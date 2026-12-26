// SPDX-License-Identifier: BSD-2-Clause-Patent
// Origin: https://github.com/lenzhang/UniXNU-xiaomipad8pro commit 3365412ecd7bfe63fd7a7c83e309a25c8bec6119
// Copyright (c) 2026 Leo Zhang.
// VideoToolbox paravirtual decoder host on the Iris VPU: H.264, HEVC, VP9 and AV1, each stream its own core session.
#include <IOKit/IOLib.h>
#include <LogLine.h>
#include <sys/proc.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include "Sm8750VideoVTWire.h"
#include "Sm8750VideoVTContract.h"
#include "Sm8750VideoVTEncHost.h"
#include "Sm8750VideoVTSurface.h"
#include "Sm8750VideoVTCallerSurface.h"
#include "../VideoOps.h"
#include "../VideoSmmu.h"
#include "../VideoStreamState.h"
#include "../VideoZeroCopy.h"
#include "../VideoLoad.h"
using namespace vtwire;
using sm8750video::native::Frame;
namespace contract = sm8750video::vtcontract;
extern "C" {
volatile uint32_t droidvm_vthost_sessions, droidvm_vthost_frames_in, droidvm_vthost_frames_out, droidvm_vthost_errors;
volatile uint32_t droidvm_vthost_error_stage, droidvm_vthost_replies, droidvm_vthost_unknown, droidvm_vthost_last_unknown;
volatile int32_t droidvm_vthost_error_value;
int arm_aperture_contains_pa(unsigned long long pa);
boolean_t pmap_valid_address(uint64_t pa);
vm_offset_t phystokv_range(uint64_t pa, vm_size_t *length);
}
namespace {
constexpr int kBadData = -12909, kUnsupported = -12910, kBadState = -12903, kDecodeError = -12911, kNoMemory = -12904;
// kVTVideoDecoderNotAvailableNowErr: the core's budget is spent; VideoToolbox's callers fall back to software for this stream.
constexpr int kNotAvailableNow = -12913, kEncoderNotAvailableNow = -12915;
constexpr int kPropNotSupported = -12900;   // the name VideoToolbox gives -12900, as the encoder host does
struct Client;
struct Session {
  Client *client = nullptr;
  uint8_t uuid[16] = {};
  uint32_t native = 0, selectedCodec = 0;
  IOLock *lock = nullptr;
  bool started=false, stopping=false, workerRunning=false;
  uint64_t invalidateRequest=0;
  unsigned unanswered=0;   // requests to the guest it has not answered
  sm8750video::codec::Config config;
  sm8750video::hevc::Entry entry;
  bool nativeInputSubmitted = false;
  sm8750video::stream::Ledger frames;
  struct Input { uint8_t *bytes=nullptr; uint32_t size=0, allocBytes=0; uint64_t reply=0, deadline=0; bool dropNoOutput=false, shown=true; } inputs[sm8750video::stream::Credits];
  contract::RejectedFrames rejected;
  bool finishWanted=false;
  uint64_t finishRequest=0;
  uint32_t finishType=0;
  // A VTTileDecompressionSession (dsts): each dtil's crop goes to its place in the canvas it names, which it holds until its
  // TDem; VideoToolbox ignores DecodeTile's status (26C5035r 0x196dfcc84), so every accepted dtil is owed exactly one TDem.
  bool tiles=false;
  struct Tile { contract::Placement at; uint8_t canvas[16]={}; sm8750video::vtsurface::Caller surface; } tile[sm8750video::stream::Credits];
  int firstError=0, closeError=0;
  uint64_t nextRequest=100;
  sm8750video::stream::Guest guest;
  uint32_t replySurfaceID=0;
  bool replyHasSurface=false;
  int replyError=0;
  uint8_t replyUuid[16]={};
  unsigned surfaceRefusals=0;
  uint64_t copyFrames=0,copyTotalUs=0,copyMaxUs=0,workerWakeups=0,irqMissed=0;
  Frame frame;
  bool zcReady = false, zcDbufPending = false;
  uint32_t dpbaExtRight = 0, dpbaExtBottom = 0;
  uint64_t zcDbufToken = 0, zcFrames = 0, zcRefused = 0;
  const char *zcLastRefusal = "none";
  int zcDbufFrameIdx = -1;
  struct ZcRaw {
    bool active = false, direct = false;
    uint32_t iova = 0;
    int slot = -1;
    uint32_t surfaceID = 0;
    uint8_t uuid[16] = {};
    sm8750video::vtsurface::Caller surface;   // held from its Dbuf reply until the frame is emitted
  } zcRaw[sm8750video::stream::Raws];
  bool frameDbufSent[sm8750video::stream::Credits] = {};
  unsigned spareSurfaces = 0; // surfaces the firmware holds beyond one for each frame: a frame that asked for one had no picture
  uint64_t currentToken=0;
  bool current=false, currentAccepted=false, currentEmitted=false, currentImage=false;
  int currentError=0;
  unsigned guestHighWater=0;
  contract::FragmentAssembler frag;
};
struct Client {
  void *transport = nullptr;
  bool (*send)(void *, const uint8_t *, uint32_t) = nullptr;
  task_t task = nullptr;
  int pid = 0;
  IOLock *lock = nullptr;
  Session *sessions[sm8750video::vload::kMaxSessions] = {};   // by the UUID each +dec names
  void *encoders[sm8750video::vload::kMaxSessions] = {};      // by the UUID each +enc names
};
Session *find(Client *c, const uint8_t uuid[16]);
void failure(Session *s, uint32_t stage, int error) {
  droidvm_vthost_errors = droidvm_vthost_errors + 1;
  droidvm_vthost_error_stage = stage;
  droidvm_vthost_error_value = error;
  if (s) { IOLockLock(s->lock); if (!s->firstError) s->firstError = error; IOLockUnlock(s->lock); sm8750_video_native_wake(); }
  IOLog("Sm8750VideoVT V5a: first-error stage %u status %d session %u\n", stage, error, s ? s->native : 0);
}
bool send(Client *c, const Writer &w, const uint8_t *b) {
  const bool ok = w.ok() && c->send(c->transport,b,w.size());
  if (ok) droidvm_vthost_replies = droidvm_vthost_replies + 1;
  else failure(nullptr,20,kDecodeError);
  return ok;
}
bool status(Client *c, const Header &h, int error) {
  uint8_t b[128]; Writer w(b,sizeof b);w.header(h.type,FlagReply,h.uuid,h.request);w.s32(cc(",err"),error);
  // A successful start or invalidate, and the "finished" answer to a second finish request, are the steps of every
  // session's close, which has its own lines. So are "not
  // supported" and "not available now", which a caller gets while it probes the decoder or the core is busy.
  const bool routine = !error || error == kPropNotSupported || error == kUnsupported || error == kNotAvailableNow ||
                       error == kEncoderNotAvailableNow ||
                       (error == kBadState && h.type == cc("dfin"));
  if (!routine)
    IOLog("Sm8750VideoVT V5a: reply %c%c%c%c request %llu status %d\n",int(h.type>>24),int((h.type>>16)&255),int((h.type>>8)&255),int(h.type&255),h.request,error);
  return send(c,w,b);
}
// The surface the client named in a Dbuf reply, as the client itself may see it.
bool lookupSurface(Session *s,uint32_t id,sm8750video::vtsurface::Caller &c){
  if(!sm8750video::vtsurface::resolve(s->client->task,id,c)){
    if(!s->surfaceRefusals++)IOLog("Sm8750VideoVT: surface %u refused to pid %d session %u\n",id,s->client->pid,s->native);
    failure(s,42,kBadData);return false;
  }
  if(contract::surface(c.layout,s->config.s.width,s->config.s.height,s->config.pixelFormat()))return true;
  sm8750video::vtsurface::release(c);failure(s,42,kBadData);return false;
}
// Through the cacheable physical aperture, cleaning each written span to PoC for non-coherent readers.
bool copyToDescriptor(const Frame &f,const contract::Surface &v,IOMemoryDescriptor *md,uint64_t baseOff,const contract::Placement *at=nullptr){
  if(!f.cpu||!md||baseOff>md->getLength()||v.size>md->getLength()-baseOff)return false;
  struct PhysicalWindow {
    IOMemoryDescriptor *md;
    uint64_t baseOff,limit;
    bool operator()(uint64_t offset,uint8_t *&va,uint64_t &len) const {
      if(offset>=limit)return false;
      IOByteCount segLen=0;
      const addr64_t pa=md->getPhysicalSegment(IOByteCount(baseOff+offset),&segLen,kIOMemoryMapperNone);
      if(!pa||!segLen)return false;
      const uint64_t maxWant=limit-offset;
      vm_size_t run=segLen<maxWant?vm_size_t(segLen):vm_size_t(maxWant);
      if(!arm_aperture_contains_pa(pa)||!pmap_valid_address(pa))return false;
      const vm_offset_t addr=phystokv_range(pa,&run);
      if(!addr||!run||run>maxWant||run>UINTPTR_MAX-addr)return false;
      va=reinterpret_cast<uint8_t *>(addr);
      len=uint64_t(run);
      return true;
    }
  } window{md,baseOff,v.size};
  struct Publisher {
    uintptr_t line;
    Publisher(){uint64_t ctr;__asm__ volatile("mrs %0, ctr_el0":"=r"(ctr));line=uintptr_t(4)<<((ctr>>16)&15);}
    void clean(const uint8_t *start,uint64_t length) const {
      if(!length)return;
      const uintptr_t step=line;
      const uintptr_t end=uintptr_t(start)+uintptr_t(length);
      for(uintptr_t a=uintptr_t(start)&~(step-1);;a+=step){
        __asm__ volatile("dc civac, %0"::"r"(a):"memory");
        if(end-a<=step)break;
      }
    }
    void finish() const {__asm__ volatile("dsb sy":::"memory");}
  } publisher;
  const uint8_t *src=const_cast<const uint8_t *>(f.cpu);
  return at?sm8750video::vtsurface::copyTileAndPublishSegments(f.layout,f.length,src,v,*at,window,publisher):
            sm8750video::vtsurface::copyAndPublishSegments(f.layout,f.length,src,v,window,publisher);
}
// The decoded picture into the client's surface, inside IOSurface's device lock.
bool copyFrame(Session *s,const Frame &f,sm8750video::vtsurface::Caller &c) {
  if(!f.memory || f.memory->getLength()<f.length || !f.cpu || !contract::layout(f.layout,f.length) || !contract::surface(c.layout,f.layout.width,f.layout.height,f.layout.format)){failure(s,60,kBadData);return false;}
  const IOReturn prepared=c.memory->prepare();
  if(prepared){failure(s,61,int(prepared));return false;}
  bool ok=sm8750video::vtsurface::lock(c,sm8750video::vtsurface::kLockWrite);
  if(ok){
    ok=copyToDescriptor(f,c.layout,c.memory,c.offset);
    sm8750video::vtsurface::unlock(c);
  }
  const IOReturn completed=c.memory->complete();
  if(completed){failure(s,83,int(completed));ok=false;}
  if(!ok)failure(s,62,kNoMemory);
  return ok;
}
// A tile's crop into its place in the canvas, inside IOSurface's device lock.
bool copyTile(Session *s,const Frame &f,Session::Tile &t) {
  if(!f.memory || f.memory->getLength()<f.length || !f.cpu || !contract::layout(f.layout,f.length) ||
     !contract::placement(t.surface.layout,f.layout.format,f.layout.width,f.layout.height,t.at)){failure(s,60,kBadData);return false;}
  const IOReturn prepared=t.surface.memory->prepare();
  if(prepared){failure(s,61,int(prepared));return false;}
  bool ok=sm8750video::vtsurface::lock(t.surface,sm8750video::vtsurface::kLockWrite);
  if(ok){
    ok=copyToDescriptor(f,t.surface.layout,t.surface.memory,t.surface.offset,&t.at);
    sm8750video::vtsurface::unlock(t.surface);
  }
  const IOReturn completed=t.surface.memory->complete();
  if(completed){failure(s,83,int(completed));ok=false;}
  if(!ok)failure(s,62,kNoMemory);
  return ok;
}
uint64_t nowUs(){uint64_t t;clock_get_uptime(&t);uint64_t ns;absolutetime_to_nanoseconds(t,&ns);return ns/1000;}
uint64_t nowMs(){uint64_t t;clock_get_uptime(&t);uint64_t ns;absolutetime_to_nanoseconds(t,&ns);return ns/1000000;}
void releaseSurfaces(Session *s){
  for(auto &zr:s->zcRaw){sm8750video::vtsurface::release(zr.surface);zr={};}
  for(auto &t:s->tile){sm8750video::vtsurface::release(t.surface);t={};}
}
// The message a frame's or tile's original request and completion use.
uint32_t replyType(const Session *s){return s->tiles?cc("dtil"):cc("dfrm");}
// Caller holds the session lock.
bool sendRequest(Session *s,const Writer &w,const uint8_t *b){
  if(!send(s->client,w,b))return false;
  ++s->unanswered;return true;
}
bool request(Session *s,Writer &w,const uint8_t *b,uint64_t id,uint32_t type){
  // Queue transport while holding the cancellation fence. The send callback
  // only appends to the receive queue; selector3/guest ACK runs independently.
  IOLockLock(s->lock);const bool live=!s->stopping&&!s->firstError;
  s->replyHasSurface=false;s->replyError=kDecodeError;
  const bool ok=live&&s->guest.begin(id,type,nowMs())&&sendRequest(s,w,b);IOLockUnlock(s->lock);
  if(live&&!ok)failure(s,30,kDecodeError);return ok;
}
// Caller holds the session lock; exactly one original reply may be claimed.
bool syncReply(Session *s,sm8750video::stream::Record &f,int error){
  const bool success=!error&&!s->stopping&&!s->firstError;
  const uint64_t id=f.completion.claimReply(success,nowMs());
  if(!id)return false;
  uint8_t b[128];Writer w(b,sizeof b);w.header(replyType(s),FlagReply,s->uuid,id);
  w.s32(cc(",err"),success?0:(error?error:kDecodeError));w.u32(cc(",inf"),0);
  return send(s->client,w,b);
}
// Demt (,frm and the Dbuf surface's UUID) or a tile's TDem (,til and its canvas's UUID; 26C5035r host 0x1972099d0).
uint32_t completionMessage(const Session *s,Writer &w,uint64_t id,int64_t token,int error,uint32_t info,const uint8_t *uuid){
  const uint32_t type=s->tiles?cc("TDem"):cc("Demt");
  w.header(type,FlagHostRequest,s->uuid,id);w.s64(s->tiles?cc(",til"):cc(",frm"),token);w.s32(cc(",err"),error);
  w.u32(cc(",inf"),info);if(uuid)w.uuid(cc(",uui"),uuid);
  return type;
}
void emitCompletion(Session *s,int error,bool image,const uint8_t *uuid){
  IOLockLock(s->lock);auto *record=s->currentAccepted?s->frames.find(s->currentToken):nullptr;
  const bool allowed=!s->stopping&&!s->firstError&&(!record||(!record->completion.expired(nowMs())&&record->completion.claimEmit()));
  const uint32_t async=record?(record->flags&1):1;IOLockUnlock(s->lock);
  if(!allowed)return;
  uint8_t b[192];const uint64_t id=s->nextRequest++;Writer w(b,sizeof b);
  // Asynchronous=1, FrameDropped=2.
  const uint32_t type=completionMessage(s,w,id,int64_t(s->currentToken),error,contract::completionInfo(async,image,error),uuid);
  s->currentError=error;s->currentImage=image&&!error;
  const bool sent=request(s,w,b,id,type);
  IOLockLock(s->lock);s->currentEmitted=sent;if(s->currentAccepted){auto *f=s->frames.find(s->currentToken);if(f){f->completion.sent(sent);if(sent||f->completion.synchronous)f->phase=sm8750video::stream::Phase::Emitted;}}IOLockUnlock(s->lock);
}
// A NULL no-output completion has no Dbuf UUID.
void emitFrame(Session *s,int error,const uint8_t *uuid=nullptr){emitCompletion(s,error,uuid!=nullptr,uuid);}
// The current tile, its canvas released: the copy failed or there was no picture to place.
void emitTile(Session *s,unsigned index,int error,bool image){
  sm8750video::vtsurface::release(s->tile[index].surface);
  uint8_t canvas[16];memcpy(canvas,s->tile[index].canvas,16);
  emitCompletion(s,error,image,canvas);
}
void settleCurrent(Session *s){
  IOLockLock(s->lock);
  if(s->currentAccepted && !s->frames.retire(s->currentToken) && !s->stopping){
    IOLockUnlock(s->lock);failure(s,73,kBadState);return;
  }
  s->guest.clear();s->current=false;s->currentAccepted=false;s->currentEmitted=false;
  IOLockUnlock(s->lock);
}
bool sendDbuf(Session *s,uint64_t token){
  uint8_t b[128];const uint64_t id=s->nextRequest++;Writer w(b,sizeof b);
  w.header(cc("Dbuf"),FlagHostRequest,s->uuid,id);w.s64(cc(",frm"),int64_t(token));
  return request(s,w,b,id,cc("Dbuf"));
}
bool deliverStageA(Session *s,uint32_t surfaceID,const uint8_t uuid[16],bool hasSurface,int replyError){
  sm8750video::vtsurface::Caller c;bool ok=!replyError&&hasSurface&&lookupSurface(s,surfaceID,c);
  IOLockLock(s->lock);const bool cancelled=s->stopping;IOLockUnlock(s->lock);
  if(ok&&!cancelled){
    const uint64_t copyStart=nowUs();
    ok=copyFrame(s,s->frame,c);
    if(ok){
      const uint64_t copyUs=nowUs()-copyStart;
      ++s->copyFrames;
      s->copyTotalUs+=copyUs;
      if(copyUs>s->copyMaxUs)s->copyMaxUs=copyUs;
    }
  }else ok=false;
  sm8750video::vtsurface::release(c);
  const int released=sm8750_video_native_frame_release_ext(s->native,&s->frame,0,-1,false);
  if(released){failure(s,74,released);return false;}
  if(cancelled)return false;
  emitFrame(s,ok?0:kDecodeError,hasSurface?uuid:nullptr);
  return true;
}
// Caller holds the session lock. Never wait inside selector3: its caller holds the guest send mutex
// that Dbuf/Demt acknowledgement needs.
bool answerAdmission(Session *s,sm8750video::stream::Record &f,uint64_t id,bool deferred=false){
  // Cancellation may have happened between the worker's loop check and this
  // lock acquisition. Test it atomically with success enqueue/publication.
  if(s->stopping||s->firstError||f.phase!=sm8750video::stream::Phase::Admitting)return false;
  uint8_t b[128];Writer w(b,sizeof b);w.header(replyType(s),FlagReply,s->uuid,id);
  w.s32(cc(",err"),0);w.u32(cc(",inf"),1);
  const bool sent=send(s->client,w,b);
  if(sent)s->frames.publish(f.token);
  else {
    // Only an immediate selector return can transfer completion ownership to
    // Apple's transport-error path. A deferred request still needs its reply.
    if(!deferred){f.phase=sm8750video::stream::Phase::Emitted;f.completion.forgo();}
    s->stopping=true;
  }
  return sent;
}
// Caller holds the session lock. A frame that ends without a picture: Asynchronous=1, FrameDropped=2. Invalidation is no error.
void emitDropped(Session *s,uint64_t token,const uint8_t *canvas){
  uint8_t b[192];Writer w(b,sizeof b);
  completionMessage(s,w,s->nextRequest++,int64_t(token),s->invalidateRequest&&!s->firstError?0:kDecodeError,3,canvas);
  sendRequest(s,w,b);
}
// Caller holds the session lock. On this answer VideoToolbox drops the guest's session, which every Demt needs, and then waits
// for the frames without a limit (VTDecompressionSessionInvalidate, macOS 27.3.1): the guest must have taken every Demt first.
void answerInvalidate(Session *s){
  if(!s->invalidateRequest||s->workerRunning||s->unanswered)return;
  Header h;h.type=cc("dinv");h.request=s->invalidateRequest;memcpy(h.uuid,s->uuid,16);
  status(s->client,h,s->closeError?kDecodeError:0);
}
void attributes(Session *s,uint32_t codedW,uint32_t codedH);
void worker(void *arg,wait_result_t){
  Session *s=static_cast<Session *>(arg);thread_set_thread_name(current_thread(),"sm8750-video-v6");
  const uint64_t irqStart=sm8750_video_native_irq_count();
  for(;;){
    // Capture event generation before checking session state and HFI queues so
    // any decoder IRQ or client message arriving mid-pass skips blocking.
    const uint32_t seen=sm8750_video_native_event_seq();
    bool progress=false;
    IOLockLock(s->lock);const bool stopping=s->stopping||s->firstError;IOLockUnlock(s->lock);if(stopping)break;
    IOLockLock(s->lock);
    auto *admission=s->frames.nextAdmission();
    bool expired=false;
    for(const auto &f:s->frames.frames)if(f.phase!=sm8750video::stream::Phase::Free&&f.completion.expired(nowMs()))expired=true;
    if(admission&&!s->stopping&&!s->firstError){
      auto &in=s->inputs[unsigned(admission-s->frames.frames)];
      expired=expired||(in.reply&&nowMs()>=in.deadline);
      if(!expired&&in.reply&&s->frames.replyReady()){
        const uint64_t reply=in.reply;
        if(answerAdmission(s,*admission,reply,true)){in.reply=in.deadline=0;progress=true;}
      }
    }
    const bool admissionStopped=s->stopping||s->firstError;
    IOLockUnlock(s->lock);
    // QT's asynchronous PV request has a 1.1 s reply deadline. A held reply
    // must fail explicitly while there is still time to wake that caller.
    if(expired){failure(s,77,kDecodeError);break;}
    if(admissionStopped)break;
    // StartSession already prepared input. Observe idle HFI errors too, before
    // the first AU and while waiting for a guest surface or Demt ACK.
    {const int rc=sm8750_video_native_poll(s->native,&s->frame);if(rc<0){failure(s,70,rc);break;}if(!rc)progress=true;}
    IOLockLock(s->lock);const uint32_t stage=s->guest.type;const bool replied=s->guest.replied;
    const int replyError=s->replyError;const bool hasSurface=s->replyHasSurface;
    const uint32_t surfaceID=s->replySurfaceID;uint8_t uuid[16];memcpy(uuid,s->replyUuid,16);
    const bool timedOut=s->guest.expired(nowMs());
    IOLockUnlock(s->lock);
    if(timedOut){failure(s,30,kDecodeError);break;}
    if(stage&&replied){
      progress=true;
      if(stage==cc("Dbuf")){
        if(s->zcDbufPending){
          IOLockLock(s->lock);s->guest.clear();const bool cancelled=s->stopping;IOLockUnlock(s->lock);
          s->zcDbufPending=false;s->zcDbufToken=0;s->zcDbufFrameIdx=-1;
          if(cancelled)break;
          if(replyError||!hasSurface){
            const int freeIdx=sm8750_video_native_raw_free_index(s->native);
            if(freeIdx<0){failure(s,31,replyError?replyError:kDecodeError);break;}
            const int rrc=sm8750_video_native_raw_requeue(s->native,uint32_t(freeIdx),0,-1);
            if(rrc){failure(s,74,rrc);break;}
            ++s->zcRefused;
            if(s->zcRefused==1||strcmp(s->zcLastRefusal,"dbuf-unavailable"))
              IOLog("Sm8750VideoVT: zerocopy copy-fallback dbuf-unavailable session %u err %d surf %u\n",
                    s->native,replyError,unsigned(hasSurface));
            s->zcLastRefusal="dbuf-unavailable";
          }else{
            bool dupActive=false;
            for(unsigned j=0;j<sm8750video::stream::Raws;++j)
              if(s->zcRaw[j].active&&s->zcRaw[j].surfaceID==surfaceID){dupActive=true;break;}
            if(dupActive){failure(s,86,kBadState);break;}
            sm8750video::native::Layout l;sm8750video::vtsurface::Caller c;
            const bool gotSurf=sm8750_video_native_layout(s->native,&l)&&lookupSurface(s,surfaceID,c);
            if(!gotSurf){sm8750video::vtsurface::release(c);failure(s,42,kBadData);break;}
            const int freeIdx=sm8750_video_native_raw_free_index(s->native);
            if(freeIdx<0||freeIdx>=int(sm8750video::stream::Raws)||s->zcRaw[freeIdx].active){
              sm8750video::vtsurface::release(c);
              failure(s,75,kBadState);break;
            }
            const auto plan=contract::zeroCopyPlan(l,c.layout,c.offset,sm8750video::vsmmu::kZeroCopyBytes);
            const char *refusal=plan.refused;
            uint32_t zcIova=0;int zcSlot=-1;int bindRc=0;
            if(!refusal){
              // The VPU writes the surface from here to the frame's FBD: hold IOSurface's device lock that long.
              if(!sm8750video::vtsurface::lock(c,sm8750video::vtsurface::kLockWrite)){
                refusal="lock";
              }else{
                bindRc=sm8750_video_native_zerocopy_bind(s->native,c.memory,plan.offset,l.bytes,&zcIova,&zcSlot);
                if(bindRc==sm8750video::kErrSmmu){
                  sm8750video::vtsurface::release(c);
                  failure(s,70,bindRc);break;
                }
                if(bindRc==1)refusal="slot-busy";
                else if(bindRc==sm8750video::kErrNoMemory)refusal="slots-full";
                else if(bindRc!=0)refusal="memory";
                if(refusal)sm8750video::vtsurface::unlock(c);
              }
            }
            if(!refusal){
              const int rrc=sm8750_video_native_raw_requeue(s->native,uint32_t(freeIdx),zcIova,zcSlot);
              if(rrc){
                sm8750_video_native_zerocopy_release_inflight(s->native,zcSlot);
                sm8750video::vtsurface::release(c);
                failure(s,74,rrc);break;
              }
              auto &zr=s->zcRaw[freeIdx];
              zr.active=true;zr.direct=true;zr.iova=zcIova;zr.slot=zcSlot;zr.surfaceID=surfaceID;
              memcpy(zr.uuid,uuid,16);zr.surface=c;
            }else{
              const contract::Surface &v=c.layout;
              ++s->zcRefused;
              if(s->zcRefused==1||strcmp(s->zcLastRefusal,refusal))
                erhai_log::logf("Sm8750VideoVT: ",
                      "zerocopy copy-fallback %s session %u sid %u fmt %08x/%08x p0 %llu/%llu p1 %llu/%llu want %u/%u crop %u/%u bindRc %d",
                      refusal,s->native,surfaceID,v.format,l.format,v.plane[0].offset,v.plane[0].stride,
                      v.plane[1].offset,v.plane[1].stride,l.stride,l.uvOffset,l.cropLeft,l.cropTop,bindRc);
              s->zcLastRefusal=refusal;
              const int rrc=sm8750_video_native_raw_requeue(s->native,uint32_t(freeIdx),0,-1);
              if(rrc){
                sm8750video::vtsurface::release(c);
                failure(s,74,rrc);break;
              }
              auto &zr=s->zcRaw[freeIdx];
              zr.active=true;zr.direct=false;zr.iova=0;zr.slot=-1;zr.surfaceID=surfaceID;
              memcpy(zr.uuid,uuid,16);zr.surface=c;
            }
          }
        }else{
          if(!deliverStageA(s,surfaceID,uuid,hasSurface,replyError))break;
        }
      }else{
        if(replyError){failure(s,31,replyError);break;}
        if(s->currentAccepted&&s->currentImage)droidvm_vthost_frames_out=droidvm_vthost_frames_out+1;
        IOLockLock(s->lock);auto *completed=s->currentAccepted?s->frames.find(s->currentToken):nullptr;
        bool syncFailed=false;
        if(completed){
          if(!completed->completion.ack())syncFailed=true;
          else if(completed->completion.synchronous&&!syncReply(s,*completed,s->currentError))syncFailed=true;
        }
        IOLockUnlock(s->lock);
        if(syncFailed){failure(s,78,kDecodeError);break;}
        settleCurrent(s);
      }
    }
    if(!s->current&&!s->zcDbufPending){
      contract::RejectedFrame rejected;
      IOLockLock(s->lock);const bool reject=s->rejected.pop(rejected);IOLockUnlock(s->lock);
      if(reject){progress=true;s->current=true;s->currentToken=uint64_t(rejected.token);s->currentAccepted=false;emitFrame(s,rejected.error);}
      else if(s->frame.hasFrame()){
        progress=true;
        IOLockLock(s->lock);auto *f=s->frames.find(s->frame.token);
        const bool valid=f&&f->phase==sm8750video::stream::Phase::Submitted;
        const uint32_t flags=valid?f->flags:0;
        const int fIdx=valid?int(f-s->frames.frames):-1;
        if(valid)f->phase=sm8750video::stream::Phase::Delivering;
        IOLockUnlock(s->lock);
        if(!valid){failure(s,75,kBadData);break;}
        s->current=true;s->currentAccepted=true;s->currentToken=s->frame.token;
        if((flags&2)||s->frame.noOutput){
          uint32_t nextIova=0;int nextSlot=-1;bool requeue=false;
          if(s->frame.index!=~0u&&s->frame.index<sm8750video::stream::Raws&&s->zcRaw[s->frame.index].active){
            auto &zr=s->zcRaw[s->frame.index];
            if((zr.direct&&zr.slot!=s->frame.zeroCopySlot)||(!zr.direct&&s->frame.zeroCopySlot>=0)){failure(s,75,kBadData);break;}
            nextIova=zr.direct?zr.iova:0;nextSlot=zr.direct?zr.slot:-1;requeue=true;
          }else if(s->frame.zeroCopySlot>=0){failure(s,75,kBadData);break;}
          const int released=sm8750_video_native_frame_release_ext(s->native,&s->frame,nextIova,nextSlot,requeue);
          if(released){failure(s,74,released);break;}
          if(!(flags&2)&&!s->tiles&&s->frameDbufSent[fIdx])++s->spareSurfaces;
          if(s->tiles)emitTile(s,unsigned(fIdx),0,false);else emitFrame(s,0);
        }else if(s->frame.index<sm8750video::stream::Raws&&s->zcRaw[s->frame.index].active){
          auto &zr=s->zcRaw[s->frame.index];
          if((zr.direct&&zr.slot!=s->frame.zeroCopySlot)||(!zr.direct&&s->frame.zeroCopySlot>=0)){failure(s,75,kBadData);break;}
          uint8_t zcUuid[16];memcpy(zcUuid,zr.uuid,16);
          if(zr.direct){
            const int released=sm8750_video_native_frame_release_ext(s->native,&s->frame,0,-1,false);
            sm8750video::vtsurface::release(zr.surface);
            zr={};
            if(released){failure(s,74,released);break;}
            ++s->zcFrames;
            emitFrame(s,0,zcUuid);
          }else{
            const uint64_t copyStart=nowUs();
            const bool ok=copyFrame(s,s->frame,zr.surface);
            if(ok){
              const uint64_t copyUs=nowUs()-copyStart;
              ++s->copyFrames;s->copyTotalUs+=copyUs;if(copyUs>s->copyMaxUs)s->copyMaxUs=copyUs;
            }
            sm8750video::vtsurface::release(zr.surface);
            zr={};
            const int released=sm8750_video_native_frame_release_ext(s->native,&s->frame,0,-1,false);
            if(released){failure(s,74,released);break;}
            emitFrame(s,ok?0:kDecodeError,zcUuid);
          }
        }else if(s->tiles){
          if(s->frame.zeroCopySlot>=0){failure(s,75,kBadData);break;}
          const uint64_t copyStart=nowUs();
          const bool ok=copyTile(s,s->frame,s->tile[fIdx]);
          if(ok){
            const uint64_t copyUs=nowUs()-copyStart;
            ++s->copyFrames;s->copyTotalUs+=copyUs;if(copyUs>s->copyMaxUs)s->copyMaxUs=copyUs;
          }
          const int released=sm8750_video_native_frame_release_ext(s->native,&s->frame,0,-1,false);
          if(released){failure(s,74,released);break;}
          emitTile(s,unsigned(fIdx),ok?0:kDecodeError,ok);
        }else{
          if(s->frame.zeroCopySlot>=0){failure(s,75,kBadData);break;}
          uint64_t dbufTok=s->currentToken;
          IOLockLock(s->lock);
          if(fIdx>=0&&!s->frameDbufSent[fIdx]){
            s->frameDbufSent[fIdx]=true;
          }else{
            int bestIdx=-1;uint64_t bestSerial=UINT64_MAX;
            for(unsigned i=0;i<sm8750video::stream::Credits;++i){
              const auto &lf=s->frames.frames[i];
              if((lf.phase==sm8750video::stream::Phase::Queued||lf.phase==sm8750video::stream::Phase::SyncQueued||
                  lf.phase==sm8750video::stream::Phase::Submitted)&&
                 !(lf.flags&2)&&!s->frameDbufSent[i]&&!s->inputs[i].dropNoOutput&&lf.serial<bestSerial){
                bestSerial=lf.serial;bestIdx=int(i);
              }
            }
            if(bestIdx>=0){s->frameDbufSent[bestIdx]=true;dbufTok=s->frames.frames[bestIdx].token;}
            else{dbufTok=s->currentToken;++s->spareSurfaces;}
          }
          IOLockUnlock(s->lock);
          sendDbuf(s,dbufTok);
        }
      }
    }
    if(s->zcReady&&!s->current&&!s->zcDbufPending&&!s->frame.hasFrame()){
      const int freeIdx=sm8750_video_native_raw_free_index(s->native);
      if(freeIdx>=0||s->spareSurfaces){
        IOLockLock(s->lock);
        int pickIdx=-1;uint64_t pickSerial=UINT64_MAX,pickTok=0;bool pickNoOut=false;
        for(unsigned i=0;i<sm8750video::stream::Credits;++i){
          const auto &f=s->frames.frames[i];
          if((f.phase==sm8750video::stream::Phase::Queued||f.phase==sm8750video::stream::Phase::SyncQueued||
              f.phase==sm8750video::stream::Phase::Submitted)&&!s->frameDbufSent[i]&&!s->inputs[i].dropNoOutput&&f.serial<pickSerial){
            pickSerial=f.serial;pickIdx=int(i);pickTok=f.token;pickNoOut=(f.flags&2)!=0||s->tiles; // a tile's place is known: no Dbuf
          }
        }
        const bool spare=pickIdx>=0&&!pickNoOut&&s->spareSurfaces;
        if(freeIdx<0&&!spare)pickIdx=-1;
        if(pickIdx>=0){
          s->frameDbufSent[pickIdx]=true;
          if(spare)--s->spareSurfaces;
          else if(!pickNoOut){s->zcDbufPending=true;s->zcDbufToken=pickTok;s->zcDbufFrameIdx=pickIdx;}
        }
        IOLockUnlock(s->lock);
        if(pickIdx>=0){
          progress=true;
          if(spare)continue;
          if(pickNoOut){
            const int rrc=sm8750_video_native_raw_requeue(s->native,uint32_t(freeIdx),0,-1);
            if(rrc){failure(s,74,rrc);break;}
          }else if(!sendDbuf(s,pickTok)){s->zcDbufPending=false;s->zcDbufToken=0;s->zcDbufFrameIdx=-1;break;}
        }
      }
    }
    // A dropped initial RASL frame completes with a null image without HFI or Dbuf; EBD frees DMA input,
    // never frame credit.
    IOLockLock(s->lock);
    auto *queued=s->frames.nextQueued();int chosen=queued?int(queued-s->frames.frames):-1;
    const bool dropChosen=chosen>=0&&s->inputs[chosen].dropNoOutput;
    if(dropChosen){
      bool earlierInFlight=false;
      for(unsigned i=0;i<sm8750video::stream::Credits;++i){
        const auto &f=s->frames.frames[i];
        if(f.phase!=sm8750video::stream::Phase::Free&&f.serial<queued->serial){earlierInFlight=true;break;}
      }
      if(earlierInFlight||s->current||s->zcDbufPending||s->frame.hasFrame()){
        chosen=-1;
      }else{
        s->inputs[chosen].dropNoOutput=false;
        queued->phase=sm8750video::stream::Phase::Delivering;
        s->current=true;s->currentAccepted=true;s->currentToken=queued->token;
      }
    }else if(chosen>=0&&s->zcReady&&!(queued->flags&2)&&!s->frameDbufSent[chosen]){
      chosen=-1;
    }
    IOLockUnlock(s->lock);
    if(dropChosen&&chosen>=0){
      progress=true;
      if(s->tiles)emitTile(s,unsigned(chosen),0,false);else emitFrame(s,0);
    }else if(chosen>=0){
      auto &in=s->inputs[chosen];auto &record=s->frames.frames[chosen];
      const int rc=sm8750_video_native_submit(s->native,in.bytes,in.size,record.token,in.shown);
      if(rc<0){failure(s,70,rc);break;}
      if(!rc){
        progress=true;
        IOFree(in.bytes,in.allocBytes);in={};
        IOLockLock(s->lock);if(!s->stopping)record.phase=sm8750video::stream::Phase::Submitted;IOLockUnlock(s->lock);
        if(!s->zcReady){
          if(!sm8750_video_native_zerocopy_init(s->native)){failure(s,70,kNoMemory);break;}
          sm8750video::native::Layout l;
          if(!sm8750_video_native_layout(s->native,&l)){failure(s,70,kBadState);break;}
          const auto wantA=sm8750video::zerocopy::directAttributes(l.width,l.height,l.codedWidth,l.codedHeight,l.bitdepth);
          if(!s->tiles&&(wantA.extendedPixelsRight!=s->dpbaExtRight||wantA.extendedPixelsBottom!=s->dpbaExtBottom))
            attributes(s,l.codedWidth,l.codedHeight);
          s->zcReady=true;
        }
      }
    }
    IOLockLock(s->lock);const bool finish=s->finishWanted;const bool rejectedPending=s->rejected.count!=0;IOLockUnlock(s->lock);
    if(finish&&chosen<0&&!s->current&&!s->zcDbufPending&&!s->frame.hasFrame()&&!rejectedPending){
      // Finish is a join, not EOS: keep pumping pictures and guest ACKs (preroll calls it with its first
      // picture in flight).
      IOLockLock(s->lock);const bool done=s->frames.pending==0;
      Header h;h.type=s->finishType;h.request=s->finishRequest;memcpy(h.uuid,s->uuid,16);
      const bool answered=done&&!s->stopping&&!s->firstError;
      if(answered){s->finishWanted=false;status(s->client,h,0);progress=true;}
      IOLockUnlock(s->lock);
    }
    if(progress)continue;
    // Block until decoder IRQ, client input/reply/finish, stop/invalidate, or
    // the nearest active progress/guest/admission deadline (no periodic polling).
    const uint64_t nativeDeadlineUs=sm8750_video_native_deadline_us(s->native);
    uint64_t deadlineUs=nativeDeadlineUs;
    IOLockLock(s->lock);
    const bool stoppingNow=s->stopping||s->firstError;
    const bool guestWaiting=s->guest.type&&!s->guest.replied;
    if(guestWaiting){
      const uint64_t d=s->guest.deadline*1000ull;
      if(d<deadlineUs)deadlineUs=d;
    }
    for(const auto &f:s->frames.frames){
      if(f.phase!=sm8750video::stream::Phase::Free&&f.completion.synchronous&&!f.completion.replied){
        const uint64_t d=f.completion.deadline*1000ull;
        if(d<deadlineUs)deadlineUs=d;
      }
    }
    for(unsigned i=0;i<sm8750video::stream::Credits;++i){
      if(s->inputs[i].reply){
        const uint64_t d=s->inputs[i].deadline*1000ull;
        if(d<deadlineUs)deadlineUs=d;
      }
    }
    IOLockUnlock(s->lock);
    if(stoppingNow)continue;
    const uint64_t irqBefore=sm8750_video_native_irq_count();
    const int waited=sm8750_video_native_wait(seen,deadlineUs);
    if(waited==1||waited==2)++s->workerWakeups;
    if((waited==2||waited==3)&&nativeDeadlineUs!=UINT64_MAX&&!guestWaiting&&sm8750_video_native_irq_count()==irqBefore){
      ++s->irqMissed;
      IOLog("Sm8750VideoVT: progress timeout without decoder IRQ, polling HFI queue (session %u missed %llu irqs %llu)\n",
            s->native,(unsigned long long)s->irqMissed,(unsigned long long)irqBefore);
      if(deadlineUs<nativeDeadlineUs){
        // Admission/sync timeout fired before nativeDeadlineUs: still poll HFI once.
        const int rc=sm8750_video_native_poll(s->native,&s->frame);
        if(rc<0){failure(s,70,rc);break;}
      }
    }
  }
  // Cancellation suppresses success before STOP/CLOSE. Old epoch replies cannot
  // enter a new session: teardown joins this worker before releasing the client.
  IOLockLock(s->lock);s->stopping=true;s->guest.cancel();
  const bool finish=s->finishWanted;const uint64_t finishID=s->finishRequest;s->finishWanted=false;
  // Whatever ended the session, each accepted frame completes exactly once.
  if(s->current && !s->currentAccepted && !s->currentEmitted)emitDropped(s,s->currentToken,nullptr);
  if(s->tiles)for(unsigned i=0;i<sm8750video::stream::Credits;++i)
    if(sm8750video::stream::exitEmit(s->frames.frames[i],true))emitDropped(s,s->frames.frames[i].token,s->tile[i].canvas);
  // A synchronous original has exactly one reply owner on every path; never emit a second frame after a
  // Demt attempt or allow a late successful reply.
  for(auto &f:s->frames.frames)if(f.phase!=sm8750video::stream::Phase::Free&&f.completion.synchronous){
    syncReply(s,f,kDecodeError);f.phase=sm8750video::stream::Phase::Emitted;
  }
  // A held async dfrm still blocks VT's RPC, and an error reply alone would not retire its frame (macOS 27.3): admit it, and
  // its Demt below retires it. When the reply is lost, VT's own transport-error path does.
  for(unsigned i=0;i<sm8750video::stream::Credits;++i)if(s->inputs[i].reply){
    uint8_t b[128];Writer w(b,sizeof b);w.header(replyType(s),FlagReply,s->uuid,s->inputs[i].reply);
    w.s32(cc(",err"),0);w.u32(cc(",inf"),1);
    s->inputs[i].reply=s->inputs[i].deadline=0;
    if(!send(s->client,w,b))s->frames.frames[i].phase=sm8750video::stream::Phase::Emitted;
  }
  contract::RejectedFrame rejection;
  while(s->rejected.pop(rejection))emitDropped(s,uint64_t(rejection.token),nullptr);
  if(!s->tiles)for(auto &f:s->frames.frames)if(sm8750video::stream::exitEmit(f,false))emitDropped(s,f.token,nullptr);
  s->frames.cancel();IOLockUnlock(s->lock);
  sm8750_video_native_cancel(s->native);
  if(s->frame.hasFrame())sm8750_video_native_frame_release(s->native,&s->frame);
  s->closeError=sm8750_video_native_close(s->native);
  releaseSurfaces(s);
  s->zcReady=false;s->zcDbufPending=false;s->zcDbufToken=0;s->zcDbufFrameIdx=-1;
  for(unsigned i=0;i<sm8750video::stream::Credits;++i)s->frameDbufSent[i]=false;
  s->spareSurfaces=0;
  for(auto &in:s->inputs)if(in.bytes){IOFree(in.bytes,in.allocBytes);in={};}
  if(finish){Header h;h.type=s->finishType;h.request=finishID;memcpy(h.uuid,s->uuid,16);status(s->client,h,kDecodeError);}
  const uint64_t sessionIrqs=sm8750_video_native_irq_count()-irqStart;
  erhai_log::logf("Sm8750VideoVT: ",
        "copy stats session %u frames %llu total-us %llu max-us %llu irqs %llu wakeups %llu zc-frames %llu zc-refused %llu last-refusal %s",
        s->native,(unsigned long long)s->copyFrames,(unsigned long long)s->copyTotalUs,(unsigned long long)s->copyMaxUs,
        (unsigned long long)sessionIrqs,(unsigned long long)s->workerWakeups,(unsigned long long)s->zcFrames,
        (unsigned long long)s->zcRefused,s->zcLastRefusal);
  IOLockLock(s->lock);s->native=0;s->workerRunning=false;answerInvalidate(s);
  IOLockWakeup(s->lock,&s->workerRunning,false);IOLockUnlock(s->lock);
  thread_terminate(current_thread());
}
void teardown(Session *s) {
  IOLockLock(s->lock);s->stopping=true;
  sm8750_video_native_wake();
  while(s->workerRunning)IOLockSleep(s->lock,&s->workerRunning,THREAD_UNINT);
  IOLockUnlock(s->lock);
  s->frag.reset([](void *p,uint32_t sz){IOFree(p,sz);});
  if(s->native){s->closeError=sm8750_video_native_close(s->native);s->native=0;}
  releaseSurfaces(s);
}
void destroy(Session *s){if(!s)return;teardown(s);IOLockFree(s->lock);delete s;}
Session *find(Client *c, const uint8_t uuid[16]) {
  for(Session *s:c->sessions)if(s&&!memcmp(s->uuid,uuid,16))return s;
  return nullptr;
}
bool descriptor(Client *c,const Header &h,const uint8_t *m,uint32_t n,contract::FormatReport &r,sm8750video::codec::Config *config) {
  const bool valid=contract::formatRequest(m,n,r,config);
  if(!valid)erhai_log::logf("Sm8750VideoVT V5b: ",
    "format %c%c%c%c request %llu pid %d fds-type %08x bytes %u declared %u codec %08x size %ux%u extensions %u atoms %u terminal-zero4 %u avcC %u decision %s",
    int(h.type>>24),int((h.type>>16)&255),int((h.type>>8)&255),int(h.type&255),h.request,c->pid,
    r.parameterType,r.bytes,r.declared,r.codec,r.width,r.height,r.extensionBytes,r.atomBytes,unsigned(r.terminalZero),r.avcBytes,r.decision);
  if(!valid&&!strcmp(r.decision,"hevc-native-envelope"))
    IOLog("Sm8750VideoVT V9d: HEVC decline pid %d request %llu size %ux%u native-reserve 0 before-PAS-HFI 1 status %d\n",c->pid,h.request,r.width,r.height,kUnsupported);
  return valid;
}
void attributes(Session *s,uint32_t codedW,uint32_t codedH) {
  Plist *p=new Plist();if(!p){failure(s,10,kNoMemory);return;}
  uint8_t b[768];
  const int attrs=contract::pixelBufferAttributes(*p,s->config.s.width,s->config.s.height,codedW,codedH,s->config.pixelFormat(),s->config.depth);
  Writer w(b,sizeof b);w.header(cc("Dpba"),0,s->uuid,0);w.plist(cc(",pba"),*p,attrs);send(s->client,w,b);delete p;
  const auto a=sm8750video::zerocopy::directAttributes(s->config.s.width,s->config.s.height,codedW,codedH,s->config.depth);
  s->dpbaExtRight=a.extendedPixelsRight;
  s->dpbaExtBottom=a.extendedPixelsBottom;
}
// dsta, or dsts for a tile session, which first tells the guest (TDsr, one way as 26C5035r's host 0x1972097c4 sends it)
// the canvas it writes and the tiles it takes.
int start(Session *s,const Header &h,const uint8_t *m,uint32_t n,bool tiles) {
  IOLockLock(s->lock);const bool started=s->started||s->stopping;IOLockUnlock(s->lock);if(started)return kBadState;
  contract::FormatReport r;if(!descriptor(s->client,h,m,n,r,&s->config)||s->config.format()!=s->selectedCodec)return kUnsupported;
  uint8_t requirements[contract::kTileStartBytes];Writer w(requirements,sizeof requirements);
  if(tiles){
    Plist *p=new Plist();if(!p)return kNoMemory;
    const bool fits=contract::tileStart(w,s->uuid,s->config.pixelFormat(),*sm8750video::caps::findById(s->config.codec()),*p);delete p;
    if(!fits)return kNoMemory;
  }
  const int rc=sm8750_video_native_open(&s->native);if(rc)return rc==-16?kNotAvailableNow:kDecodeError;
  if(const int prc=sm8750_video_native_prepare(s->native,&s->config)){
    s->closeError=sm8750_video_native_close(s->native);s->native=0;return prc==-16?kNotAvailableNow:kDecodeError;
  }
  const auto initAttr=sm8750video::zerocopy::directAttributes(s->config.s.width,s->config.s.height,
                                                             s->config.s.codedWidth,s->config.s.codedHeight,s->config.depth);
  s->dpbaExtRight=initAttr.extendedPixelsRight;
  s->dpbaExtBottom=initAttr.extendedPixelsBottom;
  s->tiles=tiles;s->started=true;s->workerRunning=true;thread_t t=nullptr;
  if(kernel_thread_start(worker,s,&t)!=KERN_SUCCESS){s->workerRunning=false;s->stopping=true;s->closeError=sm8750_video_native_close(s->native);s->native=0;return kNoMemory;}
  thread_deallocate(t);
  if(tiles)send(s->client,w,requirements);else attributes(s,s->config.s.codedWidth,s->config.s.codedHeight);
  IOLog("Sm8750VideoVT V11: %s native session %u %ux%u codec %08x profile %u level %u depth %u\n",tiles?"dsts tile":"dsta",
        s->native,s->config.s.width,s->config.s.height,s->config.format(),s->config.s.profile,s->config.hfiLevel(),s->config.depth);
  return 0;
}
int admit(Session *s,uint64_t request,contract::InputReport &r,sm8750video::vtsurface::Caller &canvas){
  IOLockLock(s->lock);
  if(!s->started||s->stopping||s->firstError||s->finishWanted||s->frames.pending==sm8750video::stream::Credits||s->frames.find(uint64_t(r.token))){
    IOLockUnlock(s->lock);r.decision="state-or-credit-or-duplicate";return kBadState;
  }
  bool dropNoOutput=false,craRestart=false;
  auto entry=s->entry;
  if(s->config.isHevc()){
    // After a jump a CRA starts a new sequence, as at the start of a session: its RASL pictures have no references.
    craRestart=r.restart&&r.picture.nalType==sm8750video::hevc::Cra;
    const auto admission=entry.admit(craRestart?sm8750video::hevc::BlaWithLeading:r.picture.nalType);
    if(admission==sm8750video::hevc::Admission::Refuse){IOLockUnlock(s->lock);r.decision="hevc-random-access";return kBadData;}
    dropNoOutput=admission==sm8750video::hevc::Admission::Skip;
  }
  const bool first=!dropNoOutput&&!s->nativeInputSubmitted;
  const uint32_t extra = first ? s->config.parameterBytes() : 0u;
  if (r.bytes > contract::kMaxAuBytes || extra > contract::kMaxAuBytes - r.bytes) {
    IOLockUnlock(s->lock);r.decision="sample-too-large";return kBadData;
  }
  uint8_t *input=nullptr; uint32_t allocSize=0, normalized=0;
  if(!dropNoOutput){
    allocSize = r.bytes + extra;
    input=static_cast<uint8_t *>(IOMalloc(allocSize));
    if(!input){IOLockUnlock(s->lock);r.decision="no-memory";return kNoMemory;}
    normalized = sm8750video::codec::normalize(r.data, r.bytes, input, allocSize, s->config, first, craRestart);
    if(!normalized){IOLockUnlock(s->lock);IOFree(input,allocSize);r.decision="normalize-failed";return kBadData;}
  }
  auto *record=s->frames.accept(uint64_t(r.token),r.flags,false);
  if(!record){IOLockUnlock(s->lock);if(input)IOFree(input,allocSize);r.decision="credit-or-duplicate";return kBadState;}
  s->entry=entry;
  if(!dropNoOutput)s->nativeInputSubmitted=true;
  record->completion.begin(r.flags,request,nowMs());
  const unsigned index=unsigned(record-s->frames.frames);s->inputs[index]={input,normalized,allocSize,0,0,dropNoOutput,r.picture.showFrame};
  s->frameDbufSent[index]=false;
  if(s->tiles){s->tile[index].at=r.at;memcpy(s->tile[index].canvas,r.canvas,16);s->tile[index].surface=canvas;canvas={};}
  // Successful admission keeps the session lock through reply publication so a worker failure cannot
  // settle an unpublished frame; error paths unlock themselves.
  droidvm_vthost_frames_in=droidvm_vthost_frames_in+1;return 0;
}
// A dfrm, or in a tile session a dtil with its canvas, the one surface the message carries.
int queue(Session *s,const uint8_t *m,uint32_t n,uint64_t request,contract::InputReport &r,bool tile,const uint32_t *ids,unsigned surfaces){
  if(tile!=s->tiles||!contract::inputRequest(m,n,r,s->config,tile))return kBadData;
  sm8750video::vtsurface::Caller canvas;
  if(tile&&(surfaces!=1||!ids||!sm8750video::vtsurface::resolve(s->client->task,ids[0],canvas)||
            !contract::placement(canvas.layout,s->config.pixelFormat(),s->config.s.width,s->config.s.height,r.at))){
    sm8750video::vtsurface::release(canvas);r.decision="tile-canvas";return kBadData;
  }
  const int rc=admit(s,request,r,canvas);
  sm8750video::vtsurface::release(canvas);
  return rc;
}
void inventory(Client *c,const Header &h) {
  Plist *p=new Plist();if(!p){status(c,h,kNoMemory);return;}uint8_t b[4096];int entries[sm8750video::caps::kCodecCount]={};
  const bool ready=sm8750_video_native_ready();
  unsigned n=0;
  if(h.type==cc("decs")&&ready){
    for(unsigned i=0;i<sm8750video::caps::kCodecCount;++i)
      entries[n++]=contract::inventoryEntry(*p,sm8750video::caps::kCodecs[i]);
  } else if(h.type==cc("encs")&&ready){
    n=sm8750_video_vtenc_inventory(p,entries,sizeof(entries)/sizeof(entries[0]));
  }
  const int list=p->array(entries,n);
  Writer w(b,sizeof b);w.header(h.type,FlagReply,h.uuid,h.request);w.plist(h.type==cc("decs")?cc(",dec"):cc(",enc"),*p,list);w.u32(cc(",ver"),6);send(c,w,b);delete p;
}
void capabilities(Client *c,const Header &h,const uint8_t *m,uint32_t n){
  int32_t codec=0,version=0;
  const sm8750video::caps::CodecCaps *ccaps = paramS32(m,n,cc(",cod"),codec) ? sm8750video::caps::findByFourcc(uint32_t(codec)) : nullptr;
  const bool supported=ccaps&&paramS32(m,n,cc(",ver"),version)&&version==6&&sm8750_video_native_ready();
  if(!supported){status(c,h,kUnsupported);return;}
  Plist *p=new Plist();if(!p){status(c,h,kNoMemory);return;}uint8_t b[2048];
  const int root=contract::capabilities(*p,*ccaps);Writer w(b,sizeof b);
  w.header(h.type,FlagReply,h.uuid,h.request);w.s32(cc(",err"),0);w.u32(cc(",ver"),6);w.plist(cc(",dca"),*p,root);send(c,w,b);delete p;
}
void properties(Client *c,const Header &h,bool value) {
  Plist *p=new Plist();if(!p){status(c,h,kNoMemory);return;}uint8_t b[512];int root;
  if(value){
    Session *s=find(c,h.uuid);bool hardware=false;
    if(s){IOLockLock(s->lock);hardware=s->started&&!s->stopping;IOLockUnlock(s->lock);}
    root=p->boolean(hardware);
  }
  else{
    const int keys[]={p->string("PropertyType"),p->string("ReadWriteStatus")};const int values[]={p->string("Boolean"),p->string("ReadOnly")};
    const int name=p->string("UsingHardwareAcceleratedVideoDecoder"),type=p->dict(keys,values,2);root=p->dict(&name,&type,1);
  }
  Writer w(b,sizeof b);w.header(h.type,FlagReply,h.uuid,h.request);w.s32(cc(",err"),0);w.plist(value?cc(",val"):cc(",sup"),*p,root);send(c,w,b);delete p;
}
}
extern "C" {
bool droidvm_vthost_available(void){return sm8750_video_native_ready();}
void *droidvm_vthost_client_open(void *transport,bool (*sendFn)(void *,const uint8_t *,uint32_t),task_t task,int pid) {
  Client *c=new Client();if(!c)return nullptr;c->lock=IOLockAlloc();if(!c->lock){delete c;return nullptr;}
  c->transport=transport;c->send=sendFn;c->task=task;c->pid=pid;return c;
}
void droidvm_vthost_client_close(void *host){Client *c=static_cast<Client *>(host);if(!c)return;for(void *&e:c->encoders)sm8750_video_vtenc_destroy(&e);for(Session *&s:c->sessions){destroy(s);s=nullptr;}IOLockFree(c->lock);delete c;}
int droidvm_vthost_message(void *host,const uint8_t *m,uint32_t n,const uint32_t *ids,unsigned surfaces) {
  Client *c=static_cast<Client *>(host);Header h;if(!c||!m||n>contract::kMaxMessageBytes||!header(m,n,h))return -1;
  if(h.type==cc("dcan")){
    if(h.flags!=FlagRequest&&h.flags!=0){
      IOLog("Sm8750VideoVT V5b: dcan request %llu pid %d decision message-flags status -1 transport-rejected 1 no-answer 1\n",h.request,c->pid);
      return -1;
    }
  }
  if(!contract::message(m,n)){
    if(h.type==cc("dcan"))IOLog("Sm8750VideoVT V5b: dcan request %llu pid %d decision message-layout status -1 transport-rejected 1 no-answer 1\n",h.request,c->pid);
    return -1;
  }
  if(sm8750video::vtenc::isEncoderMessage(h.type)){
    const sm8750video::vtenc::HostCallbacks cb{c->transport,c->send,c->task,c->pid};
    IOLockLock(c->lock);
    void *none=nullptr,**slot=&none;
    for(void *&e:c->encoders)if(e&&sm8750_video_vtenc_owns(e,h.uuid)){slot=&e;break;}
    if(slot==&none&&h.type==cc("+enc")){
      for(void *&e:c->encoders)if(!e){slot=&e;break;}
      if(slot==&none){status(c,h,kEncoderNotAvailableNow);IOLockUnlock(c->lock);return 0;}
    }
    const int rc=sm8750_video_vtenc_message(slot,&cb,m,n,ids,surfaces);
    IOLockUnlock(c->lock);
    return rc;
  }
  Session *s=nullptr;
  if(h.flags==FlagGuestReply){
    IOLockLock(c->lock);s=find(c,h.uuid);IOLockUnlock(c->lock);
    if(!s)return -1;
    int32_t error=0;paramS32(m,n,cc(",err"),error);Param uuid;bool hasSurface=false;
    if(h.type==cc("Dbuf")&&!error){
      hasSurface=surfaces==1&&param(m,n,cc(",uui"),uuid)&&uuid.type==cc("=uui")&&uuid.size==16;
      if(!hasSurface)error=kDecodeError;
    }
    IOLockLock(s->lock);
    const bool owed=s->unanswered>0;
    const bool awaited=!s->stopping&&!s->guest.expired(nowMs())&&s->guest.reply(h.request,h.type);
    if(awaited){s->replyError=error;s->replyHasSurface=hasSurface;if(hasSurface){s->replySurfaceID=ids[0];memcpy(s->replyUuid,uuid.value,16);}}
    if(owed){--s->unanswered;answerInvalidate(s);}
    IOLockUnlock(s->lock);
    if(awaited)sm8750_video_native_wake();
    return owed?0:-1;
  }
  const bool sample=h.type==cc("dfrm")||h.type==cc("dtil");
  const bool fragment=(h.flags==FlagFragment&&sample);
  if(!fragment&&h.flags!=FlagRequest&&h.flags!=0){
    if(sample)
      IOLog("Sm8750VideoVT: dfrm rejected pid %d request %llu flags %u decision message-flags status %d\n",c->pid,h.request,h.flags,kBadData);
    return kBadData;
  }
  IOLockLock(c->lock);
  s=find(c,h.uuid);const bool owned=s!=nullptr;
  if(h.type==cc("decs")||h.type==cc("encs"))inventory(c,h);
  else if(h.type==cc("dcap"))capabilities(c,h,m,n);
  else if(h.type==cc("+dec")){
    int32_t codec=0;
    const sm8750video::caps::CodecCaps *ccaps = paramS32(m,n,cc(",cod"),codec) ? sm8750video::caps::findByFourcc(uint32_t(codec)) : nullptr;
    Session **slot=nullptr;
    for(Session *&e:c->sessions)if(!e){slot=&e;break;}
    if(owned||!ccaps)status(c,h,kUnsupported);
    else if(!slot)status(c,h,kNotAvailableNow);
    else{
      s=new Session();if(s)s->lock=IOLockAlloc();
      if(!s||!s->lock){delete s;status(c,h,kNoMemory);}
      else{
        s->selectedCodec=uint32_t(codec);s->client=c;memcpy(s->uuid,h.uuid,16);*slot=s;droidvm_vthost_sessions=droidvm_vthost_sessions+1;
        Plist *p=new Plist();if(!p)status(c,h,kNoMemory);else{
          uint8_t b[320];const int key=p->string("VTHostBuildVersion"),value=p->string("Sm8750Video native V11 AVC HEVC VP9 AV1");const int info=p->dict(&key,&value,1);
          Writer w(b,sizeof b);w.header(h.type,FlagReply,h.uuid,h.request);w.s32(cc(",err"),0);w.u32(cc(",ver"),6);w.plist(cc(",hin"),*p,info);send(c,w,b);delete p;
        }
      }
    }
  }else if(!owned){
    if(sample){
      IOLog("Sm8750VideoVT: %c%c%c%c rejected pid %d request %llu decision unowned-session status %d\n",
        int(h.type>>24),int((h.type>>16)&255),int((h.type>>8)&255),int(h.type&255),c->pid,h.request,kBadState);
      IOLockUnlock(c->lock);return kBadState;
    } // guest transport-error path retires its frame
    const bool sent=(h.flags&FlagRequest)?status(c,h,kBadState):false;
    if(h.type==cc("dcan"))IOLog("Sm8750VideoVT V5b: dcan request %llu pid %d decision uuid-session status %d can-absent 1 transport %u\n",h.request,c->pid,kBadState,unsigned(sent));
  }
  else switch(h.type){
    case cc("dsta"):case cc("dsts"):status(c,h,start(s,h,m,n,h.type==cc("dsts")));break;
    case cc("dcan"):{
      sm8750video::codec::Config *candidate=new sm8750video::codec::Config();
      contract::FormatReport r;const bool valid=candidate&&descriptor(c,h,m,n,r,candidate);
      IOLockLock(s->lock);const bool active=s->started&&!s->stopping;IOLockUnlock(s->lock);
      const bool can=active&&valid&&s->config.sameFormat(*candidate);delete candidate;uint8_t b[128];Writer w(b,sizeof b);w.header(h.type,FlagReply,h.uuid,h.request);w.s32(cc(",err"),0);w.s32(cc(",can"),can?1:0);
      send(c,w,b);
      break;
    }
    case cc("dfrm"):case cc("dtil"):{
      auto allocFn=[](uint32_t sz)->void*{return IOMalloc(sz);};
      auto freeFn=[](void *p,uint32_t sz){IOFree(p,sz);};
      if(fragment){
        IOLockLock(s->lock);
        const bool acceptFrag=s->started&&!s->stopping&&!s->firstError&&!s->finishWanted;
        IOLockUnlock(s->lock);
        if(!acceptFrag){
          s->frag.reset(freeFn);
          IOLog("Sm8750VideoVT: dfrm fragment rejected pid %d decision session-state status %d\n",c->pid,kBadState);
          IOLockUnlock(c->lock);return kBadState;
        }
        const int frc=s->frag.push(m,n,false,allocFn,freeFn);
        if(frc){
          IOLog("Sm8750VideoVT: dfrm fragment rejected pid %d bytes %u decision fragment-layout status %d\n",c->pid,n,frc);
          IOLockUnlock(c->lock);return frc;
        }
        break;
      }
      const uint8_t *msg=m;uint32_t msgLen=n;bool usedFrag=false;
      if(s->frag.active()){
        IOLockLock(s->lock);
        const bool acceptFrag=s->started&&!s->stopping&&!s->firstError&&!s->finishWanted;
        IOLockUnlock(s->lock);
        if(!acceptFrag){
          s->frag.reset(freeFn);
          IOLog("Sm8750VideoVT: dfrm final fragment rejected pid %d request %llu decision session-state status %d\n",c->pid,h.request,kBadState);
          IOLockUnlock(c->lock);return kBadState;
        }
        const int frc=s->frag.push(m,n,true,allocFn,freeFn);
        if(frc){
          IOLog("Sm8750VideoVT: dfrm final fragment rejected pid %d request %llu bytes %u decision fragment-final status %d\n",c->pid,h.request,n,frc);
          IOLockUnlock(c->lock);return frc;
        }
        msg=s->frag.buf;msgLen=s->frag.totalBytes();usedFrag=true;
      }
      contract::InputReport r;const int error=queue(s,msg,msgLen,h.request,r,h.type==cc("dtil"),ids,surfaces);
      // A rejected request belongs to Apple's immediate error completion path (a dtil's at 26C5035r 0x196e12f04).
      // Returning an error and later sending Demt or TDem would complete it twice.
      if(error){
        if(usedFrag)s->frag.reset(freeFn);
        IOLog("Sm8750VideoVT: %s rejected pid %d request %llu token %lld flags %u bytes %u decision %s status %d\n",
          s->tiles?"dtil":"dfrm",c->pid,h.request,(long long)r.token,r.flags,r.bytes,r.decision,error);
        IOLockUnlock(c->lock);return error;
      }
      auto *f=s->frames.find(uint64_t(r.token));
      const bool synchronous=!(r.flags&1);
      const bool deferred=synchronous||!s->frames.replyReady()||s->frames.nextAdmission()!=f;
      bool sent=false;
      if(!synchronous){
        if(deferred){
          auto &in=s->inputs[unsigned(f-s->frames.frames)];in.reply=h.request;in.deadline=nowMs()+900;
        }else sent=answerAdmission(s,*f,h.request);
      }
      IOLockUnlock(s->lock);
      if(usedFrag)s->frag.reset(freeFn);
      sm8750_video_native_wake();
      if(!deferred&&!sent){IOLockUnlock(c->lock);return kDecodeError;}
      break;
    }
    case cc("dfin"):case cc("dtfi"):{
      s->frag.reset([](void *p,uint32_t sz){IOFree(p,sz);});
      IOLockLock(s->lock);
      const auto decision=sm8750video::stream::finishDecision(s->started,s->invalidateRequest!=0,s->firstError!=0,
        s->workerRunning,s->stopping,s->finishWanted);
      const bool schedule=decision==sm8750video::stream::FinishDecision::Schedule;
      if(schedule){s->finishWanted=true;s->finishRequest=h.request;s->finishType=h.type;}
      IOLockUnlock(s->lock);
      if(schedule)sm8750_video_native_wake();
      if(!schedule)status(c,h,decision==sm8750video::stream::FinishDecision::Failed?kDecodeError:kBadState);break;
    }
    case cc("dinv"):
      IOLockLock(s->lock);s->stopping=true;s->invalidateRequest=h.request;answerInvalidate(s);IOLockUnlock(s->lock);
      sm8750_video_native_wake();break;
    case cc("-dec"):for(Session *&e:c->sessions)if(e==s)e=nullptr;destroy(s);break;
    case cc("dsup"):properties(c,h,false);break;
    case cc("dcop"):{Param p;char key[96]="";if(param(m,n,cc(",key"),p)&&plistString(p.value,p.size,key,sizeof key)&&!strcmp(key,"UsingHardwareAcceleratedVideoDecoder"))properties(c,h,true);else status(c,h,-12900);break;}
    case cc("dset"):case cc("dmul"):status(c,h,kPropNotSupported);break;
    default:
      droidvm_vthost_unknown=droidvm_vthost_unknown+1;droidvm_vthost_last_unknown=h.type;
      IOLog("Sm8750VideoVT: request %c%c%c%c not known, refused\n",int(h.type>>24),int((h.type>>16)&255),int((h.type>>8)&255),int(h.type&255));
      if(h.flags&FlagRequest)status(c,h,kPropNotSupported);break;
  }
  IOLockUnlock(c->lock);return 0;
}
#ifdef KERNEL
IOService **sm8750_video_surface_root_slot(void) {
  static IOService *gSurfaceRoot = nullptr;
  return &gSurfaceRoot;
}
#endif
void sm8750_video_vt_release_surface_root(void) {
  sm8750video::vtsurface::releaseSurfaceRoot();
}
}
