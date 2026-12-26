/* SPDX-License-Identifier: MIT */
/* What a program may rely on (Sm8750Gpu/gpu_abi.h), against a modelled SMMU and CP. */
#include "GpuRig.h"
#include "A830Clock.h"
#include "AdrenoPM4.h"
#include <atomic>
#include <thread>

using Tags=std::vector<uint32_t>;
static uint64_t now() {return a830Now();}

static void memory()
{
    Rig rig(UINT64_C(64)<<20);
    Client a(rig);
    const GpuBoCreated cached=a.bo(5000),combined=a.bo(Page,0),hidden=a.bo(Page,GpuBoNoCpu|GpuBoGpuReadOnly);
    CHECK(cached.bytes==2*Page && cached.cpu && combined.cpu && !hidden.cpu);
    /* The GPU sees what the CPU wrote, over every page. */
    auto *bytes=reinterpret_cast<uint8_t *>(cached.cpu);
    CHECK(!bytes[0] && !bytes[2*Page-1]);
    bytes[Page+7]=0x5a;
    const uint8_t *seen=rig.cpu(cached.iova+Page+7,true);
    CHECK(seen && *seen==0x5a);
    CHECK(rig.reach(hidden.iova) && !rig.cpu(cached.iova+2*Page));
    Rig::current()=&rig;
    CHECK(!a.wait({{a.event(3).handle,3}},0));
    /* Read only holds for the GPU. */
    Client b(rig,"other");
    GpuBoCreated fresh=b.bo(Page,GpuBoGpuReadOnly);
    CHECK(!rig.cpu(fresh.iova,true) && rig.cpu(fresh.iova));
    /* No object crosses a 4 GiB line, and different programs' objects never overlap. */
    std::vector<GpuBoCreated> all;
    for(int i=0;i<40;++i) {
        GpuBoCreated large{};
        CHECK(!(i&1?a:b).create(&large,{0,UINT64_C(300)<<20,GpuBoNew,GpuBoUnbacked|GpuBoNoCpu}));
        CHECK(large.iova%0x10000==0 && (large.iova>>32)==((large.iova+large.bytes-1)>>32) && !rig.reach(large.iova));
        for(const auto &o:all)CHECK(large.iova>=o.iova+o.bytes || o.iova>=large.iova+large.bytes);
        all.push_back(large);
    }
}

static void closing()
{
    Rig rig;
    Client a(rig);
    const auto q=a.queue();
    const GpuBoCreated b=a.bo(4*Page);
    const uint64_t physical=rig.reach(b.iova);
    const size_t resident=ram.resident();
    a.submit(q.handle,{{a.ib(1)}});
    CHECK(!rig.device.closeHandle(a.c,b.handle));
    rig.settle();
    CHECK(rig.reach(b.iova)==physical);                /* the job may be using it */
    CHECK(rig.device.closeHandle(a.c,b.handle)==kIOReturnBadArgument);
    rig.run();
    CHECK(!rig.reach(b.iova) && !ram.at(physical) && ram.resident()<resident);
    /* A program that dies in the middle of a job: the same, for everything it had. */
    Client dying(rig,"dying");
    const GpuBoCreated last=dying.bo();
    const uint64_t held=rig.reach(last.iova);
    dying.submit(dying.queue().handle,{{dying.ib(2)}});
    const int pages=rig.pages_done;
    dying.quit();
    CHECK(rig.reach(last.iova)==held && rig.pages_done==pages);
    rig.run();
    CHECK(!rig.reach(last.iova) && !ram.at(held) && rig.pages_done==pages+1 && rig.faults.empty());
}

static void imports()
{
    Rig rig;
    Client a(rig);
    std::strcpy(reinterpret_cast<char *>(a.task.place(0x100000,2*Page)),"first");
    GpuBoCreated b{};
    CHECK(!a.create(&b,{0x100000,2*Page,GpuBoPages,0}));
    CHECK(!b.cpu && !std::strcmp(reinterpret_cast<const char *>(rig.cpu(b.iova)),"first"));
    /* The program maps something else there: the object keeps the pages it was made of. */
    std::strcpy(reinterpret_cast<char *>(a.task.place(0x100000,2*Page)),"second");
    CHECK(!std::strcmp(reinterpret_cast<const char *>(rig.cpu(b.iova)),"first"));
    /* Memory the program may only read is imported for reading. */
    a.task.place(0x200000,Page);
    a.task.at[0x200000]->read_only=true;
    CHECK(!a.create(&b,{0x200000,Page,GpuBoPages,0}) && rig.reach(b.iova));
    Client fresh(rig);
    fresh.task.at[0x300000]=a.task.at[0x200000];
    CHECK(!fresh.create(&b,{0x300000,Page,GpuBoPages,0}) && !rig.reach(b.iova,true));
}

static void budget()
{
    Rig rig(UINT64_C(4)<<20,UINT64_C(1)<<20);
    Client app(rig),server(rig,"server",true);
    GpuInfo info;
    rig.device.info(app.c,&info);
    CHECK(info.budget_bytes==UINT64_C(3)<<20);         /* what it can have */
    rig.device.info(server.c,&info);
    CHECK(info.budget_bytes==UINT64_C(4)<<20);
    const GpuBoCreated b=app.bo(UINT64_C(3)<<20);
    GpuBoCreated more{};
    CHECK(app.create(&more,{0,Page,GpuBoNew,0})==kIOReturnNoResources && !more.handle);
    CHECK(!server.create(&more,{0,Page,GpuBoNew,0}));  /* the rest is the render server's */
    CHECK(!app.create(&more,{0,UINT64_C(16)<<20,GpuBoNew,GpuBoUnbacked}));   /* an address costs nothing */
    CHECK(!rig.device.closeHandle(app.c,b.handle));    /* not swept yet: the next one finds it */
    CHECK(!app.create(&more,{0,UINT64_C(2)<<20,GpuBoNew,0}));
}

static void purgeable()
{
    Rig rig;
    Client a(rig);
    const auto q=a.queue();
    const GpuBoCreated b=a.bo();
    *reinterpret_cast<uint32_t *>(b.cpu)=7;
    const uint64_t physical=rig.reach(b.iova);
    const auto state=[&](uint64_t handle,uint32_t to) {uint32_t before=99;CHECK(!rig.device.setBoState(a.c,{handle,to,0},&before));rig.settle();return before;};
    a.submit(q.handle,{{a.ib(1)}});
    CHECK(state(b.handle,GpuBoEmpty)==GpuBoKeep && rig.reach(b.iova)==physical);   /* a job is running */
    rig.run();
    CHECK(!rig.reach(b.iova) && !ram.at(physical));
    CHECK(state(b.handle,GpuBoKeep)==GpuBoEmpty && rig.cpu(b.iova) && !*rig.cpu(b.iova));
    *reinterpret_cast<uint32_t *>(b.cpu)=8;
    CHECK(state(b.handle,GpuBoVolatile)==GpuBoKeep && !rig.reach(b.iova));
    CHECK(state(b.handle,GpuBoKeep)==GpuBoVolatile && *rig.cpu(b.iova)==8);
    /* Memoryless: an address, until something needs it. */
    const GpuBoCreated later=a.bo(Page,GpuBoUnbacked|GpuBoNoCpu);
    CHECK(!rig.reach(later.iova) && state(later.handle,GpuBoKeep)==GpuBoEmpty && rig.reach(later.iova));
    uint32_t before;
    const GpuBoCreated pages=(a.task.place(0x100000,Page),[&] {GpuBoCreated p{};CHECK(!a.create(&p,{0x100000,Page,GpuBoPages,0}));return p;}());
    CHECK(rig.device.setBoState(a.c,{pages.handle,GpuBoEmpty,0},&before)==kIOReturnBadArgument);
}

/* A program wants its pages back while the sweeper takes them away: they are paid for again. */
static void purgeRace()
{
    Rig rig;
    Client a(rig);
    const GpuBoCreated b=a.bo(4*Page);
    Pages &pages=*Pages::newest;
    const uint64_t held=rig.device.wiredBytes();
    uint32_t before=0,after=0;
    std::thread program;
    pages.unwired=[&] {
        program=std::thread([&] {CHECK(!rig.device.setBoState(a.c,{b.handle,GpuBoKeep,0},&after));});
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    };
    CHECK(!rig.device.setBoState(a.c,{b.handle,GpuBoVolatile,0},&before));
    rig.settle();
    program.join();
    rig.settle();
    CHECK(rig.reach(b.iova) && rig.device.wiredBytes()==held);
    CHECK(!rig.device.closeHandle(a.c,b.handle));
    rig.settle();
    CHECK(!rig.device.wiredBytes());
}

static void surfaces()
{
    Rig rig;
    Client a(rig,"a"),b(rig,"b"),stranger(rig,"stranger");
    IOSurface *s=Rig::surface(7,3*Page,{&a.task,&b.task},Page+0x100);
    const auto &pages=*s->memory->pages;
    const GpuBoCreated in_a=a.import(7),in_b=b.import(7);
    GpuBoCreated refused{};
    CHECK(stranger.create(&refused,{7,0,GpuBoSurface,0})==kIOReturnNotFound);
    CHECK(in_a.iova==in_b.iova && in_a.iova%Page==0x100 && in_a.bytes==3*Page && s->references==2);   /* the driver's and its cache's */
    const auto q=a.queue();
    a.submit(q.handle,{{a.ib(1)},{{in_a.handle,GpuSurfaceWrite,0}}});
    rig.settle();
    CHECK(pages.wired==1 && ram.at(rig.reach(in_a.iova,true))==pages.bytes+Page+0x100);
    CHECK(!rig.reach(in_a.iova+4*Page));
    for(int i=0;i<4;++i) {rig.device.tick();rig.settle();}
    CHECK(pages.wired==1);
    rig.run();
    for(int i=0;i<3;++i) {rig.device.tick();rig.settle();}
    CHECK(!pages.wired && !rig.reach(in_a.iova) && rig.device.wiredBytes()==Page);
    b.submit(b.queue().handle,{{b.ib(2)},{{in_b.handle,GpuSurfaceRead,0}}});
    rig.settle();
    CHECK(pages.wired==1 && rig.reach(in_b.iova));
    /* The owner empties it while the GPU holds it: the pages go once it lets go. */
    IOOptionBits before;
    s->memory->setPurgeable(kIOMemoryPurgeableEmpty,&before);
    rig.run();
    CHECK(pages.physical[1]);
    for(int i=0;i<3;++i) {rig.device.tick();rig.settle();}
    CHECK(!pages.physical[1]);
    CHECK(!rig.device.closeHandle(a.c,in_a.handle));
    rig.settle();
    CHECK(s->references==2);
    b.quit();
    CHECK(s->references==0);
}

/* No program waits while a surface's pages come and go: its jobs do. */
static void surfacePages()
{
    Rig rig;
    Client a(rig,"a"),b(rig,"b");
    Pages &pages=*Rig::surface(7,3*Page,{&a.task})->memory->pages;
    pages.contiguous=true;
    const GpuBoCreated s=a.import(7);
    const auto q=a.queue(),theirs=b.queue();
    const std::vector<GpuSurfaceUse> uses={{s.handle,GpuSurfaceWrite,0}};
    a.submit(q.handle,{{a.ib(1)},uses});
    CHECK(!pages.wired && !rig.onRing());
    b.submit(theirs.handle,{{b.ib(2)}});
    CHECK(rig.onRing()==1);
    rig.run();
    CHECK((rig.ran==Tags{2,1}));
    for(uint64_t at=0;at<3*Page;at+=Page)CHECK(ram.at(rig.reach(s.iova+at))==pages.bytes+at);
    CHECK(!rig.reach(s.iova+3*Page));
    /* A job that comes while the sweeper gives the pages back gets them again. */
    pages.unwired=[&] {a.submit(q.handle,{{a.ib(3)},uses});CHECK(!rig.onRing());};
    for(int i=0;i<3;++i) {rig.device.tick();rig.settle();}
    CHECK(!pages.unwired && pages.wired==1 && rig.onRing()==1);
    rig.run();
    CHECK((rig.ran==Tags{2,1,3}) && !a.slot(q.fault_slot));
    for(int i=0;i<3;++i) {rig.device.tick();rig.settle();}
    CHECK(!pages.wired);
    /* Pages that cannot be had fail the jobs that need them and nothing else. */
    Pages &others=*Rig::surface(8,Page,{&a.task})->memory->pages;
    const auto other=a.import(8);
    rig.settle();
    for(int i=0;i<3;++i) {rig.device.tick();rig.settle();}
    pages.refused=true;
    a.submit(q.handle,{{a.ib(4)},{uses[0],{other.handle,GpuSurfaceRead,0}}});
    CHECK(!pages.wired && !others.wired);
    a.submit(q.handle,{{a.ib(5)}});
    rig.run();
    CHECK((rig.ran==Tags{2,1,3,5}) && a.slot(q.fault_slot)==3 && a.slot(q.value_slot)==4 && rig.lines.size()==1);
    pages.refused=false;
    a.submit(q.handle,{{a.ib(6)},uses});
    rig.run();
    CHECK(rig.ran.back()==6 && a.slot(q.fault_slot)==3);
    /* The program goes before they came. */
    for(int i=0;i<3;++i) {rig.device.tick();rig.settle();}
    a.submit(q.handle,{{a.ib(7)},uses});
    a.quit();
    rig.run();
    CHECK(rig.ran.back()==6 && !pages.wired && !Rig::surfaces()[7]->references);
}

static void order()
{
    Rig rig;
    Client a(rig,"a"),b(rig,"b");
    const auto q=a.queue(),other=a.queue(),theirs=b.queue();
    const auto gate=a.event(),done=a.event();
    /* A wait for a value nobody promised yet holds its queue and nobody else's. */
    CHECK(a.submit(q.handle,{{a.ib(1)},{},{{gate.handle,5}},{{done.handle,3}}})==1);
    CHECK(a.submit(q.handle,{{a.ib(2),a.ib(3)}})==2);
    a.submit(other.handle,{{a.ib(10)},{},{{done.handle,3}}});
    b.submit(theirs.handle,{{b.ib(20)}});
    rig.run();
    CHECK(rig.ran==Tags{20} && !a.slot(q.value_slot) && b.slot(theirs.value_slot)==1);
    CHECK(!rig.device.signal(a.c,{gate.handle,4}));
    rig.run();
    CHECK(rig.ran.size()==1);
    CHECK(!rig.device.signal(a.c,{gate.handle,6}));
    /* What waits for work already on the ring follows it there. */
    CHECK(rig.onRing()==3);
    rig.run();
    CHECK((rig.ran.size()==5 && rig.ran[1]==1));
    CHECK(std::find(rig.ran.begin(),rig.ran.end(),10u)>std::find(rig.ran.begin(),rig.ran.end(),1u));
    CHECK(std::find(rig.ran.begin(),rig.ran.end(),3u)==std::find(rig.ran.begin(),rig.ran.end(),2u)+1);
    CHECK(a.slot(q.value_slot)==2 && a.slot(done.value_slot)==3 && a.slot(gate.value_slot)==6 && !a.slot(q.fault_slot));
    /* A job without commands is a point in the queue. */
    CHECK(a.submit(q.handle,{{},{},{{theirs.value_slot?gate.handle:gate.handle,6}},{{done.handle,9}}})==3);
    rig.run();
    CHECK(a.slot(q.value_slot)==3 && a.slot(done.value_slot)==9);
    /* An event never goes back. */
    CHECK(!rig.device.signal(a.c,{done.handle,2}) && a.slot(done.value_slot)==9);
}

static void surfaceOrder()
{
    Rig rig;
    Client app(rig,"app"),server(rig,"server"),camera(rig,"camera");
    Rig::surface(1,Page,{&app.task,&server.task,&camera.task});
    Rig::surface(2,Page,{&app.task,&server.task});
    const auto app1=app.import(1),server1=server.import(1),camera1=camera.import(1),app2=app.import(2),server2=server.import(2);
    const auto aq=app.queue(),other=app.queue(),sq=server.queue(),cq=camera.queue();
    const auto gate=app.event();
    /* Two jobs of one queue go on the ring, no more: the writer has its place in the line and waits there. */
    for(uint32_t i=0;i<2;++i)app.submit(aq.handle,{{app.ib(10+i)}});
    app.submit(aq.handle,{{app.ib(1)},{{app1.handle,GpuSurfaceWrite,0}},{},{{gate.handle,1}}});
    /* The reader was submitted after the writer, by another program: it runs after it, however long that takes. */
    server.submit(sq.handle,{{server.ib(2)},{{server1.handle,GpuSurfaceRead,0},{server2.handle,GpuSurfaceWrite,0}}});
    camera.submit(cq.handle,{{camera.ib(3)}});
    rig.settle();
    CHECK(rig.onRing()==3);
    /* The display waits for its surface's writes and nobody else's. */
    GpuRun run{};
    CHECK(rig.device.waitSurface(Rig::surfaces()[2].get(),now()+1000000,&run)==kIOReturnTimeout);
    int unknown = 0;
    CHECK(!rig.device.waitSurface(&unknown,now(),&run) && !run.done);
    while(rig.onRing())CHECK(rig.step());              /* the writer and its reader come once the ring has room */
    const uint64_t before=now();
    rig.interrupt();
    CHECK(rig.onRing()==2 && !app.slot(gate.value_slot));
    CHECK(rig.step());
    rig.interrupt();
    const uint64_t between=now();
    rig.run();
    CHECK((rig.ran==Tags{10,11,3,1,2}));
    /* The GPU went from the first job straight to the second. */
    CHECK(!rig.device.waitSurface(Rig::surfaces()[2].get(),now(),&run) && run.seq);
    CHECK(run.since>=before && run.since<=between && run.done>=between && run.done<=now());
    GpuRun first=run;
    CHECK(!rig.device.waitSurface(Rig::surfaces()[1].get(),now(),&run) && run.seq==first.seq);
    /* Readers do not hold a later writer up, nor each other. */
    server.submit(sq.handle,{{server.ib(4)},{{server1.handle,GpuSurfaceRead,0}},{{server.event().handle,1}}});
    camera.submit(cq.handle,{{camera.ib(5)},{{camera1.handle,GpuSurfaceRead,0}}});
    app.submit(other.handle,{{app.ib(6)},{{app2.handle,GpuSurfaceRead,0},{app1.handle,GpuSurfaceWrite,0}}});
    rig.run();
    CHECK((rig.ran==Tags{10,11,3,1,2,5,6}));
}

/* A job that waits for what nobody promised holds nobody up, whatever it writes. */
static void promises()
{
    Rig rig;
    const auto settled=[&](uint32_t id,uint64_t deadline=0) {
        GpuRun run{};
        return rig.device.waitSurface(Rig::surfaces()[id].get(),deadline?deadline:now(),&run)==kIOReturnSuccess;
    };
    Client app(rig,"app"),server(rig,"server",true);
    Rig::surface(1,Page,{&app.task,&server.task});
    Rig::surface(2,Page,{&app.task,&server.task});
    const auto app1=app.import(1),app2=app.import(2),server1=server.import(1);
    const auto q=app.queue(),other=app.queue(),sq=server.queue();
    const auto gate=app.event(),next=app.event();
    const std::vector<GpuSurfaceUse> writes={{app1.handle,GpuSurfaceWrite,0}};
    app.submit(q.handle,{{app.ib(1)},writes,{{gate.handle,1}}});
    server.submit(sq.handle,{{server.ib(2)},{{server1.handle,GpuSurfaceRead,0}}});
    CHECK(settled(1));
    rig.run();
    CHECK(rig.ran==Tags{2});
    /* Whoever writes the surface and signals comes first: the event says so. */
    app.submit(other.handle,{{app.ib(3)},writes,{},{{gate.handle,1}}});
    CHECK(!settled(1,now()+1000000));
    rig.run();
    CHECK((rig.ran==Tags{2,3,1}) && settled(1));
    /* Nor does what comes behind such a job: in its queue, or by an event of its own. */
    app.submit(q.handle,{{app.ib(4)},writes,{{gate.handle,2}},{{next.handle,1}}});
    app.submit(q.handle,{{app.ib(5)},{{app2.handle,GpuSurfaceWrite,0}}});
    app.submit(other.handle,{{app.ib(6)},writes,{{next.handle,1}}});
    server.submit(sq.handle,{{server.ib(7)},{{server1.handle,GpuSurfaceRead,0}}});
    CHECK(settled(1) && settled(2));
    rig.run();
    CHECK((rig.ran==Tags{2,3,1,7}));
    /* One signal lets them all go, and from then on their writes count. */
    CHECK(!rig.device.signal(app.c,{gate.handle,2}));
    CHECK(!settled(1) && !settled(2));
    server.submit(sq.handle,{{server.ib(8)},{{server1.handle,GpuSurfaceRead,0}}});
    rig.run();
    CHECK((rig.ran==Tags{2,3,1,7,4,6,8,5}));
    /* A program dies with such jobs, and another one waits for their events. */
    GpuTimeline *port=rig.device.copyEvent(app.c,next.handle);
    const auto theirs=server.event(0,port);
    port->release();
    app.submit(q.handle,{{app.ib(9)},writes,{{gate.handle,3}},{{next.handle,2}}});
    app.submit(q.handle,{{app.ib(10)},writes,{{gate.handle,4}},{{next.handle,3}}});
    server.submit(sq.handle,{{server.ib(11)},{},{{theirs.handle,3}}});
    app.quit();
    rig.run();
    CHECK(rig.ran.size()==9 && rig.ran.back()==11 && server.slot(theirs.value_slot)==3);
}

static void zeros()
{
    Rig rig;
    GpuMemory page,two;
    GpuRange range;
    const uint64_t bytes=UINT64_C(1)<<20;
    CHECK(!page.allocate(Page,36,true) && !two.allocate(2*Page,36,true));
    CHECK(!rig.space.reserveAt(&range,0,bytes) && rig.space.fill(&range,two,{ArmSmmu4KRead,false})==kIOReturnBadArgument);
    CHECK(!rig.space.fill(&range,page,{ArmSmmu4KRead,false}));
    for(uint64_t iova=0;iova<bytes;iova+=Page)CHECK(!rig.reach(iova,true) && rig.reach(iova+8)==page.spans()[0].physical+8);
    CHECK(!rig.reach(bytes) && rig.space.fill(&range,page,{ArmSmmu4KRead,false})==kIOReturnBadArgument);
    rig.space.release(&range);
    CHECK(!rig.reach(0) && !rig.space.dead());
}

/* The CPU locks a surface, on a thread of its own. */
class CpuLock {
    std::atomic<bool> held_=false;
    std::thread thread_;
public:
    CpuLock(IOSurface *s,bool writes):thread_([this,s,writes] {s->lockSurface(writes);held_=true;}) {}
    ~CpuLock() {thread_.join();}
    bool waits() const {std::this_thread::sleep_for(std::chrono::milliseconds(20));return !held_;}
};
static void cpuLocks()
{
    Rig rig;
    Client app(rig,"app"),reader(rig,"reader");
    IOSurface *s=Rig::surface(1,Page,{&app.task,&reader.task});
    const auto written=app.import(1),read=reader.import(1);
    const auto aq=app.queue(),rq=reader.queue();
    s->lockSurface(true);
    reader.submit(rq.handle,{{reader.ib(1)},{{read.handle,GpuSurfaceRead,0}}});
    s->lockSurface(false);                             /* nobody writes it */
    rig.run();
    for(uint32_t tag=2;tag<4;++tag) {
        app.submit(aq.handle,{{app.ib(tag)},{{written.handle,GpuSurfaceWrite,0}}});
        CpuLock cpu(s,tag==3);
        CHECK(cpu.waits());
        rig.run();
    }
    CHECK((rig.ran==Tags{1,2,3}));
    s->lockSurface(true);
}

/* A program empties a surface that the GPU wrote and asks for it again: CoreVideo's pools do. */
static void surfacePurge()
{
    Rig rig;
    Client a(rig);
    IOSurface *s=Rig::surface(1,3*Page,{&a.task});
    const auto image=a.import(1),again=a.import(1);
    const auto q=a.queue();
    const std::vector<GpuSurfaceUse> writes={{image.handle,GpuSurfaceWrite,0}};
    for(const bool wired:{true,false})for(const auto ask:{IOSurface::KeepCurrent,IOSurface::NonVolatile}) {
        a.submit(q.handle,{{a.ib(1)},writes});
        rig.run();
        for(int i=0;!wired && i<3;++i) {rig.device.tick();rig.settle();}
        CHECK(s->setPurgeable(IOSurface::Volatile)==IOSurface::NonVolatile && s->setPurgeable(IOSurface::KeepCurrent)==IOSurface::Volatile);
        s->setPurgeable(IOSurface::Empty);
        CHECK(s->setPurgeable(ask)==IOSurface::Empty);
        s->setPurgeable(IOSurface::NonVolatile);
        CHECK(s->setPurgeable(IOSurface::KeepCurrent)==IOSurface::NonVolatile);
    }
    a.submit(q.handle,{{a.ib(2)},writes});
    {
        CpuLock cpu(s,false);
        CHECK(cpu.waits());
        rig.run();
    }
    CHECK(rig.ran.back()==2 && !rig.device.closeHandle(a.c,again.handle));
    a.quit();
    CHECK(!s->references && s->caches.empty() && !s->current);
}

static void fairness()
{
    Rig rig;
    Client heavy(rig,"heavy"),light(rig,"light");
    const auto hq=heavy.queue(),lq=light.queue();
    for(uint32_t i=0;i<10;++i)heavy.submit(hq.handle,{{heavy.ib(100+i)}});
    light.submit(lq.handle,{{light.ib(1)}});
    rig.run();
    CHECK(rig.ran.size()==11 && std::find(rig.ran.begin(),rig.ran.end(),1u)-rig.ran.begin()<=2);
}

/* While the desktop is at work, the others share one place on their ring and take turns at it. */
static void desktop()
{
    using std::chrono::milliseconds;
    Rig rig;
    Client heavy(rig,"heavy"),server(rig,"server",true);
    const auto sq=server.queue();
    server.submit(sq.handle,{{server.ib(1)}});
    std::vector<GpuQueueCreated> queues;
    for(uint32_t i=0;i<3;++i)queues.push_back(heavy.queue());
    for(uint32_t i=0;i<6;++i)heavy.submit(queues[i/2].handle,{{heavy.ib(100+i)}});
    CHECK(rig.onRing(A830Rings::High)==1 && rig.onRing(A830Rings::Low)==1);
    server.submit(sq.handle,{{server.ib(2)}});
    CHECK(rig.onRing(A830Rings::High)==2);
    /* The desktop never pauses. The others still get their turns, and a job of theirs is followed by the next. */
    const uint64_t end=now()+UINT64_C(20000000000);
    size_t others=0;
    while(others<6 && now()<end) {
        server.submit(sq.handle,{{server.ib(3)}});
        CHECK(rig.step());
        const bool other=rig.ran.back()>=100;
        others+=other;
        rig.interrupt();
        if(other)CHECK(rig.onRing(A830Rings::Low)==(others<6));
    }
    Tags order;
    std::copy_if(rig.ran.begin(),rig.ran.end(),std::back_inserter(order),[](uint32_t tag) {return tag>=100;});
    CHECK((order==Tags{100,102,104,101,103,105}) && rig.ran[1]==2);
    rig.run();
    /* The desktop is idle again. */
    std::this_thread::sleep_for(milliseconds(40));
    for(uint32_t i=0;i<9;++i)heavy.submit(queues[i/3].handle,{{heavy.ib(200+i)}});
    CHECK(rig.onRing()==6);
    rig.run();
    /* It was at work until its last job was done, however long that took. */
    rig.pause_at=4;
    server.submit(sq.handle,{{server.ib(4)}});
    rig.run();
    std::this_thread::sleep_for(milliseconds(40));
    rig.run();
    for(const auto &queue:queues)heavy.submit(queue.handle,{{heavy.ib(300)}});
    CHECK(rig.ran.back()==4 && rig.onRing()==1);
}

/* What the desktop waits for goes with it: by a surface or an event, with its queue's earlier jobs and with what those wait for. */
static void awaited()
{
    Rig rig;
    Client heavy(rig,"heavy"),app(rig,"app"),server(rig,"server",true);
    Rig::surface(1,Page,{&app.task,&server.task});
    const auto written=app.import(1),read=server.import(1);
    const auto hq=heavy.queue(),q=app.queue(),other=app.queue(),sq=server.queue();
    const auto e=app.event();
    rig.settle();
    server.submit(sq.handle,{{server.ib(1)}});
    for(uint32_t i=0;i<3;++i)heavy.submit(hq.handle,{{heavy.ib(100+i)}});
    app.submit(other.handle,{{app.ib(10)}});
    app.submit(other.handle,{{app.ib(11)},{},{},{{e.handle,1}}});
    app.submit(q.handle,{{app.ib(12)},{},{{e.handle,1}}});
    app.submit(q.handle,{{app.ib(13)},{{written.handle,GpuSurfaceWrite,0}}});
    app.submit(q.handle,{{app.ib(14)}});
    CHECK(rig.onRing()==2);
    server.submit(sq.handle,{{server.ib(2)},{{read.handle,GpuSurfaceRead,0}}});
    rig.run();
    CHECK(rig.ran.size()==10 && (Tags(rig.ran.begin(),rig.ran.begin()+6)==Tags{1,10,11,12,13,2}));

    /* What is on the others' ring already stays there, until a recovery brings it back. */
    rig.pause_at=15;
    app.submit(q.handle,{{app.ib(15)},{{written.handle,GpuSurfaceWrite,0}}});
    rig.run();
    server.submit(sq.handle,{{server.ib(3)},{{read.handle,GpuSurfaceRead,0}}});
    CHECK(!rig.onRing(A830Rings::High) && rig.onRing(A830Rings::Low)==1);
    rig.recover(false);
    CHECK(rig.onRing(A830Rings::High)==2);
    rig.run();
    CHECK(rig.ran.size()==12 && rig.ran[10]==15 && rig.ran[11]==3);
}

/* The desktop's job goes in the middle of another's, unless it needs what that one makes. A queue's jobs stay in order on two rings, too. */
static void across()
{
    Rig rig;
    Client app(rig,"app"),server(rig,"server",true);
    Rig::surface(1,Page,{&app.task,&server.task});
    const auto written=app.import(1),read=server.import(1);
    const auto q=app.queue(),sq=server.queue(),other=server.queue();
    rig.settle();
    rig.pause_at=10;
    app.submit(q.handle,{{app.ib(10)},{{written.handle,GpuSurfaceWrite,0}}});
    rig.run();
    server.submit(sq.handle,{{server.ib(1)},{{read.handle,GpuSurfaceRead,0}}});
    app.submit(q.handle,{{app.ib(11)},{{written.handle,GpuSurfaceWrite,0}}});
    server.submit(sq.handle,{{server.ib(2)},{{read.handle,GpuSurfaceRead,0}}});
    CHECK(!rig.onRing(A830Rings::High));
    server.submit(other.handle,{{server.ib(3)}});
    CHECK(rig.onRing(A830Rings::High)==1 && rig.step());
    CHECK(rig.ran==Tags{3});
    rig.interrupt();
    CHECK(rig.step() && !rig.onRing(A830Rings::High));
    rig.interrupt();
    CHECK(rig.onRing(A830Rings::High)==3);             /* what follows one of its own ring's jobs need not wait for it */
    rig.run();
    CHECK((rig.ran==Tags{3,10,1,11,2}));

    /* A job of several command buffers can be left in each of them. */
    enum : uint32_t {More=Rig::Continued|20};
    rig.ran.clear();
    rig.pause_at=20;
    app.submit(q.handle,{{app.ib(20),app.ib(More),app.ib(21),app.ib(22)}});
    rig.run();
    server.submit(other.handle,{{server.ib(4)}});
    rig.pause_at=21;
    while(rig.step())rig.interrupt();
    server.submit(other.handle,{{server.ib(5)}});
    rig.run();
    CHECK((rig.ran==Tags{4,20,More,5,21,22}));
}

/* The governor hears of a job when the GPU gets it, whoever let it go. */
static void governor()
{
    Rig rig;
    Client a(rig);
    const auto q=a.queue();
    const auto e=a.event();
    a.submit(q.handle,{{a.ib(1)},{},{{e.handle,1}}});
    CHECK(!rig.placed);
    CHECK(!rig.device.signal(a.c,{e.handle,1}));
    CHECK(rig.placed==1);
    rig.run();
    CHECK(rig.placed==1);
}

static void limits()
{
    Rig rig(UINT64_C(4)<<20,UINT64_C(1)<<20);
    Client app(rig,"app"),server(rig,"server",true);
    /* Addresses run short: the render server still gets some. */
    std::vector<GpuRange> taken(113);
    for(GpuRange &range:taken)CHECK(!rig.space.reserve(&range,GpuMemoryMaxBytes));
    Rig::surface(9,Page,{&app.task,&server.task});
    GpuBoCreated b{};
    CHECK(app.create(&b,{0,Page,GpuBoNew,GpuBoUnbacked})==kIOReturnNoResources);
    CHECK(app.create(&b,{9,0,GpuBoSurface,0})==kIOReturnNoResources);
    CHECK(!server.create(&b,{0,Page,GpuBoNew,GpuBoUnbacked}) && !server.create(&b,{9,0,GpuBoSurface,0}));
    for(GpuRange &range:taken)rig.space.release(&range);
    CHECK(!app.create(&b,{0,Page,GpuBoNew,GpuBoUnbacked}));
    rig.settle();
    for(int i=0;i<4;++i) {rig.device.tick();rig.settle();}
    CHECK(!rig.device.wiredBytes());
    /* Surfaces count like buffers: what goes over the app's part fails its job, and the server's part stays the server's. */
    Client wide(rig,"wide");
    const uint64_t large=UINT64_C(2)<<20;
    const Pages &first=*Rig::surface(1,large,{&wide.task})->memory->pages,&second=*Rig::surface(2,large,{&wide.task})->memory->pages;
    const Pages &shown=*Rig::surface(3,UINT64_C(1)<<20,{&server.task})->memory->pages;
    const auto one=wide.import(1),two=wide.import(2);
    const auto q=wide.queue();
    rig.settle();
    CHECK(first.wired==1 && !second.wired);
    wide.submit(q.handle,{{wide.ib(1)},{{one.handle,GpuSurfaceRead,0}}});
    wide.submit(q.handle,{{wide.ib(2)},{{one.handle,GpuSurfaceRead,0},{two.handle,GpuSurfaceRead,0}}});
    rig.run();
    CHECK(rig.ran==Tags{1} && wide.slot(q.fault_slot)==2 && wide.slot(q.value_slot)==2);
    const auto mine=server.import(3);
    const auto sq=server.queue();
    server.submit(sq.handle,{{server.ib(3)},{{mine.handle,GpuSurfaceRead,0}}});
    rig.run();
    CHECK((rig.ran==Tags{1,3}) && shown.wired==1);
    for(int i=0;i<4;++i) {rig.device.tick();rig.settle();}
    CHECK(rig.device.wiredBytes()==3*Page);
    /* Jobs that wait for ever: a program gets no more than so many. */
    const auto never=wide.event();
    uint64_t value;
    size_t jobs=0;
    while(jobs<100000 && !wide.submit(q.handle,{{},{},{{never.handle,1}}},&value))++jobs;
    CHECK(jobs>=1024 && jobs<100000);
    CHECK(server.submit(sq.handle,{{server.ib(4)}}));
    rig.run();
    CHECK(rig.ran.back()==4);
}

static void waiting()
{
    Rig rig;
    Client a(rig);
    const auto q=a.queue();
    const auto e=a.event(1);
    a.submit(q.handle,{{a.ib(1)}});
    CHECK(a.wait({{q.handle,1}},now())==kIOReturnTimeout);
    CHECK(!a.wait({{q.handle,1},{e.handle,1}},now(),GpuWaitAny));
    CHECK(a.wait({{q.handle,1},{e.handle,1}},now()+2000000)==kIOReturnTimeout);
    IOReturn status=kIOReturnBusy;
    std::thread waiter([&] {status=a.wait({{q.handle,1},{e.handle,2}},UINT64_MAX);});
    while(!rig.device.lost() && !a.c->slots.waiting)std::this_thread::yield();
    rig.run();
    CHECK(!rig.device.signal(a.c,{e.handle,2}));
    waiter.join();
    CHECK(!status);
    /* An interrupt that got lost costs a second at most, whoever waits. */
    a.submit(q.handle,{{a.ib(9)}});
    CHECK(rig.step() && a.slot(q.value_slot)==1);
    rig.device.tick();
    rig.settle();
    CHECK(a.slot(q.value_slot)==2);
    /* Without the interrupt a wait looks for itself. */
    rig.polled=true;
    a.submit(q.handle,{{a.ib(2)}});
    CHECK(rig.step() && !a.wait({{q.handle,3}},now()+UINT64_C(5000000000)));
    /* The connection closes under a wait. */
    std::thread stuck([&] {status=a.wait({{e.handle,100}},UINT64_MAX);});
    while(!a.c->slots.waiting)std::this_thread::yield();
    rig.device.close(a.c);
    stuck.join();
    CHECK(status==kIOReturnAborted);
}

/* Closing the last handle to a waited event and immediately reusing its slot must still finish the wait. */
static void waitSlotReuse()
{
    Rig rig;
    Client a(rig);
    bool sawTimeout=false;
    for(int iter=0;iter<40;++iter) {
        const auto e1=a.event(0);
        IOReturn status=kIOReturnBusy;
        std::thread waiter([&] {status=a.wait({{e1.handle,5}},now()+UINT64_C(50000000));});
        while(!a.c->slots.waiting)std::this_thread::yield();
        CHECK(!rig.device.closeHandle(a.c,e1.handle));
        const auto e2=a.event(0);
        CHECK(e2.value_slot==e1.value_slot);
        waiter.join();
        if(status==kIOReturnTimeout) {sawTimeout=true;break;}
        CHECK(status==kIOReturnSuccess);
        CHECK(!rig.device.closeHandle(a.c,e2.handle));
    }
    CHECK(!sawTimeout);
}

static void sharedEvents()
{
    Rig rig;
    Client a(rig,"a"),b(rig,"b");
    const auto mine=a.event(4);
    GpuTimeline *port=rig.device.copyEvent(a.c,mine.handle);
    CHECK(port && !rig.device.copyEvent(b.c,mine.handle+(UINT64_C(1)<<32)) && !rig.device.copyEvent(a.c,a.queue().handle));
    const auto theirs=b.event(0,port);
    port->release();
    CHECK(b.slot(theirs.value_slot)==4);
    const auto q=b.queue();
    b.submit(q.handle,{{b.ib(1)},{},{{theirs.handle,5}}});
    CHECK(!rig.step());
    CHECK(!rig.device.signal(a.c,{mine.handle,5}));
    rig.run();
    CHECK(rig.ran==Tags{1} && b.slot(theirs.value_slot)==5);
    /* A program may open it as often as it likes; each handle ends for itself. */
    std::vector<GpuEventCreated> many;
    port=rig.device.copyEvent(a.c,mine.handle);
    for(int i=0;i<5000;++i)many.push_back(b.event(0,port));
    port->release();
    for(const auto &e:many) {CHECK(b.slot(e.value_slot)==5);CHECK(!rig.device.closeHandle(b.c,e.handle));}
    CHECK(b.slot(theirs.value_slot)==5 && b.wait({{theirs.handle,6}},now())==kIOReturnTimeout);
    a.quit();                                          /* the event lives on in b */
    b.submit(q.handle,{{b.ib(2)},{},{},{{theirs.handle,6}}});
    rig.run();
    CHECK(b.slot(theirs.value_slot)==6);
}

static void dying()
{
    Rig rig;
    Client a(rig,"a"),b(rig,"b");
    Rig::surface(1,Page,{&a.task,&b.task});
    const auto in_a=a.import(1),in_b=b.import(1);
    const auto never=a.event(),shared=a.event();
    GpuTimeline *port=rig.device.copyEvent(a.c,shared.handle);
    const auto theirs=b.event(0,port);
    port->release();
    const auto q=a.queue();
    a.submit(q.handle,{{a.ib(1)}});
    a.submit(q.handle,{{a.ib(2)},{{in_a.handle,GpuSurfaceWrite,0}},{{never.handle,1}},{{shared.handle,8}}});
    b.submit(b.queue().handle,{{b.ib(3)},{{in_b.handle,GpuSurfaceRead,0}}});
    /* a goes, and with it whoever would have signalled: nobody is left waiting for it. */
    a.quit();
    rig.run();
    CHECK((rig.ran==Tags{1,3}) && b.slot(theirs.value_slot)==8 && rig.faults.empty());
}

static void recovery()
{
    Rig rig;
    Client bad(rig,"bad"),good(rig,"good");
    Rig::surface(1,Page,{&bad.task,&good.task});
    const auto in_bad=bad.import(1),in_good=good.import(1);
    const auto bq=bad.queue(),gq=good.queue();
    const auto flag=bad.event();
    good.submit(gq.handle,{{good.ib(1)}});
    bad.submit(bq.handle,{{bad.ib(2)},{{in_bad.handle,GpuSurfaceWrite,0}},{},{{flag.handle,1}}});
    good.submit(gq.handle,{{good.ib(3)},{{in_good.handle,GpuSurfaceRead,0}}});
    bad.submit(bq.handle,{{bad.ib(4)}});
    const auto bad_other=bad.queue();
    bad.submit(bad_other.handle,{{bad.ib(4)},{},{{bad.event().handle,1}},{{flag.handle,2}}});
    good.submit(gq.handle,{{good.ib(5)}});
    rig.hang_at=2;
    rig.run();
    CHECK(rig.ran==Tags{1} && rig.onRing()>1);
    rig.recover(true);
    /* The guilty job says so before it counts as done, and signals. */
    CHECK(bad.slot(bq.fault_slot)==1 && bad.slot(bq.value_slot)==1 && bad.slot(flag.value_slot)==1);
    rig.run();
    /* The rest of what its program had submitted goes the same way; everybody else's runs, once, in order. */
    CHECK((rig.ran==Tags{1,3,5}));
    CHECK(good.slot(gq.value_slot)==3 && !good.slot(gq.fault_slot) && bad.slot(bq.value_slot)==2 && bad.slot(bq.fault_slot)==2);
    CHECK(bad.slot(bad_other.value_slot)==1 && bad.slot(bad_other.fault_slot)==1 && bad.slot(flag.value_slot)==2);
    CHECK(rig.lines.size()==1 && rig.lines[0].find("bad[100]")!=std::string::npos);
    /* It may go on, unless it does it again and again. */
    bad.submit(bq.handle,{{bad.ib(6)}});
    rig.run();
    CHECK(rig.ran.back()==6);
    uint64_t refused=0;
    for(int i=0;i<2;++i) {
        bad.submit(bq.handle,{{bad.ib(2)}});
        rig.run();
        rig.recover(true);
        rig.run();
    }
    CHECK(bad.submit(bq.handle,{{bad.ib(7)}},&refused)==kIOReturnNotPermitted);
    good.submit(gq.handle,{{}});
    rig.run();

    /* The driver's own failure costs nobody a job, unless the GPU stands in the same one again. */
    good.submit(gq.handle,{{good.ib(6)}});
    rig.hang_at=6;
    rig.run();
    rig.recover(false);
    CHECK(good.slot(gq.value_slot)==4);
    rig.run();
    rig.recover(false);
    CHECK(good.slot(gq.value_slot)==5 && good.slot(gq.fault_slot)==5);

    /* The GPU is gone: every wait ends, nothing is taken any more. */
    IOReturn status=kIOReturnBusy;
    const uint64_t last=good.submit(gq.handle,{{good.ib(7)}});
    std::thread waiter([&] {status=good.wait({{gq.handle,last}},UINT64_MAX);});
    while(!good.c->slots.waiting)std::this_thread::yield();
    rig.device.halt(true);
    rig.device.lose();
    waiter.join();
    uint64_t value;
    CHECK(status==kIOReturnAborted && good.page->lost && good.submit(gq.handle,{{}},&value)==kIOReturnNotResponding);
}

/* The GPU stops with work on both rings. The job it stood in pays for it, not the desktop's, which could not interrupt that. */
static void recoveryOfBoth()
{
    enum : unsigned {High=A830Rings::High,Low=A830Rings::Low};
    Rig rig;
    Client bad(rig,"bad"),good(rig,"good"),server(rig,"server",true);
    const auto bq=bad.queue(),gq=good.queue(),sq=server.queue();
    bad.submit(bq.handle,{{bad.ib(10)}});
    good.submit(gq.handle,{{good.ib(20)}});
    rig.hang_at=10;
    rig.run();
    server.submit(sq.handle,{{server.ib(1)}});
    CHECK(!rig.step() && rig.onRing(High)==1 && rig.rings.current()==Low && rig.rings.overdue(now()+A830Rings::SwitchNs));
    rig.recover(true);
    CHECK(rig.rings.current()==High && bad.slot(bq.fault_slot)==1);
    rig.run();
    CHECK((rig.ran==Tags{1,20}) && !server.slot(sq.fault_slot) && !good.slot(gq.fault_slot));

    /* No job stands on the ring that the CP does not get away from. */
    rig.slow_switch=true;
    server.submit(sq.handle,{{server.ib(2)}});
    CHECK(!rig.step() && !rig.onRing(Low) && rig.rings.current()==Low);
    rig.slow_switch=false;
    rig.recover(true);
    good.submit(gq.handle,{{good.ib(21)}});
    rig.run();
    CHECK((rig.ran==Tags{1,20,2,21}) && server.slot(sq.value_slot)==2 && !server.slot(sq.fault_slot) && !good.slot(gq.fault_slot));
}

/* The GPU is lost while the kernel waits for a write that is no longer its surface's newest. */
static void lostWriters()
{
    Rig rig;
    Client a(rig,"a"),b(rig,"b");
    Rig::surface(1,Page,{&a.task,&b.task});
    const auto in_a=a.import(1),in_b=b.import(1);
    a.submit(a.queue().handle,{{a.ib(1)},{{in_a.handle,GpuSurfaceWrite,0}}});
    std::atomic<IOReturn> status=kIOReturnBusy;
    uint32_t &waiting=a.c->first->queue->waiting;
    std::thread cpu([&] {GpuRun run{};status=rig.device.waitSurface(Rig::surfaces()[1].get(),UINT64_MAX,&run);});
    while(!a830HostWaiting(&waiting))std::this_thread::yield();
    b.submit(b.queue().handle,{{b.ib(2)},{{in_b.handle,GpuSurfaceWrite,0}}});
    uint32_t replayed=0;
    rig.device.halt(true);
    rig.device.rewind(false,&replayed);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));   /* nothing runs: it no longer looks for itself */
    rig.device.lose();
    for(int i=0;i<100 && status==kIOReturnBusy;++i)std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(status==kIOReturnAborted);
    a830Wakeup(&waiting);
    cpu.join();
}

/* What was unmapped while the GPU slept is not reached after it woke. */
static void asleep()
{
    Rig rig;
    Client a(rig);
    const auto q=a.queue();
    const GpuBoCreated b=a.bo();
    const uint64_t physical=rig.reach(b.iova);
    rig.asleep=true;
    CHECK(!rig.device.closeHandle(a.c,b.handle));
    rig.settle();
    a.submit(q.handle,{{a.ib(1)}});
    CHECK(rig.asleep && !rig.onRing());                /* the caller does not wait for the GPU to wake */
    rig.settle();
    CHECK(!rig.asleep && rig.reach(b.iova)!=physical && !rig.space.dead());
    rig.run();
    CHECK(rig.ran==Tags{1} && !rig.holders);
    /* While the GPU cannot be had, jobs wait for it. */
    rig.down=true;
    a.submit(q.handle,{{a.ib(2)}});
    CHECK(!rig.step());
    rig.down=false;
    rig.interrupt();
    rig.run();
    CHECK((rig.ran==Tags{1,2}));
    /* It left the rest's ring behind. Nobody touches either before it runs again, and then it begins with the desktop's. */
    CHECK(rig.rings.current()==A830Rings::Low && rig.rings.retired()==rig.rings.submitted());
    rig.asleep=true;
    rig.interrupt();
    CHECK(!rig.rings.failed());
    rig.asleep=false;
    rig.restart();
    a.submit(q.handle,{{a.ib(3)}});
    rig.run();
    CHECK((rig.ran==Tags{1,2,3}) && !rig.rings.failed());
}

/* A recovery begins while the job that hung still runs: what it reaches stays until the GPU stopped, and no longer. */
static void recovering()
{
    Rig rig;
    Client a(rig),b(rig,"b");
    const GpuBoCreated bo=a.bo();
    const uint64_t physical=rig.reach(bo.iova);
    bool stopped=false;
    rig.recovering=[&] {stopped=ram.at(physical) && rig.reach(bo.iova)==physical;};
    CHECK(!rig.device.closeHandle(a.c,bo.handle));
    rig.settle();
    CHECK(stopped && !ram.at(physical) && !rig.reach(bo.iova));
    b.submit(b.queue().handle,{{b.ib(1)}});
    CHECK(rig.reach(bo.iova)!=physical);
    rig.run();
    CHECK(rig.ran==Tags{1});
}

static void refusals()
{
    Rig rig;
    Client a(rig),b(rig);
    Rig::surface(1,Page,{&a.task});
    const auto q=a.queue();
    const auto e=a.event();
    const auto s=a.import(1);
    const GpuIb ib=a.ib(1),theirs=b.ib(2);
    const GpuBoCreated bo=a.bo(Page);
    uint64_t value=0;
    const auto refused=[&](uint64_t queue,const Client::Job &job) {return a.submit(queue,job,&value)==kIOReturnBadArgument;};
    CHECK(refused(e.handle,{{ib}}) && refused(q.handle+1,{{ib}}) && refused(0,{{ib}}));
    CHECK(refused(q.handle,{{{ib.iova,0,0}}}) && refused(q.handle,{{{ib.iova+2,1,0}}}) && refused(q.handle,{{{ib.iova,16,2}}}));
    CHECK(refused(q.handle,{{{ib.iova,Page/4+1,0}}}) && refused(q.handle,{{{ib.iova+(UINT64_C(1)<<33),1,0}}}));
    CHECK(refused(q.handle,{{theirs}}));               /* another program's commands */
    CHECK(refused(q.handle,{{},{{s.handle,0,0}}}) && refused(q.handle,{{},{{s.handle,4,0}}}) && refused(q.handle,{{},{{bo.handle,1,0}}}));
    CHECK(refused(q.handle,{{},{},{{bo.handle,1}}}) && refused(q.handle,{{},{},{},{{q.handle,1}}}));
    CHECK(rig.device.submit(a.c,"short",5,&value)==kIOReturnBadArgument);
    const GpuSubmit lies={q.handle,1,0,0,0};
    CHECK(rig.device.submit(a.c,&lies,sizeof lies,&value)==kIOReturnBadArgument);
    CHECK(a.submit(q.handle,{{ib}})==1);               /* none of them took a place in the queue */

    GpuBoCreated out{};
    const auto invalid=[&](GpuBoCreate request) {return a.create(&out,request)==kIOReturnBadArgument && !out.handle && !out.iova;};
    CHECK(invalid({0,0,GpuBoNew,0}) && invalid({1,Page,GpuBoNew,0}) && invalid({0,Page,GpuBoNew,16}) && invalid({0,Page,3,0}));
    CHECK(invalid({0,GpuMemoryMaxBytes+1,GpuBoNew,GpuBoUnbacked}) && invalid({1,Page,GpuBoSurface,0}) && invalid({1,0,GpuBoSurface,GpuBoGpuReadOnly}));
    CHECK(invalid({0x100001,Page,GpuBoPages,0}) && invalid({0x100000,100,GpuBoPages,0}) && invalid({0x100000,Page,GpuBoPages,GpuBoCached}));
    CHECK(a.create(&out,{0x900000,Page,GpuBoPages,0}) && !out.handle);
    uint32_t before;
    CHECK(rig.device.setBoState(a.c,{bo.handle,3,0},&before)==kIOReturnBadArgument);
    CHECK(rig.device.setBoState(a.c,{s.handle,GpuBoKeep,0},&before)==kIOReturnBadArgument);
    CHECK(rig.device.signal(a.c,{q.handle,5})==kIOReturnBadArgument && rig.device.signal(b.c,{e.handle+(UINT64_C(7)<<32),5})==kIOReturnBadArgument);
    CHECK(a.wait({},0)==kIOReturnBadArgument && a.wait({{bo.handle,1}},0)==kIOReturnBadArgument && a.wait({{e.handle,0}},0,2)==kIOReturnBadArgument);
    rig.run();
    CHECK(rig.ran==Tags{1} && rig.faults.empty() && rig.space.rangeCount()==6+4);
}

static void clocks()
{
    Rig rig;
    rig.device.setClock(19200,5000000);                /* a millisecond of the counter */
    Client a(rig);
    CHECK(a.page->clock_zero==4000000);
    rig.device.setClock(38400,5000000);                /* the counter was seeded again */
    Client b(rig);
    CHECK(a.page->clock_zero==3000000 && b.page->clock_zero==3000000);

    /* What the CP writes, 10 s ahead of the CPU, against the moment it wrote it. */
    rig.cp_ahead=UINT64_C(192000000);
    const uint64_t iova=a.bo().iova;
    auto *slot=reinterpret_cast<volatile uint64_t *>(rig.cpu(iova,true));
    A830ClockPair pair{};
    unsigned looks=0;
    const uint64_t before=now();
    const auto look=[&] {
        if(++looks%3==0)rig.step();                    /* the CP answers a while after it was asked */
        return now();
    };
    CHECK(!a830PairClocks(rig.rings[A830Rings::High],slot,iova,1000000000,look,&pair));
    CHECK(pair.cpu>=before && pair.cpu<=now());
    /* The two run at different rates: a job a minute later is as well placed as one right away. */
    rig.device.setClock(pair.gpu,pair.cpu);
    for(const uint64_t later:{UINT64_C(0),UINT64_C(60000000000)}) {
        const int64_t off=int64_t(a.page->clock_zero+GpuTicksToNs(rig.counter(pair.cpu+later))-pair.cpu-later);
        CHECK(off<1000000 && off>-1000000);
    }
    CHECK(a830PairClocks(rig.rings[A830Rings::High],slot,iova,1000,now,&pair)==kIOReturnTimeout);   /* a CP that stands still */
}

/* The CP between its two rings, without a scheduler: the machine checks who writes what and when. */
static void switching()
{
    enum : unsigned {High=A830Rings::High,Low=A830Rings::Low};
    Rig rig;
    Client a(rig);
    A830Rings &rings=rig.rings;
    std::map<uint32_t,GpuIb> ibs;
    const auto put=[&](unsigned ring,uint32_t tag) {
        const GpuIb ib=ibs.try_emplace(tag,ibs.count(tag)?ibs[tag]:a.ib(tag)).first->second;
        uint32_t words[4]={0,uint32_t(ib.iova),uint32_t(ib.iova>>32),ib.dwords},seq;
        CHECK(AdrenoPM4Type7(A8XX_PM4_CP_INDIRECT_BUFFER,3,words)==AdrenoPM4Success);
        return rings[ring].submitFramed(words,4,&seq);
    };
    const auto done=[&](Tags tags) {
        const bool same=rig.ran==tags && !rig.onRing() && rings.retired()==rings.submitted();
        rig.ran.clear();
        return same;
    };
    CHECK(!put(High,1) && !put(Low,2) && rings.current()==High);
    rig.run();
    CHECK(done({1,2}) && rings.current()==Low && rig.changes==1);

    /* High's jobs go in the middle of Low's. What comes during the switch waits for its end, and the GPU counts as busy until then. */
    rig.pause_at=3;
    CHECK(!put(Low,3) && !put(Low,4));
    rig.run();
    rig.slow_switch=true;
    CHECK(!put(High,5) && !put(High,6) && !put(Low,7) && !rig.step());
    rings.look();
    CHECK(rig.ran.empty() && rings.current()==Low && rings.submitted()-rings.retired()==6);
    rig.slow_switch=false;
    rig.run();
    CHECK(done({5,6,3,4,7}) && rig.changes==3);

    /* A job ends while the CP is on its way out: nothing of it is lost. */
    CHECK(!put(Low,8) && rig.step() && !put(High,9));
    rig.run();
    CHECK(done({8,9}));

    /* High's jobs are never left in the middle, nor for Low before it has waited long enough. Its turn ends by itself, in the middle, too. */
    rig.pause_at=10;
    CHECK(!put(High,10));
    rig.run();
    CHECK(!put(Low,20) && !put(Low,21));
    const unsigned changes=rig.changes;
    const uint64_t began=now(),end=began+UINT64_C(10000000000);
    while(rig.onRing(Low) && now()<end) {
        if(rig.onRing(High)<2)CHECK(!put(High,11));
        if(rig.changes<changes+2)rig.pause_at=20;     /* it takes longer than its turn */
        if(rig.step())rig.interrupt();else rig.settle();
    }
    const auto at20=std::find(rig.ran.begin(),rig.ran.end(),20u);
    CHECK(now()-began>=2*A830Rings::PatienceNs+A830Rings::TurnNs && rig.ran[0]==10 && at20[1]==21 && rig.changes>=changes+3);
    rig.run();
    CHECK(rings.current()==High && rig.ran.back()==11);
    rig.ran.clear();

    /* After Low finishes a turn early, an uncontested return to Low must not inherit the old TurnNs window. */
    CHECK(!put(Low,22) && !put(High,23));
    rig.run();
    CHECK(done({23,22}) && !rings.failed() && rig.faults.empty());

    /* Writes the GMU's fence dropped are given again. */
    CHECK(!put(Low,29));
    rig.run();
    CHECK(done({29}) && rings.current()==Low);
    rig.drops=3;
    CHECK(!put(High,30));
    rig.drops=3;
    rig.run();
    CHECK(done({30}) && !rings.failed());

    /* A switch that never ends, then a write that never arrives: only a recovery helps, and it starts with High. */
    rig.slow_switch=true;
    CHECK(!put(Low,40) && !rig.step() && !rings.overdue(now()) && rings.overdue(now()+A830Rings::SwitchNs) && !rings.failed());
    rig.slow_switch=false;
    rig.recover(false);
    CHECK(rings.current()==High && !rings.overdue(UINT64_MAX) && !put(High,41));
    rig.drops=~0u;
    CHECK(put(High,42) && rings.failed());
    rig.drops=0;
    rig.recover(false);
    rig.ran.clear();
    CHECK(!put(Low,43) && !put(High,44));
    rig.run();
    CHECK(done({44,43}) && !rings.failed() && rig.faults.empty());
}

int main()
{
    std::setvbuf(stdout,nullptr,_IONBF,0);
    memory();closing();imports();budget();purgeable();purgeRace();surfaces();surfacePages();
    order();surfaceOrder();promises();governor();limits();fairness();desktop();awaited();across();zeros();cpuLocks();surfacePurge();waiting();waitSlotReuse();sharedEvents();dying();
    recovery();recoveryOfBoth();lostWriters();asleep();recovering();refusals();clocks();switching();
    a830HostShutdown();
    if(!failures)std::puts("gpu device: ok");
    return failures!=0;
}
