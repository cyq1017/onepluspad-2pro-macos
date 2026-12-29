// SPDX-License-Identifier: BSD-2-Clause-Patent
// The "AOP Audio-1" device of a Mac's always-on processor, as an AudioServerPlugIn in Apple's driver service: it reads the Mic
// through Sm8750AudioDevice's read-only tap, runs the wake word model that corespeechd sets, and plays back what came before a hit.
#include "AopRingBuffer.h"

enum {
    // AppleAOPAudioPlugin.driver's 'dmpd', the longest past it plays back: 48000 frames, 3 s.
    kMaxPastDataFrames = ERHAI_AOP_SAMPLE_RATE * 3,
    // A client that starts later than that after a hit gets the live sound.
    kPastDataValidityNs = (uint64_t)kMaxPastDataFrames * 1000000000ULL / ERHAI_AOP_SAMPLE_RATE,
    // Outside a hit (voice training), so that the first read finds sound.
    kLiveLookbackFrames = ERHAI_AOP_SAMPLE_RATE / 50,
};

static uint64_t erhai_aop_read_anchor(uint64_t wp, bool pastDataEnabled, uint64_t triggerHost,
                                      uint64_t triggerStart, uint64_t nowNs, uint64_t trigNs) {
    // Pre-roll can clamp to frame zero. The host timestamp marks a hit.
    if (pastDataEnabled && triggerHost && nowNs > trigNs && nowNs - trigNs < kPastDataValidityNs &&
        wp > triggerStart) {
        return triggerStart;
    }
    return (wp > kLiveLookbackFrames) ? (wp - kLiveLookbackFrames) : 0;
}

#ifdef __OBJC__
#import <CoreAudio/AudioServerPlugIn.h>
#import <CoreAudio/CoreAudio.h>
#import <CoreFoundation/CoreFoundation.h>
#import <Foundation/Foundation.h>
#import <IOKit/IOKitLib.h>
#import <dlfcn.h>
#import <mach/mach_time.h>
#import <objc/message.h>
#import <objc/runtime.h>
#import <os/log.h>
#import <pthread.h>
#import <stdatomic.h>
#import <stdint.h>
#import <string.h>
#import <time.h>
#import "PlatformClient.h"

enum {
    kObjectID_PlugIn = kAudioObjectPlugInObject,
    kObjectID_Device = 2,
    kObjectID_Stream = 3,
};

// CoreAudio HAL custom property selectors exchanged with AVFAudio's AVVoiceTriggerClient.
enum {
    kProp_DSPD = 'dspd',
    kProp_DAPD = 'dapd',
    kProp_DMPD = 'dmpd',
    kProp_DPEL = 'dpel',
    kProp_AVTC = 'avtc',
    kProp_AVTO = 'avto',
    kProp_AVTA = 'avta',
    kProp_AVTE = 'avte',
    kProp_AOEM = 'aoem',
    kProp_AOAM = 'aoam',
    kProp_AOSR = 'aosr',
    kProp_AOLG = 'aolg',
};

enum {
    kBytesPerFrame = sizeof(Float32) * ERHAI_AOP_CHANNELS,
    kRingFramesHAL = ERHAI_AOP_SAMPLE_RATE,
    // The end of the same phrase is not a second hit.
    kTriggerCooldownNs = 1500000000ULL,
    // Before the phrase's start, for its onset.
    kPreRollFrames = ERHAI_AOP_SAMPLE_RATE / 4,
    // The driver's period: AudioTiming.h SM8750_AUDIO_LEGACY_PERIOD_FRAMES, 240 at 48 kHz.
    kTapPollNs = 5000000L,
};

static const Float64 kSampleRate = (Float64)ERHAI_AOP_SAMPLE_RATE;

// EngineStatus in Sm8750AudioDevice.cpp.
struct SmEngineStatus { volatile uint64_t sampleTime, hostTime, seed, reserved, writeEnd, inputFrames; };
_Static_assert(offsetof(struct SmEngineStatus, inputFrames) == 0x28, "Sm8750AudioDevice's engine status");

static os_log_t gLog;
static AudioServerPlugInHostRef gHost = NULL;
static dispatch_queue_t gNotifyQueue;
static pthread_mutex_t gLock = PTHREAD_MUTEX_INITIALIZER;
static mach_timebase_info_data_t gTimebase;
static double gTicksPerFrame16k = 0.0;

// HAL IO state
static UInt32 gIOClients = 0;
static UInt32 gBufferFrames = 512;
static uint64_t gIOStartHost = 0;
static struct ErhaiAopReadCursor gReadCursor;
static uint64_t gIOSeed = 1;

// VoiceTrigger HAL property state
static UInt32 gAVTE = 0;
static UInt32 gDPEL = 1;
static UInt32 gDSPD = 0;
static UInt32 gDAPD = 0;
static UInt32 gDMPD = kMaxPastDataFrames;
static UInt32 gAOEM = 0;
static UInt32 gAOAM = 0;
static UInt32 gAOLG = 0;
static CFDictionaryRef gAVTC = NULL;
static CFDictionaryRef gAVTO = NULL;

// NDE analyzer (CoreSpeechFoundation CSKeywordAnalyzerNDEAPI)
static id gNDE = nil;
static BOOL gNDEUnavailable = NO;
static uint64_t gLastTriggerHost = 0;
static uint64_t gLastTriggerRingStart = 0;

// 16 kHz stereo ring buffer and atomic write position
static struct ErhaiAopRing gRing16;
static _Atomic uint64_t gRing16WritePos = 0;

// gTapRunning owns the joinable gTapThread handle; gTapJoining + gTapCond serialize joins inside update_tap_state_locked().
static BOOL gTapRunning = NO;
static BOOL gTapExited = NO;
static BOOL gTapStopReq = NO;
static BOOL gTapJoining = NO;
static pthread_cond_t gTapCond = PTHREAD_COND_INITIALIZER;
static pthread_t gTapThread;

struct SmTapSession {
    io_connect_t conn;
    const struct SmEngineStatus *status;
    const int16_t *ring;
};

// The driver service packs a value by the type given here: a number declared 'plst' crashes coreaudiod in CFGetTypeID.
static const AudioServerPlugInCustomPropertyInfo kCustomProps[] = {
    { kProp_DSPD, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_DAPD, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_DMPD, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_DPEL, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_AVTC, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_AVTO, kAudioServerPlugInCustomPropertyDataTypeCFPropertyList, kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_AVTA, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_AVTE, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_AOEM, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_AOAM, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_AOSR, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
    { kProp_AOLG, 'raww', kAudioServerPlugInCustomPropertyDataTypeNone },
};

// Not from the caller's thread: a SetPropertyData waits for the tap thread to end, and the HAL may hold a lock meanwhile.
static void notify_prop_changed(AudioObjectPropertySelector sel) {
    dispatch_async(gNotifyQueue, ^{
        const AudioObjectPropertyAddress pa = { sel, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain };
        gHost->PropertiesChanged(gHost, kObjectID_Device, 1, &pa);
    });
}

static BOOL nde_result_compatible(id res) {
    return [res respondsToSelector:sel_registerName("isEarlyDetect")] &&
           [res respondsToSelector:sel_registerName("bestScore")] &&
           [res respondsToSelector:sel_registerName("bestStart")] &&
           [res respondsToSelector:sel_registerName("bestEnd")] &&
           [res respondsToSelector:sel_registerName("samplesFed")];
}

static void rebuild_nde_locked(void) {
    gNDE = nil;
    NSData *blob = ((__bridge NSDictionary *)gAVTC)[@"CorealisRTModel"];
    if (![blob isKindOfClass:[NSData class]] || blob.length == 0) return;
    static dispatch_once_t once;
    static void *csfHandle = NULL;
    dispatch_once(&once, ^{
        csfHandle = dlopen("/System/Library/PrivateFrameworks/CoreSpeechFoundation.framework/CoreSpeechFoundation", RTLD_NOW);
    });
    Class cls = csfHandle ? objc_getClass("CSKeywordAnalyzerNDEAPI") : Nil;
    if (!cls ||
        ![cls instancesRespondToSelector:sel_registerName("initWithBlob:")] ||
        ![cls instancesRespondToSelector:sel_registerName("checkForTriggerWithBytes:withNumberOfSamples:")] ||
        ![cls instancesRespondToSelector:sel_registerName("reset")]) {
        if (!gNDEUnavailable) {
            os_log_error(gLog, "CSKeywordAnalyzerNDEAPI ABI unavailable; disabling Hey Siri fallback");
        }
        gNDEUnavailable = YES;
        gAVTE = 0;
        return;
    }
    id inst = ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("alloc"));
    inst = ((id (*)(id, SEL, id))objc_msgSend)(inst, sel_registerName("initWithBlob:"), blob);
    if (!inst) {
        os_log_error(gLog, "CSKeywordAnalyzerNDEAPI initWithBlob failed (%ld bytes)", (long)blob.length);
        gNDEUnavailable = YES;
        gAVTE = 0;
        return;
    }
    gNDEUnavailable = NO;
    gNDE = inst;
}

static BOOL open_sm8750_tap(struct SmTapSession *tap) {
    tap->conn = IO_OBJECT_NULL;
    tap->status = NULL;
    tap->ring = NULL;
    CFMutableDictionaryRef match = IOServiceMatching("Sm8750AudioDevice");
    if (!match) return NO;
    io_iterator_t iter = IO_OBJECT_NULL;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, match, &iter) != KERN_SUCCESS) return NO;
    io_service_t micSvc = IO_OBJECT_NULL;
    io_service_t svc;
    while ((svc = IOIteratorNext(iter)) != IO_OBJECT_NULL) {
        CFTypeRef uid = IORegistryEntryCreateCFProperty(svc, CFSTR("device UID"), kCFAllocatorDefault, 0);
        if (uid && CFGetTypeID(uid) == CFStringGetTypeID() && CFEqual(uid, CFSTR("Mic"))) {
            micSvc = svc;
            CFRelease(uid);
            break;
        }
        if (uid) CFRelease(uid);
        IOObjectRelease(svc);
    }
    IOObjectRelease(iter);
    if (micSvc == IO_OBJECT_NULL) {
        os_log_error(gLog, "Sm8750AudioDevice Mic not found");
        return NO;
    }
    io_connect_t conn = IO_OBJECT_NULL;
    kern_return_t kr = IOServiceOpen(micSvc, mach_task_self(), ERHAI_AOP_SM_CLIENT_TYPE_TAP, &conn);
    IOObjectRelease(micSvc);
    if (kr != KERN_SUCCESS) {
        os_log_error(gLog, "IOServiceOpen(input tap) failed: 0x%x", kr);
        return NO;
    }
    mach_vm_address_t stAddr = 0, ringAddr = 0;
    mach_vm_size_t stSize = 0, ringSize = 0;
    kr = IOConnectMapMemory64(conn, 0, mach_task_self(), &stAddr, &stSize, kIOMapAnywhere | kIOMapReadOnly);
    if (kr != KERN_SUCCESS || stSize < sizeof(struct SmEngineStatus)) {
        os_log_error(gLog, "MapMemory(status) failed: 0x%x (size=%llu)", kr, (unsigned long long)stSize);
        IOServiceClose(conn);
        return NO;
    }
    kr = IOConnectMapMemory64(conn, ERHAI_AOP_SM_STREAM_MEMORY, mach_task_self(), &ringAddr, &ringSize,
                              kIOMapAnywhere | kIOMapReadOnly);
    const size_t needRing = (size_t)ERHAI_AOP_SM_RING_FRAMES * ERHAI_AOP_SM_CHANNELS * sizeof(int16_t);
    if (kr != KERN_SUCCESS || ringSize < needRing) {
        os_log_error(gLog, "MapMemory(ring) failed: 0x%x (size=%llu)", kr, (unsigned long long)ringSize);
        IOServiceClose(conn);
        return NO;
    }
    kr = IOConnectCallScalarMethod(conn, 0 /* StartIO */, NULL, 0, NULL, NULL);
    if (kr != KERN_SUCCESS) {
        os_log_error(gLog, "tap StartIO failed: 0x%x", kr);
        IOServiceClose(conn);
        return NO;
    }
    tap->conn = conn;
    tap->status = (const struct SmEngineStatus *)(uintptr_t)stAddr;
    tap->ring = (const int16_t *)(uintptr_t)ringAddr;
    return YES;
}

static void close_sm8750_tap(struct SmTapSession *tap) {
    if (tap->conn != IO_OBJECT_NULL) {
        IOConnectCallScalarMethod(tap->conn, 1 /* StopIO */, NULL, 0, NULL, NULL);
        IOServiceClose(tap->conn);
        tap->conn = IO_OBJECT_NULL;
        tap->status = NULL;
        tap->ring = NULL;
    }
}

static void update_tap_state_locked(void);

static void *tap_thread_main(void *arg) {
    (void)arg;
    pthread_setname_np("erhai-aop-tap");
    @autoreleasepool {
        struct SmTapSession tap;
        if (!open_sm8750_tap(&tap)) {
            pthread_mutex_lock(&gLock);
            gTapExited = YES;
            pthread_mutex_unlock(&gLock);
            return NULL;
        }
        uint64_t lastSmFrame = tap.status->inputFrames;
        int16_t monoChunk[ERHAI_AOP_MAX_DECIM_BATCH];
        struct ErhaiAopDecimator decim;
        erhai_aop_decimator_reset(&decim);
        uint64_t lastTriggerCooldownNs = 0;

        for (;;) {
            pthread_mutex_lock(&gLock);
            const BOOL stop = gTapStopReq;
            const BOOL avte = (gAVTE != 0);
            id nde = gNDE;
            pthread_mutex_unlock(&gLock);
            if (stop) break;

            const uint64_t curFrame = tap.status->inputFrames;
            __asm__ volatile("dmb ish" ::: "memory");
            if (curFrame < lastSmFrame) {
                lastSmFrame = curFrame;
                erhai_aop_decimator_reset(&decim);
            }
            uint64_t avail = curFrame - lastSmFrame;
            if (avail > ERHAI_AOP_SM_RING_FRAMES) {
                lastSmFrame = curFrame - ERHAI_AOP_SM_RING_FRAMES;
                avail = ERHAI_AOP_SM_RING_FRAMES;
            }
            if (avail < 48) {
                struct timespec ts = { 0, kTapPollNs };
                nanosleep(&ts, NULL);
                continue;
            }

            const size_t monoCount = erhai_aop_decimate_batch(
                &decim, &gRing16, tap.ring, lastSmFrame, avail, monoChunk, ERHAI_AOP_MAX_DECIM_BATCH);
            lastSmFrame += avail;
            const uint64_t writePos = gRing16.writePos;
            atomic_store_explicit(&gRing16WritePos, writePos, memory_order_release);

            if (avte && nde && monoCount > 0) {
                @autoreleasepool {
                    id res = ((id (*)(id, SEL, const int16_t *, int64_t))objc_msgSend)(
                        nde, sel_registerName("checkForTriggerWithBytes:withNumberOfSamples:"),
                        monoChunk, (int64_t)monoCount);
                    if (res) {
                        if (!nde_result_compatible(res)) {
                            os_log_error(gLog, "CSKeywordAnalyzerNDEAPI result ABI mismatch; disabling Hey Siri");
                            pthread_mutex_lock(&gLock);
                            gNDEUnavailable = YES;
                            gNDE = nil;
                            gAVTE = 0;
                            pthread_mutex_unlock(&gLock);
                            dispatch_async(gNotifyQueue, ^{   // this thread cannot wait for its own end
                                pthread_mutex_lock(&gLock);
                                update_tap_state_locked();
                                pthread_mutex_unlock(&gLock);
                            });
                            notify_prop_changed(kProp_AVTE);
                            continue;
                        }
                        const BOOL early = ((BOOL (*)(id, SEL))objc_msgSend)(res, sel_registerName("isEarlyDetect"));
                        const float score = ((float (*)(id, SEL))objc_msgSend)(res, sel_registerName("bestScore"));
                        const NSUInteger bestStart = ((NSUInteger (*)(id, SEL))objc_msgSend)(res, sel_registerName("bestStart"));
                        const NSUInteger bestEnd = ((NSUInteger (*)(id, SEL))objc_msgSend)(res, sel_registerName("bestEnd"));
                        const NSUInteger samplesFed = ((NSUInteger (*)(id, SEL))objc_msgSend)(res, sel_registerName("samplesFed"));
                        const uint64_t nowHost = mach_absolute_time();
                        const uint64_t nowNs = nowHost * gTimebase.numer / gTimebase.denom;
                        if (!early && (nowNs - lastTriggerCooldownNs > kTriggerCooldownNs)) {
                            lastTriggerCooldownNs = nowNs;
                            const uint64_t endOffset = (samplesFed > bestEnd) ? (samplesFed - bestEnd) : 0;
                            uint64_t startOffset = (samplesFed > bestStart) ? (samplesFed - bestStart) : ERHAI_AOP_SAMPLE_RATE;
                            if (startOffset > ERHAI_AOP_RING_FRAMES - 1600) startOffset = ERHAI_AOP_RING_FRAMES - 1600;
                            const uint64_t ringStart = (writePos > startOffset + kPreRollFrames)
                                ? (writePos - startOffset - kPreRollFrames) : 0;
                            const uint64_t startTicks = (uint64_t)((double)startOffset * gTicksPerFrame16k);
                            const uint64_t endTicks = (uint64_t)((double)endOffset * gTicksPerFrame16k);
                            const uint64_t trigStartHost = (nowHost > startTicks) ? (nowHost - startTicks) : nowHost;
                            const uint64_t trigEndHost = (nowHost > endTicks) ? (nowHost - endTicks) : nowHost;

                            NSDictionary *ev = @{
                                @"triggerScore" : @(score),
                                @"triggerStartSampleCount" : @(bestStart),
                                @"triggerEndSampleCount" : @(bestEnd),
                                @"triggerStartTime" : @(trigStartHost),
                                @"triggerEndTime" : @(trigEndHost),
                                @"triggerFireTime" : @(nowHost),
                                @"triggerPhraseId" : @(0),
                                @"recognizerScore" : @(score),
                                @"hardwareSamplerate" : @(ERHAI_AOP_SAMPLE_RATE),
                                @"activeChannel" : @(0),
                                @"configVersion" : @"1.0",
                                @"isContinuous" : @YES,
                            };
                            pthread_mutex_lock(&gLock);
                            if (gAVTO) CFRelease(gAVTO);
                            gAVTO = (CFDictionaryRef)CFBridgingRetain(ev);
                            gLastTriggerHost = nowHost;
                            gLastTriggerRingStart = ringStart;
                            pthread_mutex_unlock(&gLock);

                            ((void (*)(id, SEL))objc_msgSend)(nde, sel_registerName("reset"));
                            notify_prop_changed(kProp_AVTO);
                            notify_prop_changed(kProp_AVTA);
                        }
                    }
                }
            }
        }
        close_sm8750_tap(&tap);
    }
    return NULL;
}

static void update_tap_state_locked(void) {
    for (;;) {
        while (gTapJoining) {
            pthread_cond_wait(&gTapCond, &gLock);
        }
        const BOOL want = erhai_aop_should_run_tap(gAVTE != 0, (gNDE != nil && !gNDEUnavailable), gIOClients);
        if (gTapRunning && (!want || gTapExited)) {
            gTapStopReq = YES;
            gTapJoining = YES;
            pthread_t th = gTapThread;
            gTapRunning = NO;
            gTapExited = NO;
            pthread_mutex_unlock(&gLock);
            pthread_join(th, NULL);
            pthread_mutex_lock(&gLock);
            gTapJoining = NO;
            pthread_cond_broadcast(&gTapCond);
            continue;
        }
        if (want && !gTapRunning) {
            gTapStopReq = NO;
            gTapExited = NO;
            gTapRunning = YES;
            if (pthread_create(&gTapThread, NULL, tap_thread_main, NULL) != 0) {
                gTapRunning = NO;
            }
        } else if (!want && !gTapRunning) {
            // Scrub buffered PCM from RAM whenever capture is inactive.
            erhai_aop_ring_clear(&gRing16);
            atomic_store_explicit(&gRing16WritePos, 0, memory_order_release);
            gLastTriggerHost = 0;
            gLastTriggerRingStart = 0;
        }
        return;
    }
}

static ULONG gRefCount = 1;

static HRESULT Erhai_QueryInterface(void *inDriver, REFIID inUUID, LPVOID *outInterface) {
    CFUUIDRef req = CFUUIDCreateFromUUIDBytes(NULL, inUUID);
    const BOOL match = CFEqual(req, IUnknownUUID) || CFEqual(req, kAudioServerPlugInDriverInterfaceUUID);
    CFRelease(req);
    if (match) {
        __sync_fetch_and_add(&gRefCount, 1);
        *outInterface = inDriver;
        return kAudioHardwareNoError;
    }
    *outInterface = NULL;
    return E_NOINTERFACE;
}

static ULONG Erhai_AddRef(void *inDriver) { (void)inDriver; return __sync_fetch_and_add(&gRefCount, 1) + 1; }
static ULONG Erhai_Release(void *inDriver) { (void)inDriver; return __sync_sub_and_fetch(&gRefCount, 1); }

static OSStatus Erhai_Initialize(AudioServerPlugInDriverRef inDriver, AudioServerPlugInHostRef inHost) {
    (void)inDriver;
    gHost = inHost;
    gNotifyQueue = dispatch_queue_create("org.erhai.aop-audio-plugin.notify", DISPATCH_QUEUE_SERIAL);
    gLog = os_log_create("org.erhai.aop-audio-plugin", "aop");
    mach_timebase_info(&gTimebase);
    gTicksPerFrame16k = (1e9 / kSampleRate) * ((double)gTimebase.denom / (double)gTimebase.numer);
    erhai_aop_read_cursor_init(&gReadCursor, 0);
    return kAudioHardwareNoError;
}

static OSStatus Erhai_CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc,
                                   const AudioServerPlugInClientInfo *ci, AudioObjectID *outID) {
    (void)d; (void)desc; (void)ci; (void)outID;
    return kAudioHardwareUnsupportedOperationError;
}
static OSStatus Erhai_DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID id) {
    (void)d; (void)id;
    return kAudioHardwareUnsupportedOperationError;
}
static OSStatus Erhai_AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID id,
                                      const AudioServerPlugInClientInfo *ci) {
    (void)d; (void)id; (void)ci;
    return kAudioHardwareNoError;
}
static OSStatus Erhai_RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID id,
                                         const AudioServerPlugInClientInfo *ci) {
    (void)d; (void)id; (void)ci;
    return kAudioHardwareNoError;
}
static OSStatus Erhai_PerformDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID id,
                                                       UInt64 action, void *info) {
    (void)d; (void)id; (void)action; (void)info;
    return kAudioHardwareNoError;
}
static OSStatus Erhai_AbortDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID id,
                                                     UInt64 action, void *info) {
    (void)d; (void)id; (void)action; (void)info;
    return kAudioHardwareNoError;
}

static OSStatus Erhai_IsPropertySettable(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                         pid_t inClientPID, const AudioObjectPropertyAddress *inAddress,
                                         Boolean *outIsSettable) {
    (void)inDriver; (void)inClientPID;
    *outIsSettable = false;
    if (inObjectID == kObjectID_Device) {
        switch (inAddress->mSelector) {
            case kAudioDevicePropertyBufferFrameSize:
            case kAudioDevicePropertyNominalSampleRate:
            case kProp_AVTC: case kProp_AVTE: case kProp_DPEL:
            case kProp_DSPD: case kProp_DAPD: case kProp_AOEM:
            case kProp_AOAM: case kProp_AOLG:
                *outIsSettable = true;
                break;
            default: break;
        }
    } else if (inObjectID == kObjectID_Stream) {
        if (inAddress->mSelector == kAudioStreamPropertyVirtualFormat ||
            inAddress->mSelector == kAudioStreamPropertyPhysicalFormat) {
            *outIsSettable = true;
        }
    }
    return kAudioHardwareNoError;
}

static AudioStreamBasicDescription make_asbd(void) {
    AudioStreamBasicDescription f = {0};
    f.mSampleRate = kSampleRate;
    f.mFormatID = kAudioFormatLinearPCM;
    f.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    f.mBytesPerPacket = kBytesPerFrame;
    f.mFramesPerPacket = 1;
    f.mBytesPerFrame = kBytesPerFrame;
    f.mChannelsPerFrame = ERHAI_AOP_CHANNELS;
    f.mBitsPerChannel = 32;
    return f;
}

static OSStatus Erhai_GetPropertyDataSize(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                          pid_t inClientPID, const AudioObjectPropertyAddress *inAddress,
                                          UInt32 inQualifierDataSize, const void *inQualifierData,
                                          UInt32 *outDataSize) {
    (void)inDriver; (void)inClientPID; (void)inQualifierDataSize; (void)inQualifierData;
    const AudioObjectPropertySelector s = inAddress->mSelector;
    *outDataSize = 0;

    if (inObjectID == kObjectID_PlugIn) {
        switch (s) {
            case kAudioObjectPropertyBaseClass:
            case kAudioObjectPropertyClass:
            case kAudioObjectPropertyOwner:
                *outDataSize = sizeof(AudioClassID); return kAudioHardwareNoError;
            case kAudioObjectPropertyManufacturer:
            case kAudioPlugInPropertyResourceBundle:
                *outDataSize = sizeof(CFStringRef); return kAudioHardwareNoError;
            case kAudioObjectPropertyOwnedObjects:
            case kAudioPlugInPropertyDeviceList:
            case kAudioPlugInPropertyTranslateUIDToDevice:
                *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
            case kAudioObjectPropertyCustomPropertyInfoList:
                *outDataSize = sizeof(kCustomProps); return kAudioHardwareNoError;
            default: return kAudioHardwareUnknownPropertyError;
        }
    } else if (inObjectID == kObjectID_Device) {
        switch (s) {
            case kAudioObjectPropertyBaseClass:
            case kAudioObjectPropertyClass:
            case kAudioObjectPropertyOwner:
            case kAudioDevicePropertyTransportType:
            case kAudioDevicePropertyClockDomain:
            case kAudioDevicePropertyClockAlgorithm:
            case kAudioDevicePropertyClockIsStable:
            case kAudioDevicePropertyDeviceIsAlive:
            case kAudioDevicePropertyDeviceIsRunning:
            case kAudioDevicePropertyDeviceIsRunningSomewhere:
            case kAudioDevicePropertyDeviceCanBeDefaultDevice:
            case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
            case kAudioDevicePropertyLatency:
            case kAudioDevicePropertySafetyOffset:
            case kAudioDevicePropertyIsHidden:
            case kAudioDevicePropertyZeroTimeStampPeriod:
            case kAudioDevicePropertyBufferFrameSize:
            case kProp_DSPD: case kProp_DAPD: case kProp_DMPD: case kProp_DPEL:
            case kProp_AVTA: case kProp_AVTE: case kProp_AOEM: case kProp_AOAM:
            case kProp_AOSR: case kProp_AOLG:
                *outDataSize = sizeof(UInt32); return kAudioHardwareNoError;
            case kAudioObjectPropertyName:
            case kAudioObjectPropertyManufacturer:
            case kAudioDevicePropertyDeviceUID:
            case kAudioDevicePropertyModelUID:
                *outDataSize = sizeof(CFStringRef); return kAudioHardwareNoError;
            case kProp_AVTC:
            case kProp_AVTO:
                *outDataSize = sizeof(CFPropertyListRef); return kAudioHardwareNoError;
            case kAudioObjectPropertyCustomPropertyInfoList:
                *outDataSize = sizeof(kCustomProps); return kAudioHardwareNoError;
            case kAudioObjectPropertyControlList:
                *outDataSize = 0; return kAudioHardwareNoError;
            case kAudioObjectPropertyOwnedObjects:
            case kAudioDevicePropertyStreams:
                *outDataSize = (inAddress->mScope == kAudioObjectPropertyScopeOutput) ? 0 : sizeof(AudioObjectID);
                return kAudioHardwareNoError;
            case kAudioDevicePropertyRelatedDevices:
                *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
            case kAudioDevicePropertyStreamConfiguration:
                *outDataSize = (inAddress->mScope == kAudioObjectPropertyScopeInput)
                    ? (offsetof(AudioBufferList, mBuffers) + sizeof(AudioBuffer))
                    : offsetof(AudioBufferList, mBuffers);
                return kAudioHardwareNoError;
            case kAudioDevicePropertyPreferredChannelsForStereo:
                *outDataSize = sizeof(UInt32) * 2; return kAudioHardwareNoError;
            case kAudioDevicePropertyNominalSampleRate:
                *outDataSize = sizeof(Float64); return kAudioHardwareNoError;
            case kAudioDevicePropertyAvailableNominalSampleRates:
            case kAudioDevicePropertyBufferFrameSizeRange:
                *outDataSize = sizeof(AudioValueRange); return kAudioHardwareNoError;
            default: return kAudioHardwareUnknownPropertyError;
        }
    } else if (inObjectID == kObjectID_Stream) {
        switch (s) {
            case kAudioObjectPropertyBaseClass:
            case kAudioObjectPropertyClass:
            case kAudioObjectPropertyOwner:
            case kAudioStreamPropertyIsActive:
            case kAudioStreamPropertyDirection:
            case kAudioStreamPropertyTerminalType:
            case kAudioStreamPropertyStartingChannel:
            case kAudioStreamPropertyLatency:
                *outDataSize = sizeof(UInt32); return kAudioHardwareNoError;
            case kAudioStreamPropertyVirtualFormat:
            case kAudioStreamPropertyPhysicalFormat:
                *outDataSize = sizeof(AudioStreamBasicDescription); return kAudioHardwareNoError;
            case kAudioStreamPropertyAvailableVirtualFormats:
            case kAudioStreamPropertyAvailablePhysicalFormats:
                *outDataSize = sizeof(AudioStreamRangedDescription); return kAudioHardwareNoError;
            default: return kAudioHardwareUnknownPropertyError;
        }
    }
    return kAudioHardwareBadObjectError;
}

static Boolean Erhai_HasProperty(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                 pid_t inClientPID, const AudioObjectPropertyAddress *inAddress) {
    UInt32 size;
    return Erhai_GetPropertyDataSize(inDriver, inObjectID, inClientPID, inAddress, 0, NULL, &size) == kAudioHardwareNoError;
}

static OSStatus Erhai_GetPropertyData(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                      pid_t inClientPID, const AudioObjectPropertyAddress *inAddress,
                                      UInt32 inQualifierDataSize, const void *inQualifierData,
                                      UInt32 inDataSize, UInt32 *outDataSize, void *outData) {
    const AudioObjectPropertySelector s = inAddress->mSelector;
    UInt32 size;
    const OSStatus known = Erhai_GetPropertyDataSize(inDriver, inObjectID, inClientPID, inAddress,
                                                     inQualifierDataSize, inQualifierData, &size);
    if (known != kAudioHardwareNoError) return known;
    // The list of custom properties is cut to the caller's buffer; the others are written whole.
    if (inDataSize < size && s != kAudioObjectPropertyCustomPropertyInfoList) return kAudioHardwareBadPropertySizeError;

    if (inObjectID == kObjectID_PlugIn) {
        switch (s) {
            case kAudioObjectPropertyBaseClass: *(AudioClassID *)outData = kAudioObjectClassID; *outDataSize = 4; return 0;
            case kAudioObjectPropertyClass:     *(AudioClassID *)outData = kAudioPlugInClassID; *outDataSize = 4; return 0;
            case kAudioObjectPropertyOwner:     *(AudioObjectID *)outData = kAudioObjectUnknown; *outDataSize = 4; return 0;
            case kAudioObjectPropertyManufacturer:
                *(CFStringRef *)outData = CFRetain(CFSTR("Apple Inc.")); *outDataSize = sizeof(CFStringRef); return 0;
            case kAudioPlugInPropertyResourceBundle:
                *(CFStringRef *)outData = CFRetain(CFSTR("")); *outDataSize = sizeof(CFStringRef); return 0;
            case kAudioObjectPropertyOwnedObjects:
            case kAudioPlugInPropertyDeviceList:
                *(AudioObjectID *)outData = kObjectID_Device; *outDataSize = 4; return 0;
            case kAudioPlugInPropertyTranslateUIDToDevice: {
                AudioObjectID res = kAudioObjectUnknown;
                if (inQualifierDataSize == sizeof(CFStringRef) && inQualifierData) {
                    CFStringRef u = *(const CFStringRef *)inQualifierData;
                    if (u && CFEqual(u, CFSTR("AOP Audio-1"))) res = kObjectID_Device;
                }
                *(AudioObjectID *)outData = res; *outDataSize = 4; return 0;
            }
            case kAudioObjectPropertyCustomPropertyInfoList: {
                const UInt32 n = inDataSize < sizeof(kCustomProps) ? inDataSize : (UInt32)sizeof(kCustomProps);
                memcpy(outData, kCustomProps, n);
                *outDataSize = n; return 0;
            }
            default: return kAudioHardwareUnknownPropertyError;
        }
    } else if (inObjectID == kObjectID_Device) {
        switch (s) {
            case kAudioObjectPropertyBaseClass: *(AudioClassID *)outData = kAudioObjectClassID; *outDataSize = 4; return 0;
            case kAudioObjectPropertyClass:     *(AudioClassID *)outData = kAudioDeviceClassID; *outDataSize = 4; return 0;
            case kAudioObjectPropertyOwner:     *(AudioObjectID *)outData = kObjectID_PlugIn; *outDataSize = 4; return 0;
            case kAudioObjectPropertyName:
                *(CFStringRef *)outData = CFRetain(CFSTR("AOP Audio")); *outDataSize = sizeof(CFStringRef); return 0;
            case kAudioObjectPropertyManufacturer:
                *(CFStringRef *)outData = CFRetain(CFSTR("Apple Inc.")); *outDataSize = sizeof(CFStringRef); return 0;
            case kAudioDevicePropertyDeviceUID:
                *(CFStringRef *)outData = CFRetain(CFSTR("AOP Audio-1")); *outDataSize = sizeof(CFStringRef); return 0;
            case kAudioDevicePropertyModelUID:
                *(CFStringRef *)outData = CFRetain(CFSTR("AOP Audio Model")); *outDataSize = sizeof(CFStringRef); return 0;
            case kAudioDevicePropertyTransportType: *(UInt32 *)outData = kAudioDeviceTransportTypeBuiltIn; *outDataSize = 4; return 0;
            case kAudioDevicePropertyRelatedDevices: *(AudioObjectID *)outData = kObjectID_Device; *outDataSize = 4; return 0;
            case kAudioDevicePropertyClockDomain: *(UInt32 *)outData = 0; *outDataSize = 4; return 0;
            case kAudioDevicePropertyClockAlgorithm: *(UInt32 *)outData = kAudioDeviceClockAlgorithmSimpleIIR; *outDataSize = 4; return 0;
            case kAudioDevicePropertyClockIsStable: *(UInt32 *)outData = 1; *outDataSize = 4; return 0;
            case kAudioDevicePropertyDeviceIsAlive: *(UInt32 *)outData = 1; *outDataSize = 4; return 0;
            case kAudioDevicePropertyDeviceIsRunning:
            case kAudioDevicePropertyDeviceIsRunningSomewhere:
                pthread_mutex_lock(&gLock);
                *(UInt32 *)outData = (gIOClients > 0) ? 1 : 0;
                pthread_mutex_unlock(&gLock);
                *outDataSize = 4; return 0;
            case kAudioDevicePropertyDeviceCanBeDefaultDevice:
            case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
            case kAudioDevicePropertyLatency:
            case kAudioDevicePropertySafetyOffset:
                *(UInt32 *)outData = 0; *outDataSize = 4; return 0;
            case kAudioDevicePropertyIsHidden:
                *(UInt32 *)outData = 1; *outDataSize = 4; return 0;
            case kAudioDevicePropertyZeroTimeStampPeriod:
                *(UInt32 *)outData = kRingFramesHAL; *outDataSize = 4; return 0;
            case kAudioDevicePropertyBufferFrameSize:
                pthread_mutex_lock(&gLock);
                *(UInt32 *)outData = gBufferFrames;
                pthread_mutex_unlock(&gLock);
                *outDataSize = 4; return 0;
            case kAudioDevicePropertyBufferFrameSizeRange: {
                AudioValueRange r = { 64.0, 4096.0 };
                *(AudioValueRange *)outData = r; *outDataSize = sizeof(r); return 0;
            }
            case kAudioDevicePropertyNominalSampleRate:
                *(Float64 *)outData = kSampleRate; *outDataSize = sizeof(Float64); return 0;
            case kAudioDevicePropertyAvailableNominalSampleRates: {
                AudioValueRange r = { kSampleRate, kSampleRate };
                *(AudioValueRange *)outData = r; *outDataSize = sizeof(r); return 0;
            }
            case kAudioObjectPropertyControlList:
                *outDataSize = 0; return 0;
            case kAudioObjectPropertyOwnedObjects:
            case kAudioDevicePropertyStreams:
                if (inAddress->mScope == kAudioObjectPropertyScopeOutput) { *outDataSize = 0; return 0; }
                *(AudioObjectID *)outData = kObjectID_Stream; *outDataSize = 4; return 0;
            case kAudioDevicePropertyStreamConfiguration: {
                AudioBufferList *abl = (AudioBufferList *)outData;
                if (inAddress->mScope == kAudioObjectPropertyScopeInput) {
                    abl->mNumberBuffers = 1;
                    abl->mBuffers[0].mNumberChannels = ERHAI_AOP_CHANNELS;
                    abl->mBuffers[0].mDataByteSize = 0;
                    abl->mBuffers[0].mData = NULL;
                    *outDataSize = offsetof(AudioBufferList, mBuffers) + sizeof(AudioBuffer);
                } else {
                    abl->mNumberBuffers = 0;
                    *outDataSize = offsetof(AudioBufferList, mBuffers);
                }
                return 0;
            }
            case kAudioDevicePropertyPreferredChannelsForStereo: {
                UInt32 *ch = (UInt32 *)outData;
                ch[0] = 1; ch[1] = 2;
                *outDataSize = sizeof(UInt32) * 2; return 0;
            }
            case kAudioObjectPropertyCustomPropertyInfoList: {
                const UInt32 n = inDataSize < sizeof(kCustomProps) ? inDataSize : (UInt32)sizeof(kCustomProps);
                memcpy(outData, kCustomProps, n);
                *outDataSize = n; return 0;
            }
            case kProp_DSPD:
            case kProp_DAPD:
            case kProp_DMPD:
            case kProp_DPEL:
            case kProp_AVTE:
            case kProp_AOEM:
            case kProp_AOAM:
            case kProp_AOLG: {
                pthread_mutex_lock(&gLock);
                UInt32 val = 0;
                switch (s) {
                    case kProp_DSPD: val = gDSPD; break;
                    case kProp_DAPD: val = gDAPD; break;
                    case kProp_DMPD: val = gDMPD; break;
                    case kProp_DPEL: val = gDPEL; break;
                    case kProp_AVTE: val = gAVTE; break;
                    case kProp_AOEM: val = gAOEM; break;
                    case kProp_AOAM: val = gAOAM; break;
                    case kProp_AOLG: val = gAOLG; break;
                    default: break;
                }
                pthread_mutex_unlock(&gLock);
                *(UInt32 *)outData = val;
                *outDataSize = 4; return 0;
            }
            case kProp_AOSR: *(UInt32 *)outData = ERHAI_AOP_SAMPLE_RATE; *outDataSize = 4; return 0;
            case kProp_AVTA: {
                pthread_mutex_lock(&gLock);
                const uint64_t trigStart = gLastTriggerRingStart;
                const uint32_t maxPast = gDMPD;
                pthread_mutex_unlock(&gLock);
                const uint64_t wp = atomic_load_explicit(&gRing16WritePos, memory_order_acquire);
                uint64_t avail = (wp > trigStart) ? (wp - trigStart) : 0;
                if (avail > maxPast) avail = maxPast;
                *(UInt32 *)outData = (UInt32)avail;
                *outDataSize = 4; return 0;
            }
            case kProp_AVTC:
                pthread_mutex_lock(&gLock);
                *(CFPropertyListRef *)outData = gAVTC ? CFRetain(gAVTC) : CFRetain((CFDictionaryRef)@{});
                pthread_mutex_unlock(&gLock);
                *outDataSize = sizeof(CFPropertyListRef); return 0;
            case kProp_AVTO:
                pthread_mutex_lock(&gLock);
                *(CFPropertyListRef *)outData = gAVTO ? CFRetain(gAVTO) : CFRetain((CFDictionaryRef)@{});
                pthread_mutex_unlock(&gLock);
                *outDataSize = sizeof(CFPropertyListRef); return 0;
            default: return kAudioHardwareUnknownPropertyError;
        }
    } else if (inObjectID == kObjectID_Stream) {
        switch (s) {
            case kAudioObjectPropertyBaseClass: *(AudioClassID *)outData = kAudioObjectClassID; *outDataSize = 4; return 0;
            case kAudioObjectPropertyClass:     *(AudioClassID *)outData = kAudioStreamClassID; *outDataSize = 4; return 0;
            case kAudioObjectPropertyOwner:     *(AudioObjectID *)outData = kObjectID_Device; *outDataSize = 4; return 0;
            case kAudioStreamPropertyIsActive:  *(UInt32 *)outData = 1; *outDataSize = 4; return 0;
            case kAudioStreamPropertyDirection: *(UInt32 *)outData = 1; *outDataSize = 4; return 0;
            case kAudioStreamPropertyTerminalType: *(UInt32 *)outData = kAudioStreamTerminalTypeMicrophone; *outDataSize = 4; return 0;
            case kAudioStreamPropertyStartingChannel: *(UInt32 *)outData = 1; *outDataSize = 4; return 0;
            case kAudioStreamPropertyLatency:   *(UInt32 *)outData = 0; *outDataSize = 4; return 0;
            case kAudioStreamPropertyVirtualFormat:
            case kAudioStreamPropertyPhysicalFormat:
                *(AudioStreamBasicDescription *)outData = make_asbd();
                *outDataSize = sizeof(AudioStreamBasicDescription); return 0;
            case kAudioStreamPropertyAvailableVirtualFormats:
            case kAudioStreamPropertyAvailablePhysicalFormats: {
                AudioStreamRangedDescription rd;
                rd.mFormat = make_asbd();
                rd.mSampleRateRange.mMinimum = kSampleRate;
                rd.mSampleRateRange.mMaximum = kSampleRate;
                *(AudioStreamRangedDescription *)outData = rd;
                *outDataSize = sizeof(rd); return 0;
            }
            default: return kAudioHardwareUnknownPropertyError;
        }
    }
    return kAudioHardwareBadObjectError;
}

static OSStatus Erhai_SetPropertyData(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                      pid_t inClientPID, const AudioObjectPropertyAddress *inAddress,
                                      UInt32 inQualifierDataSize, const void *inQualifierData,
                                      UInt32 inDataSize, const void *inData) {
    (void)inDriver; (void)inQualifierDataSize; (void)inQualifierData;
    if (inObjectID == kObjectID_Device) {
        const AudioObjectPropertySelector s = inAddress->mSelector;
        // The first two load a model and turn the microphone on, without a permission prompt or the indicator; without the
        // third, what was said right after the trigger is lost.
        if ((s == kProp_AVTC || s == kProp_AVTE || s == kProp_DPEL) && !erhai_aop_platform_client(inClientPID)) {
            os_log_error(gLog, "refused to set '%{public}s' for pid %d",
                         s == kProp_AVTC ? "avtc" : s == kProp_AVTE ? "avte" : "dpel", inClientPID);
            return kAudioDevicePermissionsError;
        }
        pthread_mutex_lock(&gLock);
        switch (s) {
            case kAudioDevicePropertyBufferFrameSize:
                if (inDataSize == 4) gBufferFrames = *(const UInt32 *)inData;
                break;
            case kAudioDevicePropertyNominalSampleRate:
                break;
            case kProp_AVTC:
                if (inDataSize == sizeof(CFPropertyListRef) && inData) {
                    CFPropertyListRef config = *(const CFPropertyListRef *)inData;
                    if (!config || CFGetTypeID(config) != CFDictionaryGetTypeID()) {
                        pthread_mutex_unlock(&gLock);
                        return kAudioHardwareIllegalOperationError;
                    }
                    if (gAVTC) CFRelease(gAVTC);
                    gAVTC = (CFDictionaryRef)CFRetain(config);
                    rebuild_nde_locked();
                    update_tap_state_locked();
                    notify_prop_changed(kProp_AVTC);   // AVVoiceTriggerClient waits for it
                }
                break;
            case kProp_AVTE:
                if (inDataSize == 4) {
                    const UInt32 wantEnable = *(const UInt32 *)inData;
                    if (wantEnable != 0 && (gNDEUnavailable || gNDE == nil)) {
                        gAVTE = 0;
                        update_tap_state_locked();
                        pthread_mutex_unlock(&gLock);
                        return kAudioHardwareUnsupportedOperationError;
                    }
                    gAVTE = wantEnable;
                    if (gAVTE == 0 && gAVTO) {
                        CFRelease(gAVTO);
                        gAVTO = NULL;
                    }
                    update_tap_state_locked();
                    notify_prop_changed(kProp_AVTE);
                }
                break;
            case kProp_DPEL: if (inDataSize == 4) gDPEL = *(const UInt32 *)inData; break;
            case kProp_DSPD: if (inDataSize == 4) gDSPD = *(const UInt32 *)inData; break;
            case kProp_DAPD: if (inDataSize == 4) gDAPD = *(const UInt32 *)inData; break;
            case kProp_AOEM: if (inDataSize == 4) gAOEM = *(const UInt32 *)inData; break;
            case kProp_AOAM: if (inDataSize == 4) gAOAM = *(const UInt32 *)inData; break;
            case kProp_AOLG: if (inDataSize == 4) gAOLG = *(const UInt32 *)inData; break;
            default:
                pthread_mutex_unlock(&gLock);
                return kAudioHardwareUnsupportedOperationError;
        }
        pthread_mutex_unlock(&gLock);
        return kAudioHardwareNoError;
    } else if (inObjectID == kObjectID_Stream) {
        if (inAddress->mSelector == kAudioStreamPropertyVirtualFormat ||
            inAddress->mSelector == kAudioStreamPropertyPhysicalFormat) {
            return kAudioHardwareNoError;
        }
    }
    return kAudioHardwareUnsupportedOperationError;
}

static OSStatus Erhai_StartIO(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID;
    pthread_mutex_lock(&gLock);
    if (gIOClients == 0) {
        gIOStartHost = mach_absolute_time();
        gIOSeed++;
        const uint64_t wp = atomic_load_explicit(&gRing16WritePos, memory_order_acquire);
        const uint64_t nowNs = gIOStartHost * gTimebase.numer / gTimebase.denom;
        const uint64_t trigNs = gLastTriggerHost * gTimebase.numer / gTimebase.denom;
        const uint64_t anchor = erhai_aop_read_anchor(wp, gDPEL, gLastTriggerHost, gLastTriggerRingStart,
                                                      nowNs, trigNs);
        erhai_aop_read_cursor_init(&gReadCursor, anchor);
    }
    gIOClients++;
    update_tap_state_locked();
    pthread_mutex_unlock(&gLock);
    notify_prop_changed(kAudioDevicePropertyDeviceIsRunning);
    return kAudioHardwareNoError;
}

static OSStatus Erhai_StopIO(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID;
    pthread_mutex_lock(&gLock);
    if (gIOClients > 0) gIOClients--;
    update_tap_state_locked();
    pthread_mutex_unlock(&gLock);
    notify_prop_changed(kAudioDevicePropertyDeviceIsRunning);
    return kAudioHardwareNoError;
}

static OSStatus Erhai_GetZeroTimeStamp(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                       UInt32 inClientID, Float64 *outSampleTime, UInt64 *outHostTime,
                                       UInt64 *outSeed) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID;
    const uint64_t now = mach_absolute_time();
    const double elapsedTicks = (now > gIOStartHost) ? (double)(now - gIOStartHost) : 0.0;
    const uint64_t cycles = (uint64_t)((elapsedTicks / gTicksPerFrame16k) / (double)kRingFramesHAL);
    *outSampleTime = (Float64)(cycles * kRingFramesHAL);
    *outHostTime = gIOStartHost + (uint64_t)((double)(cycles * kRingFramesHAL) * gTicksPerFrame16k);
    *outSeed = gIOSeed;
    return kAudioHardwareNoError;
}

static OSStatus Erhai_WillDoIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                        UInt32 inClientID, UInt32 inOperationID, Boolean *outWillDo,
                                        Boolean *outWillDoInPlace) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID;
    *outWillDo = (inOperationID == kAudioServerPlugInIOOperationReadInput);
    *outWillDoInPlace = true;
    return kAudioHardwareNoError;
}

static OSStatus Erhai_BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 cid,
                                       UInt32 op, UInt32 nframes, const AudioServerPlugInIOCycleInfo *ci) {
    (void)d; (void)dev; (void)cid; (void)op; (void)nframes; (void)ci;
    return kAudioHardwareNoError;
}

static OSStatus Erhai_DoIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                    AudioObjectID inStreamObjectID, UInt32 inClientID, UInt32 inOperationID,
                                    UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo *inIOCycleInfo,
                                    void *ioMainBuffer, void *ioSecondaryBuffer) {
    (void)inDriver; (void)inDeviceObjectID; (void)inStreamObjectID; (void)inClientID; (void)ioSecondaryBuffer;
    if (inOperationID != kAudioServerPlugInIOOperationReadInput || !ioMainBuffer) {
        return kAudioHardwareNoError;
    }
    const uint64_t wp = atomic_load_explicit(&gRing16WritePos, memory_order_acquire);
    erhai_aop_ring_read_f32(&gRing16, &gReadCursor, wp, (int64_t)inIOCycleInfo->mInputTime.mSampleTime,
                            inIOBufferFrameSize, (float *)ioMainBuffer);
    return kAudioHardwareNoError;
}

static OSStatus Erhai_EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 cid,
                                     UInt32 op, UInt32 nframes, const AudioServerPlugInIOCycleInfo *ci) {
    (void)d; (void)dev; (void)cid; (void)op; (void)nframes; (void)ci;
    return kAudioHardwareNoError;
}

static AudioServerPlugInDriverInterface gDriverInterface = {
    NULL,
    Erhai_QueryInterface,
    Erhai_AddRef,
    Erhai_Release,
    Erhai_Initialize,
    Erhai_CreateDevice,
    Erhai_DestroyDevice,
    Erhai_AddDeviceClient,
    Erhai_RemoveDeviceClient,
    Erhai_PerformDeviceConfigurationChange,
    Erhai_AbortDeviceConfigurationChange,
    Erhai_HasProperty,
    Erhai_IsPropertySettable,
    Erhai_GetPropertyDataSize,
    Erhai_GetPropertyData,
    Erhai_SetPropertyData,
    Erhai_StartIO,
    Erhai_StopIO,
    Erhai_GetZeroTimeStamp,
    Erhai_WillDoIOOperation,
    Erhai_BeginIOOperation,
    Erhai_DoIOOperation,
    Erhai_EndIOOperation,
};

static AudioServerPlugInDriverInterface *gDriverInterfacePtr = &gDriverInterface;

__attribute__((visibility("default")))
void *ErhaiAOPAudioPluginFactory(CFAllocatorRef inAllocator, CFUUIDRef inRequestedTypeUUID) {
    (void)inAllocator;
    if (CFEqual(inRequestedTypeUUID, kAudioServerPlugInTypeUUID)) {
        return &gDriverInterfacePtr;
    }
    return NULL;
}
#endif // __OBJC__
