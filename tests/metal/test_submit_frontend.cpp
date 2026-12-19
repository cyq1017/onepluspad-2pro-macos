// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <thread>
#include <vector>

static thread_local unsigned samples, ids, groups, drains, waits, timeouts, notes, writers;
static thread_local unsigned cpuUs=71, threadId=42;
static thread_local bool failSample, failWait;
static std::atomic<uint64_t> gFrameNumber, gDetailSequence, clockTicks;
static thread_local uint64_t tEncodeBatchId;
static uint64_t nowUs() { return ++clockTicks; }
static bool nativeIsRenderServer() { return getenv("TEST_RENDER_SERVER") != nullptr; }

// Mach's thread_info and pthread_threadid_np are the expensive endpoints counted here.
struct Time { int seconds=0, microseconds=0; };
struct thread_basic_info_data_t { Time user_time, system_time; };
using mach_msg_type_number_t=unsigned;
using thread_info_t=thread_basic_info_data_t *;
enum { THREAD_BASIC_INFO_COUNT=1, THREAD_BASIC_INFO=1, KERN_SUCCESS=0 };
#define pthread_mach_thread_np fixture_mach_thread
#define pthread_threadid_np fixture_threadid
static auto pthread_mach_thread_np(pthread_t t) { return t; }
static int thread_info(pthread_t, int, thread_info_t info, unsigned *) {
    ++samples;
    info->user_time.microseconds=cpuUs;
    return failSample ? 1 : KERN_SUCCESS;
}
static int pthread_threadid_np(void *, uint64_t *tid) { ++ids; *tid=threadId; return 0; }
static void traceNote(unsigned) { ++notes; }
static void traceStartWriter() { ++writers; }

#define YES true
#define NBLOG(...) ((void)0)
#define gWaitTimeouts timeouts
enum { DISPATCH_TIME_FOREVER=0 };
static void encodeDrain() { ++drains; }
static int nmb_command_buffer_wait(int,int) { ++waits; return failWait; }
static bool nmb_command_buffer_wait_scheduled(int) { ++waits; return !failWait; }
static void dispatch_group_wait(int,int) { ++groups; }
static void noteWaitCaller(uint64_t,uint64_t,uint64_t) {}
struct Timer { void add(uint64_t) {} };
static Timer gTimeWaitCompleted, gTimeWaitScheduled;
struct DetailCommandScope { explicit DetailCommandScope(uint64_t) {} };
static void detailDefinition(uintptr_t,const char *) {}
template<class... Args> static void detailPoint(Args...) {}
static unsigned encodeCommandOf(void *) { return 7; }
#define F_OK 0
#define access(path, mode) (getenv("TEST_DUMP_ARMED") ? 0 : -1)

constexpr size_t payloadSize=257;
static thread_local unsigned payloadAllocations;
extern "C" void __sanitizer_malloc_hook(const volatile void *, size_t size) {
    if (size == payloadSize) ++payloadAllocations;
}
static thread_local unsigned byteCalls;
static bool nmb_encoder_set_bytes(int, unsigned stage, const void *bytes, size_t n, unsigned index) {
    assert(stage==1 && index==2);
    ++byteCalls;
    if (bytes) {
        assert(n==payloadSize);
        const auto *p=static_cast<const uint8_t *>(bytes);
        assert(std::all_of(p,p+n,[](uint8_t x){return x==123;}));
    }
    return bytes || !n;
}
struct Buffer {
    uint32_t createCpu=0,createTid=0,commitCpu=0,commitTid=0;
    uint64_t traceNumber=0,createdUs=0,committedUs=0;
    bool committed=false,failedLocally=false,dumpReadback=false;
    int _handle=0,_handlers=1,_schedulingHandlers=2;
    unsigned errors=0;
    void create(),commit(),complete(),waitUntilCompleted(),waitUntilScheduled(),setBytes(const void *,size_t);
    bool dumpCapture();
    void check(bool ok) { if (!ok) ++errors; }
};
#include "submit_frontend.inc"
#undef pthread_threadid_np
#undef pthread_mach_thread_np

static void testCommand(bool trace) {
    Buffer cmd;
    cmd.create();
    cmd.waitUntilCompleted();
    assert(!cmd.committed && drains==0 && waits==0 && groups==0);
    cmd.commit();
    cmd.waitUntilScheduled();
    cmd.waitUntilCompleted();
    cmd.complete();
    assert(cmd.traceNumber && cmd.createdUs && cmd.committedUs);
    assert(samples==(trace?6u:0u) && ids==(trace?4u:0u));
    assert(cmd.createCpu==(trace?71u:0u) && cmd.commitCpu==cmd.createCpu);
    assert(cmd.createTid==(trace?42u:0u) && cmd.commitTid==cmd.createTid);
    assert(drains==2 && waits==2 && groups==2 && notes==(trace?3u:0u) && writers==unsigned(trace));
    assert(records.size()==(trace?3u:0u));
    if (trace) assert(records[0].type==3 && records[1].type==2 && records[2].type==1);

    // A local refusal still joins both handler groups, without a runtime wait.
    cmd.failedLocally=true;
    cmd.waitUntilCompleted();
    cmd.waitUntilScheduled();
    assert(waits==2 && groups==4);
    cmd.failedLocally=false;
    failWait=true;
    cmd.waitUntilScheduled();
    cmd.waitUntilCompleted();
    assert(waits==4 && groups==5 && timeouts==1);

    failSample=true;
    Buffer abandoned;
    abandoned.create();
    assert(abandoned.createCpu==0 && abandoned.createTid==(trace?42u:0u));
    assert(!abandoned.committed);
}

static void testCrossThreadCommit(bool trace) {
    Buffer cmd;
    unsigned total=0;
    std::thread creator([&] {
        cpuUs=23; threadId=101;
        cmd.create();
        total=samples;
        assert(total==unsigned(trace));
    });
    creator.join();
    std::thread submitter([&] {
        cpuUs=89; threadId=202;
        cmd.commit();
        total+=samples;
        assert(total==(trace?2u:0u));
        cmd.complete();
        assert(records.size()==unsigned(trace));
        if (trace) {
            const auto &frame=records.front();
            assert(frame.type==1 && frame.tid==101 && frame.cpu0==23);
            assert(frame.tid2==202 && frame.cpu1==89);
        }
    });
    submitter.join();
}

static void testBytes() {
    Buffer buffer;
    std::array<uint8_t,payloadSize> bytes;
    bytes.fill(123);
    const unsigned before=payloadAllocations;
    buffer.setBytes(bytes.data(),bytes.size());
    bytes.fill(0);
    buffer.setBytes(nullptr,0);
    buffer.setBytes(nullptr,9);
    assert(byteCalls==0);
    batch.run();
    assert(byteCalls==3 && buffer.errors==1);
    assert(payloadAllocations-before==1);
}

static void testDump() {
    const bool live=getenv("TEST_DUMP_ARMED"), range=getenv("NATIVE_METAL_DUMP_CB");
    Buffer cmd;
    assert(!cmd.dumpCapture());
    cmd.dumpReadback=true;
    assert(!cmd.dumpCapture());
    cmd.dumpReadback=false;
    if (live) { gDumpNowFirst=gAppCommits.load()+4; gDumpNowCount=2; }
    for (unsigned i=2;i<=7;i++)
        assert(cmd.dumpCapture()==((live || range) && i>=5 && i<=6));
    assert(gAppCommits==(live || range?7u:0u));
}

int main() {
    const bool trace=getenv("SHENG_DIAG") && nativeIsRenderServer();
    std::thread producers[4];
    for (auto &t:producers) t=std::thread(testCommand,trace);
    for (auto &t:producers) t.join();
    testCrossThreadCommit(trace);
    testBytes();
    testDump();
}
