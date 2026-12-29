// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for battery temperature and FrameTrace analysis.
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../BatteryTemperature.h"
#include "../FrameTraceAnalyze.h"

/* 19.2 MHz ARM generic timer: 1 ms = 19200 ticks, numer=125 denom=3 (Wait: 19.2MHz is 1000/19.2 = 125/2.4 -> 625/12 ns/tick). */
static const uint32_t kNumer = 625;
static const uint32_t kDenom = 12;
static uint64_t ms_to_ticks(double ms) {
    return (uint64_t)(ms * 1e6 * (double)kDenom / (double)kNumer + 0.5);
}

static int approx(double a, double b, double eps) {
    return fabs(a - b) <= eps;
}

static uint8_t *build_ring_blob(uint32_t cap, uint64_t next, const ErhaiTraceEntry *slots, size_t *out_len) {
    size_t sz = sizeof(ErhaiTraceHeader) + (size_t)cap * sizeof(ErhaiTraceEntry);
    uint8_t *buf = (uint8_t *)calloc(1, sz);
    assert(buf != NULL);
    ErhaiTraceHeader h;
    memset(&h, 0, sizeof(h));
    h.magic = ERHAI_TRACE_MAGIC;
    h.version = ERHAI_TRACE_VERSION;
    h.entryBytes = sizeof(ErhaiTraceEntry);
    h.capacity = cap;
    h.on = 0;
    h.numer = kNumer;
    h.denom = kDenom;
    h.next = next;
    h.now = ms_to_ticks(1000.0);
    memcpy(buf, &h, sizeof(h));
    if (cap && slots) memcpy(buf + sizeof(h), slots, (size_t)cap * sizeof(ErhaiTraceEntry));
    *out_len = sz;
    return buf;
}

static void test_empty_ring_lengths(void) {
    ErhaiTraceEntry *entries;
    size_t count, len;
    uint8_t *buf = build_ring_blob(0, 0, NULL, &len);
    assert(erhaiTraceDecode(buf, 0, NULL, &entries, &count, NULL) != 0);
    assert(erhaiTraceDecode(buf, len - 1, NULL, &entries, &count, NULL) != 0);
    assert(erhaiTraceDecode(buf, len, NULL, &entries, &count, NULL) == 0);
    assert(entries == NULL && count == 0);
    free(buf);

    buf = build_ring_blob(2, 0, NULL, &len);
    assert(erhaiTraceDecode(buf, len, NULL, &entries, &count, NULL) == 0);
    assert(entries == NULL && count == 0);
    assert(erhaiTraceDecode(buf, len - 1, NULL, &entries, &count, NULL) != 0);
    assert(entries == NULL && count == 0);
    free(buf);
}

static void test_pipeline_decomposition(void) {
    /* Construct 4 frames on a 120 Hz display:
     * Frame 1 (content 10, fence 100): shown at t=10.0 ms (submit 2.0, gpu 2.5->5.0, prog 3.0, fdone 5.5, flip 6.0->9.8, latch 3800us)
     * Frame 2 (content 11, fence 101): shown at t=18.3 ms (interval 8.3 ms, normal)
     * Frame 3 (content 12, fence 102): shown at t=38.3 ms (interval 20.0 ms, long frame > 16.667 ms)
     * Frame 4 (content 13, fence 103): shown at t=46.6 ms (interval 8.3 ms, copy fallback shown b=2)
     */
    ErhaiTraceEntry gpu[16];
    memset(gpu, 0, sizeof(gpu));
    size_t gi = 0;
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(2.5), kErhaiTraceGpuSubmit, 100, 42, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(5.0), kErhaiTraceGpuRetire, 100, 99, 0}; /* IRQ */
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(6.0), kErhaiTraceGpuFreq, 900, 600, 5};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(11.0), kErhaiTraceGpuSubmit, 101, 42, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(13.0), kErhaiTraceGpuRetire, 101, 100, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(21.0), kErhaiTraceGpuSubmit, 102, 42, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(33.0), kErhaiTraceGpuRetire, 102, 101, 1}; /* polled */
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(35.0), kErhaiTraceGpuFreq, 1100, 800, 7};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(39.0), kErhaiTraceGpuSubmit, 103, 42, 0};
    gpu[gi++] = (ErhaiTraceEntry){ms_to_ticks(41.5), kErhaiTraceGpuRetire, 103, 102, 0};

    ErhaiTraceEntry disp[32];
    memset(disp, 0, sizeof(disp));
    size_t di = 0;
    /* Frame 1 */
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(2.0), kErhaiTraceSwapSubmit, 1, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(3.0), kErhaiTraceSwapProgram, 1, 100, 10};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(5.5), kErhaiTraceFenceDone, 10, 100, 7};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(6.0), kErhaiTraceFlipRequest, 10, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(9.8), kErhaiTraceFlipDone, 10, (1u << 16), 3800};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(10.0), kErhaiTraceShown, 10, 3, 0};
    /* Frame 2 */
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(10.5), kErhaiTraceSwapSubmit, 2, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(11.5), kErhaiTraceSwapProgram, 2, 101, 11};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(13.5), kErhaiTraceFenceDone, 11, 101, 7};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(14.0), kErhaiTraceFlipRequest, 11, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(18.0), kErhaiTraceFlipDone, 11, (1u << 16), 4000};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(18.3), kErhaiTraceShown, 11, 3, 0};
    /* Frame 3 (long frame, 20 ms interval) */
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(20.0), kErhaiTraceSwapSubmit, 3, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(22.0), kErhaiTraceSwapProgram, 3, 102, 12};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(33.5), kErhaiTraceFenceDone, 12, 102, 7};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(34.0), kErhaiTraceFlipRequest, 12, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(38.0), kErhaiTraceFlipDone, 12, (1u << 16), 4000};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(38.3), kErhaiTraceShown, 12, 3, 0};
    /* Frame 4 (copy fallback) */
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(38.5), kErhaiTraceSwapSubmit, 4, 0, 0};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(39.5), kErhaiTraceSwapProgram, 4, 103, 13};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(42.0), kErhaiTraceFenceDone, 13, 103, 7};
    disp[di++] = (ErhaiTraceEntry){ms_to_ticks(46.6), kErhaiTraceShown, 13, 2, 0};

    size_t glen = 0, dlen = 0;
    uint8_t *gbuf = build_ring_blob(16, gi, gpu, &glen);
    uint8_t *dbuf = build_ring_blob(32, di, disp, &dlen);

    ErhaiTraceHeader gh, dh;
    ErhaiTraceEntry *ge = NULL, *de = NULL;
    size_t gn = 0, dn = 0;
    int gw = 0, dw = 0;
    assert(erhaiTraceDecode(gbuf, glen, &gh, &ge, &gn, &gw) == 0);
    assert(erhaiTraceDecode(dbuf, dlen, &dh, &de, &dn, &dw) == 0);
    assert(gn == gi && dn == di && gw == 0 && dw == 0);

    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(ge, gn, gw, de, dn, dw, dh.numer, dh.denom, 120.0, &s) == 0);
    assert(s.shown_frames == 4);
    assert(s.flipped_frames == 3);
    assert(s.copied_frames == 1);
    assert(s.long_frames == 1);
    assert(approx(s.long_frame_pct, 100.0 / 3.0, 0.05));
    assert(s.frame_ms.n == 3);
    assert(approx(s.frame_ms.min_v, 8.3, 0.05));
    assert(approx(s.frame_ms.max_v, 20.0, 0.05));
    assert(s.gpu_render_ms.n == 4);
    assert(approx(s.gpu_render_ms.min_v, 2.0, 0.05));
    assert(approx(s.gpu_render_ms.max_v, 12.0, 0.05));
    assert(s.submit_to_program_ms.n == 4);
    assert(approx(s.submit_to_program_ms.min_v, 1.0, 0.05));
    assert(approx(s.submit_to_program_ms.max_v, 2.0, 0.05));
    assert(s.flip_latch_ms.n == 3);
    assert(approx(s.flip_latch_ms.min_v, 3.8, 0.05));
    assert(s.dpu_latch_us.n == 3);
    assert(approx(s.dpu_latch_us.min_v, 3800.0, 1.0));
    assert(s.gpu_retire_irq == 3 && s.gpu_retire_polled == 1);
    assert(s.gpu_freq_samples == 2);
    assert(approx(s.gpu_avg_busy_permille, 700.0, 0.1));
    assert(approx(s.gpu_freq_mhz.min_v, 900.0, 0.1) && approx(s.gpu_freq_mhz.max_v, 1100.0, 0.1));

    /* Touch-to-display helper: move_abs at 10.2 ms should match Frame 2 submit (10.5) & shown (18.3). */
    uint64_t shown_abs = 0, submit_abs = 0;
    assert(erhaiTraceFindFirstShown(de, dn, ms_to_ticks(10.2), &shown_abs, &submit_abs) == 1);
    assert(approx(erhaiTicksToMs(submit_abs - ms_to_ticks(10.2), kNumer, kDenom), 0.3, 0.05));
    assert(approx(erhaiTicksToMs(shown_abs - ms_to_ticks(10.2), kNumer, kDenom), 8.1, 0.05));
    /* Move after all frames returns 0. */
    assert(erhaiTraceFindFirstShown(de, dn, ms_to_ticks(50.0), &shown_abs, &submit_abs) == 0);

    free(ge); free(de); free(gbuf); free(dbuf);
}

static void test_ring_wrap_and_fence_wrap(void) {
    /* Capacity 4 ring with next=6 (wrapped twice): oldest entries at indices 2,3, newest at 0,1. */
    ErhaiTraceEntry slots[4];
    slots[2] = (ErhaiTraceEntry){ms_to_ticks(10.0), kErhaiTraceGpuSubmit, 0xfffffffeU, 1, 0};
    slots[3] = (ErhaiTraceEntry){ms_to_ticks(13.0), kErhaiTraceGpuRetire, 0x00000001U, 0xfffffffdU, 0};
    slots[0] = (ErhaiTraceEntry){ms_to_ticks(20.0), kErhaiTraceGpuSubmit, 0x00000002U, 1, 0};
    slots[1] = (ErhaiTraceEntry){ms_to_ticks(24.0), kErhaiTraceGpuRetire, 0x00000002U, 0x00000001U, 0};

    size_t glen = 0;
    uint8_t *gbuf = build_ring_blob(4, 6, slots, &glen);
    ErhaiTraceHeader gh;
    ErhaiTraceEntry *ge = NULL;
    size_t gn = 0;
    int gw = 0;
    assert(erhaiTraceDecode(gbuf, glen, &gh, &ge, &gn, &gw) == 0);
    assert(gw == 1 && gn == 4);
    assert(ge[0].a == 0xfffffffeU && ge[3].a == 0x00000002U);

    ErhaiTraceEntry disp[4];
    disp[0] = (ErhaiTraceEntry){ms_to_ticks(11.0), kErhaiTraceSwapProgram, 1, 0xfffffffeU, 50};
    disp[1] = (ErhaiTraceEntry){ms_to_ticks(15.0), kErhaiTraceShown, 50, 3, 0};
    disp[2] = (ErhaiTraceEntry){ms_to_ticks(21.0), kErhaiTraceSwapProgram, 2, 0x00000002U, 51};
    disp[3] = (ErhaiTraceEntry){ms_to_ticks(25.0), kErhaiTraceShown, 51, 3, 0};

    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(ge, gn, gw, disp, 4, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.gpu_wrapped == 1 && s.shown_frames == 2);
    assert(s.gpu_render_ms.n == 2);
    assert(approx(s.gpu_render_ms.min_v, 3.0, 0.05));
    assert(approx(s.gpu_render_ms.max_v, 4.0, 0.05));

    /* Corrupt header rejection */
    gbuf[0] ^= 0xff;
    ErhaiTraceEntry *bad = NULL;
    size_t badn = 0;
    assert(erhaiTraceDecode(gbuf, glen, NULL, &bad, &badn, NULL) != 0);
    assert(bad == NULL && badn == 0);

    free(ge);
    free(gbuf);
}

static void test_fence_known_only_at_fence_done(void) {
    ErhaiTraceEntry gpu[2] = {
        {ms_to_ticks(1.0), kErhaiTraceGpuSubmit, 100, 1, 0},
        {ms_to_ticks(4.0), kErhaiTraceGpuRetire, 100, 99, 0},
    };
    ErhaiTraceEntry disp[3] = {
        {ms_to_ticks(0.5), kErhaiTraceSwapProgram, 1, 0, 10},
        {ms_to_ticks(4.5), kErhaiTraceFenceDone, 10, 100, 7},
        {ms_to_ticks(11.0), kErhaiTraceShown, 10, 3, 0},
    };
    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(gpu, 2, 0, disp, 3, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.shown_frames == 1 && s.gpu_render_ms.n == 1);
    assert(approx(s.gpu_render_ms.mean, 3.0, 0.05));

    disp[1].c = 2; /* waited but not retired: no GPU sample */
    assert(erhaiTraceAnalyzeEntries(gpu, 2, 0, disp, 3, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.gpu_render_ms.n == 0);
}

static void test_display_fence_intervals(void) {
    /* A hold covers the direct fence when jobs merge, including across the reserved zero. */
    ErhaiTraceEntry gpu[] = {
        {ms_to_ticks(1), kErhaiTraceGpuSubmit, UINT32_MAX, 42, 0},
        {ms_to_ticks(2), kErhaiTraceGpuSubmit, 1, 42, 0},
        {ms_to_ticks(6), kErhaiTraceGpuRetire, UINT32_MAX, UINT32_MAX - 1, 0},
        {ms_to_ticks(9), kErhaiTraceGpuRetire, 1, UINT32_MAX, 0},
    };
    ErhaiTraceEntry disp[] = {
        {ms_to_ticks(1), kErhaiTraceSwapProgram, 1, UINT32_MAX, 10},
        {ms_to_ticks(10), kErhaiTraceFenceDone, 10, 1, 7},
        {ms_to_ticks(11), kErhaiTraceShown, 10, 3, 0},
    };
    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 1 && approx(s.gpu_render_ms.mean, 7, 0.001));

    assert(s.gpu_prior_overlap_ms.n == 1 && approx(s.gpu_prior_overlap_ms.mean, 4, 0.001));
    assert(s.gpu_final_tail_ms.n == 1 && approx(s.gpu_final_tail_ms.mean, 3, 0.001));

    /* Deferred fence, then the same interval with the predecessor already retired. */
    disp[0].b = 0;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_prior_overlap_ms.n == 1 && approx(s.gpu_prior_overlap_ms.mean, 4, 0.001));
    gpu[1].t = ms_to_ticks(7);
    ErhaiTraceEntry idle[] = {gpu[2], gpu[1], gpu[3]};
    assert(erhaiTraceAnalyzeEntries(idle, 3, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_prior_overlap_ms.n == 1 && s.gpu_prior_overlap_ms.mean == 0);
    assert(s.gpu_final_tail_ms.n == 1 && approx(s.gpu_final_tail_ms.mean, 2, 0.001));
    assert(erhaiTraceAnalyzeEntries(idle + 1, 2, 1, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 1 && !s.gpu_prior_overlap_ms.n && !s.gpu_final_tail_ms.n);

    gpu[1].t = ms_to_ticks(2);
    gpu[3].a = 2;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 1 && !s.gpu_prior_overlap_ms.n && !s.gpu_final_tail_ms.n);

    /* Recovery skipped fence 1. The next retirement covers only (1, 2]. */
    disp[0].b = 1;
    gpu[3].b = 1;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 0);

    /* An unfenced refresh cannot confirm the failed hold's fence. */
    ErhaiTraceEntry retry[] = {disp[0], disp[1], {ms_to_ticks(10.5), kErhaiTraceFenceDone, 10, 0, 9}, disp[2]};
    retry[0].b = 0;
    retry[1].c = 6;
    gpu[3].a = 1;
    gpu[3].b = UINT32_MAX;
    assert(erhaiTraceAnalyzeEntries(gpu, 4, 0, retry, 4, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.shown_frames == 1 && !s.gpu_render_ms.n);

    /* A830Rings::attach starts application ring 1 at 1 << 30. Its retirement falls between WindowServer's. */
    const uint32_t app = (1u << 30) + 100;
    ErhaiTraceEntry interleaved[] = {
        {ms_to_ticks(2), kErhaiTraceGpuSubmit, 101, 42, 0},
        {ms_to_ticks(6), kErhaiTraceGpuRetire, 100, 99, 0},
        {ms_to_ticks(7), kErhaiTraceGpuRetire, app, app - 1, 0},
        {ms_to_ticks(9), kErhaiTraceGpuRetire, 101, 100, 0},
    };
    disp[0].b = 0;
    disp[1].b = 101;
    assert(erhaiTraceAnalyzeEntries(interleaved, 4, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 1 && approx(s.gpu_render_ms.mean, 7, 0.001));
    assert(s.gpu_prior_overlap_ms.n == 1 && approx(s.gpu_prior_overlap_ms.mean, 4, 0.001));
    assert(s.gpu_final_tail_ms.n == 1 && approx(s.gpu_final_tail_ms.mean, 3, 0.001));

    /* After rollover, ring 3's fence 100 cannot establish a split for ring 0's (100, 101]. */
    ErhaiTraceEntry rollover[] = {
        {ms_to_ticks(1), kErhaiTraceGpuSubmit, 100, 43, 3},
        interleaved[0], interleaved[1], interleaved[2], interleaved[3],
    };
    assert(erhaiTraceAnalyzeEntries(rollover, 5, 0, disp, 3, 0, kNumer, kDenom, 120, &s) == 0);
    assert(s.gpu_render_ms.n == 1 && approx(s.gpu_render_ms.mean, 7, 0.001));
    assert(!s.gpu_prior_overlap_ms.n && !s.gpu_final_tail_ms.n);
}

/* The pointer moves at every refresh, over frames at every second one. */
static void test_pointer_moves_are_no_frames(void) {
    ErhaiTraceEntry disp[2 * 24];
    size_t n = 0;
    for (uint32_t i = 0; i < 24; ++i) {
        const double t = 10.0 + i * 1000.0 / 120.0;
        disp[n++] = (ErhaiTraceEntry){ms_to_ticks(t - 5.0), kErhaiTraceSwapProgram, i, 0, i + 1};
        disp[n++] = (ErhaiTraceEntry){ms_to_ticks(t), kErhaiTraceShown, i + 1, i % 2 ? 5 : 7, 0};
    }
    ErhaiTraceSummary s;
    assert(erhaiTraceAnalyzeEntries(NULL, 0, 0, disp, n, 0, kNumer, kDenom, 120.0, &s) == 0);
    assert(s.shown_frames == 12 && s.flipped_frames == 12 && approx(s.avg_fps, 60.0, 0.1));
    assert(s.frame_ms.n == 11 && approx(s.frame_ms.min_v, 1000.0 / 60.0, 0.01) && s.program_to_shown_ms.n == 12);
    assert(s.pointer_updates == 24 && s.pointer_ms.n == 23 && approx(s.pointer_ms.max_v, 1000.0 / 120.0, 0.01));
}

static void test_battery_temperature(void) {
    assert(erhaiBatteryMilliC(3120) == 31200);
    assert(erhaiBatteryMilliC(0) == 0);
    assert(erhaiBatteryMilliC(-310) == -3100);
    assert(erhaiBatteryMilliC((uint32_t)-310) == -3100);
}

int main(void) {
    test_empty_ring_lengths();
    test_battery_temperature();
    test_pointer_moves_are_no_frames();
    test_display_fence_intervals();
    test_pipeline_decomposition();
    test_ring_wrap_and_fence_wrap();
    test_fence_known_only_at_fence_done();
    puts("test_bench_host: OK");
    return 0;
}
