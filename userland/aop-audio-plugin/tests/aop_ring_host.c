// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "AopRingBuffer.h"
#include "AudioTiming.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

_Static_assert(ERHAI_AOP_SM_RING_FRAMES == SM8750_AUDIO_RING_FRAMES, "the driver's ring");

static int failures;

static void check(const char *what, bool cond) {
    if (!cond) {
        printf("FAIL: %s\n", what);
        failures++;
    }
}

int main(void) {
    static struct ErhaiAopRing ring;
    struct ErhaiAopDecimator dec;
    erhai_aop_decimator_reset(&dec);
    memset(&ring, 0, sizeof(ring));

    // 1. 3:1 stereo decimation and mono mix
    int16_t mono = 0;
    check("frame 1 does not emit", !erhai_aop_decimate_push(&dec, &ring, 3000, -6000, &mono));
    check("frame 2 does not emit", !erhai_aop_decimate_push(&dec, &ring, 3000, -6000, &mono));
    check("frame 3 emits", erhai_aop_decimate_push(&dec, &ring, 3000, -6000, &mono));
    check("writePos == 1", ring.writePos == 1);
    check("decimated L", ring.pcm[0] == 3000);
    check("decimated R", ring.pcm[1] == -6000);
    check("mono average", mono == -1500);

    // 2. Decimator reset discards partial phase cleanly on engine restart
    check("partial frame", !erhai_aop_decimate_push(&dec, &ring, 12000, 12000, &mono));
    erhai_aop_decimator_reset(&dec);
    check("after reset needs 3 frames (1)", !erhai_aop_decimate_push(&dec, &ring, 0, 0, &mono));
    check("after reset needs 3 frames (2)", !erhai_aop_decimate_push(&dec, &ring, 0, 0, &mono));
    check("after reset emits on 3rd", erhai_aop_decimate_push(&dec, &ring, 0, 0, &mono));
    check("reset cleared stale accumulator", ring.pcm[2] == 0 && ring.pcm[3] == 0);

    // 3. Ring wrap-around past ERHAI_AOP_RING_FRAMES (6 s)
    memset(&ring, 0, sizeof(ring));
    erhai_aop_decimator_reset(&dec);
    const uint64_t totalOut = (uint64_t)ERHAI_AOP_RING_FRAMES + 1000u;
    for (uint64_t f = 0; f < totalOut; ++f) {
        const int16_t l = (int16_t)((f % 2000u) - 1000);
        const int16_t r = (int16_t)(-l);
        for (uint32_t k = 0; k < ERHAI_AOP_DECIM_RATIO; ++k) {
            erhai_aop_decimate_push(&dec, &ring, l, r, NULL);
        }
    }
    check("wrapped writePos", ring.writePos == totalOut);

    // 4. Past-data anchor playback with non-zero aggregate mSampleTime offset
    struct ErhaiAopReadCursor cur;
    const uint64_t anchor = totalOut - 500u;
    erhai_aop_read_cursor_init(&cur, anchor);
    float out[64 * 2];
    erhai_aop_ring_read_f32(&ring, &cur, ring.writePos, 987654321LL, 64, out);
    const int16_t expL0 = (int16_t)((anchor % 2000u) - 1000);
    check("first callback maps non-zero sampleTime to anchor L", fabsf(out[0] - (float)expL0 / 32768.0f) < 1e-6f);
    check("first callback maps non-zero sampleTime to anchor R", fabsf(out[1] - (float)(-expL0) / 32768.0f) < 1e-6f);

    // Next callback advances by +64 samples relative to latched firstSample
    erhai_aop_ring_read_f32(&ring, &cur, ring.writePos, 987654321LL + 64, 64, out);
    const int16_t expL64 = (int16_t)(((anchor + 64u) % 2000u) - 1000);
    check("second callback advances +64 frames", fabsf(out[0] - (float)expL64 / 32768.0f) < 1e-6f);

    // 5. Clamping: read ahead of writePos clamps to writePos - frameCount; read too old clamps inside ring
    struct ErhaiAopReadCursor curAhead;
    erhai_aop_read_cursor_init(&curAhead, totalOut + 500u);
    check("ahead clamps to writePos - 64",
          erhai_aop_read_pos(&curAhead, totalOut, 0, 64) == totalOut - 64u);

    struct ErhaiAopReadCursor curOld;
    erhai_aop_read_cursor_init(&curOld, 0);
    check("stale anchor clamps to ring tail",
          erhai_aop_read_pos(&curOld, totalOut, 0, 64) == totalOut - ((uint64_t)ERHAI_AOP_RING_FRAMES - 64u));

    // 6. Underrun (writePos < frameCount) zero-fills output buffer cleanly
    for (int i = 0; i < 128; ++i) out[i] = 1.0f;
    struct ErhaiAopReadCursor curEmpty;
    erhai_aop_read_cursor_init(&curEmpty, 0);
    erhai_aop_ring_read_f32(&ring, &curEmpty, 10, 0, 64, out);
    bool allZero = true;
    for (int i = 0; i < 128; ++i) if (out[i] != 0.0f) allZero = false;
    check("underrun zero-fills", allZero);

    // 7. Privacy & private-API fallback gate: default off, NDE ABI mismatch refuses tap, stop scrubs RAM
    check("default off: no tap", !erhai_aop_should_run_tap(false, false, 0));
    check("default off even when NDE ready", !erhai_aop_should_run_tap(false, true, 0));
    check("NDE ABI mismatch blocks background tap", !erhai_aop_should_run_tap(true, false, 0));
    check("enabled + NDE ready starts tap", erhai_aop_should_run_tap(true, true, 0));
    check("active HAL IO client (enrollment) runs tap", erhai_aop_should_run_tap(false, false, 1));

    erhai_aop_ring_clear(&ring);
    check("ring_clear resets writePos", ring.writePos == 0);
    bool ringZero = true;
    for (size_t i = 0; i < ERHAI_AOP_RING_FRAMES * ERHAI_AOP_CHANNELS; ++i) {
        if (ring.pcm[i] != 0) { ringZero = false; break; }
    }
    check("ring_clear scrubs PCM buffer", ringZero);

    // 8. Full-ring burst drain (7680 frames at 48 kHz + carried phase) must not truncate mono output
    static int16_t smRing[ERHAI_AOP_SM_RING_FRAMES * ERHAI_AOP_SM_CHANNELS];
    static int16_t monoBatch[ERHAI_AOP_MAX_DECIM_BATCH];
    for (uint32_t i = 0; i < ERHAI_AOP_SM_RING_FRAMES; ++i) {
        smRing[i * 2 + 0] = (int16_t)(i % 1024u);
        smRing[i * 2 + 1] = (int16_t)(i % 1024u);
    }
    erhai_aop_decimator_reset(&dec);
    // Carry 2 frames so draining 7680 frames hits the exact worst-case output count (7682 / 3 = 2560).
    check("carry 1", !erhai_aop_decimate_push(&dec, &ring, 0, 0, NULL));
    check("carry 2", !erhai_aop_decimate_push(&dec, &ring, 0, 0, NULL));
    const uint64_t wpBefore = ring.writePos;
    const size_t drained = erhai_aop_decimate_batch(
        &dec, &ring, smRing, 1234u, ERHAI_AOP_SM_RING_FRAMES, monoBatch, ERHAI_AOP_MAX_DECIM_BATCH);
    check("full-ring drain emits all 2560 mono samples without truncation",
          drained == ERHAI_AOP_MAX_DECIM_BATCH && drained == 2560u);
    check("full-ring drain monoCount matches ring writePos delta",
          (uint64_t)drained == (ring.writePos - wpBefore));

    // 9. One tick per ns, early enough that time zero would still look recent.
    const uint64_t wp = ERHAI_AOP_SAMPLE_RATE;
    const uint64_t live = wp - kLiveLookbackFrames;
    const uint64_t hit = 2000000000ULL;
    check("recent hit keeps pre-roll at frame zero",
          erhai_aop_read_anchor(wp, true, hit, 0, hit + 1, hit) == 0);
    check("no hit uses live audio",
          erhai_aop_read_anchor(wp, true, 0, 0, hit + 1, 0) == live);
    check("expired hit uses live audio",
          erhai_aop_read_anchor(wp, true, hit, 0, hit + kPastDataValidityNs, hit) == live);
    check("recent hit keeps a nonzero anchor",
          erhai_aop_read_anchor(wp, true, hit, 1, hit + 1, hit) == 1);

    // 10. kProp_AVTA availability matches erhai_aop_read_anchor validity.
    check("avta is 0 with no trigger",
          erhai_aop_past_data_avail(wp, true, 0, 0, hit + 1, 0, 48000) == 0);
    check("avta is 0 when past data disabled",
          erhai_aop_past_data_avail(wp, false, hit, 0, hit + 1, hit, 48000) == 0);
    check("avta is 0 when trigger expired",
          erhai_aop_past_data_avail(wp, true, hit, 0, hit + kPastDataValidityNs, hit, 48000) == 0);
    check("avta is 0 when now <= trigNs",
          erhai_aop_past_data_avail(wp, true, hit, 0, hit, hit, 48000) == 0);
    check("avta is 0 when wp <= triggerStart",
          erhai_aop_past_data_avail(10, true, hit, 10, hit + 1, hit, 48000) == 0);
    check("avta reports frame-0 hit capped by maxPast",
          erhai_aop_past_data_avail(60000, true, hit, 0, hit + 1, hit, 48000) == 48000);
    check("avta reports nonzero anchor delta",
          erhai_aop_past_data_avail(wp, true, hit, 1000, hit + 1, hit, 48000) == wp - 1000);

    if (failures) return EXIT_FAILURE;
    printf("aop ring buffer: ok\n");
    return 0;
}
