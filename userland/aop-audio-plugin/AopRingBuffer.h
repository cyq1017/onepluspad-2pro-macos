// SPDX-License-Identifier: BSD-2-Clause-Patent
// 48->16 kHz stereo decimation and 6-second pre-trigger ring buffer for ErhaiAOPAudioPlugin.
#pragma once
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
    ERHAI_AOP_SAMPLE_RATE = 16000,
    ERHAI_AOP_CHANNELS = 2,          // Stereo DEC0 + DEC1 matching AID44 (InputDSP_2mic_2refs_16KHz)
    ERHAI_AOP_DECIM_RATIO = 3,       // Sm8750Audio VA TX0 runs at 48 kHz; 48000 / 16000 = 3
    ERHAI_AOP_RING_FRAMES = 16000 * 6,
    ERHAI_AOP_SM_RING_FRAMES = 7680, // Sm8750AudioDevice 48 kHz ring length (SM8750_AUDIO_RING_FRAMES)
    ERHAI_AOP_SM_CHANNELS = 2,
    // Maximum 16 kHz mono samples emitted by draining one full 48 kHz ring (including up to ratio-1 carried frames).
    ERHAI_AOP_MAX_DECIM_BATCH = (ERHAI_AOP_SM_RING_FRAMES + ERHAI_AOP_DECIM_RATIO - 1) / ERHAI_AOP_DECIM_RATIO,
    ERHAI_AOP_SM_CLIENT_TYPE_TAP = 1,
    ERHAI_AOP_SM_STREAM_MEMORY = 0x10000001u,
};

enum {
    // AppleAOPAudioPlugin.driver's 'dmpd', the longest past it plays back: 48000 frames, 3 s.
    kMaxPastDataFrames = ERHAI_AOP_SAMPLE_RATE * 3,
    // A client that starts later than that after a hit gets the live sound.
    kPastDataValidityNs = (uint64_t)kMaxPastDataFrames * 1000000000ULL / ERHAI_AOP_SAMPLE_RATE,
    // Outside a hit (voice training), so that the first read finds sound.
    kLiveLookbackFrames = ERHAI_AOP_SAMPLE_RATE / 50,
};

struct ErhaiAopDecimator {
    int32_t accL;
    int32_t accR;
    uint32_t count;
};

struct ErhaiAopRing {
    int16_t pcm[ERHAI_AOP_RING_FRAMES * ERHAI_AOP_CHANNELS];
    uint64_t writePos;
};

struct ErhaiAopReadCursor {
    uint64_t anchor;
    int64_t firstSample;
};

static inline void erhai_aop_decimator_reset(struct ErhaiAopDecimator *d) {
    d->accL = 0;
    d->accR = 0;
    d->count = 0;
}

static inline void erhai_aop_ring_clear(struct ErhaiAopRing *r) {
    memset(r->pcm, 0, sizeof(r->pcm));
    r->writePos = 0;
}

// Tap runs only when an active HAL IO client requests audio (e.g. enrollment / second pass)
// or when Hey Siri listening is enabled AND the NDE analyzer loaded and passed ABI checks.
static inline bool erhai_aop_should_run_tap(bool avteEnabled, bool ndeReady, uint32_t ioClients) {
    return (ioClients > 0) || (avteEnabled && ndeReady);
}

// Whether a past trigger is still valid for pre-roll reads or 'avta' queries.
static inline bool erhai_aop_past_data_valid(uint64_t wp, bool pastDataEnabled, uint64_t triggerHost,
                                             uint64_t triggerStart, uint64_t nowNs, uint64_t trigNs) {
    return pastDataEnabled && triggerHost && nowNs > trigNs && nowNs - trigNs < kPastDataValidityNs && wp > triggerStart;
}

// Where a client that starts now begins to read. A hit's start can be frame 0, so only its host time says there was one.
static inline uint64_t erhai_aop_read_anchor(uint64_t wp, bool pastDataEnabled, uint64_t triggerHost,
                                             uint64_t triggerStart, uint64_t nowNs, uint64_t trigNs) {
    if (erhai_aop_past_data_valid(wp, pastDataEnabled, triggerHost, triggerStart, nowNs, trigNs))
        return triggerStart;
    return wp > kLiveLookbackFrames ? wp - kLiveLookbackFrames : 0;
}

static inline uint64_t erhai_aop_past_data_avail(uint64_t wp, bool pastDataEnabled, uint64_t triggerHost,
                                                 uint64_t triggerStart, uint64_t nowNs, uint64_t trigNs,
                                                 uint64_t maxPast) {
    if (!erhai_aop_past_data_valid(wp, pastDataEnabled, triggerHost, triggerStart, nowNs, trigNs))
        return 0;
    const uint64_t avail = wp - triggerStart;
    return avail > maxPast ? maxPast : avail;
}

static inline void erhai_aop_read_cursor_init(struct ErhaiAopReadCursor *c, uint64_t anchor) {
    c->anchor = anchor;
    c->firstSample = INT64_MIN;
}

// Feed one 48 kHz stereo S16LE frame; every 3 input frames emits one 16 kHz stereo frame into ring
// and returns true with the averaged mono sample in *outMono.
static inline bool erhai_aop_decimate_push(struct ErhaiAopDecimator *d, struct ErhaiAopRing *r,
                                           int16_t left, int16_t right, int16_t *outMono) {
    d->accL += left;
    d->accR += right;
    if (++d->count < ERHAI_AOP_DECIM_RATIO) return false;
    const int16_t dl = (int16_t)(d->accL / ERHAI_AOP_DECIM_RATIO);
    const int16_t dr = (int16_t)(d->accR / ERHAI_AOP_DECIM_RATIO);
    const uint64_t slot = (r->writePos % ERHAI_AOP_RING_FRAMES) * ERHAI_AOP_CHANNELS;
    r->pcm[slot + 0] = dl;
    r->pcm[slot + 1] = dr;
    r->writePos++;
    if (outMono) *outMono = (int16_t)(((int32_t)dl + (int32_t)dr) >> 1);
    d->accL = 0;
    d->accR = 0;
    d->count = 0;
    return true;
}

// Drain up to ERHAI_AOP_SM_RING_FRAMES from the 48 kHz stereo kernel ring into the 16 kHz ring,
// writing every decimated mono sample into monoOut (capacity >= ERHAI_AOP_MAX_DECIM_BATCH) without dropping.
static inline size_t erhai_aop_decimate_batch(struct ErhaiAopDecimator *d, struct ErhaiAopRing *r,
                                              const int16_t *smRing, uint64_t startFrame, uint64_t avail,
                                              int16_t *monoOut, size_t monoCap) {
    size_t monoCount = 0;
    for (uint64_t i = 0; i < avail; ++i) {
        const uint64_t idx = (startFrame + i) % ERHAI_AOP_SM_RING_FRAMES;
        const int16_t l = smRing[idx * ERHAI_AOP_SM_CHANNELS + 0];
        const int16_t rch = smRing[idx * ERHAI_AOP_SM_CHANNELS + 1];
        int16_t mono = 0;
        if (erhai_aop_decimate_push(d, r, l, rch, &mono) && monoOut && monoCount < monoCap) {
            monoOut[monoCount++] = mono;
        }
    }
    return monoCount;
}

// Compute the clamped start frame for a HAL read of frameCount frames at reqSample, latching
// firstSample on the first callback so aggregate-clock offsets map cleanly onto anchor.
static inline uint64_t erhai_aop_read_pos(struct ErhaiAopReadCursor *c, uint64_t writePos,
                                          int64_t reqSample, uint32_t frameCount) {
    if (c->firstSample == INT64_MIN) c->firstSample = reqSample;
    const int64_t rel = reqSample - c->firstSample;
    uint64_t pos = c->anchor + (rel > 0 ? (uint64_t)rel : 0u);
    if (writePos < frameCount) return 0;
    if (pos + frameCount > writePos) {
        pos = writePos - frameCount;
    } else if (writePos - pos > (uint64_t)ERHAI_AOP_RING_FRAMES - frameCount) {
        pos = writePos - ((uint64_t)ERHAI_AOP_RING_FRAMES - frameCount);
    }
    return pos;
}

static inline void erhai_aop_ring_read_f32(const struct ErhaiAopRing *r, struct ErhaiAopReadCursor *c,
                                           uint64_t writePos, int64_t reqSample,
                                           uint32_t frameCount, float *out) {
    if (writePos < frameCount) {
        memset(out, 0, (size_t)frameCount * ERHAI_AOP_CHANNELS * sizeof(float));
        return;
    }
    const uint64_t pos = erhai_aop_read_pos(c, writePos, reqSample, frameCount);
    const float scale = 1.0f / 32768.0f;
    for (uint32_t i = 0; i < frameCount; ++i) {
        const uint64_t slot = ((pos + i) % ERHAI_AOP_RING_FRAMES) * ERHAI_AOP_CHANNELS;
        out[i * 2 + 0] = (float)r->pcm[slot + 0] * scale;
        out[i * 2 + 1] = (float)r->pcm[slot + 1] * scale;
    }
}
