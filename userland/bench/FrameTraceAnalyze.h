// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure C11 analyzer for GPU and display FrameTrace rings (shared by erhai-bench and host unit tests).
#ifndef ERHAI_FRAME_TRACE_ANALYZE_H
#define ERHAI_FRAME_TRACE_ANALYZE_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../drivers/soc/frametrace/FrameTrace.h"

typedef struct ErhaiDist {
    size_t n;
    double min_v, p50, p95, p99, max_v, mean;
} ErhaiDist;

typedef struct ErhaiTraceSummary {
    uint64_t gpu_events;
    uint64_t display_events;
    int gpu_wrapped;
    int display_wrapped;
    double duration_s;
    double avg_fps;
    uint64_t shown_frames;
    uint64_t flipped_frames;
    uint64_t copied_frames;
    uint64_t long_frames;
    uint64_t pointer_updates;
    double long_frame_pct;
    double long_frame_threshold_ms;
    uint64_t gpu_retire_irq;
    uint64_t gpu_retire_polled;
    ErhaiDist frame_ms;
    ErhaiDist pointer_ms;
    ErhaiDist submit_to_program_ms;
    ErhaiDist gpu_render_ms;
    ErhaiDist gpu_prior_overlap_ms;
    ErhaiDist gpu_final_tail_ms;
    ErhaiDist fence_wait_ms;
    ErhaiDist fence_to_flip_ms;
    ErhaiDist flip_latch_ms;
    ErhaiDist dpu_latch_us;
    ErhaiDist program_to_shown_ms;
    ErhaiDist submit_to_shown_ms;
    ErhaiDist gpu_freq_mhz;
    double gpu_avg_busy_permille;
    uint64_t gpu_freq_samples;
} ErhaiTraceSummary;

static int erhaiCmpDouble(const void *a, const void *b) {
    double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

static inline void erhaiComputeDist(double *vals, size_t n, ErhaiDist *out) {
    memset(out, 0, sizeof(*out));
    out->n = n;
    if (!n) return;
    double sum = 0.0;
    for (size_t i = 0; i < n; ++i) sum += vals[i];
    qsort(vals, n, sizeof(double), erhaiCmpDouble);
    out->min_v = vals[0];
    out->max_v = vals[n - 1];
    out->mean = sum / (double)n;
    out->p50 = vals[(size_t)((n - 1) * 0.50)];
    out->p95 = vals[(size_t)((n - 1) * 0.95)];
    out->p99 = vals[(size_t)((n - 1) * 0.99)];
}

static inline double erhaiTicksToMs(uint64_t dt, uint32_t numer, uint32_t denom) {
    if (!denom) return 0.0;
    return ((double)dt * (double)numer) / ((double)denom * 1e6);
}

static int erhaiCmpEntryTime(const void *a, const void *b) {
    uint64_t ta = ((const ErhaiTraceEntry *)a)->t;
    uint64_t tb = ((const ErhaiTraceEntry *)b)->t;
    return (ta > tb) - (ta < tb);
}

// Extract valid entries in chronological order from a raw sysctl/file buffer (ErhaiTraceHeader + slots).
// Returns 0 on success (caller frees *out_entries), non-zero on invalid header or allocation failure.
static inline int erhaiTraceDecode(const uint8_t *buf, size_t len, ErhaiTraceHeader *hdr_out,
                            ErhaiTraceEntry **out_entries, size_t *out_count, int *out_wrapped) {
    *out_entries = NULL;
    *out_count = 0;
    if (out_wrapped) *out_wrapped = 0;
    if (!buf || len < sizeof(ErhaiTraceHeader)) return -1;
    ErhaiTraceHeader h;
    memcpy(&h, buf, sizeof(h));
    if (h.magic != ERHAI_TRACE_MAGIC || h.version != ERHAI_TRACE_VERSION ||
        h.entryBytes != sizeof(ErhaiTraceEntry)) {
        return -2;
    }
    if (hdr_out) *hdr_out = h;
    if (h.capacity > (len - sizeof(h)) / sizeof(ErhaiTraceEntry)) return -3;
    if (h.capacity == 0 || h.next == 0) return 0;
    const ErhaiTraceEntry *slots = (const ErhaiTraceEntry *)(buf + sizeof(ErhaiTraceHeader));
    size_t count = h.next < (uint64_t)h.capacity ? (size_t)h.next : (size_t)h.capacity;
    int wrapped = h.next > (uint64_t)h.capacity;
    if (out_wrapped) *out_wrapped = wrapped;
    ErhaiTraceEntry *arr = (ErhaiTraceEntry *)malloc(count * sizeof(ErhaiTraceEntry));
    if (!arr) return -4;
    size_t k = 0;
    if (!wrapped) {
        for (size_t i = 0; i < count; ++i) {
            if (slots[i].kind != 0) arr[k++] = slots[i];
        }
    } else {
        size_t start = (size_t)(h.next % (uint64_t)h.capacity);
        for (size_t i = 0; i < count; ++i) {
            ErhaiTraceEntry e = slots[(start + i) % (size_t)h.capacity];
            if (e.kind != 0) arr[k++] = e;
        }
    }
    if (k > 1) qsort(arr, k, sizeof(ErhaiTraceEntry), erhaiCmpEntryTime);
    *out_entries = arr;
    *out_count = k;
    return 0;
}

// Find the first kErhaiTraceShown (and optionally first kErhaiTraceSwapSubmit) strictly after start_abs.
// Returns 1 if a shown event was found, 0 otherwise.
static inline int erhaiTraceFindFirstShown(const ErhaiTraceEntry *disp, size_t n_disp, uint64_t start_abs,
                                    uint64_t *shown_abs, uint64_t *submit_abs) {
    if (shown_abs) *shown_abs = 0;
    if (submit_abs) *submit_abs = 0;
    int got_submit = 0;
    for (size_t i = 0; i < n_disp; ++i) {
        if (disp[i].t <= start_abs) continue;
        if (!got_submit && disp[i].kind == kErhaiTraceSwapSubmit) {
            if (submit_abs) *submit_abs = disp[i].t;
            got_submit = 1;
        }
        if (disp[i].kind == kErhaiTraceShown) {
            if (shown_abs) *shown_abs = disp[i].t;
            return 1;
        }
    }
    return 0;
}

typedef struct ErhaiVec {
    double *data;
    size_t len, cap;
} ErhaiVec;

static inline int erhaiVecPush(ErhaiVec *v, double x) {
    if (v->len == v->cap) {
        size_t ncap = v->cap ? v->cap * 2 : 256;
        double *nd = (double *)realloc(v->data, ncap * sizeof(double));
        if (!nd) return -1;
        v->data = nd;
        v->cap = ncap;
    }
    v->data[v->len++] = x;
    return 0;
}

static inline void erhaiVecFree(ErhaiVec *v) {
    free(v->data);
    v->data = NULL;
    v->len = v->cap = 0;
}

typedef struct ErhaiSwapRec {
    uint32_t swap_id;
    uint64_t submit_t;
    int valid;
} ErhaiSwapRec;

typedef struct ErhaiContentRec {
    uint32_t content;
    uint32_t fence;
    uint64_t submit_t;
    uint64_t program_t;
    uint64_t fence_done_t;
    uint64_t flip_req_t;
    uint64_t flip_done_t;
    uint32_t latch_us;
    int has_submit, has_program, has_fence_done, has_flip_req, has_flip_done, has_latch_us;
} ErhaiContentRec;

// Analyze decoded GPU and display trace entries into a per-frame latency summary.
// refresh_hz defaults to 120.0 if <= 0; long frames are intervals strictly > 2 refresh periods.
static inline int erhaiTraceAnalyzeEntries(const ErhaiTraceEntry *gpu, size_t n_gpu, int gpu_wrapped,
                                    const ErhaiTraceEntry *disp, size_t n_disp, int disp_wrapped,
                                    uint32_t numer, uint32_t denom, double refresh_hz,
                                    ErhaiTraceSummary *out) {
    memset(out, 0, sizeof(*out));
    out->gpu_events = n_gpu;
    out->display_events = n_disp;
    out->gpu_wrapped = gpu_wrapped;
    out->display_wrapped = disp_wrapped;
    if (refresh_hz <= 0.0) refresh_hz = 120.0;
    out->long_frame_threshold_ms = (2000.0 / refresh_hz);

    ErhaiVec v_prior = {0}, v_tail = {0}, v_pointer = {0};
    ErhaiVec v_frame = {0}, v_s2p = {0}, v_gpu = {0}, v_fwait = {0};
    ErhaiVec v_f2f = {0}, v_flip = {0}, v_latch_us = {0}, v_p2s = {0}, v_s2s = {0}, v_gfreq = {0};

    // Index GPU submits and retires (arrays are sorted by time).
    size_t n_sub = 0, n_ret = 0;
    for (size_t i = 0; i < n_gpu; ++i) {
        if (gpu[i].kind == kErhaiTraceGpuSubmit) ++n_sub;
        else if (gpu[i].kind == kErhaiTraceGpuRetire) {
            ++n_ret;
            if (gpu[i].c) ++out->gpu_retire_polled; else ++out->gpu_retire_irq;
        } else if (gpu[i].kind == kErhaiTraceGpuFreq) {
            erhaiVecPush(&v_gfreq, (double)gpu[i].a);
            if ((gpu[i].c & (1u << 16)) == 0) {
                out->gpu_avg_busy_permille += (double)gpu[i].b;
                ++out->gpu_freq_samples;
            }
        }
    }
    if (out->gpu_freq_samples) out->gpu_avg_busy_permille /= (double)out->gpu_freq_samples;

    // Build compact tables of GPU submits and retires for fence matching.
    typedef struct { uint32_t fence, ring; uint64_t t; } GpuSub;
    typedef struct { uint32_t done, prev; uint64_t t; } GpuRet;
    GpuSub *subs = n_sub ? (GpuSub *)malloc(n_sub * sizeof(GpuSub)) : NULL;
    GpuRet *rets = n_ret ? (GpuRet *)malloc(n_ret * sizeof(GpuRet)) : NULL;
    if ((n_sub && !subs) || (n_ret && !rets)) {
        free(subs); free(rets);
        erhaiVecFree(&v_gfreq);
        return -1;
    }
    size_t si = 0, ri = 0;
    for (size_t i = 0; i < n_gpu; ++i) {
        if (gpu[i].kind == kErhaiTraceGpuSubmit) {
            subs[si].fence = gpu[i].a; subs[si].ring = gpu[i].c; subs[si].t = gpu[i].t; ++si;
        } else if (gpu[i].kind == kErhaiTraceGpuRetire) {
            rets[ri].done = gpu[i].a; rets[ri].prev = gpu[i].b; rets[ri].t = gpu[i].t; ++ri;
        }
    }

    enum { kSwapSlots = 64, kContentSlots = 64 };
    ErhaiSwapRec swaps[kSwapSlots];
    ErhaiContentRec contents[kContentSlots];
    memset(swaps, 0, sizeof(swaps));
    memset(contents, 0, sizeof(contents));
    size_t swap_cursor = 0, content_cursor = 0;

    uint64_t first_shown_t = 0, last_shown_t = 0, last_pointer_t = 0;
    for (size_t i = 0; i < n_disp; ++i) {
        const ErhaiTraceEntry *e = &disp[i];
        if (e->kind == kErhaiTraceSwapSubmit) {
            swaps[swap_cursor].swap_id = e->a;
            swaps[swap_cursor].submit_t = e->t;
            swaps[swap_cursor].valid = 1;
            swap_cursor = (swap_cursor + 1) % kSwapSlots;
        } else if (e->kind == kErhaiTraceSwapProgram) {
            uint64_t sub_t = 0;
            int has_sub = 0;
            // Find the newest matching swap_id submitted at or before program time.
            for (size_t j = 0; j < kSwapSlots; ++j) {
                size_t idx = (swap_cursor + kSwapSlots - 1 - j) % kSwapSlots;
                if (swaps[idx].valid && swaps[idx].swap_id == e->a && swaps[idx].submit_t <= e->t) {
                    sub_t = swaps[idx].submit_t;
                    has_sub = 1;
                    break;
                }
            }
            ErhaiContentRec *c = &contents[content_cursor];
            memset(c, 0, sizeof(*c));
            c->content = e->c;
            c->fence = e->b;
            c->program_t = e->t;
            c->has_program = 1;
            if (has_sub) { c->submit_t = sub_t; c->has_submit = 1; }
            content_cursor = (content_cursor + 1) % kContentSlots;
        } else if (e->kind == kErhaiTraceFenceDone || e->kind == kErhaiTraceFlipRequest ||
                   e->kind == kErhaiTraceFlipDone || e->kind == kErhaiTraceShown) {
            ErhaiContentRec *c = NULL;
            for (size_t j = 0; j < kContentSlots; ++j) {
                size_t idx = (content_cursor + kContentSlots - 1 - j) % kContentSlots;
                if (contents[idx].has_program && contents[idx].content == e->a) {
                    c = &contents[idx];
                    break;
                }
            }
            if (e->kind == kErhaiTraceFenceDone && c && !c->has_fence_done && e->t >= c->program_t) {
                c->fence_done_t = e->t;
                c->has_fence_done = 1;
                if (e->b != 0 && (e->c & 5u) == 5u) c->fence = e->b;
            } else if (e->kind == kErhaiTraceFlipRequest && c) {
                c->flip_req_t = e->t;
                c->has_flip_req = 1;
            } else if (e->kind == kErhaiTraceFlipDone && c) {
                c->flip_done_t = e->t;
                c->has_flip_done = 1;
                if (e->b & (1u << 16)) {
                    c->latch_us = e->c;
                    c->has_latch_us = 1;
                }
            } else if (e->kind == kErhaiTraceShown) {
                if (e->b & 4u) {
                    ++out->pointer_updates;
                    if (last_pointer_t) erhaiVecPush(&v_pointer, erhaiTicksToMs(e->t - last_pointer_t, numer, denom));
                    last_pointer_t = e->t;
                }
                if (!(e->b & 2u)) continue;   // the pointer alone: no frame
                ++out->shown_frames;
                if (e->b & 1u) ++out->flipped_frames; else ++out->copied_frames;
                if (last_shown_t && e->t >= last_shown_t) {
                    double dt_ms = erhaiTicksToMs(e->t - last_shown_t, numer, denom);
                    erhaiVecPush(&v_frame, dt_ms);
                    if (dt_ms > out->long_frame_threshold_ms) ++out->long_frames;
                }
                if (!first_shown_t) first_shown_t = e->t;
                last_shown_t = e->t;
                if (c) {
                    if (c->has_submit && c->program_t >= c->submit_t)
                        erhaiVecPush(&v_s2p, erhaiTicksToMs(c->program_t - c->submit_t, numer, denom));
                    if (c->has_fence_done && c->fence_done_t >= c->program_t)
                        erhaiVecPush(&v_fwait, erhaiTicksToMs(c->fence_done_t - c->program_t, numer, denom));
                    if (c->has_fence_done && c->has_flip_req && c->flip_req_t >= c->fence_done_t)
                        erhaiVecPush(&v_f2f, erhaiTicksToMs(c->flip_req_t - c->fence_done_t, numer, denom));
                    if (c->has_flip_req && c->has_flip_done && c->flip_done_t >= c->flip_req_t)
                        erhaiVecPush(&v_flip, erhaiTicksToMs(c->flip_done_t - c->flip_req_t, numer, denom));
                    if (c->has_latch_us)
                        erhaiVecPush(&v_latch_us, (double)c->latch_us);
                    if (e->t >= c->program_t)
                        erhaiVecPush(&v_p2s, erhaiTicksToMs(e->t - c->program_t, numer, denom));
                    if (c->has_submit && e->t >= c->submit_t)
                        erhaiVecPush(&v_s2s, erhaiTicksToMs(e->t - c->submit_t, numer, denom));
                    if (c->fence != 0 && n_sub && n_ret) {
                        // Match GPU submit for c->fence (latest submit <= shown time) and earliest retire covering it.
                        const GpuSub *gsub = NULL;
                        for (size_t s = n_sub; s > 0; --s) {
                            if (subs[s - 1].fence == c->fence && subs[s - 1].t <= e->t) {
                                gsub = &subs[s - 1];
                                break;
                            }
                        }
                        if (gsub) {
                            uint64_t gsub_t = gsub->t;
                            for (size_t r = 0; r < n_ret; ++r) {
                                const GpuRet *ret = &rets[r];
                                // A830Rings::look reports (prev, done] per ring, so other rings can retire in between.
                                if (ret->t < gsub_t || (int32_t)(c->fence - ret->prev) <= 0 ||
                                    (int32_t)(ret->done - c->fence) < 0)
                                    continue;
                                erhaiVecPush(&v_gpu, erhaiTicksToMs(ret->t - gsub_t, numer, denom));
                                // Only an isolated retirement with an observed predecessor has a split point.
                                // The ring's numbers skip zero at rollover.
                                uint32_t next = ret->prev == UINT32_MAX ? 1 : ret->prev + 1;
                                if (ret->done != next) break;
                                size_t p = r;
                                while (p && rets[p - 1].done != ret->prev) --p;
                                if (!p) break;
                                uint64_t prior = rets[p - 1].t;
                                // After rollover another ring can submit the same fence. Retirements carry no ring ID.
                                int ambiguous = 0;
                                for (size_t s = 0; s < n_sub && subs[s].t <= prior; ++s) {
                                    if (subs[s].fence == ret->prev && subs[s].ring != gsub->ring) {
                                        ambiguous = 1;
                                        break;
                                    }
                                }
                                if (ambiguous) break;
                                uint64_t split = prior > gsub_t ? prior : gsub_t;
                                erhaiVecPush(&v_prior, erhaiTicksToMs(split - gsub_t, numer, denom));
                                erhaiVecPush(&v_tail, erhaiTicksToMs(ret->t - split, numer, denom));
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    if (out->shown_frames >= 2 && last_shown_t > first_shown_t) {
        out->duration_s = erhaiTicksToMs(last_shown_t - first_shown_t, numer, denom) / 1000.0;
        if (out->duration_s > 0.0) out->avg_fps = (double)(out->shown_frames - 1) / out->duration_s;
    }
    if (v_frame.len > 0) out->long_frame_pct = 100.0 * (double)out->long_frames / (double)v_frame.len;

    erhaiComputeDist(v_frame.data, v_frame.len, &out->frame_ms);
    erhaiComputeDist(v_pointer.data, v_pointer.len, &out->pointer_ms);
    erhaiComputeDist(v_s2p.data, v_s2p.len, &out->submit_to_program_ms);
    erhaiComputeDist(v_gpu.data, v_gpu.len, &out->gpu_render_ms);
    erhaiComputeDist(v_prior.data, v_prior.len, &out->gpu_prior_overlap_ms);
    erhaiComputeDist(v_tail.data, v_tail.len, &out->gpu_final_tail_ms);
    erhaiComputeDist(v_fwait.data, v_fwait.len, &out->fence_wait_ms);
    erhaiComputeDist(v_f2f.data, v_f2f.len, &out->fence_to_flip_ms);
    erhaiComputeDist(v_flip.data, v_flip.len, &out->flip_latch_ms);
    erhaiComputeDist(v_latch_us.data, v_latch_us.len, &out->dpu_latch_us);
    erhaiComputeDist(v_p2s.data, v_p2s.len, &out->program_to_shown_ms);
    erhaiComputeDist(v_s2s.data, v_s2s.len, &out->submit_to_shown_ms);
    erhaiComputeDist(v_gfreq.data, v_gfreq.len, &out->gpu_freq_mhz);

    free(subs); free(rets);
    erhaiVecFree(&v_prior); erhaiVecFree(&v_tail); erhaiVecFree(&v_pointer);
    erhaiVecFree(&v_frame); erhaiVecFree(&v_s2p); erhaiVecFree(&v_gpu); erhaiVecFree(&v_fwait);
    erhaiVecFree(&v_f2f); erhaiVecFree(&v_flip); erhaiVecFree(&v_latch_us);
    erhaiVecFree(&v_p2s); erhaiVecFree(&v_s2s); erhaiVecFree(&v_gfreq);
    return 0;
}

static inline void erhaiPrintDistJson(FILE *fp, const char *name, const ErhaiDist *d, int comma) {
    fprintf(fp, "  \"%s\": {\"n\": %zu, \"min\": %.3f, \"p50\": %.3f, \"p95\": %.3f, \"p99\": %.3f, \"max\": %.3f, \"mean\": %.3f}%s\n",
            name, d->n, d->min_v, d->p50, d->p95, d->p99, d->max_v, d->mean, comma ? "," : "");
}

static inline void erhaiPrintTraceSummaryJson(FILE *fp, const ErhaiTraceSummary *s) {
    fprintf(fp, "{\n");
    fprintf(fp, "  \"gpu_events\": %llu, \"gpu_wrapped\": %d,\n",
            (unsigned long long)s->gpu_events, s->gpu_wrapped);
    fprintf(fp, "  \"display_events\": %llu, \"display_wrapped\": %d,\n",
            (unsigned long long)s->display_events, s->display_wrapped);
    fprintf(fp, "  \"duration_s\": %.6f, \"avg_fps\": %.3f,\n", s->duration_s, s->avg_fps);
    fprintf(fp, "  \"shown_frames\": %llu, \"flipped_frames\": %llu, \"copied_frames\": %llu,\n",
            (unsigned long long)s->shown_frames, (unsigned long long)s->flipped_frames, (unsigned long long)s->copied_frames);
    fprintf(fp, "  \"long_frames\": %llu, \"long_frame_pct\": %.3f, \"long_frame_threshold_ms\": %.3f,\n",
            (unsigned long long)s->long_frames, s->long_frame_pct, s->long_frame_threshold_ms);
    fprintf(fp, "  \"pointer_updates\": %llu,\n", (unsigned long long)s->pointer_updates);
    fprintf(fp, "  \"gpu_retire_irq\": %llu, \"gpu_retire_polled\": %llu,\n",
            (unsigned long long)s->gpu_retire_irq, (unsigned long long)s->gpu_retire_polled);
    fprintf(fp, "  \"gpu_avg_busy_permille\": %.1f, \"gpu_freq_samples\": %llu,\n",
            s->gpu_avg_busy_permille, (unsigned long long)s->gpu_freq_samples);
    erhaiPrintDistJson(fp, "frame_ms", &s->frame_ms, 1);
    erhaiPrintDistJson(fp, "pointer_ms", &s->pointer_ms, 1);
    erhaiPrintDistJson(fp, "submit_to_program_ms", &s->submit_to_program_ms, 1);
    erhaiPrintDistJson(fp, "gpu_render_ms", &s->gpu_render_ms, 1);
    erhaiPrintDistJson(fp, "gpu_prior_overlap_ms", &s->gpu_prior_overlap_ms, 1);
    erhaiPrintDistJson(fp, "gpu_final_tail_ms", &s->gpu_final_tail_ms, 1);
    erhaiPrintDistJson(fp, "fence_wait_ms", &s->fence_wait_ms, 1);
    erhaiPrintDistJson(fp, "fence_to_flip_ms", &s->fence_to_flip_ms, 1);
    erhaiPrintDistJson(fp, "flip_latch_ms", &s->flip_latch_ms, 1);
    erhaiPrintDistJson(fp, "dpu_latch_us", &s->dpu_latch_us, 1);
    erhaiPrintDistJson(fp, "program_to_shown_ms", &s->program_to_shown_ms, 1);
    erhaiPrintDistJson(fp, "submit_to_shown_ms", &s->submit_to_shown_ms, 1);
    erhaiPrintDistJson(fp, "gpu_freq_mhz", &s->gpu_freq_mhz, 0);
    fprintf(fp, "}\n");
}

#endif
