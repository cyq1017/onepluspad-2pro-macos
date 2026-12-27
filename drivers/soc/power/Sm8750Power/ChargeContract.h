/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Copyright (c) 2026 Leo Zhang. */
/* Status-only UCSI observation over the existing PMIC GLINK owner. This is a
 * command codec, not another GLINK client or a PD policy manager. The owner
 * serializes next/receive/timeout on its worker and must exclude other UCSI
 * users. Facts: USB PD fixed/PPS units; UCSI 1.x/2.x register layouts and
 * command fields; third-party Linux ucsi/ucsi_glink at 1c21cb9895d6 was studied
 * for wire behaviour only. No source text is incorporated.
 *
 * GLINK READ is 12 bytes, its response is header + 48 (1.x) or 528 (2.x)
 * buffer bytes + u32 result. WRITE has the same full buffer and trailing
 * reserved word, and receives a 16-byte transport ACK. Each GET is followed
 * by polling CCI and ACK_CC_CI, including polling ACK_COMPLETE. Neither the
 * transport ACK nor advertised PDOs alone authorize a contract. A cold PPM
 * must first be reset and have command notifications enabled (UCSI 1.2 4.3);
 * disabled PPMs need not process GET commands. RESET_COMPLETE is polled,
 * never acknowledged as a normal command. No connector reset or role swap.
 *
 * 1.x MessageIn is 16 bytes: fetch four PDOs, then at most three. A final
 * connector-status read must agree with the initial RDO before publication.
 * A timeout quarantines the unsequenced GLINK transaction until link reset;
 * a late response can never satisfy a subsequent request. Other failures
 * invalidate the snapshot; a later refresh starts with a drain/probe.
 *
 * Source list from the charger firmware (opt-in, sm8750_contract_allow_
 * firmware_pdos): this tablet's PPM (UCSI 1.1) advertises no PDO details
 * (bmOptionalFeatures 0), so GET_PDOS is never sent and a PD sink snapshot
 * has an RDO but no source list: no PD contract could ever be valid. With
 * the option on, a PD sink status gets a second, agreeing status read (as
 * the UCSI PDO path does), and the owner fills stage_pdo from the firmware
 * between the two. The RDO, PD opmode, sink and connection still come from
 * UCSI alone.
 */
#ifndef SM8750_CHARGE_CONTRACT_H
#define SM8750_CHARGE_CONTRACT_H
#include <stdint.h>

#define SM8750_CONTRACT_REQUEST_MAX 544u
#define SM8750_CONTRACT_OWNER 0x800bu
#define SM8750_CONTRACT_READ 0x11u
#define SM8750_CONTRACT_WRITE 0x12u
#define SM8750_CONTRACT_NOTIFY 0x13u
#define SM8750_CONTRACT_FRESH_MS 15000u

enum {SM8750_CONTRACT_NONE = 0, SM8750_CONTRACT_FIXED = 1, SM8750_CONTRACT_PPS = 2};
enum {
    SM8750_CONTRACT_OK = 0, SM8750_CONTRACT_FRAME, SM8750_CONTRACT_RETURN,
    SM8750_CONTRACT_VERSION, SM8750_CONTRACT_CCI, SM8750_CONTRACT_PAYLOAD,
    SM8750_CONTRACT_RDO, SM8750_CONTRACT_CHANGED, SM8750_CONTRACT_TIMEOUT,
    SM8750_CONTRACT_CAPABILITY
};
typedef struct {
    uint8_t protocol, object;
    uint32_t mv, ma, source_ma, source_min_mv, source_max_mv;
} Sm8750ContractDecoded;

static inline uint32_t sm8750_contract_u32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static inline void sm8750_contract_put32(uint8_t *p, uint32_t n) {
    unsigned i; for (i = 0; i != 4; ++i) p[i] = (uint8_t)(n >> (i * 8));
}
/* Decode only the selected source object. Object positions are never compacted.
 * Fixed: operating current in bits 19:10 (10 mA), max/min in 9:0. PPS:
 * voltage in 20:9 (20 mV), operating current in 6:0 (50 mA).
 * Battery/variable/EPR APDO selections are deliberately unsupported. */
static inline int sm8750_contract_decode(const uint32_t *pdo, unsigned count, uint32_t rdo, Sm8750ContractDecoded *out) {
    Sm8750ContractDecoded d = {0, 0, 0, 0, 0, 0, 0};
    uint32_t p, kind, max_request;
    unsigned object = (rdo >> 28) & 15u;
    if (!out) return 0;
    *out = d;
    if (!pdo || !count || count > 7 || !object || object > count) return 0;
    p = pdo[object - 1]; kind = p >> 30;
    d.object = (uint8_t)object;
    if (kind == 0) {
        d.protocol = SM8750_CONTRACT_FIXED;
        d.mv = ((p >> 10) & 1023u) * 50u;
        d.ma = ((rdo >> 10) & 1023u) * 10u;
        d.source_ma = (p & 1023u) * 10u;
        d.source_min_mv = d.source_max_mv = d.mv;
        max_request = (rdo & 1023u) * 10u;
        if (d.mv < 3000 || d.mv > 21000 || d.source_ma < 100 || d.source_ma > 5000 ||
            d.ma < 100 || d.ma > d.source_ma || max_request < 100 || max_request > d.source_ma) return 0;
        /* GiveBack changes the low field to a minimum rather than a maximum. */
        if ((rdo & (1u << 27)) ? max_request > d.ma : max_request < d.ma) return 0;
    } else if (kind == 3 && ((p >> 28) & 3u) == 0) {
        d.protocol = SM8750_CONTRACT_PPS;
        d.source_min_mv = ((p >> 8) & 255u) * 100u;
        d.source_max_mv = ((p >> 17) & 255u) * 100u;
        d.source_ma = (p & 127u) * 50u;
        d.mv = ((rdo >> 9) & 4095u) * 20u;
        d.ma = (rdo & 127u) * 50u;
        if ((rdo & ((1u << 27) | (3u << 7) | (3u << 21))) ||
            d.source_min_mv < 3000 || d.source_max_mv > 21000 || d.source_min_mv > d.source_max_mv ||
            d.source_ma < 500 || d.source_ma > 5000 || d.mv < d.source_min_mv || d.mv > d.source_max_mv ||
            d.ma < 50 || d.ma > d.source_ma) return 0;
    } else return 0;
    *out = d;
    return 1;
}

enum {
    Sm8750ContractIdle = 0, Sm8750ContractProbe, Sm8750ContractCapability,
    Sm8750ContractStatus, Sm8750ContractPdos0, Sm8750ContractPdos4,
    Sm8750ContractVerify, Sm8750ContractAck, Sm8750ContractCommit, Sm8750ContractNotifyRead,
    Sm8750ContractClearReset, Sm8750ContractReset, Sm8750ContractEnableBasic, Sm8750ContractEnableEvents,
    Sm8750ContractRejected
};
typedef struct {
    /* Published snapshot. valid means PD sink + complete source list + decoded
     * RDO, status_valid also covers an observed non-PD/disconnected source. */
    uint32_t generation, seq;
    uint8_t valid, status_valid, connector, connected, sink, pd, protocol, object, pdos;
    uint16_t version, status_change;
    uint32_t cci, rdo, source_pdo[7], mv, ma, source_ma;
    uint32_t status_flags, capabilities;
    uint8_t status_raw[16], status_bytes, stage_status_raw[16], stage_status_bytes;
    /* Last completed command's bounded MessageIn, before ACK clears it. These
     * are protocol data, never a contract until status/PDO/RDO agree. */
    uint32_t message_in[4];
    uint8_t message_length, message_command, cap_connectors, pending_error;
    uint64_t control_readback;       /* diagnostic only: CONTROL need not echo writes */
    uint64_t updated_ms;
    int32_t last_error;
    /* Diagnostic transport state. in_flight is 0, READ=0x11, or WRITE=0x12. */
    uint8_t in_flight, linked, quarantined, stage, next_stage, wire, wanted, polls;
    uint8_t notify_pending;          /* unknown notification; last snapshot cannot authorize more current */
    uint8_t initialized, timeout_layer; /* 1 transport, 2 command, 3 notification, 4 reset */
    uint8_t connector_event, stage_connected, stage_sink, stage_pd, stage_pdos;
    uint16_t stage_change, features;
    uint32_t stage_flags, stage_rdo, stage_pdo[7];
    uint32_t notifies, failures, timeouts, reads, writes, read_replies, write_replies, resets;
    uint64_t command, sent_ms, command_ms, poll_ms, notify_ms, reset_ms, enabled;
    /* Firmware source list (see the header comment). pdo_fallback survives a
     * relink. pdo_origin is SM8750_CONTRACT_PDO_* of the published valid
     * snapshot (0 when invalid). */
    uint8_t pdo_fallback, pdo_origin;
} Sm8750ChargeContract;
enum {SM8750_CONTRACT_PDO_NONE = 0, SM8750_CONTRACT_PDO_UCSI = 1, SM8750_CONTRACT_PDO_FIRMWARE = 2};

static inline void sm8750_contract_zero(void *v, unsigned n) {
    uint8_t *p = (uint8_t *)v; unsigned i; for (i = 0; i != n; ++i) p[i] = 0;
}
static inline void sm8750_contract_init(Sm8750ChargeContract *c) {
    sm8750_contract_zero(c, (unsigned)sizeof(*c)); c->connector = 1;
}
static inline void sm8750_contract_invalidate(Sm8750ChargeContract *c, int error, int new_generation) {
    c->valid = c->status_valid = 0;
    c->mv = c->ma = c->source_ma = c->rdo = 0;
    c->pdos = c->protocol = c->object = 0;
    sm8750_contract_zero(c->source_pdo, (unsigned)sizeof(c->source_pdo));
    c->last_error = error;
    if (new_generation) ++c->generation;
}
static inline void sm8750_contract_link(Sm8750ChargeContract *c, int up) {
    uint32_t generation = c->generation + 1, seq = c->seq;
    uint8_t fallback = c->pdo_fallback;
    sm8750_contract_init(c); c->generation = generation; c->seq = seq; c->pdo_fallback = fallback;
    c->linked = (uint8_t)(up != 0); c->wanted = 0;
    c->stage = up ? Sm8750ContractProbe : Sm8750ContractIdle;
}
static inline void sm8750_contract_refresh(Sm8750ChargeContract *c) { c->wanted = 1; }
static inline void sm8750_contract_allow_firmware_pdos(Sm8750ChargeContract *c, int allow) {
    c->pdo_fallback = (uint8_t)(allow != 0);
}
static inline int sm8750_contract_fresh(const Sm8750ChargeContract *c, uint64_t now_ms) {
    return c->valid && !c->notify_pending && now_ms >= c->updated_ms && now_ms - c->updated_ms <= SM8750_CONTRACT_FRESH_MS;
}
static inline int sm8750_contract_status_fresh(const Sm8750ChargeContract *c, uint64_t now_ms) {
    return c->status_valid && !c->notify_pending && now_ms >= c->updated_ms && now_ms - c->updated_ms <= SM8750_CONTRACT_FRESH_MS;
}
static inline void sm8750_contract_fail(Sm8750ChargeContract *c, int error, int quarantine) {
    sm8750_contract_invalidate(c, error, 0); ++c->failures;
    c->in_flight = c->wire = c->wanted = c->notify_pending = 0; c->stage = Sm8750ContractIdle;
    if (quarantine) c->quarantined = 1;
}
static inline void sm8750_contract_timeout(Sm8750ChargeContract *c, uint64_t now_ms) {
    (void)now_ms; ++c->timeouts; sm8750_contract_fail(c, SM8750_CONTRACT_TIMEOUT, 1);
}
static inline unsigned sm8750_contract_buffer_size(uint16_t version) {
    if (version >= 0x0100 && version <= 0x0120 && !(version & 15u)) return 48;
    if (version == 0x0200 || version == 0x0210) return 528;
    return 0;
}
static inline uint64_t sm8750_contract_stage_command(const Sm8750ChargeContract *c) {
    uint64_t con = (uint64_t)c->connector << 16;
    switch (c->stage) {
        case Sm8750ContractClearReset: return 0x05u;
        case Sm8750ContractReset: return 0x01u;
        case Sm8750ContractEnableBasic: return 0x80010005ull;
        case Sm8750ContractEnableEvents: {
            /* Required connection/mode/direction/partner/error/completion
             * events; optional source/power/reset events only if advertised.
             * Charging observes no alternate modes or role-swap policy. */
            uint64_t mask = 0xd8050000ull;
            if (c->features & 16u) mask |= 0x00600000ull;
            if (c->features & 64u) mask |= 0x00020000ull;
            if (c->features & 128u) mask |= 0x00800000ull;
            return mask | 0x05u;
        }
        case Sm8750ContractCapability: return 0x06u;
        case Sm8750ContractStatus: case Sm8750ContractVerify: return 0x12u | con;
        case Sm8750ContractPdos0: return 0x10u | con | ((uint64_t)1 << 23) | ((uint64_t)3 << 32) | ((uint64_t)1 << 34);
        case Sm8750ContractPdos4: return 0x10u | con | ((uint64_t)1 << 23) | ((uint64_t)4 << 24) | ((uint64_t)2 << 32) | ((uint64_t)1 << 34);
        case Sm8750ContractAck: return c->command;
        default: return 0;
    }
}
/* Call frequently (worker timer); polls are at most 5/s, with a 5 s command
 * bound. A returned frame becomes the only outstanding UCSI transport request.
 * The caller sends exactly that length, then feeds its reply to receive. */
static inline uint32_t sm8750_contract_next(Sm8750ChargeContract *c, uint64_t now_ms, uint8_t out[SM8750_CONTRACT_REQUEST_MAX]) {
    unsigned bytes, i; uint32_t opcode, length;
    if (!c->linked || c->quarantined) return 0;
    /* A latched reset is cleared asynchronously. Linux attempts RESET even
     * when that command never completes, provided transport replies arrived. */
    if (c->stage == Sm8750ContractClearReset && c->wire == 2 && !c->in_flight &&
        now_ms >= c->command_ms && now_ms - c->command_ms >= 5000) {
        c->stage = Sm8750ContractReset; c->wire = 0;
    }
    if (c->stage == Sm8750ContractReset && c->reset_ms && now_ms >= c->reset_ms && now_ms - c->reset_ms >= 10000) {
        c->timeout_layer = 4; sm8750_contract_timeout(c, now_ms); return 0;
    }
    if (c->notify_pending && now_ms >= c->notify_ms && now_ms - c->notify_ms >= 5000) {
        c->timeout_layer = 3;
        sm8750_contract_timeout(c, now_ms); return 0;
    }
    if (c->in_flight) {
        if (now_ms >= c->sent_ms && now_ms - c->sent_ms >= 1500) {
            c->timeout_layer = 1; sm8750_contract_timeout(c, now_ms);
        }
        return 0;
    }
    if (c->stage != Sm8750ContractReset && c->wire == 2 && now_ms >= c->command_ms && now_ms - c->command_ms >= 5000) {
        c->timeout_layer = 2;
        sm8750_contract_timeout(c, now_ms); return 0;
    }
    if (c->stage == Sm8750ContractIdle) {
        if (!c->wanted) return 0;
        c->wanted = 0; c->stage = c->last_error ? Sm8750ContractProbe : Sm8750ContractStatus;
        if (!c->version) c->stage = Sm8750ContractProbe;
        c->stage_pdos = 0; c->wire = 0;
    }
    if (c->wire == 2 && now_ms < c->poll_ms) return 0;
    opcode = c->stage == Sm8750ContractProbe || c->stage == Sm8750ContractNotifyRead || c->wire == 2 ? SM8750_CONTRACT_READ : SM8750_CONTRACT_WRITE;
    bytes = opcode == SM8750_CONTRACT_READ ? 0 : sm8750_contract_buffer_size(c->version);
    if (opcode == SM8750_CONTRACT_WRITE && !bytes) { sm8750_contract_fail(c, SM8750_CONTRACT_VERSION, 0); return 0; }
    length = 12 + (bytes ? bytes + 4 : 0);
    for (i = 0; i != length; ++i) out[i] = 0;
    sm8750_contract_put32(out, SM8750_CONTRACT_OWNER); sm8750_contract_put32(out + 4, 1);
    sm8750_contract_put32(out + 8, opcode);
    if (opcode == SM8750_CONTRACT_WRITE) {
        c->command = sm8750_contract_stage_command(c);
        sm8750_contract_put32(out + 20, (uint32_t)c->command);
        sm8750_contract_put32(out + 24, (uint32_t)(c->command >> 32));
        c->command_ms = now_ms; c->polls = 0;
        ++c->writes;
        if (c->stage == Sm8750ContractReset) {
            if (!c->reset_ms) c->reset_ms = now_ms;
            ++c->resets;
        }
    } else ++c->reads;
    c->in_flight = (uint8_t)opcode; c->sent_ms = now_ms;
    return length;
}
static inline void sm8750_contract_ack_stage(Sm8750ChargeContract *c, unsigned next, int connector_ack) {
    c->stage = Sm8750ContractAck; c->next_stage = (uint8_t)next;
    c->command = 0x04u | ((uint64_t)1 << 17) | (connector_ack ? (uint64_t)1 << 16 : 0);
    c->wire = 0;
}
/* A local capability rejection is not a failed PPM command. Drain its
 * COMMAND_COMPLETE before stopping; retrying initialization would reset a
 * successfully initialized PPM forever, without learning anything new. */
static inline void sm8750_contract_reject(Sm8750ChargeContract *c, int error) {
    c->pending_error = (uint8_t)error;
    sm8750_contract_ack_stage(c, Sm8750ContractRejected, 0);
}
static inline void sm8750_contract_publish(Sm8750ChargeContract *c, uint64_t now_ms) {
    Sm8750ContractDecoded d; unsigned i; int changed, valid; uint8_t origin = SM8750_CONTRACT_PDO_NONE;
    if (c->stage_connected && c->stage_sink && c->stage_pd) {
        if (c->stage_pdos) origin = SM8750_CONTRACT_PDO_UCSI;
    }
    valid = c->stage_connected && c->stage_sink && c->stage_pd &&
            sm8750_contract_decode(c->stage_pdo, c->stage_pdos, c->stage_rdo, &d);
    changed = c->status_valid && (c->connected != c->stage_connected || c->sink != c->stage_sink ||
              c->pd != c->stage_pd || c->rdo != c->stage_rdo || c->pdos != c->stage_pdos);
    for (i = 0; i != c->stage_pdos; ++i) if (c->status_valid && c->source_pdo[i] != c->stage_pdo[i]) changed = 1;
    if (changed) ++c->generation;
    c->status_valid = 1; c->valid = (uint8_t)valid;
    c->connected = c->stage_connected; c->sink = c->stage_sink; c->pd = c->stage_pd;
    c->status_flags = c->stage_flags; c->status_change = c->stage_change;
    c->status_bytes = c->stage_status_bytes;
    for (i = 0; i != 16; ++i) c->status_raw[i] = c->stage_status_raw[i];
    c->rdo = c->stage_rdo; c->pdos = c->stage_pdos;
    for (i = 0; i != 7; ++i) c->source_pdo[i] = c->stage_pdo[i];
    c->pdo_origin = valid ? origin : (uint8_t)SM8750_CONTRACT_PDO_NONE;
    c->protocol = valid ? d.protocol : 0; c->object = valid ? d.object : 0;
    c->mv = valid ? d.mv : 0; c->ma = valid ? d.ma : 0; c->source_ma = valid ? d.source_ma : 0;
    c->last_error = valid || !c->stage_pd ? SM8750_CONTRACT_OK : SM8750_CONTRACT_RDO;
    c->updated_ms = now_ms; ++c->seq; c->stage = Sm8750ContractIdle; c->wire = 0;
}
/* Return 0 not this owner/unexpected late transport ACK; 1 consumed; 2 new
 * complete snapshot or resolved notification; -1 invalidated. Notify only schedules CCI reading: the
 * notification also denotes command completion and is NOT itself a detach. */
static inline int sm8750_contract_receive(Sm8750ChargeContract *c, uint64_t now_ms, const uint8_t *data, uint32_t length) {
    uint32_t opcode, cci, result, payload, flags, rdo; uint16_t version;
    unsigned bytes, i, n, next; int notify_resolved;
    const uint8_t *message;
    if (!data || length < 12 || sm8750_contract_u32(data) != SM8750_CONTRACT_OWNER) return 0;
    opcode = sm8750_contract_u32(data + 8);
    if (opcode == SM8750_CONTRACT_NOTIFY) {
        if (length != 24 || sm8750_contract_u32(data + 16) != 0) return 0;
        ++c->notifies;
        if (c->linked && !c->quarantined && c->initialized) {
            /* The same notification reports command completion and connector
             * change. Suspend authorization until CCI distinguishes them, also
             * during a periodic GET. Preserve the active transaction and the
             * first notification's deadline across a notification storm.
             * Before initialization there is no snapshot to suspend: a late
             * pre-reset notification must not shorten RESET's own deadline. */
            if (!c->notify_pending) { c->notify_pending = 1; c->notify_ms = now_ms; }
            if (c->stage == Sm8750ContractIdle) {
                c->command_ms = now_ms; c->stage = Sm8750ContractNotifyRead; c->wire = 0;
            }
        }
        if (c->wire == 2 && !c->in_flight) c->poll_ms = now_ms;
        return 1;
    }
    if (!c->linked || c->quarantined || opcode != c->in_flight || sm8750_contract_u32(data + 4) != 1) return 0;
    c->in_flight = 0;
    if (opcode == SM8750_CONTRACT_WRITE) {
        if (length != 16) { sm8750_contract_fail(c, SM8750_CONTRACT_FRAME, 1); return -1; }
        result = sm8750_contract_u32(data + 12);
        if (result) { sm8750_contract_fail(c, SM8750_CONTRACT_RETURN, 0); return -1; }
        ++c->write_replies;
        c->wire = 2; c->poll_ms = now_ms + (c->stage == Sm8750ContractReset ? 20 : 0); return 1;
    }
    if (length != 64 && length != 544) { sm8750_contract_fail(c, SM8750_CONTRACT_FRAME, 1); return -1; }
    bytes = length - 16; version = (uint16_t)(data[12] | (uint16_t)data[13] << 8);
    if (!sm8750_contract_buffer_size(version) || sm8750_contract_buffer_size(version) != bytes || (c->version && c->version != version)) {
        sm8750_contract_fail(c, SM8750_CONTRACT_VERSION, 0); return -1;
    }
    result = sm8750_contract_u32(data + 12 + bytes);
    if (result) { sm8750_contract_fail(c, SM8750_CONTRACT_RETURN, 0); return -1; }
    ++c->read_replies;
    c->version = version; cci = sm8750_contract_u32(data + 16); c->cci = cci;
    c->control_readback = (uint64_t)sm8750_contract_u32(data + 20) | (uint64_t)sm8750_contract_u32(data + 24) << 32;
    /* Initial mailbox data is not proof of an initialized OPM. A disabled
     * PPM can answer READ/WRITE transport while ignoring GET_CAPABILITY. */
    if (c->stage == Sm8750ContractProbe && !c->initialized) {
        c->stage = (cci & (1u << 27)) ? Sm8750ContractClearReset : Sm8750ContractReset;
        c->reset_ms = 0; c->connector_event = c->notify_pending = 0;
        c->wire = 0; return 1;
    }
    if (c->stage == Sm8750ContractClearReset) {
        if ((cci & (1u << 31)) && !(cci & (1u << 28))) { c->stage = Sm8750ContractReset; c->wire = 0; }
        else { c->wire = 2; c->poll_ms = now_ms + 20; }
        c->notify_pending = 0; return 1;
    }
    if (c->stage == Sm8750ContractReset) {
        if (cci == (1u << 27)) {
            c->stage = Sm8750ContractEnableBasic; c->wire = 0;
            c->connector_event = c->notify_pending = 0; c->reset_ms = 0;
        } else if (cci) c->wire = 0; /* still doing something else: resend within the ORIGINAL reset bound */
        else { c->wire = 2; c->poll_ms = now_ms + 20; }
        return 1;
    }
    /* When BUSY, the other CCI fields are not authoritative (UCSI CCI
     * semantics); in particular they must not invent a connector event. */
    if (cci & (1u << 28)) {
        if (c->stage == Sm8750ContractProbe) { sm8750_contract_fail(c, SM8750_CONTRACT_CCI, 0); return -1; }
        c->wire = 2; c->poll_ms = now_ms + 200; return 1;
    }
    payload = (cci >> 8) & 255u;
    /* This tablet has one connector. Never acknowledge an event for a
     * connector whose status/source PDOs we did not query. */
    if (((cci >> 1) & 127u) && ((cci >> 1) & 127u) != c->connector) {
        sm8750_contract_fail(c, SM8750_CONTRACT_CCI, 0); return -1;
    }
    if (((cci >> 1) & 127u) && !c->connector_event) {
        c->connector_event = 1; sm8750_contract_invalidate(c, SM8750_CONTRACT_CHANGED, 1);
    }
    notify_resolved = c->notify_pending;
    c->notify_pending = 0;
    if (c->stage == Sm8750ContractNotifyRead) {
        if (cci & ((1u << 25) | (1u << 26) | (1u << 27) | (1u << 30))) {
            sm8750_contract_fail(c, SM8750_CONTRACT_CCI, 0); return -1;
        }
        if (cci & (1u << 31)) {
            /* A command-complete indication left to drain. Connector change
             * is acknowledged only after its own status has been queried. */
            sm8750_contract_ack_stage(c, c->connector_event ? Sm8750ContractStatus : Sm8750ContractIdle, 0);
        } else { c->stage = c->connector_event ? Sm8750ContractStatus : Sm8750ContractIdle; c->wire = 0; }
        return 2;   /* authorization changed; no new sample or freshness timestamp */
    }
    if (c->stage == Sm8750ContractProbe) {
        if (cci & (1u << 31)) sm8750_contract_ack_stage(c, Sm8750ContractCapability, 0);
        else { c->stage = Sm8750ContractCapability; c->wire = 0; }
        return notify_resolved ? 2 : 1;
    }
    /* CONTROL is the command input, not a response transaction identifier.
     * In particular a transport WRITE ACK may precede CCI completion, with
     * zero/old CONTROL in a READ. Only the serialized CCI command/ACK
     * completion advances us. Keep the original deadline across CCI=0 polls;
     * a transport timeout still quarantines late, unsequenced responses. */
    if (cci & ((1u << 25) | (1u << 26) | (1u << 27) | (1u << 30))) {
        sm8750_contract_fail(c, SM8750_CONTRACT_CCI, 0); return -1;
    }
    if (c->stage == Sm8750ContractAck) {
        if (!(cci & (1u << 29))) { c->wire = 2; c->poll_ms = now_ms + 200; return notify_resolved ? 2 : 1; }
        if (c->command & ((uint64_t)1 << 16)) {
            c->connector_event = 0;
            if ((cci >> 1) & 127u) {
                c->connector_event = 1;
                sm8750_contract_invalidate(c, SM8750_CONTRACT_CHANGED, 1);
            }
        }
        c->stage = c->next_stage; c->wire = 0;
        if (c->stage == Sm8750ContractRejected) {
            sm8750_contract_fail(c, c->pending_error, 1); return -1;
        }
        if (c->stage == Sm8750ContractStatus && !c->initialized) c->initialized = 1;
        if (c->stage == Sm8750ContractCommit) {
            if (c->connector_event) { c->stage = Sm8750ContractStatus; c->stage_pdos = 0; return 2; }
            sm8750_contract_publish(c, now_ms); return 2;
        }
        return notify_resolved ? 2 : 1;
    }
    if (!(cci & (1u << 31))) { c->wire = 2; c->poll_ms = now_ms + 200; return notify_resolved ? 2 : 1; }
    /* During ACK polling the old completion (and its data length) can remain
     * latched. Validate length only when consuming a command's MessageIn. */
    if (payload > (bytes == 48 ? 16u : 256u)) {
        if (c->stage == Sm8750ContractCapability) { sm8750_contract_reject(c, SM8750_CONTRACT_CAPABILITY); return 1; }
        sm8750_contract_fail(c, SM8750_CONTRACT_PAYLOAD, 0); return -1;
    }
    message = data + 28; next = Sm8750ContractIdle;
    if (payload) {
        uint8_t sample[16] = {0};
        for (i = 0; i != payload && i != sizeof(sample); ++i) sample[i] = message[i];
        for (i = 0; i != 4; ++i) c->message_in[i] = sm8750_contract_u32(sample + 4 * i);
        c->message_length = (uint8_t)payload; c->message_command = (uint8_t)c->command;
    }
    if (c->stage == Sm8750ContractEnableBasic || c->stage == Sm8750ContractEnableEvents) {
        c->enabled = c->command & ~0xffffull;
        next = c->stage == Sm8750ContractEnableBasic ? Sm8750ContractCapability : Sm8750ContractStatus;
    } else if (c->stage == Sm8750ContractCapability) {
        if (payload != 16) { sm8750_contract_reject(c, SM8750_CONTRACT_CAPABILITY); return 1; }
        c->capabilities = sm8750_contract_u32(message);
        c->features = (uint16_t)(message[5] | (uint16_t)message[6] << 8);
        /* bNumConnectors is seven bits; tolerate the reserved high bit as the
         * reference OPM does. Query only our physical connector even when the
         * PPM describes other ports. PD/PDO optional capabilities do not gate
         * GET_CONNECTOR_STATUS or the publication of a non-PD connection. */
        c->cap_connectors = message[4] & 127u;
        if (c->cap_connectors < c->connector) { sm8750_contract_reject(c, SM8750_CONTRACT_CAPABILITY); return 1; }
        next = c->initialized ? Sm8750ContractStatus : Sm8750ContractEnableEvents;
    } else if (c->stage == Sm8750ContractStatus || c->stage == Sm8750ContractVerify) {
        if (payload < 9 || payload > (bytes == 48 ? 16u : 19u)) { sm8750_contract_fail(c, SM8750_CONTRACT_PAYLOAD, 0); return -1; }
        flags = sm8750_contract_u32(message); rdo = sm8750_contract_u32(message + 4);
        if (c->stage == Sm8750ContractVerify) {
            if ((flags & 0xffff0000u) != (c->stage_flags & 0xffff0000u) || rdo != c->stage_rdo) {
                sm8750_contract_invalidate(c, SM8750_CONTRACT_CHANGED, 1);
                sm8750_contract_fail(c, SM8750_CONTRACT_CHANGED, 0); return -1;
            }
            next = Sm8750ContractCommit;
        } else {
            /* A new connection or PD session needs a list read after it. */
            if (c->status_valid && (c->connected != ((flags >> 19) & 1u) || c->pd != (((flags >> 16) & 7u) == 3u)) &&
                c->valid && c->pdo_origin == SM8750_CONTRACT_PDO_FIRMWARE)
                c->wanted = 1;
            if (c->status_valid && (c->connected != ((flags >> 19) & 1u) ||
                c->sink != !(flags & (1u << 20)) || c->pd != (((flags >> 16) & 7u) == 3u) || c->rdo != rdo))
                sm8750_contract_invalidate(c, SM8750_CONTRACT_CHANGED, 1);
            c->stage_flags = flags; c->stage_change = (uint16_t)flags; c->stage_rdo = rdo;
            c->stage_status_bytes = (uint8_t)(payload < 16 ? payload : 16);
            for (i = 0; i != 16; ++i) c->stage_status_raw[i] = i < payload ? message[i] : 0;
            c->stage_connected = (uint8_t)((flags >> 19) & 1u); c->stage_sink = (uint8_t)(!(flags & (1u << 20)));
            c->stage_pd = (uint8_t)(((flags >> 16) & 7u) == 3u);
            c->stage_pdos = 0; sm8750_contract_zero(c->stage_pdo, (unsigned)sizeof(c->stage_pdo));
            next = !(c->stage_connected && c->stage_sink && c->stage_pd) ? Sm8750ContractCommit :
                   (c->features & 16u) ? Sm8750ContractPdos0 : c->pdo_fallback ? Sm8750ContractVerify : Sm8750ContractCommit;
        }
    } else if (c->stage == Sm8750ContractPdos0 || c->stage == Sm8750ContractPdos4) {
        unsigned offset = c->stage == Sm8750ContractPdos0 ? 0 : 4;
        if ((payload & 3u) || payload > (offset ? 12u : 16u) || (!offset && payload < 4)) {
            sm8750_contract_fail(c, SM8750_CONTRACT_PAYLOAD, 0); return -1;
        }
        n = payload / 4;
        for (i = 0; i != n; ++i) {
            uint32_t p = sm8750_contract_u32(message + 4 * i);
            if (!p) { sm8750_contract_fail(c, SM8750_CONTRACT_PAYLOAD, 0); return -1; }
            c->stage_pdo[offset + i] = p;
        }
        c->stage_pdos = (uint8_t)(offset + n);
        if (!offset && (c->stage_pdo[0] >> 30 || ((c->stage_pdo[0] >> 10) & 1023u) != 100u || !(c->stage_pdo[0] & 1023u))) {
            sm8750_contract_fail(c, SM8750_CONTRACT_PAYLOAD, 0); return -1;
        }
        next = !offset && n == 4 ? Sm8750ContractPdos4 : Sm8750ContractVerify;
    } else { sm8750_contract_fail(c, SM8750_CONTRACT_CCI, 0); return -1; }
    sm8750_contract_ack_stage(c, next, c->connector_event && (c->stage == Sm8750ContractStatus || c->stage == Sm8750ContractVerify));
    return notify_resolved ? 2 : 1;
}
#endif
