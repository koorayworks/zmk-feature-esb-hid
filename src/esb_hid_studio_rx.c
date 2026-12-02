/*
 * Studio over ESB forwarder (receiver side).
 *
 * The receiver exposes a second USB CDC ACM port (devicetree node
 * "esb_studio_cdc", compatible zephyr,cdc-acm-uart) that the PC's
 * ZMK Studio connects to over Web Serial. This file is a dumb byte
 * bridge; the receiver has no Studio core of its own:
 *
 *   PC -> CDC -> ring buffer -> fragments of at most 62 bytes ->
 *   esb_write_payload() in PRX mode, which queues them as ACK
 *   payloads. Each fragment is attached to the ACK of the next
 *   packet the keyboard sends (a report or a Studio poll frame).
 *
 *   While a Studio client is connected (CDC DTR set) and no real
 *   fragment is queued, the loader also keeps a one-byte
 *   ESB_HID_TYPE_STUDIO_HINT in the ACK FIFO, so the keyboard learns
 *   about the session from the ACK of its own regular traffic and
 *   only then starts polling (detection-based polling; see
 *   esb_hid_tx.c). Hints are stateless and idempotent.
 *
 *   Keyboard -> ESB_HID_TYPE_STUDIO frames (handled in esb_hid_rx.c)
 *   -> esb_hid_studio_fwd_to_pc() -> message queue -> CDC out.
 *
 *   Session flush: state held for one keyboard boot / CDC session
 *   must not leak into the next. When the keyboard reports a reboot
 *   (status BOOT flag, see esb_hid_rx.c) or the CDC client goes away
 *   (DTR drop), the pending downlink bytes, the uplink queue and the
 *   ACK payloads queued in the radio are all dropped. The purge runs
 *   in the ACK loader thread, which owns the downlink ring buffer
 *   claims and is the only caller of esb_write_payload() here.
 *
 *   Session resync: a fragment can still be in flight over ESB while
 *   the flush runs and land in the uplink queue after it; its bytes
 *   (typically a lone trailing EOF) would head the next session's
 *   stream. The CDC out thread therefore drops bytes after boot and
 *   after every flush until the first SOF (0xAB) of a framed message
 *   has been forwarded.
 *
 *   Session generations: every flush, and every session start (CDC
 *   DTR rise), bumps a generation counter. Uplink chunks are stamped
 *   with the generation at queue time and the CDC out thread drops
 *   stamps from older generations, which closes the purge races (a
 *   chunk being written when the flush runs, a fragment landing in
 *   the queue right after the purge). The out thread also never
 *   writes while no client is connected, and the CDC in thread never
 *   queues downlink bytes while no client is connected: bytes parked
 *   in the CDC TX buffer are delivered at the head of the next
 *   session, and one stale response there (an old getDeviceInfo
 *   reply) is enough to abort it with a request-ID mismatch.
 *
 *   Request-ID gate: those gates still cannot stop a complete
 *   response that the keyboard generated for a previous session's
 *   request but that is only delivered after the next session has
 *   started — it is a well-formed frame and passes the resync. So
 *   the out thread additionally parses the head of every uplink
 *   message and forwards a RequestResponse only when its echoed
 *   request_id is currently outstanding for this session (registered
 *   by a passive observer on the downlink), consuming the entry as
 *   it passes; anything else is swallowed whole. Notifications
 *   carry no request ID and pass whenever the stream itself does,
 *   and so do meta error responses, which ZMK's core builds
 *   without an ID for requests it cannot route to any subsystem.
 *   See the gate section below for the exact rules.
 *
 *   Local subsystem: with CONFIG_ZMK_ESB_HID_RX_STUDIO_SETTINGS the
 *   receiver additionally serves one custom subsystem of its own
 *   ("mykeeb__esb_dongle", the Dongle Settings screen in
 *   MyKeebStudio) out of this forwarder: the keyboard's
 *   list_custom_subsystems responses are rewritten to append the
 *   receiver's entry, calls addressed to it are diverted and
 *   answered locally from the receiver's own registry (the same
 *   public RX API the receiver UI uses), and everything else is
 *   relayed exactly as before. See the local-subsystem sections
 *   below.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/ring_buffer.h>

#include <string.h>

#include <esb.h>

#include "esb_hid_frame.h"
#include "esb_hid_studio.h"

#if IS_ENABLED(CONFIG_ZMK_ESB_HID_RX_STUDIO_SETTINGS)
#include <esb_hid.h>

#include "esb_hid_dongle_settings.h"
#endif

LOG_MODULE_DECLARE(esb_hid);

#if DT_NODE_EXISTS(DT_NODELABEL(esb_studio_cdc))

#define ESB_HID_STUDIO_FRAG_MAX (CONFIG_ESB_MAX_PAYLOAD_LENGTH - ESB_HID_FRAME_HDR_LEN)

/* Local Dongle Settings subsystem (see the file header): the
 * additions below are compiled in only with
 * CONFIG_ZMK_ESB_HID_RX_STUDIO_SETTINGS; without it this file is
 * the pure relay it has always been. */
#if IS_ENABLED(CONFIG_ZMK_ESB_HID_RX_STUDIO_SETTINGS)
#define ESB_STUDIO_LOCAL_SETTINGS 1
#else
#define ESB_STUDIO_LOCAL_SETTINGS 0
#endif

static const struct device *const cdc_dev = DEVICE_DT_GET(DT_NODELABEL(esb_studio_cdc));

/* PC -> keyboard bytes waiting to be loaded into the ACK FIFO. */
RING_BUF_DECLARE(esb_studio_down_buf, 2048);
static K_SEM_DEFINE(esb_studio_down_sem, 0, K_SEM_MAX_LIMIT);
static uint8_t down_seq;

/* Keyboard -> PC fragments waiting for CDC TX. */
struct esb_studio_up_chunk {
    uint8_t len;
    /* Session generation at queue time (see studio_session_gen). */
    uint32_t gen;
    uint8_t data[ESB_HID_STUDIO_FRAG_MAX];
};

K_MSGQ_DEFINE(esb_studio_up_queue, sizeof(struct esb_studio_up_chunk), 16, 4);

/* ZMK Studio framing start-of-frame byte (FRAMING_SOF in the Studio
 * core). A framed stream always begins with it. */
#define ESB_HID_STUDIO_SOF_BYTE 0xAB

/* Session resync: fragments of a dead session can still be in flight
 * over ESB when the session flush runs; they land in the up-queue
 * afterwards and would be the first bytes the next client reads. A
 * lone trailing EOF (0xAD) is the common case, and strict framing
 * decoders abort the connection on a non-SOF first byte. So after
 * boot and after every session flush, the CDC out thread drops bytes
 * until the first SOF has been forwarded — the same idle-state
 * behaviour as the reference framing decoder. A live session is
 * unaffected: its stream starts with SOF by definition. */
static volatile bool studio_await_sof = true;

/* Session generation: bumped by every session flush and by every
 * session start, so chunks queued for a previous session can be told
 * apart from the current one's even when they reach the up-queue (or
 * are being written) after the flush's purge has already run. */
static volatile uint32_t studio_session_gen;

/* Session hygiene counters, reported (and reset) when the next
 * client connects, so the drops above stay observable on hardware:
 * uplink chunks dropped for a stale generation, and bytes dropped
 * because no client was connected to receive them. */
static volatile uint32_t up_stale_chunk_drops;
static volatile uint32_t up_unattended_byte_drops;
static volatile uint32_t down_unattended_byte_drops;

void esb_hid_studio_fwd_to_pc(const uint8_t *data, size_t len) {
    struct esb_studio_up_chunk chunk;

    if (len > sizeof(chunk.data)) {
        len = sizeof(chunk.data);
    }
    chunk.len = (uint8_t)len;
    chunk.gen = studio_session_gen;
    memcpy(chunk.data, data, len);

    if (k_msgq_put(&esb_studio_up_queue, &chunk, K_NO_WAIT) != 0) {
        LOG_WRN("Studio up-queue full, dropping fragment (%d bytes)", (int)len);
    }
}

/* Set by the link-event note: receiving a packet retired the ACK
 * FIFO head (prepare_ack_pdu_dpl pops it when preparing the next
 * ACK), so queueing one fresh hint is due. Cleared once a hint has
 * been written, which keeps at most one not-yet-delivered hint plus
 * the one currently at the FIFO head in flight; hints are stateless,
 * so an occasional duplicate or stale copy is harmless. Starts armed
 * so the first packet after boot can already carry a hint. */
static volatile bool hint_replenish_armed = true;

void esb_hid_studio_fwd_note_link_event(void) {
    hint_replenish_armed = true;
    k_sem_give(&esb_studio_down_sem);
}

/* Read the CDC DTR line. Returns false when the line state cannot be
 * read (driver without line-ctrl support); *connected is then unset. */
static bool esb_studio_cdc_dtr(bool *connected) {
    uint32_t dtr = 0;

    if (uart_line_ctrl_get(cdc_dev, UART_LINE_CTRL_DTR, &dtr) != 0) {
        return false;
    }
    *connected = dtr != 0;
    return true;
}

/* Is a Studio client attached to the CDC port? Web Serial asserts
 * DTR when the app opens the port. If the line state cannot be read,
 * assume connected: hints are cheap and the keyboard ignores them
 * when no session follows. */
static bool esb_studio_cdc_connected(void) {
    bool connected;

    if (!esb_studio_cdc_dtr(&connected)) {
        return true;
    }
    return connected;
}

/* ------------------------------------------------------------------ */
/* Request-ID gate                                                     */

/* A passive observer on the downlink (CDC in thread) registers the
 * request_id at the head of every framed Request the client sends;
 * the CDC out thread parses the head of every uplink message on the
 * fly and forwards a RequestResponse only when its echoed
 * request_id is in that outstanding set, consuming the entry as it
 * passes. A response produced for a previous session's request —
 * still in flight when the next session starts, a complete and
 * well-formed frame that no framing-level filter can tell apart —
 * names an ID the new session never registered (or has already had
 * answered), so it is swallowed whole, as is a second copy of a
 * legitimate response. Notifications (Response field 2) carry no
 * request_id and are forwarded whenever the stream itself is.
 *
 * Wire format, verified against the sources rather than assumed:
 * framing is SOF 0xAB / ESC 0xAC / EOF 0xAD with ESC + byte for a
 * data byte equal to a framing byte (zmk msg_framing, mirrored by
 * the Corne bare-metal studio_framing). Inside the frame sits a
 * protobuf zmk.studio.Response: field 1 (tag 0x0A) wraps a
 * RequestResponse whose first field is request_id (tag 0x08,
 * varint); field 2 (tag 0x12) wraps a Notification. A downlink
 * zmk.studio.Request likewise carries request_id as field 1, ahead
 * of the subsystem oneof (fields 3/4/5). Every encoder in this
 * ecosystem emits it first — the proto declares it field 1, nanopb
 * (ZMK keyboards) encodes in field order, and the Corne hand-rolled
 * writer emits it before the subsystem (resp_begin in its
 * studio.c) — and a proto3 sender that omits a zero request_id
 * instead shows its subsystem tag first, which the parsers below
 * treat as ID 0. A head that parses neither way is dropped as
 * unparseable rather than passed on faith.
 *
 * One ID-less shape is passed rather than dropped: a
 * RequestResponse whose first field is the meta field (tag 0x12
 * at that position). ZMK's core answers a request it cannot route
 * to any registered subsystem — a stock keyboard probed for a
 * custom subsystem it does not have, say — with a meta
 * simple_error, and handle_request in app/src/studio/rpc.c
 * returns that response before the request_id is patched in, so
 * it is built with the ID still zero and proto3 omits the field
 * on the wire entirely (verified against rpc.c and
 * zmk-studio-messages' studio.proto / meta.proto). No encoder
 * ever puts response data behind that field: a meta message
 * carries only an error condition or a no-response marker, and
 * clients already shrug at receiving one whose ID does not match
 * (MyKeebStudio logs the mismatch and carries on), so passing it
 * cannot poison a session the way a stale data response can. The
 * strict rule is unchanged for every data-carrying response: an
 * echoed ID that is not outstanding is still swallowed whole.
 *
 * Neither parser ever buffers a whole message (the receiver's RAM
 * is nearly full): the uplink gate holds only the raw bytes of the
 * current message head — SOF, the Response tag, the submessage
 * length varint, the request_id tag and varint, a few bytes in
 * practice — latches a pass/drop decision the moment the ID is
 * known, and streams or swallows the remainder until EOF.
 *
 * The outstanding table's lifetime belongs to the CDC in thread:
 * it reads DTR for every byte anyway, and on the
 * disconnected-to-connected transition it observes, it clears the
 * table (and resets the downlink observer) before the session's
 * first byte is observed. Registration happens only in that same
 * thread, so a clear is always ordered against registrations of
 * the session it ends — never against one it begins. The earlier
 * design keyed the table to the session generation and cleared it
 * lazily at the next register/consume after a bump; that raced,
 * because the in thread can register a new session's first request
 * before the loader thread has run the session-start bump, and the
 * response's consume then wiped the registration it was looking
 * for and dropped the response, hanging the session on its first
 * exchange. The loader's flushes therefore deliberately do not
 * touch the table: a posted flush can execute after a new session
 * has already started registering, and a keyboard reboot does not
 * end the CDC session — registrations stay valid for the client's
 * retries, while the dead boot's own responses are kept out by
 * the generation-stamped uplink chunk gates. When DTR cannot be
 * read, the fallback treats the port as always connected, no
 * transition is ever observed and the table is never cleared —
 * the same no-flush behaviour as the loader's edge detection;
 * leftover entries are bounded by the table size and evicted
 * oldest-first. */

#define ESB_HID_STUDIO_GATE_MAX_IDS 16
#define ESB_HID_STUDIO_GATE_HDR_MAX 32

/* Studio framing bytes (see the framing note above). SOF already
 * has ESB_HID_STUDIO_SOF_BYTE. */
#define ESB_HID_STUDIO_ESC_BYTE 0xAC
#define ESB_HID_STUDIO_EOF_BYTE 0xAD

/* Protobuf tags at the message heads parsed below. */
#define GATE_TAG_REQUEST_ID 0x08     /* field 1, varint (both directions) */
#define GATE_TAG_RESPONSE_RR 0x0A    /* Response field 1: RequestResponse */
#define GATE_TAG_RESPONSE_NOTIF 0x12 /* Response field 2: Notification */
#define GATE_TAG_RR_META 0x12        /* RequestResponse field 2: meta — the same
                                      * byte value as the Response-level
                                      * notification tag, one message deeper */

/* Gate hygiene counters, reported (and reset) with the rest of the
 * session hygiene counters at the next session start. */
static volatile uint32_t up_gate_msg_drops;
static volatile uint32_t up_gate_byte_drops;

static struct k_spinlock gate_table_lock;
static uint32_t gate_table_ids[ESB_HID_STUDIO_GATE_MAX_IDS];
static uint8_t gate_table_count;

/* Empty the outstanding table. Called only from the CDC in thread,
 * at the session transition it observes itself (see the gate note
 * above); consumes in the CDC out thread only ever remove entries,
 * so no clear can land between a registration and its response. */
static void gate_table_clear(void) {
    k_spinlock_key_t key = k_spin_lock(&gate_table_lock);

    gate_table_count = 0;
    k_spin_unlock(&gate_table_lock, key);
}

static void gate_register_id(uint32_t id) {
    k_spinlock_key_t key = k_spin_lock(&gate_table_lock);

    for (int i = 0; i < gate_table_count; i++) {
        if (gate_table_ids[i] == id) {
            k_spin_unlock(&gate_table_lock, key);
            return;
        }
    }
    if (gate_table_count == ESB_HID_STUDIO_GATE_MAX_IDS) {
        /* More requests in flight than the table holds: evict the
         * oldest registration. If its response ever arrives it is
         * dropped as unknown and the client recovers by retrying,
         * while the requests it is actively waiting for stay gated
         * correctly. */
        LOG_WRN("Studio request-id table full, evicting oldest id %u", gate_table_ids[0]);
        memmove(&gate_table_ids[0], &gate_table_ids[1],
                (ESB_HID_STUDIO_GATE_MAX_IDS - 1) * sizeof(gate_table_ids[0]));
        gate_table_count--;
    }
    gate_table_ids[gate_table_count++] = id;
    k_spin_unlock(&gate_table_lock, key);
}

/* Remove id from the outstanding set; returns true when it was
 * outstanding (and this response is therefore its first). */
static bool gate_consume_id(uint32_t id) {
    k_spinlock_key_t key = k_spin_lock(&gate_table_lock);
    bool found = false;

    for (int i = 0; i < gate_table_count; i++) {
        if (gate_table_ids[i] == id) {
            memmove(&gate_table_ids[i], &gate_table_ids[i + 1],
                    (gate_table_count - i - 1) * sizeof(gate_table_ids[0]));
            gate_table_count--;
            found = true;
            break;
        }
    }
    k_spin_unlock(&gate_table_lock, key);
    return found;
}

/* Downlink request observer (CDC in thread only): watches the bytes
 * on their way into the downlink ring and registers the request_id
 * at the head of each framed Request. Passive — it never alters,
 * delays or drops the stream itself. */
#if !ESB_STUDIO_LOCAL_SETTINGS
enum gate_down_state {
    GATE_DOWN_WAIT_SOF,
    GATE_DOWN_FIRST_TAG,
    GATE_DOWN_ID_VARINT,
    GATE_DOWN_IN_MSG,
};

static enum gate_down_state gate_down_state = GATE_DOWN_WAIT_SOF;
static bool gate_down_escaped;
static uint32_t gate_down_id;
static uint8_t gate_down_id_bytes;

static void gate_down_reset(void) {
    gate_down_state = GATE_DOWN_WAIT_SOF;
    gate_down_escaped = false;
}

static void gate_down_observe(uint8_t byte) {
    if (gate_down_escaped) {
        gate_down_escaped = false;
        /* byte is a literal payload byte: fall through. */
    } else if (byte == ESB_HID_STUDIO_SOF_BYTE) {
        /* A SOF always (re)starts a message head, even mid-message
         * (the framing layer's error recovery does the same). */
        gate_down_state = GATE_DOWN_FIRST_TAG;
        return;
    } else if (byte == ESB_HID_STUDIO_EOF_BYTE) {
        gate_down_state = GATE_DOWN_WAIT_SOF;
        return;
    } else if (byte == ESB_HID_STUDIO_ESC_BYTE && gate_down_state != GATE_DOWN_WAIT_SOF) {
        gate_down_escaped = true;
        return;
    } else if (gate_down_state == GATE_DOWN_WAIT_SOF) {
        return;
    }

    /* Payload byte. */
    switch (gate_down_state) {
    case GATE_DOWN_FIRST_TAG:
        if (byte == GATE_TAG_REQUEST_ID) {
            gate_down_id = 0;
            gate_down_id_bytes = 0;
            gate_down_state = GATE_DOWN_ID_VARINT;
        } else {
            /* First field is not request_id: with the field order
             * every client encoder emits, that is the proto3-omitted
             * zero ID — but only register 0 when the field really
             * is a Request subsystem (fields 3/4/5, all
             * length-delimited: tags 0x1A/0x22/0x2A). Any other head
             * is not a Request this observer understands. */
            if (byte == 0x1A || byte == 0x22 || byte == 0x2A) {
                gate_register_id(0);
            }
            gate_down_state = GATE_DOWN_IN_MSG;
        }
        break;
    case GATE_DOWN_ID_VARINT:
        gate_down_id |= (uint32_t)(byte & 0x7F) << (7 * gate_down_id_bytes);
        gate_down_id_bytes++;
        if ((byte & 0x80) == 0) {
            gate_register_id(gate_down_id);
            gate_down_state = GATE_DOWN_IN_MSG;
        } else if (gate_down_id_bytes >= 5) {
            /* Not a uint32 varint: not a parseable request head. */
            gate_down_state = GATE_DOWN_IN_MSG;
        }
        break;
    default:
        break;
    }
}

#endif /* !ESB_STUDIO_LOCAL_SETTINGS */

/* ------------------------------------------------------------------ */
/* Local subsystem: the receiver's own Dongle Settings                 */

#if ESB_STUDIO_LOCAL_SETTINGS

/* A diverted call's CallRequest must fit the capture buffer:
 * subsystem index field plus a payload of at most
 * ESB_STUDIO_LOCAL_PAYLOAD_MAX bytes (the Dongle Settings
 * requests are at most 5 bytes; the headroom is for protocol
 * growth). Bigger calls relay. */
#define ESB_STUDIO_LOCAL_PAYLOAD_MAX 72
#define ESB_STUDIO_LOCAL_CALL_MAX 80
/* Framed local response: the largest executor payload (160)
 * wrapped in CallResponse / custom / RequestResponse / Response
 * plus framing, with escape headroom. */
#define ESB_STUDIO_LOCAL_RESP_MAX 256
/* A captured list response longer than this is forwarded
 * unrewritten (the local entry is then missing for the session
 * until a shorter list response arrives). The buffer adds slack
 * for the appended entry and length-prefix growth. */
#define ESB_STUDIO_LIST_CAP_MAX 320
#define ESB_STUDIO_LIST_CAP_BUF (ESB_STUDIO_LIST_CAP_MAX + 64)
/* The held message head: SOF plus the request_id, subsystem tag
 * and length, custom tag and CallRequest length varints, raw as
 * received (framing escapes included). The worst legitimate
 * head is about 24 bytes; a head that outgrows the buffer is
 * spliced into the ring and relayed unclassified. */
#define ESB_STUDIO_PREFIX_MAX 40

/* Raw tag varints of the fields the classifier branches on:
 * (field << 3) | 2 for the length-delimited subsystem fields. */
#define TAP_TAG_REQUEST_ID 0x08 /* Request field 1, varint */
#define TAP_TAG_CUSTOM 802      /* Request field 100, length-delimited */
#define TAP_TAG_LIST 0x0A       /* custom field 1 (list) */
#define TAP_TAG_CALL 0x12       /* custom field 2 (call) */

/* One diverted custom.call request for the local subsystem: the
 * CallRequest's payload bytes (the subsystem's own request
 * message), with the Studio request_id it arrived under. */
struct esb_studio_local_call {
    uint32_t request_id;
    uint8_t len;
    uint8_t payload[ESB_STUDIO_LOCAL_PAYLOAD_MAX];
};

/* Local call mailbox (gate_table_lock: deposited by the CDC in
 * thread, taken by the ACK loader thread). */
static struct esb_studio_local_call local_call;
static bool local_call_ready;

/* List-rewrite state. The pending marker is written by the
 * downlink classifier (CDC in thread) and read by the uplink
 * gate (CDC out thread); the learned index is written by the
 * uplink gate and read by both — the same cross-context pattern
 * as the gate table's registrations, with the flush rules of
 * esb_studio_local_session_clear() below. */
static volatile bool list_pending_valid;
static volatile uint32_t list_pending_id;
static volatile bool local_index_valid;
static volatile uint8_t local_index;

/* List-response capture buffer (CDC out thread only). */
static uint8_t cap_buf[ESB_STUDIO_LIST_CAP_BUF];
static uint16_t cap_len;

/* Hygiene counters for the local subsystem, reported (and
 * reset) with the rest of the session hygiene counters when the
 * next client connects. */
static volatile uint32_t up_local_calls_diverted;
static volatile uint32_t up_local_list_rewrites;

/* Drop the local-subsystem session state: a queued call belongs
 * to the client that asked, and the pending list marker and the
 * learned index are re-learned from its next list exchange.
 * Called from the session flush paths (ACK loader thread); the
 * request-ID gate table is deliberately NOT part of this —
 * flushes never touch it. */
static void esb_studio_local_session_clear(void) {
    k_spinlock_key_t key = k_spin_lock(&gate_table_lock);

    local_call_ready = false;
    k_spin_unlock(&gate_table_lock, key);
    list_pending_valid = false;
    local_index_valid = false;
}

static bool tap_deposit_call(const struct esb_studio_local_call *call) {
    k_spinlock_key_t key = k_spin_lock(&gate_table_lock);
    bool deposited = false;

    if (!local_call_ready) {
        local_call = *call;
        local_call_ready = true;
        deposited = true;
    }
    k_spin_unlock(&gate_table_lock, key);
    return deposited;
}

static bool esb_studio_take_local_call(struct esb_studio_local_call *out) {
    k_spinlock_key_t key = k_spin_lock(&gate_table_lock);
    bool taken = false;

    if (local_call_ready) {
        *out = local_call;
        local_call_ready = false;
        taken = true;
    }
    k_spin_unlock(&gate_table_lock, key);
    return taken;
}

/* ------------------------------------------------------------------ */
/* Small protobuf buffer helpers (shared by the classifier's           */
/* CallRequest parse and the uplink list-response rewrite)             */

static bool buf_varint(const uint8_t *buf, size_t len, size_t *pos, uint64_t *out) {
    uint64_t v = 0;
    unsigned int shift = 0;

    while (*pos < len && shift < 70) {
        uint8_t b = buf[(*pos)++];

        v |= (uint64_t)(b & 0x7F) << shift;
        if ((b & 0x80) == 0) {
            *out = v;
            return true;
        }
        shift += 7;
    }
    return false;
}

static bool buf_skip(const uint8_t *buf, size_t len, size_t *pos, uint32_t wire) {
    uint64_t v;

    switch (wire) {
    case 0:
        return buf_varint(buf, len, pos, &v);
    case 1:
        if (len - *pos < 8) {
            return false;
        }
        *pos += 8;
        return true;
    case 2:
        if (!buf_varint(buf, len, pos, &v) || v > len - *pos) {
            return false;
        }
        *pos += (size_t)v;
        return true;
    case 5:
        if (len - *pos < 4) {
            return false;
        }
        *pos += 4;
        return true;
    default:
        return false;
    }
}

/* Length of the canonical varint encoding of v. */
static size_t buf_varint_len(uint64_t v) {
    size_t n = 1;

    while (v >= 0x80) {
        v >>= 7;
        n++;
    }
    return n;
}

static size_t buf_put_varint(uint8_t *out, uint64_t v) {
    size_t n = 0;

    do {
        uint8_t b = (uint8_t)(v & 0x7F);

        v >>= 7;
        if (v != 0) {
            b |= 0x80;
        }
        out[n++] = b;
    } while (v != 0);
    return n;
}

/* ------------------------------------------------------------------ */
/* Downlink request classifier (CDC in thread only)                    */
/*                                                                     */
/* The request observer above, extended. It registers the            */
/* request_id at the head of each framed Request with identical      */
/* semantics (explicit ID, or the proto3-omitted zero ID when the    */
/* head is a subsystem field other than custom — the custom tag's    */
/* first byte never registered 0, and neither does its full tag      */
/* here). On top of that it classifies the subsystem field:          */
/*                                                                     */
/*  - custom.list_custom_subsystems: relayed, but its request ID     */
/*    arms the pending-list marker the uplink rewrite waits for.     */
/*  - custom.call: the message head is held out of the downlink      */
/*    ring (in tap_prefix, raw as received) while the classifier     */
/*    decides, and the CallRequest bytes are captured unescaped.     */
/*    At EOF the capture is parsed: addressed to the local           */
/*    subsystem it is diverted (held bytes dropped, call             */
/*    deposited in the local mailbox); anything else is spliced      */
/*    back into the ring byte-identically (the framing layer         */
/*    escapes only SOF/ESC/EOF, so unescape-then-escape is the       */
/*    identity) and relayed as before. A capture that overflows      */
/*    its buffer is spliced at that point and the rest of the        */
/*    message relays live.                                           */
/*                                                                     */
/* The one structural difference from the plain observer: the        */
/* classifier runs BEFORE the byte enters the ring (it must be       */
/* able to keep held bytes out). Registration timing is              */
/* unaffected: a response can only return after the whole request    */
/* has been relayed and processed.                                   */

enum tap_state {
    TAP_WAIT_SOF,
    TAP_FIRST_TAG,  /* first field tag varint */
    TAP_ID_VARINT,  /* request_id varint */
    TAP_SUBSYS_TAG, /* subsystem field tag varint */
    TAP_SUBSYS_LEN, /* subsystem field length varint */
    TAP_CUSTOM_TAG, /* first tag inside the custom field */
    TAP_CALL_LEN,   /* CallRequest length varint */
    TAP_CAPTURE,    /* capturing a custom.call until EOF */
    TAP_IN_MSG,     /* classified: relay the rest */
};

static enum tap_state tap_state = TAP_WAIT_SOF;
static bool tap_escaped;
static uint32_t tap_id;
static uint64_t tap_varint;
static uint8_t tap_varint_bytes;
static uint32_t tap_tag;
static uint16_t tap_call_len;
static uint8_t tap_prefix[ESB_STUDIO_PREFIX_MAX];
static uint8_t tap_prefix_len;
static uint8_t tap_capture[ESB_STUDIO_LOCAL_CALL_MAX];
static uint8_t tap_capture_len;
static bool tap_capture_overflow;
static uint32_t tap_gen;

static void tap_reset(void) {
    tap_state = TAP_WAIT_SOF;
    tap_escaped = false;
    tap_prefix_len = 0;
    tap_capture_len = 0;
    tap_capture_overflow = false;
    tap_gen = studio_session_gen;
}

/* Put one byte into the downlink ring (classifier path). False
 * when the ring is full; the byte is lost, like the plain path's
 * drop. */
static bool tap_ring_put(uint8_t byte) {
    if (ring_buf_put(&esb_studio_down_buf, &byte, 1) < 1) {
        LOG_WRN("Studio down-buffer full, dropping CDC byte");
        return false;
    }
    return true;
}

/* Splice the held head prefix into the ring, raw as received. */
static bool tap_splice_prefix(void) {
    for (int i = 0; i < tap_prefix_len; i++) {
        if (!tap_ring_put(tap_prefix[i])) {
            tap_prefix_len = 0;
            return false;
        }
    }
    tap_prefix_len = 0;
    return true;
}

/* Splice the captured CallRequest bytes back into the ring,
 * escaped (byte-identical: see the classifier note above). */
static bool tap_splice_capture(void) {
    for (int i = 0; i < tap_capture_len; i++) {
        uint8_t b = tap_capture[i];

        if (b == ESB_HID_STUDIO_SOF_BYTE || b == ESB_HID_STUDIO_ESC_BYTE ||
            b == ESB_HID_STUDIO_EOF_BYTE) {
            if (!tap_ring_put(ESB_HID_STUDIO_ESC_BYTE)) {
                return false;
            }
        }
        if (!tap_ring_put(b)) {
            return false;
        }
    }
    tap_capture_len = 0;
    return true;
}

/* Classification resolved to "relay": the held prefix joins the
 * ring and the rest of the message streams live. Returns true
 * (bytes entered the ring: wake the loader). A ring-full splice
 * failure abandons the classification; the message is corrupt
 * either way — a byte of it never reached the ring. */
static bool tap_to_relay(void) {
    tap_state = TAP_IN_MSG;
    if (!tap_splice_prefix()) {
        tap_reset();
    }
    return true;
}

/* Append a raw byte to the held head prefix. Returns false when
 * the byte was simply held. On prefix overflow the held bytes
 * are spliced, this byte joins them in the ring and the message
 * relays unclassified (reported as true: wake the loader). */
static bool tap_prefix_push(uint8_t byte) {
    if (tap_prefix_len >= sizeof(tap_prefix)) {
        tap_to_relay();
        (void)tap_ring_put(byte);
        return true;
    }
    tap_prefix[tap_prefix_len++] = byte;
    return false;
}

/* One step of the classifier's varint accumulator. Returns
 * 0 = more bytes, 1 = complete, 2 = overlong (not a value this
 * protocol carries: the caller abandons the classification). */
static int tap_varint_step(uint8_t byte) {
    tap_varint |= (uint64_t)(byte & 0x7F) << (7 * tap_varint_bytes);
    tap_varint_bytes++;
    if ((byte & 0x80) == 0) {
        return 1;
    }
    return tap_varint_bytes >= 5 ? 2 : 0;
}

/* The subsystem field's tag is complete (tap_varint holds the
 * raw tag varint): branch on it. */
static bool tap_subsys_tag_done(void) {
    uint64_t tag = tap_varint;

    tap_tag = (uint32_t)tag;
    tap_varint = 0;
    tap_varint_bytes = 0;
    if ((tag & 7) != 2) {
        /* Not a length-delimited subsystem field: not a
         * head this classifier follows. */
        return tap_to_relay();
    }
    tap_state = TAP_SUBSYS_LEN;
    return false;
}

/* Parse the captured CallRequest region (the first tap_call_len
 * captured bytes): field 1 = subsystem_index, field 2 = payload.
 * True — and `out` filled — when the call addresses the local
 * subsystem with a payload that fits the mailbox. */
static bool tap_parse_call(struct esb_studio_local_call *out) {
    const uint8_t *buf = tap_capture;
    size_t len = tap_call_len;
    size_t pos = 0;
    bool have_index = false;
    uint64_t index = 0;
    const uint8_t *payload = NULL;
    size_t payload_len = 0;

    if (len > tap_capture_len || !local_index_valid) {
        return false;
    }
    while (pos < len) {
        uint64_t tag;

        if (!buf_varint(buf, len, &pos, &tag)) {
            return false;
        }
        uint32_t field = (uint32_t)(tag >> 3);
        uint32_t wire = (uint32_t)(tag & 7);

        if (field == 1 && wire == 0 && !have_index) {
            if (!buf_varint(buf, len, &pos, &index)) {
                return false;
            }
            have_index = true;
        } else if (field == 2 && wire == 2 && payload == NULL) {
            uint64_t plen;

            if (!buf_varint(buf, len, &pos, &plen) || plen > len - pos) {
                return false;
            }
            payload = buf + pos;
            payload_len = (size_t)plen;
            pos += (size_t)plen;
        } else if (!buf_skip(buf, len, &pos, wire)) {
            return false;
        }
    }
    if (!have_index || index != local_index || payload_len > ESB_STUDIO_LOCAL_PAYLOAD_MAX) {
        return false;
    }
    out->request_id = tap_id;
    out->len = (uint8_t)payload_len;
    if (payload_len > 0) {
        memcpy(out->payload, payload, payload_len);
    }
    return true;
}

/* EOF: finish the current message. Returns true when the
 * loader should wake: bytes entered the ring, or a local call
 * was diverted (whose bytes never enter the ring). */
static bool tap_eof(void) {
    if (tap_state != TAP_CAPTURE) {
        (void)tap_splice_prefix();
        if (!tap_ring_put(ESB_HID_STUDIO_EOF_BYTE)) {
            tap_reset();
            return false;
        }
        return true;
    }
    /* A captured custom.call ends here. Divert it when it is
     * ours and the mailbox is free; otherwise splice the
     * captured bytes back and relay the message whole. */
    struct esb_studio_local_call call;

    if (!tap_capture_overflow && tap_parse_call(&call) && tap_deposit_call(&call)) {
        tap_prefix_len = 0;
        tap_capture_len = 0;
        up_local_calls_diverted++;
        return true; /* the EOF is part of the diversion */
    }
    tap_splice_prefix();
    tap_splice_capture();
    (void)tap_ring_put(ESB_HID_STUDIO_EOF_BYTE);
    return true;
}

/* A payload (unescaped) byte of the current message. Returns
 * true when bytes entered the ring (wake the loader). */
static bool tap_payload(uint8_t byte) {
    int step;

    switch (tap_state) {
    case TAP_FIRST_TAG:
        if (tap_prefix_push(byte)) {
            return true;
        }
        step = tap_varint_step(byte);
        if (step == 0) {
            return false;
        }
        if (step == 2) {
            return tap_to_relay();
        }
        if (tap_varint == TAP_TAG_REQUEST_ID) {
            tap_varint = 0;
            tap_varint_bytes = 0;
            tap_state = TAP_ID_VARINT;
            return false;
        }
        /* First field is not request_id: with the field order
         * every client encoder emits, that is the
         * proto3-omitted zero ID — but only register 0 when
         * the field really is a Request subsystem (fields
         * 3/4/5, all length-delimited: tags 0x1A/0x22/0x2A).
         * The custom tag (802) is not among them, so a
         * subsystem-first custom request registers nothing,
         * exactly as the plain observer behaved. */
        tap_id = 0;
        if (tap_varint == 0x1A || tap_varint == 0x22 || tap_varint == 0x2A) {
            gate_register_id(0);
        }
        return tap_subsys_tag_done();
    case TAP_ID_VARINT:
        if (tap_prefix_push(byte)) {
            return true;
        }
        step = tap_varint_step(byte);
        if (step == 0) {
            return false;
        }
        if (step == 2) {
            return tap_to_relay();
        }
        tap_id = (uint32_t)tap_varint;
        gate_register_id(tap_id);
        tap_varint = 0;
        tap_varint_bytes = 0;
        tap_state = TAP_SUBSYS_TAG;
        return false;
    case TAP_SUBSYS_TAG:
        if (tap_prefix_push(byte)) {
            return true;
        }
        step = tap_varint_step(byte);
        if (step == 0) {
            return false;
        }
        if (step == 2) {
            return tap_to_relay();
        }
        return tap_subsys_tag_done();
    case TAP_SUBSYS_LEN:
        if (tap_prefix_push(byte)) {
            return true;
        }
        step = tap_varint_step(byte);
        if (step == 0) {
            return false;
        }
        if (step == 2 || tap_varint > 65535) {
            return tap_to_relay();
        }
        if (tap_tag == TAP_TAG_CUSTOM) {
            tap_varint = 0;
            tap_varint_bytes = 0;
            tap_state = TAP_CUSTOM_TAG;
            return false;
        }
        return tap_to_relay();
    case TAP_CUSTOM_TAG:
        if (tap_prefix_push(byte)) {
            return true;
        }
        step = tap_varint_step(byte);
        if (step == 0) {
            return false;
        }
        if (step == 2) {
            return tap_to_relay();
        }
        if (tap_varint == TAP_TAG_LIST) {
            /* A list request: relay it, but remember its
             * ID — its response gets the local entry
             * appended on the way back. */
            list_pending_id = tap_id;
            list_pending_valid = true;
            return tap_to_relay();
        }
        if (tap_varint == TAP_TAG_CALL) {
            tap_varint = 0;
            tap_varint_bytes = 0;
            tap_state = TAP_CALL_LEN;
            return false;
        }
        return tap_to_relay();
    case TAP_CALL_LEN:
        if (tap_prefix_push(byte)) {
            return true;
        }
        step = tap_varint_step(byte);
        if (step == 0) {
            return false;
        }
        if (step == 2 || tap_varint > 4096) {
            return tap_to_relay();
        }
        tap_call_len = (uint16_t)tap_varint;
        tap_capture_len = 0;
        tap_capture_overflow = false;
        tap_state = TAP_CAPTURE;
        return false;
    case TAP_CAPTURE:
        if (tap_capture_len >= ESB_STUDIO_LOCAL_CALL_MAX) {
            /* Too big to hold: put back what was captured
             * and relay the rest live, this byte included. */
            tap_splice_prefix();
            tap_splice_capture();
            tap_capture_overflow = true;
            tap_state = TAP_IN_MSG;
            (void)tap_ring_put(byte);
            return true;
        }
        tap_capture[tap_capture_len++] = byte;
        return false; /* captured: held out of the ring */
    default: /* TAP_IN_MSG */
        return tap_ring_put(byte);
    }
}

/* Feed one byte through the classifier. Returns true when the
 * loader should wake: the byte (or a splice it completed)
 * entered the downlink ring, or it completed the diversion of
 * a local-subsystem call. */
static bool tap_feed(uint8_t byte) {
    /* A flush purged the ring mid-message: the classification
     * (and its held bytes) belongs to the dead session. */
    if (tap_gen != studio_session_gen) {
        tap_reset();
    }

    if (tap_escaped) {
        tap_escaped = false;
        /* byte is a literal payload byte: fall through. */
    } else if (byte == ESB_HID_STUDIO_SOF_BYTE) {
        /* A SOF always (re)starts a message head, even
         * mid-message (the framing layer's error recovery
         * does the same). A held head or capture in progress
         * is abandoned: those bytes were never relayed, so
         * nothing partial reaches the keyboard, and the
         * partial call never executes. */
        tap_state = TAP_FIRST_TAG;
        tap_varint = 0;
        tap_varint_bytes = 0;
        tap_prefix_len = 0;
        tap_capture_len = 0;
        tap_capture_overflow = false;
        tap_id = 0;
        tap_gen = studio_session_gen;
        tap_prefix[tap_prefix_len++] = byte;
        return false;
    } else if (byte == ESB_HID_STUDIO_EOF_BYTE) {
        bool wake = tap_eof();

        tap_state = TAP_WAIT_SOF;
        return wake;
    } else if (byte == ESB_HID_STUDIO_ESC_BYTE && tap_state != TAP_WAIT_SOF) {
        tap_escaped = true;
        /* The ESC marker itself is framing: during a capture
         * it is held out with its literal; while the head is
         * held it belongs to the prefix; in relay state it
         * streams to the ring. */
        if (tap_state == TAP_CAPTURE) {
            return false;
        }
        if (tap_state == TAP_IN_MSG) {
            return tap_ring_put(byte);
        }
        return tap_prefix_push(byte);
    } else if (tap_state == TAP_WAIT_SOF) {
        return tap_ring_put(byte);
    }

    return tap_payload(byte);
}

#endif /* ESB_STUDIO_LOCAL_SETTINGS */

/* Uplink gate (CDC out thread only): parses each message head on
 * the fly and latches a pass/drop decision for the whole message.
 * While undecided, the head's raw bytes are held; a pass writes
 * them out and streams the rest, a drop swallows the rest until
 * EOF. The held bytes are raw wire bytes (ESC sequences included),
 * so a passed message is forwarded byte-identically. */
enum gate_up_state {
    GATE_UP_WAIT_SOF,
    GATE_UP_HDR_TAG,
    GATE_UP_HDR_RR_LEN,
    GATE_UP_HDR_ID_TAG,
    GATE_UP_HDR_ID_VAL,
    GATE_UP_PASS,
    GATE_UP_DROP,
    /* Capturing a list_custom_subsystems response whole so the
     * local subsystem's entry can be appended at EOF (only
     * entered with CONFIG_ZMK_ESB_HID_RX_STUDIO_SETTINGS). */
    GATE_UP_CAPTURE,
};

static enum gate_up_state gate_up_state = GATE_UP_WAIT_SOF;
static bool gate_up_escaped;
static uint8_t gate_up_hold[ESB_HID_STUDIO_GATE_HDR_MAX];
static uint8_t gate_up_hold_len;
static uint32_t gate_up_id;
static uint8_t gate_up_varint_bytes;
/* Generation the machine state belongs to; a chunk of a newer
 * generation resets the machine before its first byte is fed. */
static uint32_t gate_up_gen;

static void gate_up_reset(void) {
    gate_up_state = GATE_UP_WAIT_SOF;
    gate_up_escaped = false;
    gate_up_hold_len = 0;
    gate_up_gen = studio_session_gen;
#if ESB_STUDIO_LOCAL_SETTINGS
    /* A capture in progress belonged to the dead generation,
     * and so did the pending-list marker (the flush functions
     * clear it too; this covers the mid-chunk stale path). */
    cap_len = 0;
    list_pending_valid = false;
#endif
}

static void gate_up_decide_pass(void) {
    for (int i = 0; i < gate_up_hold_len; i++) {
        uart_poll_out(cdc_dev, gate_up_hold[i]);
    }
    gate_up_hold_len = 0;
    gate_up_state = GATE_UP_PASS;
}

static void gate_up_decide_drop(const char *why) {
    LOG_DBG("Studio uplink gate: dropping message (%s)", why);
    up_gate_msg_drops++;
    up_gate_byte_drops += gate_up_hold_len;
    gate_up_hold_len = 0;
    gate_up_state = GATE_UP_DROP;
}

#if ESB_STUDIO_LOCAL_SETTINGS
/* ------------------------------------------------------------------ */
/* Local subsystem: list-response capture and rewrite                  */
/*                                                                     */
/* When the response to a pending list_custom_subsystems request       */
/* passes the request-ID gate, it is captured whole (unescaped)        */
/* instead of streamed, and at EOF the surgery in                      */
/* list_response_rewrite() runs on it: append the local entry to       */
/* the keyboard's subsystem list (its own entries and indices do       */
/* not move), or synthesize a local-only list when the keyboard        */
/* answered with a meta error. A capture that overflows, and any       */
/* message the surgery does not recognize, is forwarded unchanged.     */

static void gate_up_emit(uint8_t byte) { uart_poll_out(cdc_dev, byte); }

static void gate_up_emit_escaped(uint8_t byte) {
    if (byte == ESB_HID_STUDIO_SOF_BYTE || byte == ESB_HID_STUDIO_ESC_BYTE ||
        byte == ESB_HID_STUDIO_EOF_BYTE) {
        gate_up_emit(ESB_HID_STUDIO_ESC_BYTE);
    }
    gate_up_emit(byte);
}

/* The response head matched the pending list request: stop
 * streaming and capture the message instead. The held head
 * bytes are unescaped into the capture buffer (the gate's ESC
 * pairing guarantees no dangling escape sits in the hold at a
 * decision point: the parser only advances on literal bytes,
 * which complete any pending pair). */
static void gate_up_begin_capture(void) {
    size_t n = 0;
    bool esc = false;

    for (int i = 1; i < gate_up_hold_len; i++) {
        uint8_t b = gate_up_hold[i];

        if (esc) {
            cap_buf[n++] = b;
            esc = false;
        } else if (b == ESB_HID_STUDIO_ESC_BYTE) {
            esc = true;
        } else {
            cap_buf[n++] = b;
        }
    }
    cap_len = (uint16_t)n;
    gate_up_hold_len = 0;
    gate_up_state = GATE_UP_CAPTURE;
}

/* Capture overflow: the response is longer than the capture
 * cap. Emit what was captured (escaped) and stream the rest —
 * the message is forwarded unchanged, only the local entry is
 * missing. `byte` is the payload byte that did not fit;
 * was_escaped says how it arrived, so its wire form can be
 * re-emitted exactly. */
static void gate_up_capture_overflow(uint8_t byte, bool was_escaped) {
    gate_up_emit(ESB_HID_STUDIO_SOF_BYTE);
    for (size_t i = 0; i < cap_len; i++) {
        gate_up_emit_escaped(cap_buf[i]);
    }
    cap_len = 0;
    list_pending_valid = false;
    gate_up_state = GATE_UP_PASS;
    if (was_escaped) {
        gate_up_emit(ESB_HID_STUDIO_ESC_BYTE);
    }
    gate_up_emit(byte);
}

/*
 * The list-response surgery on the captured message in cap_buf
 * (unescaped Response bytes). Returns the new message length
 * and sets *out_index on success; returns 0 to forward the
 * captured message unchanged.
 *
 * Append case: the subsystem list is a repeated field — the
 * custom content is a sequence of field-1 entries — so the
 * local entry {index = the keyboard's entry count, identifier}
 * is inserted at the end of the custom content, and the two
 * enclosing length prefixes (custom, RequestResponse) grow in
 * place: entry insertion plus up to one varint growth each,
 * applied from the last position to the first so earlier
 * offsets stay valid.
 *
 * Meta case: the keyboard's core could not route the custom
 * field at all. A list response holding only the local entry
 * (index 0) is synthesized, reusing the request_id field bytes
 * verbatim when the response carried them.
 */
static size_t list_response_rewrite(uint8_t *out_index) {
    uint8_t *buf = cap_buf;
    size_t len = cap_len;
    size_t cap = sizeof(cap_buf);
    size_t pos = 0;
    uint64_t tag, v;
    size_t rr_len_at = 0, cust_len_at = 0;
    uint64_t rr_len = 0, cust_len = 0;
    size_t cust_end = 0;
    size_t id_span_at = 0, id_span_len = 0;
    bool have_id = false, have_custom = false, have_meta = false;
    size_t entry_count = 0;
    size_t id_len;
    uint8_t entry[40];
    size_t entry_len = 0, entry_field_len;

    id_len = strlen(ESB_HID_SETTINGS_SUBSYSTEM_ID);
    if (id_len == 0 || id_len > 30) {
        return 0;
    }

    /* Response { field 1: RequestResponse } */
    if (!buf_varint(buf, len, &pos, &tag) || tag != 0x0A || !buf_varint(buf, len, &pos, &rr_len) ||
        rr_len > len - pos) {
        return 0;
    }
    rr_len_at = pos - buf_varint_len(rr_len);

    {
        size_t rr_end = pos + (size_t)rr_len;
        size_t p = pos;

        while (p < rr_end) {
            size_t field_at = p;
            uint32_t field, wire;

            if (!buf_varint(buf, rr_end, &p, &tag)) {
                return 0;
            }
            field = (uint32_t)(tag >> 3);
            wire = (uint32_t)(tag & 7);
            if (field == 1 && wire == 0) {
                if (!buf_varint(buf, rr_end, &p, &v)) {
                    return 0;
                }
                id_span_at = field_at;
                id_span_len = p - field_at;
                have_id = true;
            } else if (field == 2 && wire == 2) {
                uint64_t mlen;

                if (!buf_varint(buf, rr_end, &p, &mlen) || mlen > rr_end - p) {
                    return 0;
                }
                p += (size_t)mlen;
                have_meta = true;
            } else if (field == 100 && wire == 2) {
                size_t q;

                if (!buf_varint(buf, rr_end, &p, &cust_len) || cust_len > rr_end - p) {
                    return 0;
                }
                cust_len_at = p - buf_varint_len(cust_len);
                cust_end = p + (size_t)cust_len;
                /* The list is a repeated field: count the
                 * field-1 entries (each is one
                 * CustomSubsystemInfo) and validate their
                 * bounds. */
                q = p;
                while (q < cust_end) {
                    uint32_t cf, cw;

                    if (!buf_varint(buf, cust_end, &q, &tag)) {
                        return 0;
                    }
                    cf = (uint32_t)(tag >> 3);
                    cw = (uint32_t)(tag & 7);
                    if (cf == 1 && cw == 2) {
                        uint64_t elen;

                        if (!buf_varint(buf, cust_end, &q, &elen) || elen > cust_end - q) {
                            return 0;
                        }
                        q += (size_t)elen;
                        entry_count++;
                    } else if (!buf_skip(buf, cust_end, &q, cw)) {
                        return 0;
                    }
                }
                have_custom = true;
                p = cust_end;
            } else if (!buf_skip(buf, rr_end, &p, wire)) {
                return 0;
            }
        }
    }

    if (!have_custom && !have_meta) {
        return 0;
    }

    /* The local entry: CustomSubsystemInfo { index,
     * identifier } (canonical proto3: a zero index — the
     * meta case, or an empty keyboard list — is omitted). */
    if (have_custom && entry_count > 0) {
        entry[entry_len++] = 0x08;
        entry_len += buf_put_varint(entry + entry_len, entry_count);
    }
    entry[entry_len++] = 0x12;
    entry_len += buf_put_varint(entry + entry_len, id_len);
    memcpy(entry + entry_len, ESB_HID_SETTINGS_SUBSYSTEM_ID, id_len);
    entry_len += id_len;
    /* The entry as a list field: tag + length + content. */
    entry_field_len = 1 + buf_varint_len(entry_len) + entry_len;

    if (!have_custom) {
        /* Meta case: synthesize the local-only list
         * response. */
        size_t cust_content_len = entry_field_len;
        size_t cust_field_len = 2 + buf_varint_len(cust_content_len) + cust_content_len;
        size_t rr_new_len = id_span_len + cust_field_len;
        size_t total = 1 + buf_varint_len(rr_new_len) + rr_new_len;
        uint8_t out[96];
        size_t n = 0;

        if (total > sizeof(out)) {
            return 0;
        }
        out[n++] = 0x0A;
        n += buf_put_varint(out + n, rr_new_len);
        if (have_id) {
            memcpy(out + n, buf + id_span_at, id_span_len);
            n += id_span_len;
        }
        out[n++] = 0xA2;
        out[n++] = 0x06;
        n += buf_put_varint(out + n, cust_content_len);
        out[n++] = 0x0A;
        n += buf_put_varint(out + n, entry_len);
        memcpy(out + n, entry, entry_len);
        n += entry_len;
        memcpy(buf, out, n);
        *out_index = 0;
        return n;
    }

    {
        uint64_t cust_new = cust_len + entry_field_len;
        size_t dv1 = buf_varint_len(cust_new) - buf_varint_len(cust_len);
        uint64_t rr_new = rr_len + entry_field_len + dv1;
        size_t dv2 = buf_varint_len(rr_new) - buf_varint_len(rr_len);
        size_t growth = entry_field_len + dv1 + dv2;
        size_t at;

        if (len + growth > cap) {
            return 0;
        }
        /* 1: the entry at the end of the custom content. */
        memmove(buf + cust_end + entry_field_len, buf + cust_end, len - cust_end);
        at = cust_end;
        buf[at++] = 0x0A;
        at += buf_put_varint(buf + at, entry_len);
        memcpy(buf + at, entry, entry_len);
        len += entry_field_len;
        /* 2-3: update the length prefixes, last position
         * first so earlier offsets stay valid. The new
         * value is always written (it grew even when its
         * varint did not); the tail only shifts when the
         * varint itself grew. */
        if (dv1 > 0) {
            size_t from = cust_len_at + buf_varint_len(cust_len);

            memmove(buf + from + dv1, buf + from, len - from);
            len += dv1;
        }
        buf_put_varint(buf + cust_len_at, cust_new);
        if (dv2 > 0) {
            size_t from = rr_len_at + buf_varint_len(rr_len);

            memmove(buf + from + dv2, buf + from, len - from);
            len += dv2;
        }
        buf_put_varint(buf + rr_len_at, rr_new);
        *out_index = (uint8_t)entry_count;
        return len;
    }
}

/* EOF inside a capture: run the rewrite, then emit the message
 * (rewritten or original) framed. */
static void gate_up_capture_finish(void) {
    uint8_t index = 0;
    size_t new_len = list_response_rewrite(&index);
    size_t msg_len = new_len > 0 ? new_len : cap_len;

    if (new_len > 0) {
        local_index = index;
        local_index_valid = true;
        up_local_list_rewrites++;
    }
    list_pending_valid = false;
    gate_up_emit(ESB_HID_STUDIO_SOF_BYTE);
    for (size_t i = 0; i < msg_len; i++) {
        gate_up_emit_escaped(cap_buf[i]);
    }
    gate_up_emit(ESB_HID_STUDIO_EOF_BYTE);
    cap_len = 0;
}
#endif /* ESB_STUDIO_LOCAL_SETTINGS */

static void gate_up_feed(uint8_t byte) {
    if (gate_up_state == GATE_UP_WAIT_SOF) {
        if (byte != ESB_HID_STUDIO_SOF_BYTE) {
            /* Stale byte ahead of the next frame (post-flush junk
             * or inter-message noise): drop it. */
            return;
        }
        if (studio_await_sof) {
            studio_await_sof = false;
            LOG_INF("Studio uplink resynced (first SOF forwarded)");
        }
        gate_up_hold[0] = byte;
        gate_up_hold_len = 1;
        gate_up_escaped = false;
        gate_up_state = GATE_UP_HDR_TAG;
        return;
    }

    /* Inside a message: settle the framing role of this byte first.
     * An escaped byte is literal payload even when it equals a
     * framing byte. */
    bool payload = true;
#if ESB_STUDIO_LOCAL_SETTINGS
    bool was_escaped = gate_up_escaped;
#endif

    if (gate_up_escaped) {
        gate_up_escaped = false;
    } else if (byte == ESB_HID_STUDIO_ESC_BYTE) {
        gate_up_escaped = true;
        payload = false;
    } else if (byte == ESB_HID_STUDIO_SOF_BYTE) {
        /* Unescaped SOF mid-message: the sender aborted the frame
         * (the reference framing decoder drops to its error state
         * here). Restart the head parse with this SOF. A partial
         * head that was never decided is framing garbage and stays
         * unforwarded; count its held bytes as dropped. */
        if (gate_up_state >= GATE_UP_HDR_TAG && gate_up_state <= GATE_UP_HDR_ID_VAL) {
            up_gate_byte_drops += gate_up_hold_len;
        }
#if ESB_STUDIO_LOCAL_SETTINGS
        else if (gate_up_state == GATE_UP_CAPTURE) {
            /* An aborted list response: the capture dies
             * with the message. */
            up_gate_msg_drops++;
            up_gate_byte_drops += cap_len;
            cap_len = 0;
            list_pending_valid = false;
        }
#endif
        gate_up_hold[0] = byte;
        gate_up_hold_len = 1;
        gate_up_state = GATE_UP_HDR_TAG;
        return;
    } else if (byte == ESB_HID_STUDIO_EOF_BYTE) {
        if (gate_up_state == GATE_UP_PASS) {
            uart_poll_out(cdc_dev, byte);
        }
#if ESB_STUDIO_LOCAL_SETTINGS
        else if (gate_up_state == GATE_UP_CAPTURE) {
            gate_up_capture_finish();
        }
#endif
        else if (gate_up_state == GATE_UP_DROP) {
            up_gate_byte_drops++;
        } else {
            /* EOF inside an undecided head: a truncated message.
             * Nothing of it was forwarded; count it as dropped. */
            up_gate_msg_drops++;
            up_gate_byte_drops += gate_up_hold_len + 1;
        }
        gate_up_hold_len = 0;
        gate_up_state = GATE_UP_WAIT_SOF;
        return;
    }

    /* Ordinary byte (payload or ESC marker): route it by state. */
    if (gate_up_state == GATE_UP_PASS) {
        uart_poll_out(cdc_dev, byte);
    } else if (gate_up_state == GATE_UP_DROP) {
        up_gate_byte_drops++;
    }
#if ESB_STUDIO_LOCAL_SETTINGS
    else if (gate_up_state == GATE_UP_CAPTURE) {
        /* Capturing a list response: payload bytes are the
         * unescaped message; ESC markers are framing and are
         * not captured. */
        if (payload) {
            if (cap_len >= ESB_STUDIO_LIST_CAP_MAX) {
                gate_up_capture_overflow(byte, was_escaped);
            } else {
                cap_buf[cap_len++] = byte;
            }
        }
        return;
    }
#endif
    else {
        if (gate_up_hold_len >= sizeof(gate_up_hold)) {
            /* A head longer than any parseable request head: give
             * up on this message (this byte is swallowed too). */
            gate_up_decide_drop("overlong head");
            up_gate_byte_drops++;
            return;
        }
        gate_up_hold[gate_up_hold_len++] = byte;
    }

    if (!payload) {
        return;
    }

    /* Payload byte: advance the head parser while undecided. */
    switch (gate_up_state) {
    case GATE_UP_HDR_TAG:
        if (byte == GATE_TAG_RESPONSE_RR) {
            gate_up_varint_bytes = 0;
            gate_up_state = GATE_UP_HDR_RR_LEN;
        } else if (byte == GATE_TAG_RESPONSE_NOTIF) {
            /* Notifications carry no request_id: they pass whenever
             * the surrounding session gates let the stream through
             * at all. */
            gate_up_decide_pass();
        } else {
            gate_up_decide_drop("unknown Response head");
        }
        break;
    case GATE_UP_HDR_RR_LEN:
        gate_up_varint_bytes++;
        if ((byte & 0x80) == 0) {
            gate_up_state = GATE_UP_HDR_ID_TAG;
        } else if (gate_up_varint_bytes >= 5) {
            gate_up_decide_drop("overlong length varint");
        }
        break;
    case GATE_UP_HDR_ID_TAG:
        if (byte == GATE_TAG_REQUEST_ID) {
            gate_up_id = 0;
            gate_up_varint_bytes = 0;
            gate_up_state = GATE_UP_HDR_ID_VAL;
        } else if (gate_consume_id(0)) {
            /* request_id omitted (proto3 zero) and a request really
             * carried no ID in this session. */
#if ESB_STUDIO_LOCAL_SETTINGS
            if (list_pending_valid && list_pending_id == 0) {
                /* The pending list request carried ID 0:
                 * capture its response for the local-entry
                 * rewrite. */
                gate_up_begin_capture();
            } else {
                gate_up_decide_pass();
            }
#else
            gate_up_decide_pass();
#endif
        } else if (byte == GATE_TAG_RR_META) {
            /* First field of the RequestResponse is the meta field
             * and no ID-0 request is outstanding: this is the
             * ID-less meta error ZMK's core builds for a request it
             * could not route to any subsystem, which by
             * construction never carries an echoed ID (see the gate
             * note above). It holds only an error condition, so it
             * passes like a notification does; data responses keep
             * the strict outstanding-ID rule. */
            gate_up_decide_pass();
        } else {
            gate_up_decide_drop("response without request_id");
        }
        break;
    case GATE_UP_HDR_ID_VAL:
        gate_up_id |= (uint32_t)(byte & 0x7F) << (7 * gate_up_varint_bytes);
        gate_up_varint_bytes++;
        if ((byte & 0x80) == 0) {
            if (gate_consume_id(gate_up_id)) {
#if ESB_STUDIO_LOCAL_SETTINGS
                if (list_pending_valid && list_pending_id == gate_up_id) {
                    /* The pending list request's response:
                     * capture it for the local-entry
                     * rewrite. */
                    gate_up_begin_capture();
                } else {
                    gate_up_decide_pass();
                }
#else
                gate_up_decide_pass();
#endif
            } else {
                gate_up_decide_drop("unknown or already-answered request_id");
            }
        } else if (gate_up_varint_bytes >= 5) {
            gate_up_decide_drop("overlong request_id varint");
        }
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ */
/* Session flush                                                       */

/* Posted by esb_hid_studio_fwd_flush_session(); the purge itself runs
 * in the ACK loader thread (see the file header). */
static volatile bool flush_requested;

void esb_hid_studio_fwd_flush_session(void) {
    flush_requested = true;
    k_sem_give(&esb_studio_down_sem);
}

/* Drop everything held for the current session. Loader thread only.
 *
 * The radio half needs care: esb_flush_tx() only runs while the ESB
 * state machine is IDLE, but a listening PRX sits in ESB_STATE_PRX,
 * so the ACK payloads queued in the radio's TX FIFO are cleared by
 * suspending RX first and restarting it right after. The gap is
 * sub-millisecond; a frame lost in it is covered by the sender's
 * retries / the status heartbeat. If RX was not listening (link not
 * started yet), the FIFO is cleared while idle and starting RX stays
 * with the link retry loop, as before. */
static void esb_studio_do_flush(void) {
    ring_buf_reset(&esb_studio_down_buf);
    k_msgq_purge(&esb_studio_up_queue);
    studio_await_sof = true;
    /* Everything queued or in flight from before this point belongs
     * to the dead session; the generation bump lets the CDC out
     * thread drop it even if it surfaces after the purge. */
    studio_session_gen++;
    hint_replenish_armed = true;
#if ESB_STUDIO_LOCAL_SETTINGS
    /* Local-subsystem session state (queued call, pending list
     * marker, learned index) dies with the session; the
     * request-ID gate table deliberately does not. */
    esb_studio_local_session_clear();
#endif

    int err = esb_stop_rx();

    if (err == 0) {
        err = esb_flush_tx();
        if (err) {
            LOG_WRN("Studio flush: esb_flush_tx failed: %d", err);
        }
        err = esb_start_rx();
        if (err) {
            LOG_ERR("Studio flush: esb_start_rx failed: %d", err);
        }
    } else if (err == -EALREADY) {
        err = esb_flush_tx();
        if (err) {
            LOG_WRN("Studio flush: esb_flush_tx failed: %d", err);
        }
    } else {
        LOG_DBG("Studio flush: radio untouched (esb_stop_rx: %d)", err);
    }

    LOG_INF("Studio session flushed");
}

/* Uplink-only flush for a session start (DTR rise): purge whatever
 * the previous session left in the up-queue, re-arm the resync and
 * bump the generation, but leave the downlink ring and the radio
 * alone — the new client may already be sending, and its bytes are
 * the new session's own. Loader thread only. */
static void esb_studio_do_uplink_flush(void) {
    k_msgq_purge(&esb_studio_up_queue);
    studio_await_sof = true;
    studio_session_gen++;
#if ESB_STUDIO_LOCAL_SETTINGS
    esb_studio_local_session_clear();
#endif

    LOG_INF("Studio uplink flushed (new session)");
}

/* Report the session hygiene counters accumulated since the last
 * session start, then reset them. Loader thread only. */
static void esb_studio_report_hygiene(void) {
#if ESB_STUDIO_LOCAL_SETTINGS
    if (up_local_calls_diverted != 0 || up_local_list_rewrites != 0) {
        LOG_INF("Studio local subsystem: %u call(s) answered locally, %u list response(s) "
                "rewritten",
                up_local_calls_diverted, up_local_list_rewrites);
        up_local_calls_diverted = 0;
        up_local_list_rewrites = 0;
    }
#endif
    if (up_stale_chunk_drops == 0 && up_unattended_byte_drops == 0 &&
        down_unattended_byte_drops == 0 && up_gate_msg_drops == 0) {
        return;
    }
    LOG_INF("Studio session hygiene: dropped %u stale uplink chunk(s), %u uplink byte(s) "
            "and %u downlink byte(s) while no client was connected; "
            "request-id gate dropped %u message(s), %u byte(s)",
            up_stale_chunk_drops, up_unattended_byte_drops, down_unattended_byte_drops,
            up_gate_msg_drops, up_gate_byte_drops);
    up_stale_chunk_drops = 0;
    up_unattended_byte_drops = 0;
    down_unattended_byte_drops = 0;
    up_gate_msg_drops = 0;
    up_gate_byte_drops = 0;
}

/* Watch the CDC client's DTR edges: flush when a readable DTR drops
 * from connected to not-connected, and start each new session from a
 * clean uplink state when it rises. The unreadable case (fallback:
 * assume connected) never flushes, it has no edge to detect. */
static bool dtr_sample_valid;
static bool dtr_was_connected;

static void esb_studio_check_dtr_edges(void) {
    bool connected;

    if (!esb_studio_cdc_dtr(&connected)) {
        return;
    }
    if (dtr_sample_valid && dtr_was_connected && !connected) {
        LOG_INF("Studio client disconnected (DTR drop)");
        esb_studio_do_flush();
    } else if (dtr_sample_valid && !dtr_was_connected && connected) {
        LOG_INF("Studio client connected (DTR rise)");
        esb_studio_report_hygiene();
        esb_studio_do_uplink_flush();
    }
    dtr_sample_valid = true;
    dtr_was_connected = connected;
}

static void esb_studio_maybe_load_hint(void) {
    if (!hint_replenish_armed || !esb_studio_cdc_connected()) {
        return;
    }

    uint8_t flags = ESB_HID_STUDIO_HINT_CONNECTED;
    if (ring_buf_size_get(&esb_studio_down_buf) > 0) {
        flags |= ESB_HID_STUDIO_HINT_DOWNLINK_PENDING;
    }

    struct esb_payload payload = {
        .length = ESB_HID_FRAME_HDR_LEN + 1,
        .pipe = esb_hid_rx_studio_pipe(),
        .noack = 0,
    };
    payload.data[0] = ESB_HID_TYPE_STUDIO_HINT;
    payload.data[1] = down_seq++;
    payload.data[ESB_HID_FRAME_HDR_LEN] = flags;

    if (esb_write_payload(&payload) == 0) {
        hint_replenish_armed = false;
    }
    /* On -ENOMEM (ACK FIFO full) stay armed and retry on the next
     * link event / timeout, when a slot may have freed up. */
}

/* Load queued downlink bytes into the ESB ACK payload FIFO. The FIFO
 * holds only a few payloads, so this runs whenever new CDC data
 * arrives and whenever a link packet was received (which means one
 * ACK payload was just consumed and a slot may be free again).
 * Real fragments always take priority over the session hint. */
#if ESB_STUDIO_LOCAL_SETTINGS
/* ------------------------------------------------------------------ */
/* Local subsystem: response building and execution (loader thread)    */

/*
 * Build the framed wire bytes of a CallResponse for a local
 * call: Response { RequestResponse { request_id, custom {
 * field 2: CallResponse { subsystem_index, payload } } } },
 * SOF/EOF/ESC framed with the Studio framing rules (only
 * SOF/ESC/EOF are escaped). Returns the framed length, or 0
 * when it does not fit `cap`.
 */
static size_t esb_studio_build_call_response(uint32_t request_id, uint8_t subsystem_index,
                                             const uint8_t *payload, size_t payload_len,
                                             uint8_t *out, size_t cap) {
    /* CallResponse { 1: subsystem_index, 2: payload }, carried
     * as field 2 (call) of a zmk.custom.Response, which is the
     * custom field (100) of a RequestResponse { 1:
     * request_id, 100: custom }, carried as field 1 of a
     * Response. */
    size_t cr_len = 2 + buf_varint_len(subsystem_index) + buf_varint_len(payload_len) + payload_len;
    size_t cust_len = 1 + buf_varint_len(cr_len) + cr_len;
    size_t rr_len = 1 + buf_varint_len(request_id) + 2 + buf_varint_len(cust_len) + cust_len;
    size_t n = 0;
    size_t esc_count = 0;
    size_t framed_len, w;

    if (1 + buf_varint_len(rr_len) + rr_len > cap) {
        return 0;
    }
    out[n++] = 0x0A;
    n += buf_put_varint(out + n, rr_len);
    out[n++] = 0x08;
    n += buf_put_varint(out + n, request_id);
    out[n++] = 0xA2;
    out[n++] = 0x06;
    n += buf_put_varint(out + n, cust_len);
    out[n++] = 0x12;
    n += buf_put_varint(out + n, cr_len);
    out[n++] = 0x08;
    n += buf_put_varint(out + n, subsystem_index);
    out[n++] = 0x12;
    n += buf_put_varint(out + n, payload_len);
    memcpy(out + n, payload, payload_len);
    n += payload_len;

    /* Frame in place, expanding backwards: SOF, the raw
     * message with SOF/ESC/EOF escaped, EOF. A raw byte's
     * framed position is never below its raw position + 1,
     * so the backward pass cannot clobber unread bytes. */
    for (size_t i = 0; i < n; i++) {
        if (out[i] == ESB_HID_STUDIO_SOF_BYTE || out[i] == ESB_HID_STUDIO_ESC_BYTE ||
            out[i] == ESB_HID_STUDIO_EOF_BYTE) {
            esc_count++;
        }
    }
    framed_len = n + esc_count + 2;
    if (framed_len > cap) {
        return 0;
    }
    w = framed_len;
    out[--w] = ESB_HID_STUDIO_EOF_BYTE;
    for (size_t i = n; i-- > 0;) {
        uint8_t b = out[i];

        out[--w] = b;
        if (b == ESB_HID_STUDIO_SOF_BYTE || b == ESB_HID_STUDIO_ESC_BYTE ||
            b == ESB_HID_STUDIO_EOF_BYTE) {
            out[--w] = ESB_HID_STUDIO_ESC_BYTE;
        }
    }
    out[--w] = ESB_HID_STUDIO_SOF_BYTE;
    return framed_len;
}

/* The executor's ops, over the receiver's public API (the same
 * entry points the receiver UI uses, so the registry and the
 * pairing state machine stay single-owned by esb_hid_rx.c). */
static void esb_studio_settings_snapshot(void *ctx, int64_t now_ms,
                                         struct esb_hid_settings_state *out) {
    struct esb_hid_pairing_status pairing;

    ARG_UNUSED(ctx);
    ARG_UNUSED(now_ms);

    memset(out, 0, sizeof(*out));
    out->active_slot = esb_hid_rx_get_active_slot();
    if (esb_hid_pairing_get_status(&pairing) == 0) {
        /* The window counts as open while it can still take a
         * candidate (DONE is a completed pairing, IDLE is
         * closed). */
        out->pairing_window_open = pairing.state == ESB_HID_PAIRING_SEARCHING ||
                                   pairing.state == ESB_HID_PAIRING_CANDIDATE ||
                                   pairing.state == ESB_HID_PAIRING_ASSIGNING;
    }
    for (int i = 0; i < ESB_HID_SLOT_COUNT; i++) {
        struct esb_hid_slot_info info;

        if (esb_hid_rx_get_slot_info(i, &info) != 0) {
            continue;
        }
        out->slots[i].used = info.used;
        if (info.used) {
            /* The stored registry name (get_slot_info falls
             * back to the live broadcast name when the stored
             * name is empty). An unused slot reports no name:
             * there is no registered keyboard to name. */
            strncpy(out->slots[i].name, info.name, ESB_HID_NAME_MAX);
            out->slots[i].name[ESB_HID_NAME_MAX] = '\0';
            /* link_up is "heard within the slot's effective
             * link-lost timeout", the same judgement the
             * receiver UI shows. */
            out->slots[i].connected = info.link_up;
        }
    }
}

static int esb_studio_settings_set_active(void *ctx, uint8_t slot) {
    ARG_UNUSED(ctx);
    /* -EINVAL for an out-of-range or unused slot; the switch
     * itself keeps the release / flush / re-inject contract. */
    return esb_hid_rx_set_active_slot(slot);
}

static int esb_studio_settings_delete_slot(void *ctx, uint8_t slot) {
    struct esb_hid_slot_info info;

    ARG_UNUSED(ctx);
    /* The module's delete clears an already-empty slot
     * silently; the Dongle Settings contract (and the dongle
     * firmware) reject an unused slot with a status instead,
     * so check first. */
    if (esb_hid_rx_get_slot_info(slot, &info) != 0 || !info.used) {
        return -EINVAL;
    }
    return esb_hid_rx_delete_slot(slot);
}

static int esb_studio_settings_open_pairing_window(void *ctx, int64_t now_ms) {
    struct esb_hid_pairing_status pairing;

    ARG_UNUSED(ctx);
    ARG_UNUSED(now_ms);

    if (esb_hid_pairing_get_status(&pairing) == 0 &&
        (pairing.state == ESB_HID_PAIRING_SEARCHING ||
         pairing.state == ESB_HID_PAIRING_CANDIDATE ||
         pairing.state == ESB_HID_PAIRING_ASSIGNING)) {
        /* A window is already live: keep it (the contract
         * allows either behaviour), and the returned state
         * reports it open. */
        return 0;
    }
    /* The boot window's targeting rule: the first free slot. */
    for (int i = 0; i < ESB_HID_SLOT_COUNT; i++) {
        struct esb_hid_slot_info info;

        if (esb_hid_rx_get_slot_info(i, &info) == 0 && !info.used) {
            int err = esb_hid_pairing_open(i);

            /* Lost a race with the on-device UI: a window
             * is open either way. */
            return err == -EBUSY ? 0 : err;
        }
    }
    return -ENOSPC;
}

static const struct esb_hid_settings_ops esb_studio_settings_ops = {
    .snapshot = esb_studio_settings_snapshot,
    .set_active = esb_studio_settings_set_active,
    .delete_slot = esb_studio_settings_delete_slot,
    .open_pairing_window = esb_studio_settings_open_pairing_window,
};

/* Response scratch (ACK loader thread only): the executor
 * payload and its framed CallResponse form. */
static uint8_t local_resp_payload[ESB_HID_SETTINGS_RESPONSE_MAX];
static uint8_t local_resp_framed[ESB_STUDIO_LOCAL_RESP_MAX];

/* Execute at most one diverted local call. Runs in the ACK
 * loader thread — the thread that also executes the session
 * flushes — so a flush the command itself posts can be settled
 * deterministically below. */
static void esb_studio_local_service(void) {
    struct esb_studio_local_call call;
    uint8_t index;
    size_t payload_len, framed_len;

    if (!esb_studio_take_local_call(&call)) {
        return;
    }
    if (!local_index_valid) {
        /* A call can only have been diverted after the index
         * was learned; reaching this means the session state
         * changed under the call. */
        LOG_ERR("Studio local subsystem: local index unknown at answer time (request %u)",
                call.request_id);
        return;
    }
    index = local_index;
    payload_len = esb_hid_settings_execute(&esb_studio_settings_ops, call.payload, call.len,
                                           k_uptime_get(), local_resp_payload,
                                           sizeof(local_resp_payload));
    if (payload_len == 0) {
        LOG_ERR("Studio local subsystem: executor produced no response for request %u",
                call.request_id);
        return;
    }
    if (flush_requested) {
        /* The command itself (a slot switch, or deleting the
         * active slot) posted a session flush. Settle it
         * BEFORE answering: the flush purges the up-queue and
         * bumps the generation, so an answer queued ahead of
         * it would die as stale; answered after it, the
         * response is stamped with the new generation and
         * becomes its first message. The request-ID gate
         * table is not touched by flushes, so the answer
         * still consumes this call's registration. (The
         * flush also clears the local session state; the
         * call and its index were copied out above.) */
        flush_requested = false;
        esb_studio_do_flush();
    }
    framed_len = esb_studio_build_call_response(call.request_id, index, local_resp_payload,
                                                payload_len, local_resp_framed,
                                                sizeof(local_resp_framed));
    if (framed_len == 0) {
        LOG_ERR("Studio local subsystem: response for request %u does not fit", call.request_id);
        return;
    }
    /* Enqueue through the normal uplink path, in
     * fragment-sized chunks stamped with the current
     * generation, so the CDC out thread runs the answer
     * through the same session and request-ID gates as a
     * keyboard response. */
    for (size_t off = 0; off < framed_len; off += ESB_HID_STUDIO_FRAG_MAX) {
        size_t n = framed_len - off;

        if (n > ESB_HID_STUDIO_FRAG_MAX) {
            n = ESB_HID_STUDIO_FRAG_MAX;
        }
        esb_hid_studio_fwd_to_pc(local_resp_framed + off, n);
    }
    LOG_INF("Studio local subsystem: answered local call (request %u, %u-byte response)",
            call.request_id, (unsigned int)framed_len);
}
#endif /* ESB_STUDIO_LOCAL_SETTINGS */

static void esb_studio_ack_loader_thread(void) {
    uint8_t *claim_buf;

    while (1) {
        k_sem_take(&esb_studio_down_sem, K_MSEC(100));

        /* Generation at the start of this pass: if a flush runs
         * below (posted, or a DTR edge), bytes claimed in this pass
         * straddle the flush boundary and must not be loaded. */
        uint32_t pass_gen = studio_session_gen;

        if (flush_requested) {
            flush_requested = false;
            esb_studio_do_flush();
        }
        esb_studio_check_dtr_edges();

#if ESB_STUDIO_LOCAL_SETTINGS
        /* Answer a diverted Dongle Settings call, if one is
         * waiting. After the flush handling above, so a call
         * deposited for a session a flush just ended is already
         * cleared and never answered into the new session. */
        esb_studio_local_service();
#endif

        bool fifo_full = false;

        while (ring_buf_size_get(&esb_studio_down_buf) > 0) {
            uint32_t claim_len = ring_buf_get_claim(&esb_studio_down_buf, &claim_buf,
                                                    ESB_HID_STUDIO_FRAG_MAX);

            if (claim_len == 0) {
                break;
            }

            if (studio_session_gen != pass_gen) {
                /* A flush ran in this pass and reset the ring, so
                 * this claim is void; leave the bytes for the next
                 * pass rather than load pre-flush bytes into the
                 * ACK FIFO. */
                ring_buf_get_finish(&esb_studio_down_buf, 0);
                LOG_WRN("Studio downlink load deferred across a session flush");
                break;
            }

            struct esb_payload payload = {
                .length = (uint8_t)(claim_len + ESB_HID_FRAME_HDR_LEN),
                .pipe = esb_hid_rx_studio_pipe(),
                .noack = 0,
            };
            payload.data[0] = ESB_HID_TYPE_STUDIO;
            payload.data[1] = down_seq;
            memcpy(&payload.data[ESB_HID_FRAME_HDR_LEN], claim_buf, claim_len);

            int err = esb_write_payload(&payload);

            if (err) {
                /* ACK FIFO full: keep the claim (commit 0) and wait
                 * for the next link event / timeout to retry. */
                ring_buf_get_finish(&esb_studio_down_buf, 0);
                LOG_DBG("ACK payload load deferred: %d", err);
                fifo_full = true;
                break;
            }

            ring_buf_get_finish(&esb_studio_down_buf, claim_len);
            down_seq++;
        }

        /* No fragment left the loader in this pass and the FIFO has
         * room: top up the session hint instead. If fragments are
         * still buffered, the keyboard learns about the downlink from
         * the fragments themselves once they are loaded. */
        if (!fifo_full && ring_buf_size_get(&esb_studio_down_buf) == 0) {
            esb_studio_maybe_load_hint();
        }
    }
}

K_THREAD_DEFINE(esb_hid_studio_ack_loader_thread, 1024, esb_studio_ack_loader_thread, NULL, NULL,
                NULL, K_PRIO_PREEMPT(8), 0, 0);

static void esb_studio_cdc_in_thread(void) {
    /* This thread's own view of the client connection. The
     * request-ID gate table is cleared on the rising transition
     * observed here — in the only thread that registers into it —
     * so the clear is ordered before the new session's first
     * registration by construction (see the gate note above). */
    bool session_open = false;

    while (1) {
        uint8_t byte;

        if (uart_poll_in(cdc_dev, &byte) < 0) {
            k_sleep(K_MSEC(1));
            continue;
        }

        bool connected;
        bool dtr_readable = esb_studio_cdc_dtr(&connected);

        if (dtr_readable && !connected) {
            /* No client session: this byte is the tail of a dead
             * session draining out of the CDC RX buffer late. It
             * must not enter the downlink ring, where it would head
             * the next session's request stream. */
            down_unattended_byte_drops++;
            session_open = false;
#if ESB_STUDIO_LOCAL_SETTINGS
            tap_reset();
#else
            gate_down_reset();
#endif
            continue;
        }

        if (dtr_readable && !session_open) {
            /* First byte of a new session as this thread sees it:
             * start the gate table and the downlink observer from
             * empty, before this byte is observed. When DTR cannot
             * be read, the fallback treats the port as always
             * connected and this never runs — no transition is
             * observable, exactly as for the loader's edge
             * detection. */
            gate_table_clear();
#if ESB_STUDIO_LOCAL_SETTINGS
            tap_reset();
#else
            gate_down_reset();
#endif
            session_open = true;
        }

#if ESB_STUDIO_LOCAL_SETTINGS
        /* The classifier decides per byte whether it enters the
         * ring (and registers the request_id on the way), is
         * held for classification, or completes a diverted
         * local call; it reports whether the loader should
         * wake. */
        if (tap_feed(byte)) {
            k_sem_give(&esb_studio_down_sem);
        }
#else
        if (ring_buf_put(&esb_studio_down_buf, &byte, 1) < 1) {
            LOG_WRN("Studio down-buffer full, dropping CDC byte");
            continue;
        }
        /* The byte is on its way to the keyboard: let the gate
         * observer note the request_id if this is a request head. */
        gate_down_observe(byte);
        k_sem_give(&esb_studio_down_sem);
#endif
    }
}

K_THREAD_DEFINE(esb_hid_studio_cdc_in_thread, 768, esb_studio_cdc_in_thread, NULL, NULL, NULL,
                K_PRIO_PREEMPT(8), 0, 0);

static void esb_studio_cdc_out_thread(void) {
    struct esb_studio_up_chunk chunk;

    while (1) {
        k_msgq_get(&esb_studio_up_queue, &chunk, K_FOREVER);

        if (chunk.gen != studio_session_gen) {
            /* Queued for a session that has since been flushed (the
             * fragment was in flight over ESB while the purge ran,
             * or the queue was purged around it): it belongs to a
             * dead session and must never head a new one. */
            up_stale_chunk_drops++;
            continue;
        }

        if (!esb_studio_cdc_connected()) {
            /* No client: bytes written now would wait in the CDC TX
             * buffer and be delivered at the head of the NEXT
             * session, poisoning it — one stale getDeviceInfo
             * response is enough for an instant request-ID mismatch.
             * Drop them instead; a client re-issues its requests
             * when it connects. */
            up_unattended_byte_drops += chunk.len;
            continue;
        }

        if (chunk.gen != gate_up_gen) {
            /* First chunk of a new session generation: any message
             * the gate was in the middle of belonged to the dead
             * session. */
            gate_up_reset();
        }

        for (int i = 0; i < chunk.len; i++) {
            if (chunk.gen != studio_session_gen) {
                /* A flush ran while this chunk was being written:
                 * stop rather than finish a dead session's message
                 * into the next one. */
                up_stale_chunk_drops++;
                gate_up_reset();
                break;
            }
            gate_up_feed(chunk.data[i]);
        }
    }
}

K_THREAD_DEFINE(esb_hid_studio_cdc_out_thread, 768, esb_studio_cdc_out_thread, NULL, NULL, NULL,
                K_PRIO_PREEMPT(8), 0, 0);

static int esb_hid_studio_rx_init(void) {
    if (!device_is_ready(cdc_dev)) {
        LOG_ERR("Studio CDC device not ready");
        return -ENODEV;
    }
    LOG_INF("Studio over ESB forwarder ready (CDC %s)", cdc_dev->name);
    return 0;
}

SYS_INIT(esb_hid_studio_rx_init, APPLICATION, 97);

#else /* DT_NODE_EXISTS(DT_NODELABEL(esb_studio_cdc)) */

/* Shield did not provide the CDC node: keep the rx.c call sites
 * linkable, forwarding is simply inert. */
void esb_hid_studio_fwd_to_pc(const uint8_t *data, size_t len) {
    ARG_UNUSED(data);
    ARG_UNUSED(len);
}

void esb_hid_studio_fwd_note_link_event(void) {}

void esb_hid_studio_fwd_flush_session(void) {}

#endif
