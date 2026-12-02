/*
 * Dongle Settings payload codec + executor. See
 * esb_hid_dongle_settings.h for the contract. Encoding is
 * canonical proto3: zero-valued scalars are omitted (the Studio
 * decoder defaults them), fields are written in field-number
 * order. Ported from the dongle-rx firmware; the byte format is
 * identical.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "esb_hid_dongle_settings.h"

#include <string.h>

#include <errno.h>

/* ------------------------------------------------------------------ */
/* protobuf writer (bounded, overflow-flagged)                         */

struct pb_writer {
    uint8_t *buf;
    size_t cap;
    size_t len;
    bool ok;
};

static void pb_byte(struct pb_writer *w, uint8_t b) {
    if (w->len >= w->cap) {
        w->ok = false;
        return;
    }
    w->buf[w->len++] = b;
}

static void pb_varint(struct pb_writer *w, uint64_t v) {
    do {
        uint8_t b = (uint8_t)(v & 0x7F);

        v >>= 7;
        if (v != 0) {
            b |= 0x80;
        }
        pb_byte(w, b);
    } while (v != 0);
}

static void pb_tag(struct pb_writer *w, uint32_t field, uint32_t wire) {
    pb_varint(w, ((uint64_t)field << 3) | wire);
}

static void pb_field_varint(struct pb_writer *w, uint32_t field, uint64_t v) {
    pb_tag(w, field, 0);
    pb_varint(w, v);
}

static void pb_field_sint32(struct pb_writer *w, uint32_t field, int32_t v) {
    /* zigzag: (n << 1) ^ (n >> 31) */
    pb_field_varint(w, field, (uint64_t)(uint32_t)((v << 1) ^ (v >> 31)));
}

static void pb_field_bytes(struct pb_writer *w, uint32_t field, const uint8_t *data, size_t len) {
    pb_tag(w, field, 2);
    pb_varint(w, len);
    for (size_t i = 0; i < len; i++) {
        pb_byte(w, data[i]);
    }
}

/* ------------------------------------------------------------------ */
/* protobuf reader                                                     */

struct pb_reader {
    const uint8_t *buf;
    size_t len;
    size_t pos;
};

static bool pb_read_varint(struct pb_reader *r, uint64_t *out) {
    uint64_t v = 0;
    unsigned int shift = 0;

    while (r->pos < r->len && shift < 70) {
        uint8_t b = r->buf[r->pos++];

        v |= (uint64_t)(b & 0x7F) << shift;
        if ((b & 0x80) == 0) {
            *out = v;
            return true;
        }
        shift += 7;
    }
    return false;
}

static bool pb_read_tag(struct pb_reader *r, uint32_t *field, uint32_t *wire) {
    uint64_t tag;

    if (!pb_read_varint(r, &tag) || tag == 0) {
        return false;
    }
    *field = (uint32_t)(tag >> 3);
    *wire = (uint32_t)(tag & 7);
    return true;
}

/* Bound a length-delimited field into a sub-reader. */
static bool pb_read_sub(struct pb_reader *r, uint32_t wire, struct pb_reader *sub) {
    uint64_t len;

    if (wire != 2 || !pb_read_varint(r, &len) || len > r->len - r->pos) {
        return false;
    }
    sub->buf = r->buf + r->pos;
    sub->len = (size_t)len;
    sub->pos = 0;
    r->pos += (size_t)len;
    return true;
}

static bool pb_skip_field(struct pb_reader *r, uint32_t wire) {
    uint64_t v;
    struct pb_reader sub;

    switch (wire) {
    case 0:
        return pb_read_varint(r, &v);
    case 1:
        if (r->len - r->pos < 8) {
            return false;
        }
        r->pos += 8;
        return true;
    case 2:
        return pb_read_sub(r, wire, &sub);
    case 5:
        if (r->len - r->pos < 4) {
            return false;
        }
        r->pos += 4;
        return true;
    default:
        return false;
    }
}

/* ------------------------------------------------------------------ */
/* State encoding                                                      */

/* Encoded State upper bound: 4 slots x (2 + 2 + 18 + 2) wrapped
 * in 2 more bytes each, plus 4 bytes of header. */
#define STATE_ENC_MAX 120

static size_t encode_state(const struct esb_hid_settings_state *st, uint8_t *buf, size_t cap) {
    struct pb_writer w = {.buf = buf, .cap = cap, .ok = true};

    if (st->active_slot != 0) {
        pb_field_varint(&w, 1, st->active_slot);
    }
    if (st->pairing_window_open) {
        pb_field_varint(&w, 2, 1);
    }
    for (uint32_t i = 0; i < ESB_HID_SLOT_COUNT; i++) {
        const struct esb_hid_settings_slot *slot = &st->slots[i];
        uint8_t sbuf[32];
        struct pb_writer sw = {.buf = sbuf, .cap = sizeof(sbuf), .ok = true};
        size_t name_len = strlen(slot->name);

        if (name_len > ESB_HID_NAME_MAX) {
            name_len = ESB_HID_NAME_MAX;
        }
        if (i != 0) {
            pb_field_varint(&sw, 1, i);
        }
        if (slot->used) {
            pb_field_varint(&sw, 2, 1);
        }
        if (name_len > 0) {
            pb_field_bytes(&sw, 3, (const uint8_t *)slot->name, name_len);
        }
        if (slot->connected) {
            pb_field_varint(&sw, 4, 1);
        }
        if (!sw.ok) {
            return 0;
        }
        pb_field_bytes(&w, 3, sbuf, sw.len);
    }
    return w.ok ? w.len : 0;
}

/* ------------------------------------------------------------------ */
/* Executor                                                            */

enum settings_cmd {
    CMD_NONE = 0,
    CMD_GET_SLOTS,
    CMD_SET_ACTIVE,
    CMD_DELETE_SLOT,
    CMD_OPEN_PAIRING,
};

/* Parse the { field 1: index } body of set_active / delete_slot.
 * A missing index defaults to 0 (proto3). False when malformed. */
static bool parse_index(const uint8_t *buf, size_t len, uint32_t *index) {
    struct pb_reader r = {.buf = buf, .len = len};

    *index = 0;
    while (r.pos < r.len) {
        uint32_t field, wire;

        if (!pb_read_tag(&r, &field, &wire)) {
            return false;
        }
        if (field == 1 && wire == 0) {
            uint64_t v;

            if (!pb_read_varint(&r, &v)) {
                return false;
            }
            *index = v > UINT32_MAX ? UINT32_MAX : (uint32_t)v;
        } else if (!pb_skip_field(&r, wire)) {
            return false;
        }
    }
    return true;
}

static size_t respond_error(uint8_t *resp, size_t resp_cap, int32_t status) {
    uint8_t ebuf[8];
    struct pb_writer ew = {.buf = ebuf, .cap = sizeof(ebuf), .ok = true};
    struct pb_writer w = {.buf = resp, .cap = resp_cap, .ok = true};

    pb_field_sint32(&ew, 1, status);
    if (!ew.ok) {
        return 0;
    }
    pb_field_bytes(&w, 3, ebuf, ew.len);
    return w.ok ? w.len : 0;
}

static size_t respond_state(const struct esb_hid_settings_ops *ops, int64_t now_ms, uint8_t *resp,
                            size_t resp_cap) {
    struct esb_hid_settings_state st;
    uint8_t sbuf[STATE_ENC_MAX];
    size_t slen;
    struct pb_writer w = {.buf = resp, .cap = resp_cap, .ok = true};

    ops->snapshot(ops->ctx, now_ms, &st);
    slen = encode_state(&st, sbuf, sizeof(sbuf));
    if (slen == 0) {
        return 0;
    }
    pb_field_bytes(&w, 1, sbuf, slen);
    return w.ok ? w.len : 0;
}

static size_t respond_result(const struct esb_hid_settings_ops *ops, int64_t now_ms,
                             int32_t status, uint8_t *resp, size_t resp_cap) {
    struct esb_hid_settings_state st;
    uint8_t sbuf[STATE_ENC_MAX];
    uint8_t rbuf[STATE_ENC_MAX + 8];
    size_t slen;
    struct pb_writer rw = {.buf = rbuf, .cap = sizeof(rbuf), .ok = true};
    struct pb_writer w = {.buf = resp, .cap = resp_cap, .ok = true};

    ops->snapshot(ops->ctx, now_ms, &st);
    slen = encode_state(&st, sbuf, sizeof(sbuf));
    if (slen == 0) {
        return 0;
    }
    if (status != 0) {
        pb_field_sint32(&rw, 1, status);
    }
    pb_field_bytes(&rw, 2, sbuf, slen);
    if (!rw.ok) {
        return 0;
    }
    pb_field_bytes(&w, 2, rbuf, rw.len);
    return w.ok ? w.len : 0;
}

static int32_t map_op_status(int rc, int32_t slot_status, int32_t nospc_status) {
    if (rc == 0) {
        return ESB_HID_SETTINGS_STATUS_OK;
    }
    if (rc == -EINVAL) {
        return slot_status;
    }
    if (rc == -ENOSPC) {
        return nospc_status;
    }
    return ESB_HID_SETTINGS_STATUS_INTERNAL;
}

size_t esb_hid_settings_execute(const struct esb_hid_settings_ops *ops, const uint8_t *req,
                                size_t req_len, int64_t now_ms, uint8_t *resp, size_t resp_cap) {
    struct pb_reader r = {.buf = req, .len = req_len};
    enum settings_cmd cmd = CMD_NONE;
    uint32_t index = 0;
    bool malformed = false;

    while (r.pos < r.len && !malformed) {
        uint32_t field, wire;
        struct pb_reader sub;

        if (!pb_read_tag(&r, &field, &wire)) {
            malformed = true;
            break;
        }
        if (field >= 1 && field <= 4) {
            if (!pb_read_sub(&r, wire, &sub)) {
                malformed = true;
                break;
            }
            if (cmd == CMD_NONE) {
                cmd = (enum settings_cmd)field;
                if ((cmd == CMD_SET_ACTIVE || cmd == CMD_DELETE_SLOT) &&
                    !parse_index(sub.buf, sub.len, &index)) {
                    malformed = true;
                }
            }
        } else if (!pb_skip_field(&r, wire)) {
            malformed = true;
        }
    }

    if (malformed || cmd == CMD_NONE) {
        return respond_error(resp, resp_cap, ESB_HID_SETTINGS_STATUS_INVALID);
    }

    switch (cmd) {
    case CMD_GET_SLOTS:
        return respond_state(ops, now_ms, resp, resp_cap);
    case CMD_SET_ACTIVE:
    case CMD_DELETE_SLOT: {
        int32_t status;

        if (index >= ESB_HID_SLOT_COUNT) {
            status = ESB_HID_SETTINGS_STATUS_SLOT;
        } else if (cmd == CMD_SET_ACTIVE) {
            status = map_op_status(ops->set_active(ops->ctx, (uint8_t)index),
                                   ESB_HID_SETTINGS_STATUS_SLOT,
                                   ESB_HID_SETTINGS_STATUS_INTERNAL);
        } else {
            status = map_op_status(ops->delete_slot(ops->ctx, (uint8_t)index),
                                   ESB_HID_SETTINGS_STATUS_SLOT,
                                   ESB_HID_SETTINGS_STATUS_INTERNAL);
        }
        return respond_result(ops, now_ms, status, resp, resp_cap);
    }
    case CMD_OPEN_PAIRING: {
        int32_t status = map_op_status(ops->open_pairing_window(ops->ctx, now_ms),
                                       ESB_HID_SETTINGS_STATUS_INTERNAL,
                                       ESB_HID_SETTINGS_STATUS_NO_FREE_SLOT);

        return respond_result(ops, now_ms, status, resp, resp_cap);
    }
    default:
        return respond_error(resp, resp_cap, ESB_HID_SETTINGS_STATUS_INVALID);
    }
}
