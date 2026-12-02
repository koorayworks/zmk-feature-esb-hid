/*
 * Dongle Settings service: the pure logic behind the
 * MyKeebStudio custom subsystem "mykeeb__esb_dongle", which lets
 * the user manage THIS receiver's own slots (switch the active
 * keyboard, delete a registration, open a pairing window) from
 * the Dongle Settings screen. The wire contract is
 * docs/DONGLE_SETTINGS_FIRMWARE_GUIDE.md in the MyKeebStudio
 * repository; the Studio side is implemented against it.
 *
 * Ported from the dongle-rx firmware (Dongle RX for the
 * nRF52820 receiver), where the same executor serves the same
 * subsystem; the byte format is identical. This module only
 * translates between the subsystem payload (the bytes inside a
 * zmk.custom CallRequest/CallResponse, framing and subsystem
 * routing live in esb_hid_studio_rx.c) and a small ops table the
 * receiver glue implements over the public RX API in
 * <esb_hid.h>. It owns no state and no threads, so it stays
 * host-testable in principle, exactly like the original.
 *
 * Payload layout (proto3, hand-rolled like the rest of this
 * module — no protobuf runtime):
 *
 *   Request:  field 1 get_slots (empty)
 *             field 2 set_active    { field 1: uint32 index }
 *             field 3 delete_slot   { field 1: uint32 index }
 *             field 4 open_pairing_window (empty)
 *   Response: field 1 State                     (get_slots)
 *             field 2 result { field 1: sint32 status,
 *                              field 2: State } (commands)
 *             field 3 error  { field 1: sint32 status }
 *                                                  (bad request)
 *   State:    field 1 uint32 active_slot
 *             field 2 bool pairing_window_open
 *             field 3 repeated Slot
 *   Slot:     field 1 uint32 index, field 2 bool used,
 *             field 3 string name, field 4 bool connected
 *
 * Status codes (sint32): 0 ok, -1 invalid request, -2 slot
 * rejected (out of range / not registered; state unchanged),
 * -3 no free slot (open_pairing_window), -4 internal error.
 * Command failures still return field 2 with the status and the
 * full current State; field 3 is only for requests that could
 * not be parsed or carry no known command.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esb_hid.h> /* ESB_HID_SLOT_COUNT, ESB_HID_NAME_MAX */

#ifdef __cplusplus
extern "C" {
#endif

/* The custom subsystem identifier MyKeebStudio looks up through
 * the standard custom.list_custom_subsystems call. */
#define ESB_HID_SETTINGS_SUBSYSTEM_ID "mykeeb__esb_dongle"

/* Upper bound for one response payload: a State with four
 * 16-char names is 104 bytes; the command-result wrapper adds a
 * few more. */
#define ESB_HID_SETTINGS_RESPONSE_MAX 160

#define ESB_HID_SETTINGS_STATUS_OK 0
#define ESB_HID_SETTINGS_STATUS_INVALID (-1)
#define ESB_HID_SETTINGS_STATUS_SLOT (-2)
#define ESB_HID_SETTINGS_STATUS_NO_FREE_SLOT (-3)
#define ESB_HID_SETTINGS_STATUS_INTERNAL (-4)

struct esb_hid_settings_slot {
    bool used;
    /* Registry name bytes, NUL-terminated (at most
     * ESB_HID_NAME_MAX visible chars). Empty when unused. */
    char name[ESB_HID_NAME_MAX + 1];
    bool connected;
};

/* The State message content, always with all four slots. */
struct esb_hid_settings_state {
    uint32_t active_slot;
    bool pairing_window_open;
    struct esb_hid_settings_slot slots[ESB_HID_SLOT_COUNT];
};

/*
 * Operations the glue provides. All callbacks run in the
 * caller's context (the receiver glue serialises them the same
 * way the other forwarder work is serialised), so the snapshot
 * and the mutations are consistent with each other. set_active /
 * delete_slot return 0 or -EINVAL (mapped to STATUS_SLOT);
 * open_pairing_window returns 0 or -ENOSPC
 * (STATUS_NO_FREE_SLOT); any other negative is STATUS_INTERNAL.
 */
struct esb_hid_settings_ops {
    void *ctx;
    void (*snapshot)(void *ctx, int64_t now_ms, struct esb_hid_settings_state *out);
    int (*set_active)(void *ctx, uint8_t slot);
    int (*delete_slot)(void *ctx, uint8_t slot);
    int (*open_pairing_window)(void *ctx, int64_t now_ms);
};

/*
 * Execute one subsystem payload and write the response payload
 * to resp (capacity resp_cap). Returns the response length
 * (always > 0 on success), or 0 when the response would not fit
 * (cannot happen with ESB_HID_SETTINGS_RESPONSE_MAX).
 */
size_t esb_hid_settings_execute(const struct esb_hid_settings_ops *ops, const uint8_t *req,
                                size_t req_len, int64_t now_ms, uint8_t *resp, size_t resp_cap);

#ifdef __cplusplus
}
#endif
