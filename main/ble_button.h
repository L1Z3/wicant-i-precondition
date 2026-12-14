#ifndef __BLE_BUTTON_H__
#define __BLE_BUTTON_H__

#include <stdbool.h>

/*
 * BLE button listener.
 *
 * The 0xFFE0/0xFFE3 button exposes a notify characteristic (0xFFE1); a press
 * sends one 0x01 notification.  The listener scans for the button service,
 * connects as a GATT client, subscribes, and toggles preconditioning on each
 * debounced 0x01 notification.
 *
 * Pairing is explicit: outside a Pair request the listener only targets the
 * stored address.  The address is stored in NVS; Unpair is the only automatic
 * reset.  A Pair attempt keeps the old address if it times out.
 */
bool ble_button_init(void);

void ble_button_set_paused(bool paused);
bool ble_button_paused(void);

/* Start a Pair window: bind the next 0xFFE0/0xFFE3 device, keeping the old
 * address until a new one is found. */
void ble_button_learn(void);

/* Stop a Pair window; resume the old pairing if one exists. */
void ble_button_cancel_learn(void);

/* Forget the stored address and disconnect. */
void ble_button_forget(void);

/* malloc'd JSON; caller frees. */
char *ble_button_status_json(void);

#endif
