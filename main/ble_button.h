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
 * Scanning is only used to find a new button during Pair.  On boot, a stored
 * pairing connects directly to the saved address; there is no background GAP
 * scan.  The address is stored in NVS and survives reboots.  A Pair attempt
 * keeps the old address if it times out.
 */
bool ble_button_init(void);

/* Stop the task and its connection before the Bluetooth stack is torn down. */
void ble_button_stop(void);

/* Start a Pair window: bind the next 0xFFE0/0xFFE3 device, keeping the old
 * address until a new one is found.  Returns false if the listener is not
 * running or the request could not be delivered. */
bool ble_button_learn(void);

/* Stop a Pair window; resume the old pairing if one exists. */
bool ble_button_cancel_learn(void);

/* Forget the stored address and disconnect. */
bool ble_button_forget(void);

/* malloc'd JSON; caller frees. */
char *ble_button_status_json(void);

#endif
