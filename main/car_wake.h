#ifndef __CAR_WAKE_H__
#define __CAR_WAKE_H__

#include <stdbool.h>
#include <stdint.h>
#include "can.h"

// Car-side M-CAN session preamble that wakes a sleeping E-GMP car before a
// head-unit command is replayed: 0x4F1 00 D0, then the 0x4A2 F3 43 / F3 C3
// envelope. Measured on a sleeping car: the BMS came up ~0.7 s into this
// preamble, before the 0x4C5 that followed it, and the car applied the limit.
//
// This is sufficient to wake the car for lock/unlock and charge limit changes,
// but not enough for climate commands that require HV battery power. 
//
// climate.c sends the same preamble for a remote-command replay. After the
// remote-commands branch is rebased, it should build those frames here too
// instead of carrying a second copy.
#define EGMP_CAR_WAKE_STEP_COUNT 9U

// Build preamble step 0..8 into out (DLC and payload set). The caller owns
// the pacing: one frame per 40 ms tick continues straight into the command.
// Returns false for an out-of-range step or a null output.
bool egmp_car_wake_frame(uint8_t step, twai_message_t *out);

#endif
