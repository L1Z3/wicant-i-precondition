// Shared car-side wake preamble, see car_wake.h.
#include "car_wake.h"
#include <string.h>

#define CAR_WAKE_F1_ID 0x4F1U
#define CAR_WAKE_F2_ID 0x4A2U

bool egmp_car_wake_frame(uint8_t step, twai_message_t *out) {
    if (out == NULL || step >= EGMP_CAR_WAKE_STEP_COUNT) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    if (step < 3U) {
        out->identifier = CAR_WAKE_F1_ID;
        out->data_length_code = 2U;
        out->data[1] = 0xD0;
    } else {
        out->identifier = CAR_WAKE_F2_ID;
        out->data_length_code = 8U;
        out->data[2] = 0xF3;
        out->data[3] = (step < 6U) ? 0x43U : 0xC3U;
    }
    return true;
}
