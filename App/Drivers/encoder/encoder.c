/* Task 2: Implement your encoder driver here (overflow-safe delta, velocity, health). */
#include "encoder.h"
#include <stdint.h>
#include <math.h>

bool Encoder_Init(Encoder_t* encoder, TIM_HandleTypeDef* htim) {
    if (encoder == NULL || htim == NULL) {
        return false;
    }
    encoder->htim = htim;
    QEI_Init(htim);
    encoder->last_count = QEI_GetCount(htim);
    encoder->omega_deg_s = 0.0f;
    encoder->total_counts = 0;
    return true;
}

static int32_t calculate_delta(uint16_t current_count, uint16_t last_count) {
    int32_t delta = (int32_t)current_count - (int32_t)last_count;
    if (delta > 32767) {
        delta -= 65536;
    } else if (delta < -32768) {
        delta += 65536;
    }
    return delta;
}


#define deg_count (360.0f / 4096.0f)  // cus 4096 counts per revolution

bool Encoder_Update(Encoder_t* encoder, float dt_s) {
    if (encoder == NULL ||encoder->htim == NULL ||!isfinite(dt_s) || dt_s <= 0.0f) {
        return false;
    }
    uint16_t current_count = QEI_GetCount(encoder->htim);
    int32_t delta = calculate_delta(current_count, encoder->last_count);

    if(delta == -32768) {
        // delta exceeds the maximum allowed range
        return false;
    }
    

    if ((delta > 0 && encoder->total_counts > INT64_MAX - delta) || (delta < 0 && encoder->total_counts < INT64_MIN - delta)) {
        // overflow/underflow detected
        return false;
    }
    encoder->total_counts += delta;
    encoder->omega_deg_s = (delta * deg_count) / dt_s;
    encoder->last_count = current_count;
    return true;
}
