/* Task 2: Implement your EMA filter here (must compile with zero HAL/RTOS/driver dependencies). */
#include "ema.h"
#include <stddef.h> // for NULL
#include <math.h>

bool EMA_Init(EMA_t* ema, float alpha) {
    if (ema == NULL || !isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) {
        return false;
    }
    ema->alpha = alpha;
    ema->value = 0.0f; // Initialize to zero or any other desired initial value
    ema->initialized = false; // Mark as not initialized yet
    return true;
}

bool EMA_Update(EMA_t* ema, float measurement, float* filtered_value) {
    if (ema == NULL || filtered_value == NULL || !isfinite(measurement)) {
        return false;
    }
    if (!ema->initialized) {
        ema->value = measurement;
        ema->initialized = true;
    } else {
        ema->value = ema->alpha * measurement + (1.0f - ema->alpha) * ema->value;
    }
    *filtered_value = ema->value;
    return true;
}

void EMA_Reset(EMA_t* ema) {
    if (ema == NULL) {
        return;
    }
    ema->value = 0.0f;
    ema->initialized = false;
}
