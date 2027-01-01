/* Task 2: Design your hardware-agnostic EMA filter interface here. */
/**
 * @brief Header file for the Exponential Moving Average (EMA) filter.
 * This filter provides a simple interface for initializing, updating, and resetting an EMA filter. It is designed to be hardware-agnostic and does not depend on any specific HAL, RTOS, or driver libraries.
 * @note The EMA filter maintains an internal state that is updated with each new measurement. It can be reset to its initial state using the EMA_Reset function.
 */
#ifndef EMA_H
#define EMA_H

#include <stdbool.h>

typedef struct {
    float alpha;       // Smoothing factor (0 < alpha <= 1)
    float value;       // Current EMA value
    bool initialized;  // Flag to check if the EMA has been initialized
} EMA_t;
/**
 * @brief Initializes the EMA filter with the specified smoothing factor.
 * @param ema Pointer to the EMA filter struct
 * @param alpha smoothing factor for the EMA filter (0 < alpha <= 1)
 * @return true if on success, false if arguments are invalid (NULL or alpha out of range)
 */
bool EMA_Init(EMA_t* ema, float alpha);

/**
 * @brief Updates the EMA filter with a new measurement.
 * @param ema Pointer to the EMA filter struct
 * @param measurement The new measurement to be incorporated into the EMA
 * @param filtered_value Pointer to store the updated EMA value after incorporating the new measurement
 * @return true on success, false if arguments are invalid (NULL)
 */
bool EMA_Update(EMA_t* ema, float measurement, float* filtered_value);

/**
 * @brief Resets the EMA filter to its initial state.
 * @param ema Pointer to the EMA filter struct
 * @note this function resets the previous EMA value and keep the smoothing factor unchanged (alpha)
 */
void EMA_Reset(EMA_t* ema);

#endif // EMA_H