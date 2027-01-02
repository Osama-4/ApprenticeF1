/* Task 2: Implement your rotary encoder driver here (overflow-safe delta, velocity, health). */

/**
 * @file encoder.h
 * @brief Header file for the rotary encoder driver.
 * 
 * This driver provides functions to initialize and update the state of a rotary encoder connected to a timer peripheral. It handles overflow-safe delta calculations, velocity estimation, and maintains the total count of encoder ticks.
 * @note the encoder uses 4096 counts per revolution (CPR) and the velocity is calculated in degrees per second.
 * @note motion between samples must be less than 32768 counts in either direction
 */

#ifndef ENCODER_H
#define ENCODER_H

#include "qei.h"
#include <stdbool.h>

typedef struct {
    TIM_HandleTypeDef* htim;
    uint16_t last_count;
    float omega_deg_s; 
    int64_t total_counts;
} Encoder_t;

/**
 * @brief initialize the encoder driver
 * @param encoder pointer to the encoder state
 * @param htim pointer to the timer handle used for the encoder
 * @return true if initialization was successful, false if arguments are invalid (NULL)
 */
bool Encoder_Init(Encoder_t* encoder, TIM_HandleTypeDef* htim);


/**
 * @brief update the encoder driver
 * @param encoder pointer to the encoder state
 * @param dt_s time step in seconds
 * @return true if update was successful, false if arguments are invalid (NULL or non-positive dt_s)
 * state remains unchanged if update fails
 */
bool Encoder_Update(Encoder_t* encoder, float dt_s);
#endif 