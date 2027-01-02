#include "app_main.h"
#include "gpio_ext.h"
#include "profiler.h"
#include "servo.h"
#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"
#include "encoder.h"
#include "ema.h"
#include "telemetry.h"
#include "uart_tx.h"

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   // led_0 (green)
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    // led_1 (red)

#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0    // btn 0: cycle target
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1    // btn 1: limit switch

/* Timing parameters */
#define MOTION_PERIOD_MS  10U          /* 100 Hz */
#define SAFETY_PERIOD_MS  20U          /*  50 Hz */
#define BLINK_HALF_MS    250U          /*   2 Hz */
#define DEBOUNCE_MS       20U

#define ARM_MAX_RATE_DPS  60.0f
#define ARM_SAFE_ANGLE     0.0f

#define OVERSPEED_LIMIT_DPS  100.0f
#define OVERSPEED_CLEAR_DPS  80.0f
#define SAFE_ANGLE_DEG      1.0f

static const float k_waypoints_deg[] = { 0.0f, 45.0f, 80.0f, -80.0f };

#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Shared hardware handles */
static TIM_HandleTypeDef s_htim2 = { .Instance = TIM2 };
static Servo_t           s_arm;
static osThreadId_t      s_motion_thread = NULL;   /* set once in App_Init */

#define FLAG_SAFETY_TRIP  0x0001U              /* SafetyTask -> MotionTask */
#define FLAG_OVERSPEED 0X0001U

#define FLAG_ENCODER_STALE 0x0002U
#define ENCODER_STALE_TIMEOUT_S 0.3f
#define ENCODER_MOVE_TOL_DEG 0.2f

typedef struct {
    bool     stable;
    bool     last_raw;
    uint32_t last_change_ms;
} Debounce_t;

static void Debounce_Init(Debounce_t* db, bool initial, uint32_t now_ms) {
    db->stable         = initial;
    db->last_raw       = initial;
    db->last_change_ms = now_ms;
}

// Returns true on rising edge (unpressed -> pressed)
static bool Debounce_Update(Debounce_t* db, bool raw, uint32_t now_ms) {
    bool prev_stable = db->stable;
    if (raw != db->last_raw) {
        db->last_raw       = raw;
        db->last_change_ms = now_ms;
    } else if ((now_ms - db->last_change_ms) >= DEBOUNCE_MS) {
        db->stable = raw;
    }
    return (!prev_stable && db->stable);
}

static void MotionTask(void* arg) {
    osEventFlagsId_t guard_flags = (osEventFlagsId_t)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    TIM_HandleTypeDef htim3 = { .Instance = TIM3 };
    Encoder_t encoder;
    EMA_t ema;

    if(!Encoder_Init(&encoder, &htim3) || !EMA_Init(&ema, 0.2f)) {
        return;
    }

    uint32_t   next_tick  = osKernelGetTickCount();
    uint32_t   last_tick  = next_tick;
    uint32_t   last_blink = next_tick;
    uint8_t    step       = 0U;
    Debounce_t cycle_btn;

    Debounce_Init(&cycle_btn, false, next_tick);

    bool overspeed_active = false;
    bool encoder_stale = false;
    int64_t monitor_start_counts = 0;
    float monitor_elapsed_s = 0.0f;
    bool monitor_active = false;
    float invalid_elapsed_s = 0.0f;

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float    dt  = (float)(now - last_tick) / 1000.0f;
        last_tick    = now;

        float angle_deg = 0.0f;
        float raw_val = 0.0f;
        float ema_val = 0.0f;
        bool sample_ok = false;

        if(dt >0.0f && Encoder_Update(&encoder, dt)) {
            angle_deg = (float)encoder.total_counts * (360.0f / 4096.0f); //convert counts to degrees
            raw_val = encoder.omega_deg_s;
            sample_ok = EMA_Update(&ema, raw_val, &ema_val);
        }
        if (sample_ok){
            const float values[]= {angle_deg, raw_val, ema_val};
            uint8_t frame[TELEMETRY_FRAME_SIZE(3)];
            size_t len = Telemetry_PackFrame(frame, sizeof(frame), now, values, 3U);
            if(len > 0U) {
                UART_SendBytes(NULL, frame, (uint16_t)len);
            }
        }

        //Repeated Encoder_Update failure
        if(sample_ok){
            invalid_elapsed_s = 0.0f;
        } else if(dt>0.0f){
            invalid_elapsed_s += dt;
            if(invalid_elapsed_s >= ENCODER_STALE_TIMEOUT_S){
                encoder_stale = true;
                (void)osEventFlagsSet(guard_flags, FLAG_ENCODER_STALE);
                step = 0U;
                Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
            }

        }

        //stale/frozen-encoder detection
        bool motion_requested = fabsf(prof.target - prof.current) > ENCODER_MOVE_TOL_DEG;

        if(!encoder_stale && sample_ok && motion_requested){
            if(!monitor_active || encoder.total_counts != monitor_start_counts){
                monitor_start_counts = encoder.total_counts;
                monitor_elapsed_s = 0.0f;
                monitor_active = true;
            } else {
                monitor_elapsed_s += dt;
            }
                if(monitor_elapsed_s >= ENCODER_STALE_TIMEOUT_S){
                    encoder_stale = true;
                    (void)osEventFlagsSet(guard_flags, FLAG_ENCODER_STALE);
                    step = 0U;
                    Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
                }
            }else{
                monitor_active = false;
                monitor_elapsed_s = 0.0f;
                }
                
        

        if (sample_ok && fabsf(ema_val) > OVERSPEED_LIMIT_DPS) {
            overspeed_active = true;
            (void)osEventFlagsSet(guard_flags, FLAG_OVERSPEED);

            step = 0U;
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
        } else if (sample_ok && overspeed_active && prof.current == ARM_SAFE_ANGLE && fabsf(angle_deg) <= SAFE_ANGLE_DEG && fabsf(ema_val) < OVERSPEED_CLEAR_DPS) {
            overspeed_active = false;
            (void)osEventFlagsClear(guard_flags, FLAG_OVERSPEED);
        }  //Condition for terminating overspeed protection
    

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        bool pressed = Debounce_Update(&cycle_btn, raw_cycle, now);

        if (pressed && !overspeed_active && !encoder_stale) {
            step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            Profiler_SetTarget(&prof, k_waypoints_deg[step]);
        }

        /* Safety trip: retract through the profiler so its state stays truthful */
        uint32_t flags = osThreadFlagsWait(FLAG_SAFETY_TRIP, osFlagsWaitAny, 0U);

        if (((flags & osFlagsError) == 0U) && ((flags & FLAG_SAFETY_TRIP) != 0U)) {
            step = 0U;
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
        }

        float cmd_deg = Profiler_Update(&prof, dt);
        Servo_SetAngle(&s_arm, cmd_deg);   /* MotionTask is the sole servo owner */

        next_tick += MOTION_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void SafetyTask(void* arg) {
    osEventFlagsId_t guard_flags = (osEventFlagsId_t)arg;

    uint32_t   next_tick = osKernelGetTickCount();
    Debounce_t limit_btn;

    Debounce_Init(&limit_btn, false, next_tick);

    for (;;) {
        uint32_t now       = osKernelGetTickCount();
        bool     raw_limit = (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);

        (void)Debounce_Update(&limit_btn, raw_limit, now);
        uint32_t flags = osEventFlagsGet(guard_flags);
        if((flags & osFlagsError) !=0 || limit_btn.stable || (flags & FLAG_OVERSPEED) != 0U || (flags & FLAG_ENCODER_STALE) != 0U){
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        } else {
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        }
        if(limit_btn.stable){
            (void)osThreadFlagsSet(s_motion_thread, FLAG_SAFETY_TRIP);
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_motion_attr = {
    .name       = "MotionTask",
    .stack_size = 1024U,
    .priority   = osPriorityNormal,
};

static const osThreadAttr_t s_safety_attr = {
    .name       = "SafetyTask",
    .stack_size = 1024U,
    .priority   = (osPriority_t)(osPriorityAboveNormal),
};

void App_Init(void) {
    Servo_Init(&s_arm, &s_htim2, TIM_CHANNEL_1);
    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    osEventFlagsId_t guard_flags = osEventFlagsNew(NULL);

    if (guard_flags == NULL) {
        GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        return;
    }

    s_motion_thread = osThreadNew(MotionTask, guard_flags, &s_motion_attr);
    (void)osThreadNew(SafetyTask, guard_flags, &s_safety_attr);
}