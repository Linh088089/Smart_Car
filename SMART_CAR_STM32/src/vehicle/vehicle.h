/**
  ******************************************************************************
  * @file    vehicle.h
  * @brief   Vehicle State Machine & Coordination Coordinator for STM32F446RE
  *          Smart Car System - Project DOAN2 (Task 05)
  ******************************************************************************
  * @attention
  *
  * Operational Rules & Architectural Responsibilities:
  * 1. After reset, vehicle strictly boots into DISARMED state.
  * 2. Quiescent state DISARMED keeps Motor in Coast and Servo DISABLED.
  * 3. Forward / Reverse drive commands are rejected unless vehicle is ARMED.
  * 4. Vehicle requires explicit arming (via SYS_CMD_ARM with key 0x55AA or Vehicle_Arm).
  * 5. Heartbeat or link reconnection NEVER auto-starts motion.
  * 6. Command timeout (200 ms) calls Motor_Stop() immediately in coordination loop.
  * 7. Direction change strictly respects Motor + Encoder dwell and standstill interlocks.
  * 8. Sequence-tagged CMD_DISTANCE_RUN is handled by the bounded distance
  *    controller; it remains rejected until physical encoder calibration is
  *    explicitly confirmed in firmware configuration.
  * 9. This module coordinates high-level state and calls Motor / Servo / Safety APIs;
  *    it does NOT manipulate hardware TIM/GPIO registers directly.
  *
  ******************************************************************************
  */

#ifndef VEHICLE_H
#define VEHICLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ========================================================================== */
/* Vehicle State Machine States                                               */
/* ========================================================================== */
typedef enum {
    VEHICLE_STATE_INIT = 0,         /*!< Hardware boot & peripheral verification */
    VEHICLE_STATE_DISARMED,         /*!< Safe quiescent state (Motor Coast, Servo Disabled) */
    VEHICLE_STATE_READY,            /*!< Armed and standby; Servo Enabled; awaiting commands */
    VEHICLE_STATE_MANUAL_FORWARD,   /*!< Actively driving forward */
    VEHICLE_STATE_MANUAL_REVERSE,   /*!< Actively driving reverse */
    VEHICLE_STATE_MANUAL_STOP,      /*!< Armed and stopped in Coast mode */
    VEHICLE_STATE_FAULT,            /*!< Safety fault / Communication loss */
    VEHICLE_STATE_ESTOP             /*!< Emergency Stop active / latched */
} Vehicle_State_t;

/**
  * @brief Return status codes for Vehicle API
  */
typedef enum {
    VEHICLE_STATUS_OK = 0,
    VEHICLE_STATUS_ERROR,
    VEHICLE_STATUS_NOT_ARMED,
    VEHICLE_STATUS_ESTOP_ACTIVE,
    VEHICLE_STATUS_TIMEOUT,
    VEHICLE_STATUS_INVALID_PARAM,
    VEHICLE_STATUS_UNSUPPORTED_CMD
} Vehicle_Status_t;

/* ========================================================================== */
/* Public Vehicle Coordination API                                            */
/* ========================================================================== */

/**
  * @brief  Initialize Vehicle State Machine.
  *         Enforces safe boot into DISARMED state (Motor Coast, Servo Disabled).
  * @retval Vehicle_Status_t
  */
Vehicle_Status_t Vehicle_Init(void);

/**
  * @brief  Periodic background Vehicle State Machine coordination loop.
  *         Inspects Safety supervisor, evaluates CAN command queue, executes
  *         hold-to-drive timeout cutoffs, and coordinates Motor and Servo modules.
  * @param  current_tick_ms SysTick timestamp in milliseconds.
  * @retval Vehicle_Status_t
  */
Vehicle_Status_t Vehicle_Process(uint32_t current_tick_ms);

/**
  * @brief  Arm the vehicle, enabling steering servo and permitting motion commands.
  *         Requires communication to be healthy, no faults, and vehicle stationary.
  * @retval VEHICLE_STATUS_OK on success, or error code if arming preconditions fail.
  */
Vehicle_Status_t Vehicle_Arm(void);

/**
  * @brief  Disarm the vehicle to safe quiescent state.
  *         Immediately stops motor and disables steering servo PWM.
  * @retval VEHICLE_STATUS_OK
  */
Vehicle_Status_t Vehicle_Disarm(void);

/**
  * @brief  Check whether the vehicle is currently armed.
  * @retval true if armed (READY, MANUAL_FORWARD, MANUAL_REVERSE, MANUAL_STOP), false otherwise.
  */
bool Vehicle_IsArmed(void);

/**
  * @brief  Get current vehicle operational state.
  * @retval Vehicle_State_t
  */
Vehicle_State_t Vehicle_GetState(void);
const char* Vehicle_GetLastTransitionReason(void);

/**
  * @brief  Get human-readable string representation of vehicle state.
  * @param  state Vehicle_State_t state enum.
  * @retval const char* string.
  */
const char* Vehicle_GetStateString(Vehicle_State_t state);
int32_t Vehicle_GetSessionDistanceMm(void);

typedef struct {
    int32_t start_ticks;
    int32_t stop_ticks;      /* Encoder count at exact motor PWM=0 cutoff */
    int32_t final_ticks;     /* Encoder count after stationary confirmation */
    int32_t delta_ticks;     /* final_ticks - start_ticks */
    int32_t coasting_ticks;  /* final_ticks - stop_ticks */
    int32_t stop_mm;         /* Calculated distance at motor cutoff */
    int32_t final_mm;        /* Final calculated distance after stationary */
    int32_t coasting_mm;     /* |coasting_ticks| * meters_per_tick */
    uint32_t target_mm;      /* Requested distance (0 for continuous PWM/PI) */
    int32_t stopping_err_mm; /* final_mm - target_mm (0 if target_mm == 0) */
    int32_t cutoff_vel_mms;  /* Measured velocity immediately before cutoff (mm/s) */
    int32_t rem_at_cutoff_mm;/* Remaining distance at cutoff (mm) */
    uint8_t cfg_pwm_pct;     /* Configured PWM (distance PWM mode) */
    uint8_t peak_pwm_pct;    /* Peak applied PWM during session */
    uint32_t mpt_nm;         /* Nanometers per tick (integer, avoids float printf under newlib-nano) */
    const char *reason;
} Vehicle_DistSessionLog_t;

typedef struct {
    uint8_t reason;
    uint8_t duty_pct;
    int32_t ticks;
    uint32_t target_ticks;
} Vehicle_DistFaultLog_t;

typedef struct {
    uint8_t seq;
    uint8_t req_id;
    uint8_t old_mode;
    uint8_t new_mode;
    uint16_t old_target;
    uint16_t new_target;
    uint8_t ok;
    uint8_t rej;
    uint8_t applied_duty;
    int32_t speed_mms;
} Vehicle_DistSpeedLog_t;

#define VEHICLE_ARM_EVENT_CAP 16U
typedef struct {
    uint32_t timestamp_ms;
    uint32_t seq;
    uint8_t prev_state;
    uint8_t new_state;
    uint8_t prev_armed;
    uint8_t new_armed;
    uint8_t is_first_cause;
    uint8_t fault_flags;
    uint8_t dist_reason;
    uint8_t dist_seq;
    uint8_t duty_pct;
    int32_t dist_mm;
    const char *reason;
} Vehicle_ArmEvent_t;

bool Vehicle_TakeDistSessionLog(Vehicle_DistSessionLog_t *out);
bool Vehicle_TakeDistFaultLog(Vehicle_DistFaultLog_t *out);
bool Vehicle_TakeDistSpeedLog(Vehicle_DistSpeedLog_t *out);
bool Vehicle_TakeArmEventLog(Vehicle_ArmEvent_t *out);
uint32_t Vehicle_GetArmEventCount(void);
bool Vehicle_GetArmEvent(uint32_t idx, Vehicle_ArmEvent_t *out);

#ifdef SPEED_CTRL_HW_COMMISSIONING
bool Vehicle_PiBenchGrant(uint8_t target_cmps, uint32_t now);
void Vehicle_PiBenchCancel(void);
uint8_t Vehicle_PiBenchStatus(uint8_t *target_cmps, uint32_t *started, const char **reason);
#endif

#ifdef __cplusplus
}
#endif

#endif /* VEHICLE_H */

