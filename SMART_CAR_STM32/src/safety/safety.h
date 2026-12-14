/**
  ******************************************************************************
  * @file    safety.h
  * @brief   System Safety Supervisor & Fault Management for STM32F446RE
  *          Smart Car System - Project DOAN2 (Task 05)
  ******************************************************************************
  * @attention
  *
  * Safety Architecture & Responsibility:
  * - Independent monitoring of communication heartbeats and command fresh windows.
  * - Software Emergency Stop (E-Stop) latch management.
  * - Multi-fault detection and aggregation (E-Stop, Timeout, Bus-off, Actuator faults).
  * - Verification of safe clearing conditions (Standstill, Neutral, Connected).
  * - Sequence number deduplication and rollover validation.
  *
  * NOTICE ON FAIL-SAFE LIMITS:
  * - Dynamic back-EMF braking is NOT universally safe for all speeds and drivers.
  *   Therefore, the default safe stopping action is Motor_Stop() (Hi-Z Coast).
  * - Security key 0x55AA prevents accidental bus corruptions from toggling faults,
  *   but is NOT considered cryptographic authentication.
  *
  ******************************************************************************
  */

#ifndef SAFETY_H
#define SAFETY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ========================================================================== */
/* Safety Fault Bitmask Flags                                                 */
/* ========================================================================== */
#define SAFETY_FAULT_NONE               0x00U
#define SAFETY_FAULT_ESTOP              (1U << 0) /*!< E-Stop asserted or latched */
#define SAFETY_FAULT_CMD_TIMEOUT        (1U << 1) /*!< Drive command age > 200 ms */
#define SAFETY_FAULT_HEARTBEAT_TIMEOUT  (1U << 2) /*!< Heartbeat / Link loss > 500 ms */
#define SAFETY_FAULT_BUS_OFF            (1U << 3) /*!< Hardware CAN bus-off state */
#define SAFETY_FAULT_MOTOR_ERROR        (1U << 4) /*!< Motor module reported error */
#define SAFETY_FAULT_SERVO_ERROR        (1U << 5) /*!< Servo module reported error */
#define SAFETY_FAULT_ENCODER_STALE      (1U << 6) /*!< Encoder feedback stale / invalid */
#define SAFETY_FAULT_SEQUENCE_DUP       (1U << 7) /*!< Repeated or out-of-order sequence */

/**
  * @brief Return status codes for Safety API
  */
typedef enum {
    SAFETY_STATUS_OK = 0,
    SAFETY_STATUS_ERROR,
    SAFETY_STATUS_ESTOP_ACTIVE,
    SAFETY_STATUS_TIMEOUT,
    SAFETY_STATUS_INVALID_PARAM
} Safety_Status_t;

/* ========================================================================== */
/* Public Safety Supervisor API                                               */
/* ========================================================================== */

/**
  * @brief  Initialize the safety supervisor module. Clears all faults and latches.
  * @retval Safety_Status_t
  */
Safety_Status_t Safety_Init(void);

/**
  * @brief  Periodic background safety evaluation.
  *         Inspects CAN link, command age, actuator health, and E-Stop state.
  * @param  current_tick_ms Current SysTick timestamp in milliseconds.
  * @retval Safety_Status_t
  */
Safety_Status_t Safety_Process(uint32_t current_tick_ms);

/**
  * @brief  Assert software Emergency Stop. Latches the E-Stop state immediately.
  */
void Safety_TriggerEStop(void);

/**
  * @brief  Attempt to clear latched E-Stop and active recoverable faults.
  *         Only succeeds if vehicle is stationary, neutral commanded, and CAN is connected.
  * @retval true if successfully unlatched and cleared, false if unsafe to clear.
  */
bool Safety_RequestClearFault(void);

/**
  * @brief  Check whether E-Stop is actively latched.
  * @retval true if latched, false otherwise.
  */
bool Safety_IsEStopActive(void);

/**
  * @brief  Check whether all safety criteria are met to permit motor motion.
  * @retval true if safe to drive, false otherwise.
  */
bool Safety_IsSafeToDrive(void);

/**
  * @brief  Query if the manual drive command has timed out (> 200 ms).
  * @retval true if timed out, false if fresh.
  */
bool Safety_IsCommandTimedOut(void);

/**
  * @brief  Query if the CAN bus link or gateway heartbeat has timed out (> 500 ms).
  * @retval true if link timed out, false if active.
  */
bool Safety_IsHeartbeatTimedOut(void);

/**
  * @brief  Get aggregated system fault bitmask flags.
  * @retval uint8_t bitmask (SAFETY_FAULT_*).
  */
uint8_t Safety_GetFaultFlags(void);

/**
  * @brief  Validate incoming rolling sequence number with 8-bit rollover support.
  *         Rejects duplicate packets (same sequence number) within a session.
  * @param  new_seq Incoming sequence number (0..255).
  * @retval true if sequence is a valid forward progression, false if duplicate or invalid.
  */
bool Safety_ValidateSequenceNumber(uint8_t new_seq);

/**
  * @brief  Reset sequence tracker (e.g. on session start or reconnect).
  */
void Safety_ResetSequenceTracker(void);
void Safety_GetSequenceState(uint8_t *last, bool *initialized);   /* read-only diagnostic */

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_H */

