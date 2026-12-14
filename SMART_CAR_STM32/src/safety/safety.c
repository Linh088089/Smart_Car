/**
  ******************************************************************************
  * @file    safety.c
  * @brief   System Safety Supervisor & Fault Management Implementation
  *          Smart Car System - Project DOAN2 (Task 05)
  ******************************************************************************
  */

#include "safety.h"
#include "motor.h"
#include "servo.h"
#include "encoder.h"
#include "can_protocol.h"
#include <string.h>

/* Private module state */
static volatile bool    s_is_estop_latched  = false;
static volatile uint8_t s_fault_flags       = SAFETY_FAULT_NONE;
static volatile bool    s_is_safe_to_drive  = false;

/* Sequence number tracking */
static uint8_t s_last_valid_seq  = 0U;
static bool    s_seq_initialized = false;

/* ========================================================================== */
/* Public Safety Supervisor Implementation                                    */
/* ========================================================================== */

Safety_Status_t Safety_Init(void)
{
    s_is_estop_latched  = false;
    s_fault_flags       = SAFETY_FAULT_NONE;
    s_is_safe_to_drive  = false;

    s_last_valid_seq    = 0U;
    s_seq_initialized   = false;

    return SAFETY_STATUS_OK;
}

Safety_Status_t Safety_Process(uint32_t current_tick_ms)
{
    (void)current_tick_ms;

    /* 1. Evaluate E-Stop assertions */
    CAN_EStopCommand_t estop_cmd;
    if (CAN_Protocol_GetEStopStatus(&estop_cmd) == CAN_STATUS_OK)
    {
        if (estop_cmd.is_active || (CAN_Protocol_GetFaultFlags() & CAN_FAULT_FLAG_ESTOP) != 0U)
        {
            s_is_estop_latched = true;
        }
    }

    if (s_is_estop_latched)
    {
        s_fault_flags |= SAFETY_FAULT_ESTOP;
    }
    else
    {
        s_fault_flags &= ~SAFETY_FAULT_ESTOP;
    }

    /* 2. Evaluate CAN Bus Link State & Heartbeat */
    CAN_LinkState_t link = CAN_Protocol_GetLinkState();
    if (link == CAN_LINK_BUS_OFF)
    {
        s_fault_flags |= SAFETY_FAULT_BUS_OFF;
    }
    else
    {
        s_fault_flags &= ~SAFETY_FAULT_BUS_OFF;
    }

    if (link == CAN_LINK_TIMEOUT || link == CAN_LINK_DISCONNECTED)
    {
        s_fault_flags |= SAFETY_FAULT_HEARTBEAT_TIMEOUT;
    }
    else
    {
        s_fault_flags &= ~SAFETY_FAULT_HEARTBEAT_TIMEOUT;
    }

    /* 3. Evaluate Drive Command Freshness (200 ms timeout) */
    if (!CAN_Protocol_IsCommandFresh())
    {
        s_fault_flags |= SAFETY_FAULT_CMD_TIMEOUT;
    }
    else
    {
        s_fault_flags &= ~SAFETY_FAULT_CMD_TIMEOUT;
    }

    /* 4. Evaluate Actuator Health States */
    if (Motor_GetState() == MOTOR_STATE_ERROR)
    {
        s_fault_flags |= SAFETY_FAULT_MOTOR_ERROR;
    }
    else
    {
        s_fault_flags &= ~SAFETY_FAULT_MOTOR_ERROR;
    }

    if (Servo_GetState() == SERVO_STATE_ERROR)
    {
        s_fault_flags |= SAFETY_FAULT_SERVO_ERROR;
    }
    else
    {
        s_fault_flags &= ~SAFETY_FAULT_SERVO_ERROR;
    }

    if (!Encoder_IsFeedbackValid())
    {
        s_fault_flags |= SAFETY_FAULT_ENCODER_STALE;
    }
    else
    {
        s_fault_flags &= ~SAFETY_FAULT_ENCODER_STALE;
    }

    /* 5. Aggregate Safe-To-Drive status */
    /* Note: CMD_TIMEOUT does not permanently fault the vehicle, but prevents driving */
    uint8_t critical_faults = s_fault_flags & (uint8_t)(~SAFETY_FAULT_CMD_TIMEOUT);
    if (!s_is_estop_latched && critical_faults == SAFETY_FAULT_NONE && CAN_Protocol_IsCommandFresh())
    {
        s_is_safe_to_drive = true;
    }
    else
    {
        s_is_safe_to_drive = false;
    }

    if (s_is_estop_latched)
    {
        return SAFETY_STATUS_ESTOP_ACTIVE;
    }
    else if ((s_fault_flags & (SAFETY_FAULT_HEARTBEAT_TIMEOUT | SAFETY_FAULT_CMD_TIMEOUT)) != 0U)
    {
        return SAFETY_STATUS_TIMEOUT;
    }
    else if (critical_faults != SAFETY_FAULT_NONE)
    {
        return SAFETY_STATUS_ERROR;
    }

    return SAFETY_STATUS_OK;
}

void Safety_TriggerEStop(void)
{
    s_is_estop_latched = true;
    s_fault_flags     |= SAFETY_FAULT_ESTOP;
    s_is_safe_to_drive = false;

    /* Immediately command motor to safe Coast */
    Motor_Stop();
    Servo_Disable(); /* Do not command a steering sweep during E-stop. */
}

bool Safety_RequestClearFault(void)
{
    /* Safety Preconditions required to clear latched faults:
     * 1. CAN physical link is healthy (CONNECTED).
     * 2. Motor is confirmed stationary by encoder.
     * 3. Motor commanded duty is zero / neutral.
     * 4. No physical bus-off.
     */
    CAN_LinkState_t link = CAN_Protocol_GetLinkState();
    if (link != CAN_LINK_CONNECTED)
    {
        return false;
    }

    if (Encoder_IsStationary() == 0U)
    {
        return false;
    }

    if (Motor_GetCurrentDuty() != 0U)
    {
        return false;
    }

    if ((s_fault_flags & SAFETY_FAULT_BUS_OFF) != 0U)
    {
        return false;
    }

    /* Clear faults */
    s_is_estop_latched = false;
    s_fault_flags      = SAFETY_FAULT_NONE;

    CAN_Protocol_ClearEStop();
    CAN_Protocol_ClearFaultFlags();
    Motor_ClearFault();

    return true;
}

bool Safety_IsEStopActive(void)
{
    return s_is_estop_latched;
}

bool Safety_IsSafeToDrive(void)
{
    return s_is_safe_to_drive;
}

bool Safety_IsCommandTimedOut(void)
{
    return ((s_fault_flags & SAFETY_FAULT_CMD_TIMEOUT) != 0U);
}

bool Safety_IsHeartbeatTimedOut(void)
{
    return ((s_fault_flags & SAFETY_FAULT_HEARTBEAT_TIMEOUT) != 0U);
}

uint8_t Safety_GetFaultFlags(void)
{
    return s_fault_flags;
}

bool Safety_ValidateSequenceNumber(uint8_t new_seq)
{
    if (!s_seq_initialized)
    {
        s_last_valid_seq  = new_seq;
        s_seq_initialized = true;
        return true;
    }

    /* Reject exact duplicate sequence number (duplicate packet retransmission) */
    if (new_seq == s_last_valid_seq)
    {
        return false;
    }

    /* Calculate unsigned 8-bit delta with rollover support (e.g., 255 -> 0 is delta 1) */
    uint8_t delta = (uint8_t)(new_seq - s_last_valid_seq);

    /* Valid forward window is [1 .. 127] */
    if (delta > 0U && delta < 128U)
    {
        s_last_valid_seq = new_seq;
        return true;
    }

    /* Delta >= 128 indicates stale, out-of-order, or severe backward packet jump */
    return false;
}

void Safety_GetSequenceState(uint8_t *last, bool *initialized)
{
    if (last) *last = s_last_valid_seq;
    if (initialized) *initialized = s_seq_initialized;
}

void Safety_ResetSequenceTracker(void)
{
    s_seq_initialized = false;
    s_last_valid_seq  = 0U;
}

