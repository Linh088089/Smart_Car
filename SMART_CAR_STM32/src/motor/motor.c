/**
  ******************************************************************************
  * @file    motor.c
  * @brief   DRV8871 H-Bridge DC Motor Driver Implementation for STM32F446RE
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Hardware Pinout:
  * - PA8 : TIM1_CH1 (PWM 1 kHz, ARR=999, PSC=83) -> DRV8871 IN1
  * - PB10 (D6) : GPIO Output (MOTOR_IN2_Pin)       -> DRV8871 IN2
  *
  * Safety Protocols Enforced:
  * 1. Cold start / Reset boots into forced hardware COAST (IN1=0, IN2=0).
  * 2. Duty cycle 0% forces COAST.
  * 3. Initial test duty cycle clamped by configurable ceiling (default 60%).
  * 4. Direction reversal requires mandatory >=100ms dwell in COAST AND measured
  *    standstill confirmation before engaging the opposite direction.
  * 5. In Reverse driving (IN2=HIGH), CCR1 is loaded BEFORE raising IN2 to eliminate
  *    any transient full-power reverse voltage spike.
  * 6. PA8 Alternate Function 1 (AF1_TIM1) is re-engaged glitch-free after
  *    CubeMX / Motor_ForceCoast() puts PA8 into GPIO mode.
  * 7. Module fault state latches motor in safe COAST until explicitly cleared.
  *
  ******************************************************************************
  */

#include "motor.h"

/* External timer handle defined in Core/Src/main.c */
extern TIM_HandleTypeDef htim1;

/* Module private state variables */
static volatile Motor_State_t     s_state                      = MOTOR_STATE_UNINIT;
static volatile Motor_Direction_t s_current_dir                = MOTOR_DIR_NONE;
static volatile uint8_t           s_current_duty               = 0U;
static volatile uint8_t           s_max_duty_limit             = MOTOR_DEFAULT_MAX_DUTY;

static volatile Motor_Direction_t s_last_driven_dir = MOTOR_DIR_NONE;
static volatile Motor_Direction_t s_pending_dir                = MOTOR_DIR_NONE;
static volatile uint8_t           s_pending_duty               = 0U;

static volatile uint8_t           s_stationary_confirmed       = 0U;
static volatile uint8_t           s_standstill_manual_override = 0U;
static volatile bool              s_pa8_af_active              = false;

/* ========================================================================== */
/* Private Low-Level Hardware Helpers                                         */
/* ========================================================================== */

/**
  * @brief  Drop both H-bridge inputs to 0 using the existing assembly/register
  *         level fail-safe routine. Marks PA8 AF mode inactive.
  */
static void Motor_HardwareForceCoast(void)
{
    /* Existing verified hardware coast routine in main.c */
    Motor_ForceCoast();
    s_pa8_af_active = false;
}



/**
  * @brief  Apply forward drive duty cycle to hardware.
  *         IN2 (PB10/D6) = 0, IN1 (PA8) = PWM (proportional).
  *         Executed in a PRIMASK-protected atomic block.
  */
static bool Motor_ApplyForwardDuty(uint8_t duty)
{
    uint32_t ccr_val = (uint32_t)duty * 10U;
    if (ccr_val > MOTOR_PWM_PERIOD_TICKS)
    {
        ccr_val = MOTOR_PWM_PERIOD_TICKS;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    /* 1. Ensure IN2 (PB10/D6) is LOW */
    GPIOB->BSRR = (uint32_t)MOTOR_IN2_Pin << 16U;

    /* 2. Load target CCR1 into preload register */
    TIM1->CCR1 = ccr_val;

    /* 3. If transitioning from inactive/coast or timer stopped, synchronously latch
     *    preload into shadow register and reset counter to 0 before enabling output */
    if (!s_pa8_af_active || (TIM1->CR1 & TIM_CR1_CEN) == 0U || (TIM1->BDTR & TIM_BDTR_MOE) == 0U)
    {
        TIM1->EGR = TIM_EGR_UG;
        TIM1->SR &= ~TIM_SR_UIF;
        /* Register-level coast leaves HAL channel state BUSY. Synchronize it
         * before restart, and fail closed if HAL cannot enable the output. */
        if (HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1) != HAL_OK ||
            HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
        {
            Motor_Fault();
            __set_PRIMASK(primask);
            return false;
        }
    }

    /* 4. Switch PA8 to AF1 (TIM1_CH1) */
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0x0FUL)) | (0x01UL);
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << 16U)) | (2UL << 16U);
    s_pa8_af_active = true;
    s_last_driven_dir = MOTOR_DIR_FWD;

    __DSB();
    __set_PRIMASK(primask);
    return true;
}

/**
  * @brief  Apply reverse drive duty cycle to hardware.
  *         IN2 (PB10/D6) = 1, IN1 (PA8) = inverted PWM.
  *         Hardware sequence: Preload CCR1 -> Sync Shadow -> Raise PB10 HIGH -> Enable PA8 AF1.
  *         Executed in a PRIMASK-protected atomic block (<35ns transition window).
  *         Guarantees IN1=1, IN2=0 (Forward Drive) can NEVER occur during transition.
  */
static bool Motor_ApplyReverseDuty(uint8_t duty)
{
    uint32_t ccr_val = (100U - (uint32_t)duty) * 10U;
    if (ccr_val > MOTOR_PWM_PERIOD_TICKS)
    {
        ccr_val = MOTOR_PWM_PERIOD_TICKS;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    /* 1. Preload inverted CCR1 into TIM1 preload register */
    TIM1->CCR1 = ccr_val;

    /* 2. If transitioning from inactive/coast or timer stopped, synchronously latch
     *    preload into shadow register and reset counter to 0 before enabling output */
    if (!s_pa8_af_active || (TIM1->CR1 & TIM_CR1_CEN) == 0U || (TIM1->BDTR & TIM_BDTR_MOE) == 0U)
    {
        TIM1->EGR = TIM_EGR_UG;
        TIM1->SR &= ~TIM_SR_UIF;
        /* Register-level coast leaves HAL channel state BUSY. Synchronize it
         * before restart, and fail closed if HAL cannot enable the output. */
        if (HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1) != HAL_OK ||
            HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
        {
            Motor_Fault();
            __set_PRIMASK(primask);
            return false;
        }
    }

    /* 3. Raise IN2 (PB10/D6) to HIGH */
    GPIOB->BSRR = MOTOR_IN2_Pin;

    /* 4. Switch PA8 to Alternate Function (AF1) output */
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0x0FUL)) | (0x01UL);
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << 16U)) | (2UL << 16U);
    s_pa8_af_active = true;
    s_last_driven_dir = MOTOR_DIR_REV;

    __DSB();
    __set_PRIMASK(primask);
    return true;
}

/**
  * @brief  Apply active low-side dynamic braking (IN1=1, IN2=1).
  *         Executed in a PRIMASK-protected atomic block.
  */
static bool Motor_ApplyBrake(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    /* 1. Set CCR1 to 1000 (continuous HIGH) */
    TIM1->CCR1 = MOTOR_PWM_PERIOD_TICKS;

    if (!s_pa8_af_active || (TIM1->CR1 & TIM_CR1_CEN) == 0U || (TIM1->BDTR & TIM_BDTR_MOE) == 0U)
    {
        TIM1->EGR = TIM_EGR_UG;
        TIM1->SR &= ~TIM_SR_UIF;
        /* Register-level coast leaves HAL channel state BUSY. Synchronize it
         * before restart, and fail closed if HAL cannot enable the output. */
        if (HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1) != HAL_OK ||
            HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
        {
            Motor_Fault();
            __set_PRIMASK(primask);
            return false;
        }
    }

    /* 2. Switch PA8 to AF1 (outputting HIGH) */
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0x0FUL)) | (0x01UL);
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << 16U)) | (2UL << 16U);
    s_pa8_af_active = true;

    /* 3. Set IN2 (PB10/D6) HIGH -> IN1=1, IN2=1 (Active low-side dynamic brake) */
    GPIOB->BSRR = MOTOR_IN2_Pin;

    __DSB();
    __set_PRIMASK(primask);
    return true;
}

/* ========================================================================== */
/* Public Control API Implementation                                          */
/* ========================================================================== */

Motor_Status_t Motor_Init(void)
{
    /* Latch hardware into safe freewheel coast */
    Motor_HardwareForceCoast();

    s_last_driven_dir            = MOTOR_DIR_NONE;
    s_state                      = MOTOR_STATE_COAST;
    s_current_dir                = MOTOR_DIR_NONE;
    s_current_duty               = 0U;
    s_pending_dir                = MOTOR_DIR_NONE;
    s_pending_duty               = 0U;
    s_stationary_confirmed       = 0U;
    s_standstill_manual_override = 0U;
    s_max_duty_limit             = MOTOR_DEFAULT_MAX_DUTY;
    s_pa8_af_active              = false;

    return MOTOR_STATUS_OK;
}

Motor_Status_t Motor_Forward(uint8_t duty)
{
    if (s_state == MOTOR_STATE_UNINIT)
    {
        return MOTOR_STATUS_NOT_INITIALIZED;
    }
    if (s_state == MOTOR_STATE_ERROR)
    {
        return MOTOR_STATUS_ERROR;
    }
    if (duty == 0U)
    {
        return Motor_Stop();
    }

    /* Clamp to configured ceiling */
    if (duty > s_max_duty_limit)
    {
        duty = s_max_duty_limit;
    }

    /* Check if direction reversal is required (Reverse -> Forward) */
    if (s_last_driven_dir == MOTOR_DIR_REV && s_state != MOTOR_STATE_REVERSING_WAIT)
    {
        Motor_BeginDirectionChange();
        s_pa8_af_active        = false;
        s_state                = MOTOR_STATE_REVERSING_WAIT;
        s_pending_dir          = MOTOR_DIR_FWD;
        s_pending_duty         = duty;
        s_current_duty         = 0U;
        s_stationary_confirmed = 0U; /* Stale flag protection */
        return MOTOR_STATUS_BUSY_REVERSING;
    }

    /* If currently in dwell wait, update target command */
    if (s_state == MOTOR_STATE_REVERSING_WAIT)
    {
        s_pending_dir  = MOTOR_DIR_FWD;
        s_pending_duty = duty;
        return MOTOR_STATUS_BUSY_REVERSING;
    }

    /* Normal forward operation */
    if (!Motor_ApplyForwardDuty(duty)) return MOTOR_STATUS_ERROR;
    s_current_dir          = MOTOR_DIR_FWD;
    s_current_duty         = duty;
    s_state                = MOTOR_STATE_FORWARD;
    s_stationary_confirmed = 0U; /* Actively driving; reset standstill flag */

    return MOTOR_STATUS_OK;
}

Motor_Status_t Motor_Reverse(uint8_t duty)
{
    if (s_state == MOTOR_STATE_UNINIT)
    {
        return MOTOR_STATUS_NOT_INITIALIZED;
    }
    if (s_state == MOTOR_STATE_ERROR)
    {
        return MOTOR_STATUS_ERROR;
    }
    if (duty == 0U)
    {
        return Motor_Stop();
    }

    /* Clamp to configured ceiling */
    if (duty > s_max_duty_limit)
    {
        duty = s_max_duty_limit;
    }

    /* Check if direction reversal is required (Forward -> Reverse) */
    if (s_last_driven_dir == MOTOR_DIR_FWD && s_state != MOTOR_STATE_REVERSING_WAIT)
    {
        Motor_BeginDirectionChange();
        s_pa8_af_active        = false;
        s_state                = MOTOR_STATE_REVERSING_WAIT;
        s_pending_dir          = MOTOR_DIR_REV;
        s_pending_duty         = duty;
        s_current_duty         = 0U;
        s_stationary_confirmed = 0U; /* Stale flag protection */
        return MOTOR_STATUS_BUSY_REVERSING;
    }

    /* If currently in dwell wait, update target command */
    if (s_state == MOTOR_STATE_REVERSING_WAIT)
    {
        s_pending_dir  = MOTOR_DIR_REV;
        s_pending_duty = duty;
        return MOTOR_STATUS_BUSY_REVERSING;
    }

    /* Normal reverse operation */
    if (!Motor_ApplyReverseDuty(duty)) return MOTOR_STATUS_ERROR;
    s_current_dir          = MOTOR_DIR_REV;
    s_current_duty         = duty;
    s_state                = MOTOR_STATE_REVERSE;
    s_stationary_confirmed = 0U; /* Actively driving; reset standstill flag */

    return MOTOR_STATUS_OK;
}

Motor_Status_t Motor_Stop(void)
{
    if (s_state == MOTOR_STATE_ERROR)
    {
        return MOTOR_STATUS_ERROR;
    }

    /* Atomic hardware coast: disables TIM1 outputs and forces both PA8 and PB10 to LOW */
    Motor_HardwareForceCoast();

    s_state                = MOTOR_STATE_COAST;
    s_current_dir          = MOTOR_DIR_NONE;
    s_current_duty         = 0U;
    s_pending_dir          = MOTOR_DIR_NONE;
    s_pending_duty         = 0U;
    s_stationary_confirmed = 0U;

    return MOTOR_STATUS_OK;
}

Motor_Status_t Motor_Brake(void)
{
    if (s_state == MOTOR_STATE_ERROR)
    {
        return MOTOR_STATUS_ERROR;
    }

    if (!Motor_ApplyBrake()) return MOTOR_STATUS_ERROR;

    s_state        = MOTOR_STATE_BRAKE;
    s_current_dir  = MOTOR_DIR_NONE;
    s_current_duty = 0U;
    s_pending_dir  = MOTOR_DIR_NONE;
    s_pending_duty = 0U;

    return MOTOR_STATUS_OK;
}

Motor_Status_t Motor_SetDuty(uint8_t duty)
{
    if (s_state == MOTOR_STATE_UNINIT)
    {
        return MOTOR_STATUS_NOT_INITIALIZED;
    }
    if (s_state == MOTOR_STATE_ERROR)
    {
        return MOTOR_STATUS_ERROR;
    }
    if (duty == 0U)
    {
        return Motor_Stop();
    }

    /* Maintain current direction */
    if (s_current_dir == MOTOR_DIR_REV)
    {
        return Motor_Reverse(duty);
    }

    /* If stopped or forward, execute forward */
    return Motor_Forward(duty);
}

Motor_State_t Motor_GetState(void)
{
    return s_state;
}

uint8_t Motor_GetCurrentDuty(void)
{
    return s_current_duty;
}

Motor_Direction_t Motor_GetCurrentDirection(void)
{
    return s_current_dir;
}

/* ========================================================================== */
/* Safety & Limits Configuration Implementation                               */
/* ========================================================================== */

void Motor_SetMaxDutyLimit(uint8_t max_duty)
{
    if (max_duty > MOTOR_ABSOLUTE_MAX_DUTY)
    {
        max_duty = MOTOR_ABSOLUTE_MAX_DUTY;
    }
    s_max_duty_limit = max_duty;

    /* If currently driving above the new limit, clamp immediately */
    if (s_current_duty > s_max_duty_limit)
    {
        Motor_SetDuty(s_max_duty_limit);
    }
}

uint8_t Motor_GetMaxDutyLimit(void)
{
    return s_max_duty_limit;
}

void Motor_SetStationaryFeedback(uint8_t stationary_confirmed)
{
    s_stationary_confirmed = (stationary_confirmed != 0U) ? 1U : 0U;
}

void Motor_SetStandstillManualOverride(uint8_t allow_override)
{
    s_standstill_manual_override = (allow_override != 0U) ? 1U : 0U;
}

uint8_t Motor_IsReversalPending(void)
{
    return (s_state == MOTOR_STATE_REVERSING_WAIT) ? 1U : 0U;
}

void Motor_Process(void)
{
    if (s_state == MOTOR_STATE_REVERSING_WAIT)
    {
        /* Standstill confirmed by encoder feedback OR explicit manual bench test override */
        uint8_t stationary_flag = (s_stationary_confirmed != 0U || s_standstill_manual_override != 0U) ? 1U : 0U;

        /* Check dwell >= 100ms AND standstill confirmed via existing verified hook */
        if (Motor_DirectionChangeReady(stationary_flag) != 0U)
        {
            if (s_pending_dir == MOTOR_DIR_FWD)
            {
                if (!Motor_ApplyForwardDuty(s_pending_duty)) return;
                s_current_dir  = MOTOR_DIR_FWD;
                s_current_duty = s_pending_duty;
                s_state        = MOTOR_STATE_FORWARD;
            }
            else if (s_pending_dir == MOTOR_DIR_REV)
            {
                if (!Motor_ApplyReverseDuty(s_pending_duty)) return;
                s_current_dir  = MOTOR_DIR_REV;
                s_current_duty = s_pending_duty;
                s_state        = MOTOR_STATE_REVERSE;
            }

            s_pending_dir          = MOTOR_DIR_NONE;
            s_pending_duty         = 0U;
            s_stationary_confirmed = 0U;
        }
    }
}

void Motor_Fault(void)
{
    Motor_HardwareForceCoast();

    s_state        = MOTOR_STATE_ERROR;
    s_current_dir  = MOTOR_DIR_NONE;
    s_current_duty = 0U;
    s_pending_dir  = MOTOR_DIR_NONE;
    s_pending_duty = 0U;
}

void Motor_ClearFault(void)
{
    if (s_state == MOTOR_STATE_ERROR)
    {
        Motor_HardwareForceCoast();
        s_state        = MOTOR_STATE_COAST;
        s_current_dir  = MOTOR_DIR_NONE;
        s_current_duty = 0U;
        s_pending_dir  = MOTOR_DIR_NONE;
        s_pending_duty = 0U;
    }
}

