#include "actuator_pwm.h"

#include "tim.h"

#define SERVO_MIN_US 800U
#define SERVO_MAX_US 2200U

void ActuatorPwm_Init(void)
{
  (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  __HAL_TIM_MOE_ENABLE(&htim1);
}

void ActuatorPwm_SetServoUs(uint8_t index0_3, uint16_t pulse_us)
{
  uint32_t cmp;
  uint32_t arr;

  if (pulse_us < SERVO_MIN_US)
  {
    pulse_us = SERVO_MIN_US;
  }
  if (pulse_us > SERVO_MAX_US)
  {
    pulse_us = SERVO_MAX_US;
  }

  /* TIM3 tick = 1 µs, period 20 ms -> CCR ≈ pulse width in µs. */
  cmp = pulse_us;
  if (cmp > __HAL_TIM_GET_AUTORELOAD(&htim3))
  {
    cmp = __HAL_TIM_GET_AUTORELOAD(&htim3);
  }

  switch (index0_3)
  {
    case 0:
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, cmp);
      break;
    case 1:
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, cmp);
      break;
    case 2:
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, cmp);
      break;
    default:
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, cmp);
      break;
  }
}

void ActuatorPwm_SetPushDuty(uint16_t duty0_1000)
{
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
  uint32_t cmp;

  if (duty0_1000 > ACTUATOR_PUSH_PWM_MAX)
  {
    duty0_1000 = ACTUATOR_PUSH_PWM_MAX;
  }
  cmp = ((uint32_t)duty0_1000 * arr) / ACTUATOR_PUSH_PWM_MAX;
  if (cmp > __HAL_TIM_GET_AUTORELOAD(&htim1))
  {
    cmp = __HAL_TIM_GET_AUTORELOAD(&htim1);
  }
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, cmp);
}
