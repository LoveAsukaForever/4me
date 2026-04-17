#ifndef ACTUATOR_PWM_H
#define ACTUATOR_PWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/** TIM3: 50 Hz servo PWM, pulse width typically 1000–2000 µs. */
void ActuatorPwm_Init(void);
void ActuatorPwm_SetServoUs(uint8_t index0_3, uint16_t pulse_us);

/** TIM1: push-rod bridge PWM, duty 0 … ACTUATOR_PUSH_PWM_MAX -> 0 … full ARR. */
#define ACTUATOR_PUSH_PWM_MAX 1000U
void ActuatorPwm_SetPushDuty(uint16_t duty0_1000);

#ifdef __cplusplus
}
#endif

#endif /* ACTUATOR_PWM_H */
