#ifndef CONTROL_DATA_H
#define CONTROL_DATA_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** Legacy single-axis demo (TIM2 PWM + fake encoder). */
typedef struct
{
  float targetPosition;
  float targetVelocity;
  uint32_t timestampMs;
} MotorTarget_t;

/**
 * Full robot command aligned with project hardware:
 * - chassis: Vx, Vy, Wz -> three M3508 on CAN1 (omni) via speed loop
 * - CAN2: up to 4 torques (conveyor M3508, M2006 pairs, etc.)
 * - TIM3: four servos (pan, tilt, grip, spare) pulse width us
 * - TIM1: electric push rod PWM duty
 */
typedef struct
{
  float targetPosition;
  float targetVelocity;
  float vx;
  float vy;
  float wz;
  /** Host /action via msg_id 0x02: 0=idle, 1=planning, 2=pickup, 3=shoot. */
  uint8_t action_flag;
  uint16_t servo_us[4];
  uint16_t push_duty;
  int16_t can2_torque[4];
  uint32_t timestampMs;
} RobotCommand_t;

typedef struct
{
  int32_t encoderCount;
  int16_t encoderDelta;
  uint8_t limitSwitchState;
  float measuredVelocity;
  int16_t wheel_rpm[3];
  int16_t can2_rpm[4];
  uint32_t timestampMs;
} SensorData_t;

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_DATA_H */
