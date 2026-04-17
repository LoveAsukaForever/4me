/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "queue.h"
#include "control_data.h"
#include "ros_bridge.h"
#include "uart_cmd_rx.h"
#ifndef ROS_BRIDGE_ENABLE_ROSSERIAL
#define ROS_BRIDGE_ENABLE_ROSSERIAL 0
#endif
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "dji_can.h"
#include "chassis_kinematics.h"
#include "actuator_pwm.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <limits.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  float kp;
  float ki;
  float kd;
  float integral;
  float previousError;
} PidController_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_PWM_TIMER               (&htim2)
#define MOTOR_PWM_CHANNEL             TIM_CHANNEL_1
#define MOTOR_PWM_PERIOD_TICKS        999U
#define LIMIT_SWITCH_GPIO_PORT        GPIOC
#define LIMIT_SWITCH_0_PIN            GPIO_PIN_0
#define LIMIT_SWITCH_1_PIN            GPIO_PIN_1
#define LIMIT_SWITCH_2_PIN            GPIO_PIN_2
#define LIMIT_SWITCH_3_PIN            GPIO_PIN_3
#define COMM_TX_BUFFER_SIZE           96U

/* Link watchdog: no valid C,P=,V= for this long -> PWM off */
#define COMM_TIMEOUT_MS               250U
/* After reset, allow this time for first command before stopping output */
#define LINK_GRACE_BEFORE_FIRST_CMD_MS 800U

/* Position target slew limit (units/sec, same as encoder/P units) */
#define TARGET_POS_SLEW_PER_SEC       8000.0f
/* Add V * gain to PID output (tune with your P/V semantics) */
#define VELOCITY_FF_GAIN              0.15f
#define PID_INTEGRAL_CLAMP            400.0f

/* CAN1: three M3508 omni wheels — speed loop (tune on vehicle). */
#define CHASSIS_WHEEL_BASE_SCALE      0.35f
#define CHASSIS_RPM_PER_UNIT          180.0f
#define CHASSIS_WHL_KP                12.0f
#define CHASSIS_WHL_KI                0.4f
#define CHASSIS_WHL_I_CLAMP           8000.0f
#define CHASSIS_IQ_CLAMP              12000

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
QueueHandle_t xQueueRobotCommand = NULL;
QueueHandle_t xQueueSensorData = NULL;

static TaskHandle_t motorControlTaskHandle = NULL;
static TaskHandle_t sensorReadTaskHandle = NULL;
static TaskHandle_t commandParseTaskHandle = NULL;
static TaskHandle_t communicationTaskHandle = NULL;
static TaskHandle_t actionTaskHandle = NULL;

static volatile SensorData_t g_latestSensorData = {0};
static volatile RobotCommand_t g_latestRobotCommand = {0};

/* Action outputs override (applied in MotorControlTask). */
static volatile bool g_actionPushOverrideEn = false;
static volatile uint16_t g_actionPushOverrideDuty = 0U;
static volatile bool g_actionServoOverrideEn = false;
static volatile uint16_t g_actionServoUs[4] = {1500U, 1500U, 1500U, 1500U};
static volatile bool g_actionCan2OverrideEn = false;
static volatile int16_t g_actionCan2Torque[4] = {0, 0, 0, 0};

/* Motor task period jitter (FreeRTOS ticks): for thesis / debugger Live Watch. */
static volatile int32_t g_motorPeriodJitterMinTicks = INT32_MAX;
static volatile int32_t g_motorPeriodJitterMaxTicks = INT32_MIN;
static volatile int32_t g_motorPeriodJitterLastErrTicks = 0;
static volatile uint32_t g_motorPeriodJitterSampleCount = 0U;

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void MotorControlTask(void *argument);
static void SensorReadTask(void *argument);
static void CommandParseTask(void *argument);
static void CommunicationTask(void *argument);
static void ActionTask(void *argument);
static void Action_ClearCan2Override(void);
static float PID_Compute(PidController_t *pid, float target, float measured, float dtSec);
static void PID_Reset(PidController_t *pid);
static uint16_t MotorControlToPwmTicks(float controlOutput);
static bool MotorLinkOk(uint32_t nowMs);
static int16_t ClampMotorIq(float x);

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  (void)HAL_TIM_PWM_Start(MOTOR_PWM_TIMER, MOTOR_PWM_CHANNEL);
  DjiCan_Init();
  ActuatorPwm_Init();

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  xQueueRobotCommand = xQueueCreate(1, sizeof(RobotCommand_t));
  xQueueSensorData = xQueueCreate(1, sizeof(SensorData_t));
  UartCmdRx_Init();
  UartCmdRx_SeedDefaultCommand();
  RosBridge_Init();
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* Motor highest among control; comm lowest */
  xTaskCreate(MotorControlTask, "MotorCtrl", 256, NULL, tskIDLE_PRIORITY + 5U, &motorControlTaskHandle);
  xTaskCreate(CommandParseTask, "CmdParse", 256, NULL, tskIDLE_PRIORITY + 4U, &commandParseTaskHandle);
  xTaskCreate(SensorReadTask, "SensorRead", 256, NULL, tskIDLE_PRIORITY + 3U, &sensorReadTaskHandle);
  xTaskCreate(ActionTask, "Action", 256, NULL, tskIDLE_PRIORITY + 3U, &actionTaskHandle);
  xTaskCreate(CommunicationTask, "Comm", 256, NULL, tskIDLE_PRIORITY + 2U, &communicationTaskHandle);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void Action_ClearCan2Override(void)
{
  uint8_t ci;
  for (ci = 0U; ci < 4U; ci++)
  {
    g_actionCan2Torque[ci] = 0;
  }
}

static void PID_Reset(PidController_t *pid)
{
  pid->integral = 0.0f;
  pid->previousError = 0.0f;
}

static float PID_Compute(PidController_t *pid, float target, float measured, float dtSec)
{
  float error = target - measured;
  float derivative;
  float output;

  pid->integral += error * dtSec;
  if (pid->integral > PID_INTEGRAL_CLAMP)
  {
    pid->integral = PID_INTEGRAL_CLAMP;
  }
  if (pid->integral < -PID_INTEGRAL_CLAMP)
  {
    pid->integral = -PID_INTEGRAL_CLAMP;
  }
  derivative = (error - pid->previousError) / dtSec;
  output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);
  pid->previousError = error;

  return output;
}

static bool MotorLinkOk(uint32_t nowMs)
{
  const uint32_t last = UartCmdRx_GetLastCommandTickMs();

  if (last == 0U)
  {
    return (nowMs < LINK_GRACE_BEFORE_FIRST_CMD_MS);
  }
  return ((uint32_t)(nowMs - last) <= COMM_TIMEOUT_MS);
}

static uint16_t MotorControlToPwmTicks(float controlOutput)
{
  float pwm = controlOutput;

  if (pwm < 0.0f)
  {
    pwm = 0.0f;
  }
  if (pwm > (float)MOTOR_PWM_PERIOD_TICKS)
  {
    pwm = (float)MOTOR_PWM_PERIOD_TICKS;
  }

  return (uint16_t)pwm;
}

static int16_t ClampMotorIq(float x)
{
  if (x > (float)CHASSIS_IQ_CLAMP)
  {
    return (int16_t)CHASSIS_IQ_CLAMP;
  }
  if (x < -(float)CHASSIS_IQ_CLAMP)
  {
    return (int16_t)-CHASSIS_IQ_CLAMP;
  }
  return (int16_t)x;
}

static void MotorControlTask(void *argument)
{
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(5U);
  static TickType_t s_prevLoopTick = 0U;
  const float dtSec = 0.005f;
  RobotCommand_t cmd = {0};
  SensorData_t sensor = {0};
  PidController_t pid = {
    .kp = 0.8f,
    .ki = 0.05f,
    .kd = 0.01f,
    .integral = 0.0f,
    .previousError = 0.0f
  };
  float measuredPosition;
  float controlOutput;
  float pos_cmd_filtered = 0.0f;
  uint16_t pwmTicks;
  uint32_t nowMs;
  bool slew_aligned = false;
  static float s_wheelIntegral[3] = {0};
  static bool s_prevChassisActive = false;
  DjiMotorFeedback_t fb1[8];

  (void)argument;

  for (;;)
  {
    TickType_t loopTick = xTaskGetTickCount();
    int32_t errTicks = 0;

    if (s_prevLoopTick != 0U)
    {
      TickType_t dtTicks = loopTick - s_prevLoopTick;
      errTicks = (int32_t)dtTicks - (int32_t)period;
      g_motorPeriodJitterLastErrTicks = errTicks;
      g_motorPeriodJitterSampleCount++;
      if (errTicks < g_motorPeriodJitterMinTicks)
      {
        g_motorPeriodJitterMinTicks = errTicks;
      }
      if (errTicks > g_motorPeriodJitterMaxTicks)
      {
        g_motorPeriodJitterMaxTicks = errTicks;
      }
    }
    s_prevLoopTick = loopTick;

    float trans;
    bool chassis_active;
    float vx_eff;
    float vy_eff;
    float wz_eff;

    (void)xQueuePeek(xQueueRobotCommand, &cmd, 0U);
    (void)xQueuePeek(xQueueSensorData, &sensor, 0U);

    /* Fusion rules (host /action + /cmd_vel, serial_hw msg 0x02):
     * - action=0 (idle) or 1 (planning): chassis follows /cmd_vel as commanded
     * - action=2 (pickup): chassis allowed, speed scaled for safer approach
     * - action=3 (shoot): chassis vx/vy/wz forced to 0; ActionTask runs shoot I/O
     */
    vx_eff = cmd.vx;
    vy_eff = cmd.vy;
    wz_eff = cmd.wz;
    if (cmd.action_flag == 3U)
    {
      vx_eff = 0.0f;
      vy_eff = 0.0f;
      wz_eff = 0.0f;
    }
    else if (cmd.action_flag == 2U)
    {
      const float k = 0.35f;
      vx_eff *= k;
      vy_eff *= k;
      wz_eff *= k;
    }

    trans = fabsf(vx_eff) + fabsf(vy_eff) + fabsf(wz_eff);
    chassis_active = (trans > 1e-4f);

    if (chassis_active && (!s_prevChassisActive))
    {
      memset(s_wheelIntegral, 0, sizeof(s_wheelIntegral));
    }
    if ((!chassis_active) && s_prevChassisActive)
    {
      slew_aligned = false;
    }
    s_prevChassisActive = chassis_active;

    measuredPosition = (float)sensor.encoderCount;
    nowMs = HAL_GetTick();

    if (!MotorLinkOk(nowMs))
    {
      int16_t z8[8] = {0};

      PID_Reset(&pid);
      slew_aligned = false;
      s_prevChassisActive = false;
      pos_cmd_filtered = measuredPosition;
      __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIMER, MOTOR_PWM_CHANNEL, 0U);
      memset(s_wheelIntegral, 0, sizeof(s_wheelIntegral));
      DjiCan_SetCan1TorqueAll(z8);
      DjiCan_SetCan2TorqueAll(z8);
      DjiCan_FlushTx();
      ActuatorPwm_SetServoUs(0, 1500U);
      ActuatorPwm_SetServoUs(1, 1500U);
      ActuatorPwm_SetServoUs(2, 1500U);
      ActuatorPwm_SetServoUs(3, 1500U);
      ActuatorPwm_SetPushDuty(0U);
      g_latestRobotCommand = cmd;
      vTaskDelayUntil(&lastWakeTime, period);
      continue;
    }

    {
      int16_t iq1[8] = {0};
      int16_t iq2[8] = {0};

      memcpy(iq2, cmd.can2_torque, sizeof(cmd.can2_torque));
      if (g_actionCan2OverrideEn)
      {
        uint8_t ci;
        for (ci = 0U; ci < 4U; ci++)
        {
          iq2[ci] = g_actionCan2Torque[ci];
        }
      }

      if (chassis_active)
      {
        float w0, w1, w2;
        float t0, t1, t2;
        float err0, err1, err2;

        __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIMER, MOTOR_PWM_CHANNEL, 0U);
        ChassisOmni3_VelToWheels(vx_eff, vy_eff, wz_eff, CHASSIS_WHEEL_BASE_SCALE, &w0, &w1, &w2);
        t0 = w0 * CHASSIS_RPM_PER_UNIT;
        t1 = w1 * CHASSIS_RPM_PER_UNIT;
        t2 = w2 * CHASSIS_RPM_PER_UNIT;

        DjiCan_GetCan1Feedback(fb1);
        err0 = t0 - (float)fb1[0].rpm;
        err1 = t1 - (float)fb1[1].rpm;
        err2 = t2 - (float)fb1[2].rpm;
        s_wheelIntegral[0] += err0 * dtSec;
        s_wheelIntegral[1] += err1 * dtSec;
        s_wheelIntegral[2] += err2 * dtSec;
        if (s_wheelIntegral[0] > CHASSIS_WHL_I_CLAMP)
        {
          s_wheelIntegral[0] = CHASSIS_WHL_I_CLAMP;
        }
        if (s_wheelIntegral[0] < -CHASSIS_WHL_I_CLAMP)
        {
          s_wheelIntegral[0] = -CHASSIS_WHL_I_CLAMP;
        }
        if (s_wheelIntegral[1] > CHASSIS_WHL_I_CLAMP)
        {
          s_wheelIntegral[1] = CHASSIS_WHL_I_CLAMP;
        }
        if (s_wheelIntegral[1] < -CHASSIS_WHL_I_CLAMP)
        {
          s_wheelIntegral[1] = -CHASSIS_WHL_I_CLAMP;
        }
        if (s_wheelIntegral[2] > CHASSIS_WHL_I_CLAMP)
        {
          s_wheelIntegral[2] = CHASSIS_WHL_I_CLAMP;
        }
        if (s_wheelIntegral[2] < -CHASSIS_WHL_I_CLAMP)
        {
          s_wheelIntegral[2] = -CHASSIS_WHL_I_CLAMP;
        }
        iq1[0] = ClampMotorIq(CHASSIS_WHL_KP * err0 + CHASSIS_WHL_KI * s_wheelIntegral[0]);
        iq1[1] = ClampMotorIq(CHASSIS_WHL_KP * err1 + CHASSIS_WHL_KI * s_wheelIntegral[1]);
        iq1[2] = ClampMotorIq(CHASSIS_WHL_KP * err2 + CHASSIS_WHL_KI * s_wheelIntegral[2]);
      }
      else
      {
        memset(s_wheelIntegral, 0, sizeof(s_wheelIntegral));
        if (!slew_aligned)
        {
          pos_cmd_filtered = measuredPosition;
          PID_Reset(&pid);
          slew_aligned = true;
        }
        {
          const float max_step = TARGET_POS_SLEW_PER_SEC * dtSec;
          float err_slew = cmd.targetPosition - pos_cmd_filtered;
          if (err_slew > max_step)
          {
            pos_cmd_filtered += max_step;
          }
          else if (err_slew < -max_step)
          {
            pos_cmd_filtered -= max_step;
          }
          else
          {
            pos_cmd_filtered = cmd.targetPosition;
          }
        }
        controlOutput = PID_Compute(&pid, pos_cmd_filtered, measuredPosition, dtSec);
        controlOutput += VELOCITY_FF_GAIN * cmd.targetVelocity;
        pwmTicks = MotorControlToPwmTicks(controlOutput);
        __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIMER, MOTOR_PWM_CHANNEL, pwmTicks);
      }

      DjiCan_SetCan1TorqueAll(iq1);
      DjiCan_SetCan2TorqueAll(iq2);
      DjiCan_FlushTx();
    }

    {
      uint16_t su0 = cmd.servo_us[0];
      uint16_t su1 = cmd.servo_us[1];
      uint16_t su2 = cmd.servo_us[2];
      uint16_t su3 = cmd.servo_us[3];
      if (g_actionServoOverrideEn)
      {
        su0 = g_actionServoUs[0];
        su1 = g_actionServoUs[1];
        su2 = g_actionServoUs[2];
        su3 = g_actionServoUs[3];
      }
      ActuatorPwm_SetServoUs(0, su0);
      ActuatorPwm_SetServoUs(1, su1);
      ActuatorPwm_SetServoUs(2, su2);
      ActuatorPwm_SetServoUs(3, su3);
    }
    if (g_actionPushOverrideEn)
    {
      ActuatorPwm_SetPushDuty(g_actionPushOverrideDuty);
    }
    else
    {
      ActuatorPwm_SetPushDuty(cmd.push_duty);
    }

    g_latestRobotCommand = cmd;
    vTaskDelayUntil(&lastWakeTime, period);
  }
}

static void SensorReadTask(void *argument)
{
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10U);
  static int32_t lastEncoderCount = 0;
  SensorData_t sensor = {0};
  DjiMotorFeedback_t fb1[8];
  DjiMotorFeedback_t fb2[8];
  uint8_t k;

  (void)argument;

  for (;;)
  {
    sensor.encoderCount = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    sensor.encoderDelta = (int16_t)(sensor.encoderCount - lastEncoderCount);
    sensor.measuredVelocity = (float)sensor.encoderDelta * 100.0f;
    lastEncoderCount = sensor.encoderCount;

    DjiCan_GetCan1Feedback(fb1);
    DjiCan_GetCan2Feedback(fb2);
    sensor.wheel_rpm[0] = fb1[0].rpm;
    sensor.wheel_rpm[1] = fb1[1].rpm;
    sensor.wheel_rpm[2] = fb1[2].rpm;
    for (k = 0U; k < 4U; k++)
    {
      sensor.can2_rpm[k] = fb2[k].rpm;
    }

    sensor.limitSwitchState = 0U;
    sensor.limitSwitchState |= (uint8_t)(HAL_GPIO_ReadPin(LIMIT_SWITCH_GPIO_PORT, LIMIT_SWITCH_0_PIN) == GPIO_PIN_RESET) << 0U;
    sensor.limitSwitchState |= (uint8_t)(HAL_GPIO_ReadPin(LIMIT_SWITCH_GPIO_PORT, LIMIT_SWITCH_1_PIN) == GPIO_PIN_RESET) << 1U;
    sensor.limitSwitchState |= (uint8_t)(HAL_GPIO_ReadPin(LIMIT_SWITCH_GPIO_PORT, LIMIT_SWITCH_2_PIN) == GPIO_PIN_RESET) << 2U;
    sensor.limitSwitchState |= (uint8_t)(HAL_GPIO_ReadPin(LIMIT_SWITCH_GPIO_PORT, LIMIT_SWITCH_3_PIN) == GPIO_PIN_RESET) << 3U;
    sensor.timestampMs = HAL_GetTick();

    (void)xQueueOverwrite(xQueueSensorData, &sensor);
    g_latestSensorData = sensor;

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

static void CommandParseTask(void *argument)
{
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(2U);

  (void)argument;

  for (;;)
  {
    UartCmdRx_Process();
    RosBridge_SpinOnce();

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

static void ActionTask(void *argument)
{
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(20U);
  RobotCommand_t cmd = {0};
  uint32_t shootEnterMs = 0U;
  uint8_t lastAction = 0U;
  /* shootReported: 0=idle, 1=SHOOT_ACTIVE sent, 2=SHOOT_DONE sent, 3=fault latched this cycle */
  uint8_t shootReported = 0U;
  bool faultSent = false;

  (void)argument;

  for (;;)
  {
    const uint32_t nowMs = HAL_GetTick();
    const uint32_t lastValid = UartCmdRx_GetLastCommandTickMs();
    bool linkOk;
    uint32_t shootElapsed;

    (void)xQueuePeek(xQueueRobotCommand, &cmd, 0U);

    if (lastValid == 0U)
    {
      linkOk = (nowMs < LINK_GRACE_BEFORE_FIRST_CMD_MS);
    }
    else
    {
      linkOk = ((uint32_t)(nowMs - lastValid) <= COMM_TIMEOUT_MS);
    }

    if (!linkOk)
    {
      g_actionPushOverrideEn = false;
      g_actionPushOverrideDuty = 0U;
      g_actionServoOverrideEn = false;
      g_actionCan2OverrideEn = false;
      Action_ClearCan2Override();
      shootReported = 0U;
      if (!faultSent)
      {
        UartCmdTx_SendActionStatus(255U); /* FAULT */
        faultSent = true;
      }
      vTaskDelayUntil(&lastWakeTime, period);
      continue;
    }
    faultSent = false;

    /* Host /action edge -> status for serial_hw /board_action (UInt8 on ROS side). */
    if ((cmd.action_flag == 1U) && (lastAction != 1U))
    {
      UartCmdTx_SendActionStatus(10U); /* PLANNING_ACTIVE */
    }
    if ((cmd.action_flag == 2U) && (lastAction != 2U))
    {
      UartCmdTx_SendActionStatus(20U); /* PICK_ACTIVE */
    }

    /* Leaving shoot: drop overrides and allow a new shoot cycle later. */
    if ((lastAction == 3U) && (cmd.action_flag != 3U))
    {
      shootReported = 0U;
      g_actionPushOverrideEn = false;
      g_actionPushOverrideDuty = 0U;
      g_actionServoOverrideEn = false;
      g_actionCan2OverrideEn = false;
      Action_ClearCan2Override();
    }
    lastAction = cmd.action_flag;

    if (cmd.action_flag == 2U)
    {
      /* Pickup: light intake PWM + optional gate (minimal, tune on hardware). */
      g_actionPushOverrideEn = true;
      g_actionPushOverrideDuty = 200U;
      g_actionServoOverrideEn = false;
      g_actionCan2OverrideEn = false;
    }
    else if (cmd.action_flag == 3U)
    {
      /* Shoot: friction (CAN2 ch0) + gate servo + push rod, with total timeout -> FAULT. */
      const uint32_t SHOOT_MS_SPIN = 180U;
      const uint32_t SHOOT_MS_PUSH_END = 450U;
      const uint32_t SHOOT_MS_COAST = 600U;
      const uint32_t SHOOT_MS_ABORT = 3500U;

      if (shootReported == 0U)
      {
        shootEnterMs = nowMs;
        UartCmdTx_SendActionStatus(30U); /* SHOOT_ACTIVE */
        shootReported = 1U;
      }

      shootElapsed = (uint32_t)(nowMs - shootEnterMs);

      if (shootElapsed > SHOOT_MS_ABORT)
      {
        g_actionPushOverrideEn = false;
        g_actionPushOverrideDuty = 0U;
        g_actionServoOverrideEn = false;
        g_actionCan2OverrideEn = false;
        Action_ClearCan2Override();
        if (shootReported != 3U)
        {
          UartCmdTx_SendActionStatus(255U);
          shootReported = 3U;
        }
      }
      else if (shootElapsed < SHOOT_MS_SPIN)
      {
        g_actionCan2OverrideEn = true;
        g_actionCan2Torque[0] = 420;
        g_actionCan2Torque[1] = 0;
        g_actionCan2Torque[2] = 0;
        g_actionCan2Torque[3] = 0;
        g_actionServoOverrideEn = true;
        g_actionServoUs[0] = cmd.servo_us[0];
        g_actionServoUs[1] = cmd.servo_us[1];
        g_actionServoUs[2] = 1880U;
        g_actionServoUs[3] = cmd.servo_us[3];
        g_actionPushOverrideEn = true;
        g_actionPushOverrideDuty = 0U;
      }
      else if (shootElapsed < SHOOT_MS_PUSH_END)
      {
        g_actionCan2OverrideEn = true;
        g_actionCan2Torque[0] = 480;
        g_actionCan2Torque[1] = 0;
        g_actionCan2Torque[2] = 0;
        g_actionCan2Torque[3] = 0;
        g_actionServoOverrideEn = true;
        g_actionServoUs[2] = 1880U;
        g_actionPushOverrideEn = true;
        g_actionPushOverrideDuty = 880U;
      }
      else if (shootElapsed < SHOOT_MS_COAST)
      {
        g_actionCan2OverrideEn = true;
        g_actionCan2Torque[0] = 200;
        g_actionCan2Torque[1] = 0;
        g_actionCan2Torque[2] = 0;
        g_actionCan2Torque[3] = 0;
        g_actionServoOverrideEn = true;
        g_actionServoUs[2] = 1880U;
        g_actionPushOverrideEn = true;
        g_actionPushOverrideDuty = 0U;
      }
      else
      {
        g_actionPushOverrideEn = false;
        g_actionPushOverrideDuty = 0U;
        g_actionServoOverrideEn = false;
        g_actionCan2OverrideEn = false;
        Action_ClearCan2Override();
        if (shootReported == 1U)
        {
          UartCmdTx_SendActionStatus(31U); /* SHOOT_DONE */
          shootReported = 2U;
        }
      }
    }
    else
    {
      g_actionPushOverrideEn = false;
      g_actionPushOverrideDuty = 0U;
      g_actionServoOverrideEn = false;
      g_actionCan2OverrideEn = false;
      Action_ClearCan2Override();
    }

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

static void CommunicationTask(void *argument)
{
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(20U);
  SensorData_t sensor = {0};
  RobotCommand_t cmd = {0};

  (void)argument;

  for (;;)
  {
    (void)xQueuePeek(xQueueSensorData, &sensor, 0U);
    (void)xQueuePeek(xQueueRobotCommand, &cmd, 0U);

    RosBridge_PublishState(&sensor, &cmd);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

/* USER CODE END Application */

