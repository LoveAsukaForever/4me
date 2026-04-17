#include "ros_bridge.h"

#include "main.h"
#include "uart_cmd_rx.h"
#include <stdio.h>
#include <string.h>

#ifndef ROS_BRIDGE_ENABLE_ROSSERIAL
#define ROS_BRIDGE_ENABLE_ROSSERIAL 0
#endif

#if ROS_BRIDGE_ENABLE_ROSSERIAL

#include "STM32Hardware.h"
#include <ros.h>
#include <std_msgs/String.h>

static ros::NodeHandle g_nodeHandle;

static std_msgs::String g_stateMsg;
static ros::Publisher g_statePub("robot_state", &g_stateMsg);

static void MotorTargetCallback(const std_msgs::String &msg)
{
  float position = 0.0f;
  float velocity = 0.0f;

  /* Command format example: "P=120.0,V=35.0" */
  if (sscanf(msg.data, "P=%f,V=%f", &position, &velocity) == 2)
  {
    UartCmdRx_NotifyRosMotorTarget(position, velocity);
  }
}

static ros::Subscriber<std_msgs::String> g_targetSub("motor_target", MotorTargetCallback);

extern "C" void RosBridge_Init(void)
{
  g_nodeHandle.initNode();
  g_nodeHandle.subscribe(g_targetSub);
  g_nodeHandle.advertise(g_statePub);
}

extern "C" void RosBridge_SpinOnce(void)
{
  g_nodeHandle.spinOnce();
}

extern "C" void RosBridge_PublishState(const SensorData_t *sensor, const RobotCommand_t *cmd)
{
  static char stateBuffer[140];
  int len;

  if ((sensor == NULL) || (cmd == NULL))
  {
    return;
  }

  len = snprintf(stateBuffer, sizeof(stateBuffer),
                 "ENC=%ld,D=%d,LS=%u,TP=%.2f,TV=%.2f,Vx=%.3f,Vy=%.3f,Wz=%.3f,W0=%d,W1=%d,W2=%d",
                 (long)sensor->encoderCount,
                 (int)sensor->encoderDelta,
                 (unsigned int)sensor->limitSwitchState,
                 (double)cmd->targetPosition,
                 (double)cmd->targetVelocity,
                 (double)cmd->vx,
                 (double)cmd->vy,
                 (double)cmd->wz,
                 (int)sensor->wheel_rpm[0],
                 (int)sensor->wheel_rpm[1],
                 (int)sensor->wheel_rpm[2]);
  if (len > 0)
  {
    g_stateMsg.data = stateBuffer;
    g_statePub.publish(&g_stateMsg);
  }
}

#else

extern "C" void RosBridge_Init(void)
{
}

extern "C" void RosBridge_SpinOnce(void)
{
}

extern "C" void RosBridge_PublishState(const SensorData_t *sensor, const RobotCommand_t *cmd)
{
  (void)sensor;
  (void)cmd;
}

#endif
