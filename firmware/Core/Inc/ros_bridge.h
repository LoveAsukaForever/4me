#ifndef ROS_BRIDGE_H
#define ROS_BRIDGE_H

#include <stdbool.h>
#include "control_data.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Set ROS_BRIDGE_ENABLE_ROSSERIAL=1 and provide ros_lib headers
 * to enable rosserial-based communication.
 */
void RosBridge_Init(void);
void RosBridge_SpinOnce(void);
void RosBridge_PublishState(const SensorData_t *sensor, const RobotCommand_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* ROS_BRIDGE_H */
