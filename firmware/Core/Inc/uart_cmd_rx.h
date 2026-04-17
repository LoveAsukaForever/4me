#ifndef UART_CMD_RX_H
#define UART_CMD_RX_H

#include <stdbool.h>
#include <stdint.h>
#include "control_data.h"

#ifdef __cplusplus
extern "C" {
#endif

void UartCmdRx_Init(void);
void UartCmdRx_Process(void);

/** After queue is created: seed neutral servos and zero motion. */
void UartCmdRx_SeedDefaultCommand(void);

/** Rosserial / ROS callback path: updates P,V on the live command snapshot. */
void UartCmdRx_NotifyRosMotorTarget(float p, float v);

void UartCmdRx_MarkCommandTick(void);
uint32_t UartCmdRx_GetLastCommandTickMs(void);

void UartCmdTx_SendTelemetry(const SensorData_t *sensor, const RobotCommand_t *cmd);

/** serial_hw binary protocol: board -> host action/status (msg_id=0x02, payload=1 byte). */
void UartCmdTx_SendActionStatus(uint8_t status_code);

#ifdef __cplusplus
}
#endif

#endif /* UART_CMD_RX_H */
