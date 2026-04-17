#include "uart_cmd_rx.h"

#include "control_data.h"
#include "main.h"
#include "usart.h"
#include "stm32f4xx_hal.h"

#include <string.h>
#include <stddef.h>

#include "FreeRTOS.h"
#include "queue.h"

extern QueueHandle_t xQueueRobotCommand;

static volatile uint32_t s_lastValidCmdTickMs;

void UartCmdRx_MarkCommandTick(void)
{
  s_lastValidCmdTickMs = HAL_GetTick();
}

uint32_t UartCmdRx_GetLastCommandTickMs(void)
{
  return s_lastValidCmdTickMs;
}

#if !defined(ROS_BRIDGE_ENABLE_ROSSERIAL) || (ROS_BRIDGE_ENABLE_ROSSERIAL == 0)

#define UART_RX_RING_SIZE 256U
#define UART_BIN_MAX_PAYLOAD 64U

/* serial_hw binary frame format:
 *   0xFC 0xFB | msg_id(1) | len(1) | payload(len) | crc16_hi crc16_lo | 0xFD 0xFE
 *
 * CRC algorithm: CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF).
 * CRC input bytes (aligned with host SerialHW.cpp):
 *   0xFC 0xFB msg_id len payload
 * i.e. include the 2-byte header, exclude CRC bytes and 2-byte footer.
 *
 * MCU -> host (msg_id=0x02, len=1): UInt8 status on ROS /board_action
 *   10 PLANNING_ACTIVE, 20 PICK_ACTIVE, 30 SHOOT_ACTIVE, 31 SHOOT_DONE, 255 FAULT
 */

#define UART_BIN_SOF0 0xFCU
#define UART_BIN_SOF1 0xFBU
#define UART_BIN_EOF0 0xFDU
#define UART_BIN_EOF1 0xFEU

enum
{
  RX_ST_WAIT_SOF0 = 0,
  RX_ST_WAIT_SOF1,
  RX_ST_READ_ID,
  RX_ST_READ_LEN,
  RX_ST_READ_PAYLOAD,
  RX_ST_READ_CRC_HI,
  RX_ST_READ_CRC_LO,
  RX_ST_WAIT_EOF0,
  RX_ST_WAIT_EOF1,
};

static uint8_t s_rxRing[UART_RX_RING_SIZE];
static volatile uint16_t s_rxHead;
static volatile uint16_t s_rxTail;

static uint8_t s_rxByte;

static uint8_t s_rxState;
static uint8_t s_msgId;
static uint8_t s_len;
static uint8_t s_payload[UART_BIN_MAX_PAYLOAD];
static uint8_t s_payloadIdx;
static uint16_t s_crcRx;

static RobotCommand_t s_robotCmd;

static void RobotCmd_ApplyDefaults(void)
{
  memset(&s_robotCmd, 0, sizeof(s_robotCmd));
  /* 0=idle: chassis follows /cmd_vel until host sends /action. */
  s_robotCmd.action_flag = 0U;
  s_robotCmd.servo_us[0] = 1500U;
  s_robotCmd.servo_us[1] = 1500U;
  s_robotCmd.servo_us[2] = 1500U;
  s_robotCmd.servo_us[3] = 1500U;
}

static void RobotCmd_QueueOverwrite(void)
{
  s_robotCmd.timestampMs = HAL_GetTick();
  if (xQueueRobotCommand != NULL)
  {
    (void)xQueueOverwrite(xQueueRobotCommand, &s_robotCmd);
  }
}

void UartCmdRx_SeedDefaultCommand(void)
{
  RobotCmd_ApplyDefaults();
  RobotCmd_QueueOverwrite();
}

void UartCmdRx_NotifyRosMotorTarget(float p, float v)
{
  if (xQueueRobotCommand == NULL)
  {
    return;
  }
  s_robotCmd.targetPosition = p;
  s_robotCmd.targetVelocity = v;
  s_robotCmd.timestampMs = HAL_GetTick();
  UartCmdRx_MarkCommandTick();
  (void)xQueueOverwrite(xQueueRobotCommand, &s_robotCmd);
}

static void UartRxRing_PushByte(uint8_t b)
{
  uint16_t next = (uint16_t)((s_rxHead + 1U) % UART_RX_RING_SIZE);
  if (next != s_rxTail)
  {
    s_rxRing[s_rxHead] = b;
    s_rxHead = next;
  }
}

static bool UartRxRing_PopByte(uint8_t *out)
{
  if (s_rxTail == s_rxHead)
  {
    return false;
  }
  *out = s_rxRing[s_rxTail];
  s_rxTail = (uint16_t)((s_rxTail + 1U) % UART_RX_RING_SIZE);
  return true;
}

static uint16_t Crc16CcittFalse(const uint8_t *data, size_t len)
{
  uint16_t crc = 0xFFFFU;
  size_t i;
  uint8_t j;

  if (data == NULL)
  {
    return 0xFFFFU;
  }

  for (i = 0; i < len; i++)
  {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (j = 0; j < 8U; j++)
    {
      if ((crc & 0x8000U) != 0U)
      {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      }
      else
      {
        crc = (uint16_t)(crc << 1);
      }
    }
  }

  return crc;
}

static void HandleValidFrame(uint8_t msg_id, const uint8_t *payload, uint8_t len)
{
  bool ok = false;

  if (payload == NULL)
  {
    return;
  }

  if ((msg_id == 0x01U) && (len == 12U))
  {
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    memcpy(&vx, &payload[0], 4U);
    memcpy(&vy, &payload[4], 4U);
    memcpy(&wz, &payload[8], 4U);
    s_robotCmd.vx = vx;
    s_robotCmd.vy = vy;
    s_robotCmd.wz = wz;
    ok = true;
  }
  else if ((msg_id == 0x02U) && (len == 1U))
  {
    s_robotCmd.action_flag = payload[0];
    ok = true;
  }

  if (ok)
  {
    UartCmdRx_MarkCommandTick();
    RobotCmd_QueueOverwrite();
  }
}

static void Parser_Reset(void)
{
  s_rxState = RX_ST_WAIT_SOF0;
  s_msgId = 0U;
  s_len = 0U;
  s_payloadIdx = 0U;
  s_crcRx = 0U;
}

void UartCmdRx_Init(void)
{
  s_rxHead = 0U;
  s_rxTail = 0U;
  s_lastValidCmdTickMs = 0U;
  RobotCmd_ApplyDefaults();
  Parser_Reset();

  if (HAL_UART_Receive_IT(&huart1, &s_rxByte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }

  UartRxRing_PushByte(s_rxByte);
  (void)HAL_UART_Receive_IT(&huart1, &s_rxByte, 1U);
}

void UartCmdRx_Process(void)
{
  uint8_t ch;
  uint8_t crc_input[4U + UART_BIN_MAX_PAYLOAD];
  uint16_t crc_calc;

  while (UartRxRing_PopByte(&ch))
  {
    switch (s_rxState)
    {
      case RX_ST_WAIT_SOF0:
        if (ch == UART_BIN_SOF0)
        {
          s_rxState = RX_ST_WAIT_SOF1;
        }
        break;

      case RX_ST_WAIT_SOF1:
        if (ch == UART_BIN_SOF1)
        {
          s_rxState = RX_ST_READ_ID;
        }
        else
        {
          s_rxState = RX_ST_WAIT_SOF0;
        }
        break;

      case RX_ST_READ_ID:
        s_msgId = ch;
        s_rxState = RX_ST_READ_LEN;
        break;

      case RX_ST_READ_LEN:
        s_len = ch;
        s_payloadIdx = 0U;
        if (s_len > UART_BIN_MAX_PAYLOAD)
        {
          Parser_Reset();
        }
        else if (s_len == 0U)
        {
          s_rxState = RX_ST_READ_CRC_HI;
        }
        else
        {
          s_rxState = RX_ST_READ_PAYLOAD;
        }
        break;

      case RX_ST_READ_PAYLOAD:
        s_payload[s_payloadIdx++] = ch;
        if (s_payloadIdx >= s_len)
        {
          s_rxState = RX_ST_READ_CRC_HI;
        }
        break;

      case RX_ST_READ_CRC_HI:
        s_crcRx = (uint16_t)((uint16_t)ch << 8);
        s_rxState = RX_ST_READ_CRC_LO;
        break;

      case RX_ST_READ_CRC_LO:
        s_crcRx |= (uint16_t)ch;
        s_rxState = RX_ST_WAIT_EOF0;
        break;

      case RX_ST_WAIT_EOF0:
        if (ch == UART_BIN_EOF0)
        {
          s_rxState = RX_ST_WAIT_EOF1;
        }
        else
        {
          Parser_Reset();
        }
        break;

      case RX_ST_WAIT_EOF1:
        if (ch == UART_BIN_EOF1)
        {
          crc_input[0] = UART_BIN_SOF0;
          crc_input[1] = UART_BIN_SOF1;
          crc_input[2] = s_msgId;
          crc_input[3] = s_len;
          if (s_len > 0U)
          {
            memcpy(&crc_input[4], s_payload, s_len);
          }
          crc_calc = Crc16CcittFalse(crc_input, (size_t)(4U + s_len));
          if (crc_calc == s_crcRx)
          {
            HandleValidFrame(s_msgId, s_payload, s_len);
          }
        }
        Parser_Reset();
        break;

      default:
        Parser_Reset();
        break;
    }
  }
}

void UartCmdTx_SendTelemetry(const SensorData_t *sensor, const RobotCommand_t *cmd)
{
  (void)sensor;
  (void)cmd;
}

void UartCmdTx_SendActionStatus(uint8_t status_code)
{
  uint8_t frame[2U + 1U + 1U + 1U + 2U + 2U];
  uint8_t crc_input[5U];
  uint16_t crc;

  /* msg_id=0x02, len=1, payload=status_code */
  frame[0] = UART_BIN_SOF0;
  frame[1] = UART_BIN_SOF1;
  frame[2] = 0x02U;
  frame[3] = 1U;
  frame[4] = status_code;

  crc_input[0] = frame[0];
  crc_input[1] = frame[1];
  crc_input[2] = frame[2];
  crc_input[3] = frame[3];
  crc_input[4] = frame[4];
  crc = Crc16CcittFalse(crc_input, sizeof(crc_input));

  frame[5] = (uint8_t)(crc >> 8);
  frame[6] = (uint8_t)(crc & 0xFFU);
  frame[7] = UART_BIN_EOF0;
  frame[8] = UART_BIN_EOF1;

  (void)HAL_UART_Transmit(&huart1, frame, (uint16_t)sizeof(frame), 20U);
}

#else /* ROS_BRIDGE_ENABLE_ROSSERIAL */

void UartCmdRx_Init(void)
{
  s_lastValidCmdTickMs = 0U;
}

void UartCmdRx_Process(void)
{
}

void UartCmdRx_SeedDefaultCommand(void)
{
}

void UartCmdRx_NotifyRosMotorTarget(float p, float v)
{
  (void)p;
  (void)v;
}

void UartCmdTx_SendTelemetry(const SensorData_t *sensor, const RobotCommand_t *cmd)
{
  (void)sensor;
  (void)cmd;
}

void UartCmdTx_SendActionStatus(uint8_t status_code)
{
  (void)status_code;
}

#endif
