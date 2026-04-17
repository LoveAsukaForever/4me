#include "dji_can.h"

#include "can.h"
#include "stm32f4xx_hal.h"

#include <string.h>

static DjiMotorFeedback_t s_fb1[8];
static DjiMotorFeedback_t s_fb2[8];

static int16_t s_tx1[8];
static int16_t s_tx2[8];

static void PackInt16Le(uint8_t *dst, int16_t v)
{
  dst[0] = (uint8_t)((uint16_t)v & 0xFFU);
  dst[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
}

static void ParseFeedback(const uint8_t data[8], DjiMotorFeedback_t *fb)
{
  uint16_t ang = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
  int16_t rpm = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
  int16_t tq = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));

  fb->angle_raw = ang;
  fb->rpm = rpm;
  fb->torque_raw = tq;
  fb->temp_c = data[6];
  fb->last_rx_ms = HAL_GetTick();
}

static void HandleRxFifo(CAN_HandleTypeDef *hcan, DjiMotorFeedback_t *store)
{
  CAN_RxHeaderTypeDef hdr;
  uint8_t data[8];

  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
  {
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
    {
      break;
    }
    if (hdr.IDE != CAN_ID_STD)
    {
      continue;
    }
    {
      uint32_t id = hdr.StdId;
      if ((id >= 0x201U) && (id <= 0x208U))
      {
        ParseFeedback(data, &store[id - 0x201U]);
      }
    }
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan->Instance == CAN1)
  {
    HandleRxFifo(hcan, s_fb1);
  }
  else if (hcan->Instance == CAN2)
  {
    HandleRxFifo(hcan, s_fb2);
  }
}

void DjiCan_Init(void)
{
  CAN_FilterTypeDef f = {0};

  memset(s_fb1, 0, sizeof(s_fb1));
  memset(s_fb2, 0, sizeof(s_fb2));
  memset(s_tx1, 0, sizeof(s_tx1));
  memset(s_tx2, 0, sizeof(s_tx2));

  f.FilterMode = CAN_FILTERMODE_IDMASK;
  f.FilterScale = CAN_FILTERSCALE_32BIT;
  f.FilterIdHigh = 0U;
  f.FilterIdLow = 0U;
  f.FilterMaskIdHigh = 0U;
  f.FilterMaskIdLow = 0U;
  f.FilterFIFOAssignment = CAN_RX_FIFO0;
  f.FilterActivation = ENABLE;
  f.SlaveStartFilterBank = 14;

  f.FilterBank = 0;
  if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK)
  {
    Error_Handler();
  }

  f.FilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan2, &f) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_CAN_Start(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);

  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    Error_Handler();
  }
}

void DjiCan_GetCan1Feedback(DjiMotorFeedback_t out[8])
{
  if (out != NULL)
  {
    memcpy(out, s_fb1, sizeof(s_fb1));
  }
}

void DjiCan_GetCan2Feedback(DjiMotorFeedback_t out[8])
{
  if (out != NULL)
  {
    memcpy(out, s_fb2, sizeof(s_fb2));
  }
}

void DjiCan_SetCan1TorqueAll(const int16_t iq[8])
{
  if (iq != NULL)
  {
    memcpy(s_tx1, iq, sizeof(s_tx1));
  }
}

void DjiCan_SetCan2TorqueAll(const int16_t iq[8])
{
  if (iq != NULL)
  {
    memcpy(s_tx2, iq, sizeof(s_tx2));
  }
}

static void Transmit200_1ff(CAN_HandleTypeDef *hcan, const int16_t iq[8])
{
  CAN_TxHeaderTypeDef hdr;
  uint8_t d8[8];
  uint32_t mb;

  hdr.IDE = CAN_ID_STD;
  hdr.RTR = CAN_RTR_DATA;
  hdr.DLC = 8;
  hdr.TransmitGlobalTime = DISABLE;

  hdr.StdId = 0x200U;
  for (int i = 0; i < 4; i++)
  {
    PackInt16Le(&d8[i * 2], iq[i]);
  }
  if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) > 0U)
  {
    (void)HAL_CAN_AddTxMessage(hcan, &hdr, d8, &mb);
  }

  hdr.StdId = 0x1FFU;
  for (int i = 0; i < 4; i++)
  {
    PackInt16Le(&d8[i * 2], iq[i + 4]);
  }
  if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) > 0U)
  {
    (void)HAL_CAN_AddTxMessage(hcan, &hdr, d8, &mb);
  }
}

void DjiCan_FlushTx(void)
{
  Transmit200_1ff(&hcan1, s_tx1);
  Transmit200_1ff(&hcan2, s_tx2);
}
