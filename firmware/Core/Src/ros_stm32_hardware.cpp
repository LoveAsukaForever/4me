#ifndef ROS_BRIDGE_ENABLE_ROSSERIAL
#define ROS_BRIDGE_ENABLE_ROSSERIAL 0
#endif

#if ROS_BRIDGE_ENABLE_ROSSERIAL

#include "STM32Hardware.h"
#include "main.h"

#include <cstring>

static STM32Hardware *g_hw = nullptr;

STM32Hardware::STM32Hardware()
    : rx_head_(0U), rx_tail_(0U), rx_byte_(0U)
{
  (void)std::memset(rx_ring_, 0, sizeof(rx_ring_));
}

void STM32Hardware::PushRxByte(uint8_t b)
{
  uint32_t next = (rx_head_ + 1U) % kRxRingSize;
  if (next != rx_tail_)
  {
    rx_ring_[rx_head_] = b;
    rx_head_ = next;
  }
}

void STM32Hardware::HandleRxCompleteIsr()
{
  PushRxByte(rx_byte_);
  if (HAL_UART_Receive_IT(&huart1, &rx_byte_, 1U) != HAL_OK)
  {
    Error_Handler();
  }
}

void STM32Hardware::init()
{
  g_hw = this;
  rx_head_ = 0U;
  rx_tail_ = 0U;
  if (HAL_UART_Receive_IT(&huart1, &rx_byte_, 1U) != HAL_OK)
  {
    Error_Handler();
  }
}

int STM32Hardware::read()
{
  if (rx_tail_ == rx_head_)
  {
    return -1;
  }
  uint8_t b = rx_ring_[rx_tail_];
  rx_tail_ = (rx_tail_ + 1U) % kRxRingSize;
  return (int)b;
}

void STM32Hardware::write(uint8_t *data, int length)
{
  if ((data == nullptr) || (length <= 0))
  {
    return;
  }
  (void)HAL_UART_Transmit(&huart1, data, (uint16_t)length, 50U);
}

unsigned long STM32Hardware::time()
{
  return (unsigned long)HAL_GetTick();
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart == nullptr) || (huart->Instance != USART1) || (g_hw == nullptr))
  {
    return;
  }
  g_hw->HandleRxCompleteIsr();
}

#else
/* rosserial disabled: keep this translation unit empty */
extern "C" void RosStm32Hardware_DisabledStub(void) {}
#endif
