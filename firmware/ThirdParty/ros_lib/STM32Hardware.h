#ifndef ROS_STM32_HARDWARE_H_
#define ROS_STM32_HARDWARE_H_

#include "stm32f4xx_hal.h"
#include "usart.h"
#include <stdint.h>

extern UART_HandleTypeDef huart1;

/**
 * rosserial HAL UART transport (USART1, interrupt RX ring, blocking TX).
 * Must match rosserial_python serial_node baud (default 115200 in usart.c).
 */
class STM32Hardware
{
public:
  STM32Hardware();

  void init();

  int read();

  void write(uint8_t *data, int length);

  unsigned long time();

  void HandleRxCompleteIsr();

private:
  static constexpr uint16_t kRxRingSize = 512U;
  uint8_t rx_ring_[kRxRingSize];
  volatile uint32_t rx_head_;
  volatile uint32_t rx_tail_;
  uint8_t rx_byte_;

  void PushRxByte(uint8_t b);
};

#endif
