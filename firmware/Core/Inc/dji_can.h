#ifndef DJI_CAN_H
#define DJI_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef struct
{
  uint16_t angle_raw;
  int16_t rpm;
  int16_t torque_raw;
  uint8_t temp_c;
  uint32_t last_rx_ms;
} DjiMotorFeedback_t;

void DjiCan_Init(void);

/** Eight slots: CAN IDs 0x201–0x204 then 0x205–0x208. */
void DjiCan_GetCan1Feedback(DjiMotorFeedback_t out[8]);
void DjiCan_GetCan2Feedback(DjiMotorFeedback_t out[8]);

void DjiCan_SetCan1TorqueAll(const int16_t iq[8]);
void DjiCan_SetCan2TorqueAll(const int16_t iq[8]);

/** Send 0x200 + 0x1FF for both buses (call at control rate). */
void DjiCan_FlushTx(void);

#ifdef __cplusplus
}
#endif

#endif /* DJI_CAN_H */
