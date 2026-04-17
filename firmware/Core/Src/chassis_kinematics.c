#include "chassis_kinematics.h"

#include <stddef.h>

void ChassisOmni3_VelToWheels(float vx, float vy, float wz, float wheel_scale, float *w0, float *w1, float *w2)
{
  const float c120 = -0.5f;
  const float s120 = 0.8660254f;

  if ((w0 == NULL) || (w1 == NULL) || (w2 == NULL))
  {
    return;
  }

  *w0 = (vx + wheel_scale * wz);
  *w1 = (c120 * vx + s120 * vy + wheel_scale * wz);
  *w2 = (c120 * vx - s120 * vy + wheel_scale * wz);
}
