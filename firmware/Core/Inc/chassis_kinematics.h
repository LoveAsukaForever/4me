#ifndef CHASSIS_KINEMATICS_H
#define CHASSIS_KINEMATICS_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Three omni wheels at 0°, 120°, 240° (same phase convention as typical RM omni layout).
 * Output wheel linear speeds in arbitrary units; scale with motor Kv in the speed loop.
 */
void ChassisOmni3_VelToWheels(float vx, float vy, float wz, float wheel_scale, float *w0, float *w1, float *w2);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_KINEMATICS_H */
