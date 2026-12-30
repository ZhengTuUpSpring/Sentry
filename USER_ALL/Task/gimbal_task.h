#ifndef __GIMBAL_TASK_H
#define __GIMBAL_TASK_H

#define AUTO_AIM_TIMEOUT_MS  200  
#define yaw_offset -86.5f
#define pitch_offset 0.0f
#define pitch_aim_test 1.75f
#define pitch_sensitiy 0.05
#define yaw_sensitiy 0.005f

#define YAW_MECH_MIN_ANGLE_DEG      -137.0f
#define YAW_MECH_MAX_ANGLE_DEG      -54.0f
#define YAW_SOFT_LIMIT_BAND_DEG     2.0f
#define YAW_TARGET_INSET_DEG        1.0f
#define YAW_TARGET_MIN_ANGLE_DEG    (YAW_MECH_MIN_ANGLE_DEG + YAW_SOFT_LIMIT_BAND_DEG + YAW_TARGET_INSET_DEG)  
#define YAW_TARGET_MAX_ANGLE_DEG    (YAW_MECH_MAX_ANGLE_DEG - YAW_SOFT_LIMIT_BAND_DEG - YAW_TARGET_INSET_DEG)   

#define YAW_MIN_ANGLE_DEG -137.0f
#define YAW_MAX_ANGLE_DEG -54.0f

#define AUTOAIM_HOLD_MS 500  

#define YAW_SCAN_STEP_DEG         0.1f
#define YAW_SCAN_MIN_ANGLE_DEG    (-132.0f)
#define YAW_SCAN_MAX_ANGLE_DEG    (-59.0f)

extern void gimbal_task(void *argument);
extern void gimbal_task_create(void);
extern void auto_aim_gimbal_task(void *argument);
#endif
