#ifndef CH_CON_H
#define CH_CON_H

#include "control_3508.h"
#include "main.h"
#include "arm_math.h"

#define E_P 2.5f

#define CHASSIS_WHEEL_RADIUS 0.07625
#define CHASSIS_WHEEL_MOTRO_REDUCTION_RATIO 19
#define CHASSIS_WHEEL_L 0.3
#define CHASSIS_WHEEL_W 0.4
#define LOW_FILTER_A 0.9

#define CHASSIS_WHEEL_SIGN_A 1.0f
#define CHASSIS_WHEEL_SIGN_B 1.0f
#define CHASSIS_WHEEL_SIGN_C 1.0f
#define CHASSIS_WHEEL_SIGN_D 1.0f

#define CHASSIS_CMD_TO_YAW_RADPS  0.001813f

#define YAW_KD  1.85f
#define RAD2DEG 57.29578f

#define GIMBAL_GEAR_RATIO   3.822f

#define deviation_angle 23.58f//19.0f//19.0f

#define YAW_VELMAX 7.0f

#define rpm_to_rad 0.10472

#define yaw_sensity 1
#define degree2rad 0.0174533f

/* ===== 底盘世界角锁定（导航平移时朝向回正）===== */
#define CHASSIS_HEADING_KP       12.0f    /* RPM/deg：角度误差→自旋转速增益，上车调 */
#define CHASSIS_HEADING_KI        0.0f
#define CHASSIS_HEADING_KD       20.0f    /* 误差微分阻尼，抑制回正过冲，上车调 */
#define CHASSIS_HEADING_MAX_RPM  2500.0f  /* 自旋输出上限（与现有固定自旋同级） */
#define CHASSIS_HEADING_MAX_IRPM 600.0f   /* 积分输出上限 */


typedef struct{

	int16_t c_x;
	int16_t c_y;

	int16_t c_rotate;
	float32_t beganangle_cwtw;
  float32_t angle_cmtw;
	float32_t cos;
	float32_t sin;

}Chassis_CoordinateSystem_Typedef;
typedef struct {
  float yaw_refspeed;
	float yaw_pid_speed;
	float yaw_imu_target;
	float yaw_ref_angle;
}test_yaw;
extern test_yaw yaw_speed;

typedef struct{

  float DM4310_angle;
	float world2chassis_angle;
	float yaw_unwarp;
}chassis_rotation;
extern  chassis_rotation rotion_jisuan;

extern void sin_control(float x_speed,float y_speed,float rc_yaw);
extern void Chassis_Init(void);
extern M3508_HandleTypeDef wheelJoint_motorHandle[4];	
extern void Chassis_WheatWheel_Solution(int16_t chassisXvector,int16_t chassisYvectory,int16_t chassisRotatevector);
extern void ChassisGyro_Task(int16_t worldXvector, int16_t worldYvector, int16_t worldZrotate, float c_angle_deg);
																			
extern float OmniWheel_GetOmega(void);	

extern void chassis_spin_counter(float x_speed, float y_speed,int16_t chassis_spin_speed);

extern void chassis_nav_auto(float x_speed,float y_speed,float spin_speed);

/* 云台 yaw 独立控制块: chassis_Yaw_task 每拍调用; flag=1 云台锁定/否则小陀螺 */
extern void chassis_yaw_lock_control(uint8_t flag);
extern void chassis_yaw_lock_reset(void);   /* 进入小陀螺模式时清锁, 下次重新锁当前朝向 */
 extern void chassis_nav_auto_te(float x_speed,float y_speed,float spin_speed,float aim_get);
#endif
