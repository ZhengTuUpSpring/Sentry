#include "main.h"
#include "chassis_control.h"
#include "control_3508.h"
#include "math.h"
#include "stdlib.h"
#include "pid.h"
#include "stdlib.h"
#include "string.h"
#include "arm_math.h"
#include "4310_control.h"
#include "receive_task.h"
#include "BMI088.h"
#include "limit_power_control.h"
#include "RC_control.h"
#include "chassis_angle_calculation.h"
#include "soft_start.h"

#define DEADLINE 100
#define RADIAN_COEF_CHASSIS 0.017453292519943295f
#define CHASSIS_SQRT2_HALF 0.70710678f

/*define chassis motor handle*/
M3508_HandleTypeDef wheelJoint_motorHandle[4];

chassis_rotation rotion_jisuan;
test_yaw yaw_speed;

/* ===== 底盘世界角锁定（导航平移时朝向回正）===== */
static pid_type_def chassis_heading_pid;
static float heading_target_deg = 0.0f;   /* 目标底盘世界角(度, 左正, 纯 c_angle 不带 deviation) */
static uint8_t heading_lock_on = 0;
/**
  * @func			void Chassis_Init(void)
  * @brief          底盘驱动初始化
  * @param[in]      none
  * @retval         none
  */
Chassis_CoordinateSystem_Typedef chassis_vectors;
void Chassis_Init(void)
{ 
	/*底盘电机初始化*/
	#if (CHASSiS_SPEED_PID_MODE == 0)
	M3508_Init(0x01, &wheelJoint_motorHandle[0], PID_DELTA, 1);
	M3508_Init(0x02, &wheelJoint_motorHandle[1], PID_DELTA, 1);
	M3508_Init(0x03, &wheelJoint_motorHandle[2], PID_DELTA, 1);
	M3508_Init(0x04, &wheelJoint_motorHandle[3], PID_DELTA, 1);
	#else
	M3508_Init(0x01, &wheelJoint_motorHandle[0], PID_DELTA);
	M3508_Init(0x02, &wheelJoint_motorHandle[1], PID_DELTA);
	M3508_Init(0x03, &wheelJoint_motorHandle[2], PID_DELTA);
	M3508_Init(0x04, &wheelJoint_motorHandle[3], PID_DELTA);
	#endif
	/*底盘坐标系初始化*/
	chassis_vectors.c_x=0;
	chassis_vectors.c_y=0;
	chassis_vectors.c_rotate=0;
	chassis_vectors.cos=0.0f;
	chassis_vectors.sin=0.0f;

}
/**
  * @brief          全向轮底盘运动学解算
  * @param[in]      chassisXvector:底盘坐标系下，x方向下的速度
  * @param[in]      chassisYvectory:底盘坐标系下，y方向下的速度
  * @param[in]      chassisRotatevector:底盘(世界)坐标系下，底盘旋转的速度
  * @retval         none
  */
float avaible_power;
 
void Chassis_WheatWheel_Solution(int16_t chassisXvector,int16_t chassisYvectory,int16_t chassisRotatevector)
{
	/*获取底盘电机基础数据*/
	M3508_GetBasicData(&wheelJoint_motorHandle[0], 1);
	M3508_GetBasicData(&wheelJoint_motorHandle[1], 1);
	M3508_GetBasicData(&wheelJoint_motorHandle[2], 1);
	M3508_GetBasicData(&wheelJoint_motorHandle[3], 1);

	/* 全向轮解算 */
	float targetspeedMA=chassisXvector*CHASSIS_SQRT2_HALF+chassisYvectory*CHASSIS_SQRT2_HALF-chassisRotatevector;
	float targetspeedMB=chassisXvector*CHASSIS_SQRT2_HALF-chassisYvectory*CHASSIS_SQRT2_HALF-chassisRotatevector;
	float targetspeedMC=-chassisXvector*CHASSIS_SQRT2_HALF-chassisYvectory*CHASSIS_SQRT2_HALF-chassisRotatevector;
	float targetspeedMD=-chassisXvector*CHASSIS_SQRT2_HALF+chassisYvectory*CHASSIS_SQRT2_HALF-chassisRotatevector;

	/* 软启动: 用 tick 差值算真实 dt, 对 4 轮 RPM 目标做限斜率缓启动 */
	static TickType_t ss_last_tick = 0;
	TickType_t ss_now = xTaskGetTickCount();
	float ss_dt = (ss_last_tick == 0) ? 0.0f
	           : (float)(ss_now - ss_last_tick) / (float)configTICK_RATE_HZ;
	ss_last_tick = ss_now;
	if (ss_dt > 0.0f && ss_dt < 0.1f) {
		soft_start_wheels(&targetspeedMA, &targetspeedMB, &targetspeedMC, &targetspeedMD, ss_dt);
	}

	/* 调试: 把轮 0 的实际转速反馈回填到软启动快照 */
	soft_start_debug.fb_rpm = (float)wheelJoint_motorHandle[0].basic_data.speed_rpm;

	/* pid运算 */
	float set_current[4];
	set_current[0]=M3508_SpeedLoopPIDController(&(wheelJoint_motorHandle[0].speed_control_data), wheelJoint_motorHandle[0].basic_data.speed_rpm, targetspeedMA);
	set_current[1]=M3508_SpeedLoopPIDController(&(wheelJoint_motorHandle[1].speed_control_data), wheelJoint_motorHandle[1].basic_data.speed_rpm, targetspeedMB);
	set_current[2]=M3508_SpeedLoopPIDController(&(wheelJoint_motorHandle[2].speed_control_data), wheelJoint_motorHandle[2].basic_data.speed_rpm, targetspeedMC);
	set_current[3]=M3508_SpeedLoopPIDController(&(wheelJoint_motorHandle[3].speed_control_data), wheelJoint_motorHandle[3].basic_data.speed_rpm, targetspeedMD);
	
	float power[4];
	float total_power = 0.0f;
	
	power[0] = Forecast_Power_Cal(&Chassis_Power_Modul,&wheelJoint_motorHandle[0],set_current[0]);
	power[1] = Forecast_Power_Cal(&Chassis_Power_Modul,&wheelJoint_motorHandle[1],set_current[1]);
	power[2] = Forecast_Power_Cal(&Chassis_Power_Modul,&wheelJoint_motorHandle[2],set_current[2]);
	power[3] = Forecast_Power_Cal(&Chassis_Power_Modul,&wheelJoint_motorHandle[3],set_current[3]);
	
	for(uint8_t i = 0;i<4;i++)
	{
		total_power += power[i];
	}

	avaible_power = Max_Power - total_power;
	
	if(avaible_power<-360){avaible_power=-360;}
	base_con.avi_power=avaible_power;
	CAN_cmd_supcap_control(avaible_power);
	
	CAN_cmd_chassis((int16_t )set_current[0], (int16_t )set_current[1], (int16_t )set_current[2], (int16_t )set_current[3]);
}
/**
  * @brief          底盘小陀螺任务
  * @param[in]      worldXvector：世界/云台坐标系下，x方向速度
  * @param[in]      worldYvector：世界/云台坐标系下，y方向速度
  * @param[in]      worldZrotate：小陀螺转速
  * @param[in]      c_angle：世界/云台坐标系与底盘坐标系的夹角 
  * @retval         none
  */
void ChassisGyro_Task(int16_t worldXvector,int16_t worldYvector,int16_t worldZrotate,float c_angle_deg)
{
	/* c_angle_deg: 世界/云台坐标系与底盘坐标系的夹角，单位：degree */
	chassis_vectors.angle_cmtw = c_angle_deg * RADIAN_COEF_CHASSIS;
	/* cos,sin计算：arm_sin_cos_f32输入单位为degree */
	arm_sin_cos_f32(c_angle_deg, &chassis_vectors.sin, &chassis_vectors.cos);
	/*将世界坐标系下的目标速度映射到底盘坐标系*/
	chassis_vectors.c_x = -worldXvector*chassis_vectors.cos - worldYvector*chassis_vectors.sin;
	chassis_vectors.c_y = worldYvector*chassis_vectors.cos - worldXvector*chassis_vectors.sin;
	//扔给底盘结算函数
	Chassis_WheatWheel_Solution(chassis_vectors.c_x, chassis_vectors.c_y, worldZrotate);
}


void sin_control(float x_speed,float y_speed,float rc_yaw)
{
	  static float phase = 0.0f;
    static TickType_t last_tick = 0;

    /* 计算真实时间步长 */
    TickType_t now = xTaskGetTickCount();
    float dt = (last_tick == 0) ? 0.001f
              : (float)(now - last_tick) / (float)configTICK_RATE_HZ;
    if (dt > 0.1f) dt = 0.1f;
    last_tick = now;

    /* DDS 相位累加 */
    const float freq = 0.08f;
    phase += 2.0f * PI * freq * dt;
    if (phase >= 2.0f * PI) phase -= 2.0f * PI;

    /* 正弦变速自旋 */
    const float amplitude = 2000.0f;
    float sin_value =1000+ amplitude * fabsf(arm_sin_f32(phase));
		
//		gimbal_world_lock(x_speed,y_speed,rc_yaw,sin_value);
}

/**
 * @brief  4个电机端 RPM → 底盘角速度
 * @param  rpm_LF, rpm_RF, rpm_RR, rpm_LR  4个电机的 RPM（电机端）
 * @return 底盘角速度（rad/s）
 */
float OmniWheel_GetOmega(void)
{
	  M3508_GetBasicData(&wheelJoint_motorHandle[0], 1);
    M3508_GetBasicData(&wheelJoint_motorHandle[1], 1);
    M3508_GetBasicData(&wheelJoint_motorHandle[2], 1);
    M3508_GetBasicData(&wheelJoint_motorHandle[3], 1);

    float wheel_a = CHASSIS_WHEEL_SIGN_A * 
              (float)wheelJoint_motorHandle[0].basic_data.speed_rpm;
    float wheel_b = CHASSIS_WHEEL_SIGN_B * 
              (float)wheelJoint_motorHandle[1].basic_data.speed_rpm;
    float wheel_c = CHASSIS_WHEEL_SIGN_C * 
              (float)wheelJoint_motorHandle[2].basic_data.speed_rpm;
    float wheel_d = CHASSIS_WHEEL_SIGN_D * 
              (float)wheelJoint_motorHandle[3].basic_data.speed_rpm;
    /* 1. 电机端 RPM → 轮子端 RPM */
    float rpm_wheelA = wheel_a / GEAR_RATIO;
    float rpm_wheelB = wheel_b / GEAR_RATIO;
    float rpm_wheelC = wheel_c / GEAR_RATIO;
    float rpm_wheelD = wheel_d / GEAR_RATIO;

    /* 2. 轮子端 RPM → 轮子线速度 (m/s) */
    float k = PI * WHEEL_DIAMETER / 60.0f;  
    float v_LF = rpm_wheelA * k;
    float v_RF = rpm_wheelB * k;
    float v_RR = rpm_wheelC * k;
    float v_LR = rpm_wheelD * k;

    return (v_LF + v_RF + v_RR + v_LR) / (4.0f * CHASSIS_R);
}  

static float        gimbal_lock_target_yaw = 0.0f;  /* 锁定的世界目标角度 */
static uint8_t      gimbal_lock_inited = 0;         /* 初始化标志 */

#define YAW_VELMAX_COUNTER   14.0f

void chassis_spin_counter(float x_speed, float y_speed,int16_t chassis_spin_speed)
{
    if (!YAWImu_IsValid()) {
        (void)DM4310_Pos_Unwrap_Deg(DM_4310.para.pos);

        mit_ctrl(&hcan2, &DM_4310, DM_4310.id,
                 0.0f, 0.0f, 0.0f, YAW_KD, 0.0f);
        Chassis_WheatWheel_Solution(0, 0, 0);
        return;
    }

    float omega_chassis = BMI088.Gyro[2];           
    float vel_cmd = 1.5f * omega_chassis;

    if (vel_cmd >  YAW_VELMAX_COUNTER) vel_cmd =  YAW_VELMAX_COUNTER;
    if (vel_cmd < -YAW_VELMAX_COUNTER) vel_cmd = -YAW_VELMAX_COUNTER;

    /* 摩擦力前馈 */
    float ff_tor = friction_compensation_calc_torque(&YAW_fric, vel_cmd);

    mit_ctrl(&hcan2, &DM_4310, DM_4310.id,
             0.0f,vel_cmd, 0.0f, YAW_KD, ff_tor);
		
    /* ---- 2. 底盘: 世界速度矢量 → 车体系 + 自旋 ---- */
    float gimbal_rel  = DM4310_Pos_Unwrap_Deg(DM_4310.para.pos);
    float yaw_unwrap  = YawImu_Unwrap_Deg(YAWImuReceiveData.yaw);
    float c_angle_deg = Normalize_Angle180(yaw_unwrap - gimbal_rel);

    ChassisGyro_Task(-y_speed * 6, x_speed * 6, chassis_spin_speed, c_angle_deg);
}

void chassis_yaw_lock_control(uint8_t flag)
{
    if (!YAWImu_IsValid()) {
        (void)DM4310_Pos_Unwrap_Deg(DM_4310.para.pos);

        mit_ctrl(&hcan2, &DM_4310, DM_4310.id,
                 0.0f, 0.0f, 0.0f, YAW_KD, 0.0f);
        return;
    }

    if (!gimbal_lock_inited) {
        gimbal_lock_target_yaw = YAWImuReceiveData.yaw;
        gimbal_lock_inited = 1;
    }
    gimbal_lock_target_yaw = Normalize_Angle360(gimbal_lock_target_yaw);
		yaw_speed.yaw_imu_target=gimbal_lock_target_yaw;
		yaw_speed.yaw_ref_angle=YAWImuReceiveData.yaw;
    float angle_corr = DM_PositionLoopPIDController(
        &gimbal_lock_angle_pid,
        YAWImuReceiveData.yaw,
        gimbal_lock_target_yaw
    );
	 
    float omega_chassis = BMI088.Gyro[2];
    float get_speed = -OmniWheel_GetOmega();
    float vel_cmd = 0;
		yaw_speed.yaw_pid_speed=angle_corr;
		
    if (flag == 1)
    {
      vel_cmd = get_speed -angle_corr;
			yaw_speed.yaw_refspeed=vel_cmd;
    }
    else { vel_cmd = 2.0f * omega_chassis; }

    if (vel_cmd >  YAW_VELMAX_COUNTER) vel_cmd =  YAW_VELMAX_COUNTER;
    if (vel_cmd < -YAW_VELMAX_COUNTER) vel_cmd = -YAW_VELMAX_COUNTER;

    float ff_tor = friction_compensation_calc_torque(&YAW_fric, vel_cmd);

    mit_ctrl(&hcan2, &DM_4310, DM_4310.id,
             0.0f, vel_cmd, 0.0f, YAW_KD, ff_tor);
}

void chassis_nav_auto(float x_speed,float y_speed,float spin_speed)
{
    float gimbal_rel  = DM4310_Pos_Unwrap_Deg(DM_4310.para.pos);
    float yaw_unwrap = YawImu_Unwrap_Deg(YAWImuReceiveData.yaw);

    float c_angle_raw = Normalize_Angle180(yaw_unwrap-gimbal_rel-deviation_angle);
    float c_angle_deg = c_angle_raw - deviation_angle;

    ChassisGyro_Task(-y_speed * 6, x_speed * 6, spin_speed, c_angle_deg);
}