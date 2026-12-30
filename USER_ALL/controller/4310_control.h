#ifndef CON_4310
#define CON_4310

#include "apply_4310.h"
#include "stdbool.h"
#include "pid.h"
#include "math.h"

extern pid_type_def yaw_new_pid;
#define CAN_YAW_CONTROL 0x01

#define YAW_MOTOR_ID  0x02  /* yaw motor CMD(tx) id=2; feedback id=1 (see CAN_YAW_CONTROL) */

#define YAW_SPEED_KP 5.0f
#define YAW_SPEED_KI 0.0f
#define YAW_SPPED_KD 0.0f

#define YAW_POS_KP 0.001f
#define YAW_POS_KI 0.0f
#define YAW_POS_KD 0.0f

#define YAW_PID_KP 0.08f
#define YAW_PID_KI 0.0005f
#define YAW_PID_KD 0.0f
#define YAW_PID_OUTMAX 20

#define GIMBAL_LOCK_ANGLE_KP     0.09f // (5.0f * PI / 180.0f)
#define GIMBAL_LOCK_ANGLE_KI       0.00f   /* 先不开积分, 观察有无稳态偏置 */
#define GIMBAL_LOCK_ANGLE_KD       0.05f
#define GIMBAL_LOCK_ANGLE_MAX_OUT  5.0f   /* 角度修正最大输出 (rad/s) */
#define GIMBAL_LOCK_ANGLE_MAX_IOUT 1.0f

extern pid_type_def gimbal_lock_angle_pid;      /* 角度环PID */
extern pid_type_def gimbal_pid;

extern bool motor1_init(motor_t *motor1);
extern void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data);
extern void enable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
extern motor_t DM_4310;

extern void speed_ctrl(CAN_HandleTypeDef* hcan,uint16_t motor_id, float vel) ;
extern void YAW_4310motor_init(void);
extern void pos_speed_ctrl(CAN_HandleTypeDef* hcan,uint16_t motor_id, float pos, float vel);
extern void mit_ctrl(CAN_HandleTypeDef* hcan, motor_t *motor, uint16_t motor_id, float pos, float vel,float kp, float kd, float tor);


extern volatile uint32_t g_yaw_cmd_tick;

extern void mit_ctrl_watchdog(CAN_HandleTypeDef* hcan, motor_t *motor, uint16_t motor_id, float pos, float vel,float kp, float kd, float tor);
extern void disable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);

/* ------------------------------------------------------------------------- */
/* Friction feedforward: Models both Coulomb (constant, direction-dependent) */
/* and viscous (speed-proportional) friction.                                */
/*                                                                           */
/*   tau = Tc * tanh(alpha * omega) + Bv * omega                             */
/*                                                                           */
/* Tc    – Coulomb friction torque (N·m)                                     */
/* Bv    – viscous damping coefficient (N·m / (rad/s))                       */
/* alpha – tanh steepness (s/rad), controls how sharp the zero-crossing is   */
/* omega – angular velocity (rad/s)                                          */
/* ------------------------------------------------------------------------- */
typedef struct
{
    float coulomb_torque_nm;
    float viscous_coefficient_nm_per_rad_s;
    float tanh_slope_s_per_rad;
    float output_per_nm;
} friction_compensation_t;

extern void friction_compensation_init(friction_compensation_t *compensation,
                                float coulomb_torque_nm,
                                float viscous_coefficient_nm_per_rad_s,
                                float tanh_slope_s_per_rad,
                                float output_per_nm);

/* Return the feedforward torque in N·m. */
extern float friction_compensation_calc_torque(const friction_compensation_t *compensation,
                                        float angular_velocity_rad_s);

extern float friction_compensation_calc_output(const friction_compensation_t *compensation,
                                        float angular_velocity_rad_s);

extern friction_compensation_t YAW_fric;

#endif
