#ifndef __4310_DRIVER_H
#define __4310_DRIVER_H

#include "main.h"
#include "can_config.h"

typedef enum
{
    MOTOR_MODE_MIT    = 0,
    MOTOR_MODE_POSVEL = 1,
    MOTOR_MODE_SPEED  = 2,
} motor_mode_e;
#define MIT_MODE 			0x000
#define POS_MODE			0x100
#define SPEED_MODE		0x200

#define P_MIN -12.5f
#define P_MAX 12.5f
/* 反馈位置 p_int 的解算量程：单位「度」。DM4310 物理行程 ±12.5rad ≈ ±716°，
   取 ±720° 与原工程一致，下游 pitch_spevel_control / gimbal_task 全部按「度」处理 */
#define DM4310_POS_MAX_DEG 720.0f
#define V_MIN -30.0f
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -10.0f
#define T_MAX 10.0f

#define PITCH_MAX 20.0f
#define PITCH_MIN -25.0f

/* ---------- pitch 遥控增量控制 ---------- */
#define PITCH_CH_DEADBAND   20      /* 摇杆死区，摇杆自走就加大 */
#define PITCH_CH_SENS       0.14f   /* 灵敏度：目标角度变化量 / 遥控单位 */

#define PITCH_PID_KP       3.0f   /* 位置环 Kp：角度误差 → 速度 (rad/s) */
#define PITCH_PID_KI       0.0f    /* 位置环 Ki：积分（不乘 dt，按 5ms 周期折算） */
#define PITCH_PID_KD       0.0f    /* 位置环 Kd：微分（MIT 的 kd 已提供阻尼，通常置 0） */
#define PITCH_MIT_KD       1.5f    /* MIT 阻尼系数 kd，作为速度模式的阻尼项下发 */
#define PITCH_PID_MAX_OUT  5.0f    /* 位置环输出限幅：速度上限 (rad/s) */
#define PITCH_PID_MAX_IOUT 1.0f    /* 位置环积分限幅 */

#define PITCH_KP 50.0f
#define PITCH_KD 1.2f
/******************************************** 达妙电机数据结构体 ********************************************/
typedef struct
{
    int id;                // 电机内部设置的 can id
    int state;             // 电机状态
    int p_int;             // 整型位置信息
    int v_int;             // 整型速度信息
    int t_int;             // 整型扭矩信息
    int kp_int;            // 整型Kp信息
    int kd_int;            // 整型Kd信息
    float pos;             // 最终解析出来的位置信息
    float vel;             // 最终解析出来的速度信息
    float tor;             // 最终解析出来的扭矩信息
    float Kp;              // 最终解析出来的Kp数据
    float Kd;              // 最终解析出来的Kd数据
    float Tmos;            // 板子MOS温度
    float Tcoil;           // 电机线圈温度
} motor_fbpara_t;

typedef struct
{
    uint8_t mode;            // 电机控制模式
    float pos_set;           // 电机位置设定
    float vel_set;           // 电机速度设定
    float tor_set;           // 电机扭矩设定
    float cur_set;           // 电机电流设定
    float kp_set;            // Kp设定
    float kd_set;            // Kd设定
} motor_ctrl_t;

typedef struct
{
    uint8_t read_flag;             // 读标志
    uint8_t write_flag;            // 写标志
    uint8_t save_flag;             // 保存标志
        
    float UV_Value;                // 低压保护值
    float KT_Value;                // 扭矩系数
    float OT_Value;                // 过温保护值
    float OC_Value;                // 过流保护值
    float ACC;                     // 加速度
    float DEC;                     // 减速度
    float MAX_SPD;                 // 最大速度
    uint32_t MST_ID;               // 反馈ID
    uint32_t ESC_ID;               // 接收ID
    uint32_t TIMEOUT;              // 超时警报时间
    uint32_t cmode;                // 控制模式
    float    Damp;                 // 电机粘滞系数
    float    Inertia;              // 电机转动惯量
    uint32_t hw_ver;               // 保留
    uint32_t sw_ver;               // 软件版本号
    uint32_t SN;                   // 保留
    uint32_t NPP;                  // 电机极对数
    float    Rs;                   // 电阻
    float    Ls;                   // 电感
    float    Flux;                 // 磁链
    float    Gr;                   // 齿轮减速比
    float    PMAX;                 // 位置映射范围
    float    VMAX;                 // 速度映射范围
    float    TMAX;                 // 扭矩映射范围
    float    I_BW;                 // 电流环控制带宽
    float    KP_ASR;               // 速度环Kp
    float    KI_ASR;               // 速度环Ki
    float    KP_APR;               // 位置环Kp
    float    KI_APR;               // 位置环Ki
    float    OV_Value;             // 过压保护值
    float    GREF;                 // 齿轮力矩效率
    float    Deta;                 // 速度环阻尼系数
    float    V_BW;                 // 速度环滤波带宽
    float    IQ_cl;                // 电流环增强系数
    float    VL_cl;                // 速度环增强系数
    uint32_t can_br;               // CAN波特率代码
    uint32_t sub_ver;              // 子版本号
    float    u_off;                // u相偏置
    float    v_off;                // v相偏置
    float    k1;                   // 补偿因子1
    float    k2;                   // 补偿因子2
    float    m_off;                // 角度偏移
    float    dir;                  // 方向
    float    p_m;                  // 电机位置
    float    x_out;                // 输出轴位置
} esc_inf_t;

typedef struct
{
    uint16_t id;            // can id
    uint16_t mst_id;        // master id 标识作用
	  uint8_t start_flag;
    motor_fbpara_t para;    // 电机的反馈信息结构体
    motor_ctrl_t ctrl;      // 电机的控制参数结构体
    esc_inf_t tmp;          // 电机的寄存器参数结构体	
	  motor_ctrl_t cmd;
} motor_t;

/******************************************** 函数声明 ********************************************/
extern int   float_to_uint(float x_float, float x_min, float x_max, int bits);
extern float uint_to_float(int x_int, float x_min, float x_max, int bits);

extern void enable_motor_mode(fd_can* hfdcan, uint16_t motor_id, uint16_t mode_id);
extern void disable_motor_mode(fd_can* hfdcan, uint16_t motor_id, uint16_t mode_id);
extern void save_pos_zero(fd_can* hfdcan, uint16_t motor_id, uint16_t mode_id);

extern void speed_ctrl(fd_can* hfdcan, uint16_t motor_id, float vel);
extern void pos_ctrl(fd_can* hfdcan, uint16_t motor_id, float pos, float vel);
extern void pos_speed_ctrl(fd_can* hfdcan, uint16_t motor_id, float pos, float vel);
extern void mit_ctrl(fd_can* hfdcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float tor);

extern void dm4310_ctrl_send(fd_can* hfdcan, motor_t *motor);
extern void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data);
extern void pitch_con(void);
extern motor_t pitch_4310_motor;

extern void motor_init(void);
extern void pitch_spevel_control(float target_deg);

extern  float Float_Limit(float value, float min, float max);
extern void pitch_mit_control(float target_deg);
extern void pitch_mit_speed_control(float target_deg);

typedef struct
{
	float gun_angle_deg ;
	float gun_angle_rad;
	float torque;
}gun_gdata;
extern gun_gdata gundata;

#define PITCH_SCAN_STEP        0.28f
#define PITCH_TURN_MARGIN      0.5f   // 先试 0.5~1.0

#endif
