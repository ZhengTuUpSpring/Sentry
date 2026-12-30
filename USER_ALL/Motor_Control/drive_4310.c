#include "drive_4310.h"
#include "can_config.h"
#include "string.h"
#include "fdcan.h"
#include "motor_pid.h"
#include "motor_data.h"
#include "gimbal_task.h"
pid_type_def pitch_pos_pid;
/* pitch DM4310 电机实例（反馈结构体，供 receive_task 解析写入） */
motor_t pitch_4310_motor = {0};

/******************************************** 数据类型转换辅助函数 ********************************************/
//数据类型转换辅助函数（小数转整型）
int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}
//数据类型转换辅助函数（整型转小数）
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /* converts unsigned int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

/******************************************** 达妙电机控制命令 ********************************************/

//达妙电机使能函数，使电机进入工作模式
/**
************************************************************************
* @brief:      	enable_motor_mode: 启用电机模式函数
* @param[in]:   hfdcan:    指向 FDCAN_HandleTypeDef 结构的指针
* @param[in]:   motor_id:  电机ID，指定目标电机
* @param[in]:   mode_id:   控制模式偏移（MIT=0x000 / POS=0x100 / SPEED=0x200）
* @retval:     	void
* @details:    	通过CAN总线向特定电机发送启用特定模式的命令
************************************************************************
**/
void enable_motor_mode(fd_can* hfdcan, uint16_t motor_id, uint16_t mode_id)
{
	uint8_t data[8];
	uint16_t id = motor_id + mode_id;

	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFC;

	fdcanx_send_data(hfdcan, id, data, 8);
}

//达妙电机失能函数
/**
************************************************************************
* @brief:      	disable_motor_mode: 禁用电机模式函数
* @param[in]:   hfdcan:    指向 FDCAN_HandleTypeDef 结构的指针
* @param[in]:   motor_id:  电机ID，指定目标电机
* @param[in]:   mode_id:   控制模式偏移（MIT=0x000 / POS=0x100 / SPEED=0x200）
* @retval:     	void
* @details:    	通过CAN总线向特定电机发送禁用特定模式的命令
************************************************************************
**/
void disable_motor_mode(fd_can* hfdcan, uint16_t motor_id, uint16_t mode_id)
{
	uint8_t data[8];
	uint16_t id = motor_id + mode_id;

	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFD;

	fdcanx_send_data(hfdcan, id, data, 8);
}


//达妙电机保存0点函数
/**
************************************************************************
* @brief:      	save_pos_zero: 保存位置零点函数
* @param[in]:   hfdcan:    指向 FDCAN_HandleTypeDef 结构的指针
* @param[in]:   motor_id:  电机ID，指定目标电机
* @param[in]:   mode_id:   控制模式偏移（MIT=0x000 / POS=0x100 / SPEED=0x200）
* @retval:     	void
* @details:    	通过CAN总线向特定电机发送保存位置零点的命令
************************************************************************
**/
void save_pos_zero(fd_can* hfdcan, uint16_t motor_id, uint16_t mode_id)
{
	uint8_t data[8];
	uint16_t id = motor_id + mode_id;

	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFE;

	fdcanx_send_data(hfdcan, id, data, 8);
}

//速度控制模式
void speed_ctrl(fd_can* hfdcan,uint16_t motor_id,float vel)
{
	uint16_t id;
	uint8_t *vbuf;
	uint8_t data[4];

	id = motor_id + SPEED_MODE;
	vbuf=(uint8_t*)&vel;

	data[0] = *vbuf;
	data[1] = *(vbuf+1);
	data[2] = *(vbuf+2);
	data[3] = *(vbuf+3);

	fdcanx_send_data(hfdcan, id, data, 4);
}

/**
************************************************************************
* @brief:      	pos_ctrl: 位置控制函数
* @param[in]:   hfdcan:    指向 FDCAN_HandleTypeDef 结构的指针
* @param[in]:   motor_id:  电机ID，指定目标电机
* @param[in]:   pos:       位置给定值
* @param[in]:   vel:       速度给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送位置控制命令（速度前馈为0）
************************************************************************
**/
void pos_ctrl(fd_can* hfdcan,uint16_t motor_id, float pos, float vel)
{
	uint16_t id;
	uint8_t *pbuf, *vbuf;
	uint8_t data[8];

	id = motor_id + POS_MODE;
	pbuf=(uint8_t*)&pos;
	vbuf=(uint8_t*)&vel;

	data[0] = *pbuf;
	data[1] = *(pbuf+1);
	data[2] = *(pbuf+2);
	data[3] = *(pbuf+3);

	data[4] = *vbuf;
	data[5] = *(vbuf+1);
	data[6] = *(vbuf+2);
	data[7] = *(vbuf+3);

	fdcanx_send_data(hfdcan, id, data, 8);
}

//速度位置控制模式
void pos_speed_ctrl(fd_can* hfdcan,uint16_t motor_id, float pos, float vel)
{
	uint16_t id;
	uint8_t *pbuf, *vbuf;
	uint8_t data[8];

	id = motor_id + POS_MODE;
	pbuf=(uint8_t*)&pos;
	vbuf=(uint8_t*)&vel;

	data[0] = *pbuf;
	data[1] = *(pbuf+1);
	data[2] = *(pbuf+2);
	data[3] = *(pbuf+3);

	data[4] = *vbuf;
	data[5] = *(vbuf+1);
	data[6] = *(vbuf+2);
	data[7] = *(vbuf+3);

	fdcanx_send_data(hfdcan, id, data, 8);
}

/**
************************************************************************
* @brief:      	mit_ctrl: MIT模式下的电机控制函数
* @param[in]:   hfdcan:    指向 FDCAN_HandleTypeDef 结构的指针
* @param[in]:   motor_id:  电机ID，指定目标电机
* @param[in]:   pos:       位置给定值
* @param[in]:   vel:       速度给定值
* @param[in]:   kp:        位置比例系数
* @param[in]:   kd:        位置微分系数
* @param[in]:   tor:       转矩给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送MIT模式下的控制帧。
************************************************************************
**/
void mit_ctrl(fd_can* hfdcan, uint16_t motor_id, float pos, float vel,float kp, float kd, float tor)
{
	uint8_t data[8];
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	uint16_t id = motor_id + MIT_MODE;

	pos_tmp = float_to_uint(pos, P_MIN, P_MAX, 16);
	vel_tmp = float_to_uint(vel, V_MIN, V_MAX, 12);
	tor_tmp = float_to_uint(tor, T_MIN, T_MAX, 12);
	kp_tmp  = float_to_uint(kp,  KP_MIN, KP_MAX, 12);
	kd_tmp  = float_to_uint(kd,  KD_MIN, KD_MAX, 12);

	data[0] = (pos_tmp >> 8);
	data[1] = pos_tmp;
	data[2] = (vel_tmp >> 4);
	data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	data[4] = kp_tmp;
	data[5] = (kd_tmp >> 4);
	data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	data[7] = tor_tmp;

	fdcanx_send_data(hfdcan, id, data, 8);
}

//控制模式发送
void dm4310_ctrl_send(fd_can* hfdcan, motor_t *motor)
{
	switch(motor->ctrl.mode)
	{
		case 0:
			mit_ctrl(hfdcan, motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set, motor->ctrl.kp_set, motor->ctrl.kd_set, motor->ctrl.tor_set);
			break;
		case 1:
			pos_speed_ctrl(hfdcan, motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set);
			break;
		case 2:
			speed_ctrl(hfdcan, motor->id, motor->ctrl.vel_set);
			break;
	}
}

/******************************************** 达妙电机反馈解析 ********************************************/

/**
  * @func			      void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data)
  * @brief          解算出达妙电机的反馈帧数据
  * @param[in]      motor：传入被填充的结构体
  * @param[in]      rx_data：接收到的can帧原始数据
  * @retval         none
  */
void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data)
{
    motor->para.id = (rx_data[0])&0x0F;
    motor->para.state = (rx_data[0])>>4;
    motor->para.p_int=(rx_data[1]<<8)|rx_data[2];
    motor->para.v_int=(rx_data[3]<<4)|(rx_data[4]>>4);
    motor->para.t_int=((rx_data[4]&0xF)<<8)|rx_data[5];
	  motor->para.pos = uint_to_float(motor->para.p_int, -DM4310_POS_MAX_DEG, DM4310_POS_MAX_DEG, 16); // 单位：度，量程 ±720°
    motor->para.vel = uint_to_float(motor->para.v_int, -motor->tmp.VMAX, motor->tmp.VMAX, 12); // (-45.0,45.0)
    motor->para.tor = uint_to_float(motor->para.t_int, -motor->tmp.TMAX, motor->tmp.TMAX, 12); // (-18.0,18.0)
    motor->para.Tmos = (float)(rx_data[6]);
    motor->para.Tcoil = (float)(rx_data[7]);
}

void motor_init(void)
{
    memset(&pitch_4310_motor, 0, sizeof(motor_t));

    pitch_4310_motor.id = 4;             
    pitch_4310_motor.ctrl.mode = 0;        
    pitch_4310_motor.cmd.mode  = 0;

    pitch_4310_motor.start_flag = 0;
	
	 pitch_4310_motor.tmp.PMAX = 12.5f;  
   pitch_4310_motor.tmp.VMAX = 30.0f;
   pitch_4310_motor.tmp.TMAX = 10.0f;

   /* pitch 位置环 PID：角度误差 → 速度指令，供 pitch_mit_speed_control 使用 */
   {
       const fp32 pid[3] = {PITCH_PID_KP, PITCH_PID_KI, PITCH_PID_KD};
       PID_init(&pitch_pos_pid, PID_POSITION, pid, PITCH_PID_MAX_OUT, PITCH_PID_MAX_IOUT);
   }

   enable_motor_mode(&pitch_can, pitch_4310_motor.id, MIT_MODE);
}
 float Float_Limit(float value, float min, float max)
{
    if (value > max) return max;
    if (value < min) return min;
	return value;
}
void pitch_spevel_control(float target_deg)
{
    float target_rad;
    float current_rad;
    float vel_cmd;

    /* 限幅必须在换算成弧度之前做，阈值 PITCH_MIN/PITCH_MAX 的单位是度 */
    target_deg = Float_Limit(target_deg, PITCH_MIN, PITCH_MAX);

    target_rad  = target_deg * 3.14159f / 180.0f;
    current_rad = pitch_4310_motor.para.pos * 3.14159f / 180.0f;

    vel_cmd = PID_calc(&pitch_pos_pid, current_rad, target_rad);

    /* 到位后只留微弱阻尼，不硬锁 */
    if (fabsf(target_rad - current_rad) < 0.005f)
    {
        vel_cmd *= 0.1f;
    }

    vel_cmd = Float_Limit(vel_cmd, -3.0f, 3.0f);
		debugerr.pitch_speed=vel_cmd;
    pos_speed_ctrl(&pitch_can, pitch_4310_motor.id, target_rad, vel_cmd);
}
gun_gdata gundata;
float Get_GunAngle(void)
{
    float motor_pos = pitch_4310_motor.para.pos;
    float gun_angle = motor_pos;  
	
	if(gun_angle>PITCH_MAX)gun_angle=PITCH_MAX;
	if(gun_angle<PITCH_MIN)gun_angle=PITCH_MIN;
	
    return gun_angle;
}
#define MAX_TOUR 1.2f
#define PAI  3.1415926535f
float Get_GravityTorque(void)
{
    gundata.gun_angle_deg = Get_GunAngle();  
    gundata.gun_angle_rad = gundata.gun_angle_deg * PAI / 180.0f;
    gundata.torque = MAX_TOUR * cosf(gundata.gun_angle_rad);
	  
    return gundata.torque;
}
#define rad2degree 57.2958f;
#define degree2rad 0.01745f
void pitch_mit_control(float target_deg)
{
	target_deg = Float_Limit(target_deg, PITCH_MIN, PITCH_MAX);
	float get_set=degree2rad*target_deg;
	float ff = 1.263f * cosf((pitch_4310_motor.para.pos + 20.0f) * 0.0174533f);

	mit_ctrl(&pitch_can,pitch_4310_motor.id,get_set,0,PITCH_KP,PITCH_KD,ff);
}

/**
  * @brief       pitch MIT 速度环：角度误差经 PID 得到速度指令，只下发 vel + kd
  * @param[in]   target_deg: 目标 pitch 角度（度）
  * @note        内部用弧度参与 PID，输出单位 rad/s；MIT 帧只填速度与 kd，
  *              位置 / kp / 扭矩均置 0（kp=0 表示不启用 MIT 内部位置环）。
  */
void pitch_mit_speed_control(float target_deg)
{
    float target_rad;
    float current_rad;
    float vel_cmd;

    /* 限幅在换算弧度之前做，PITCH_MIN/PITCH_MAX 单位是度 */
    target_deg = Float_Limit(target_deg, PITCH_MIN, PITCH_MAX);

    target_rad  = target_deg * 3.14159f / 180.0f;
    current_rad = pitch_4310_motor.para.pos * 3.14159f / 180.0f;

    /* 角度误差 → 速度指令（rad/s） */
    vel_cmd = PID_calc(&pitch_pos_pid, current_rad, target_rad);
    vel_cmd = Float_Limit(vel_cmd, -PITCH_PID_MAX_OUT, PITCH_PID_MAX_OUT);
			debugerr.pitch_set=vel_cmd;
    /* MIT：只发速度 + 阻尼 */
    mit_ctrl(&pitch_can, pitch_4310_motor.id, 0.0f, vel_cmd, 0.0f, PITCH_MIT_KD, 1.0f);
}

static int8_t pitch_scan_dir = 1;     // 1: 向上扫, -1: 向下扫
float pitch_set = pitch_offset;
void pitch_con(void)
{
    float next_set;

    next_set = pitch_set + pitch_scan_dir * PITCH_SCAN_STEP;

    if (pitch_scan_dir > 0)
    {
        if (next_set >= (PITCH_MAX - PITCH_TURN_MARGIN))
        {
            next_set = PITCH_MAX - PITCH_TURN_MARGIN;
            pitch_scan_dir = -1;
        }
    }
    else
    {
        if (next_set <= (PITCH_MIN + PITCH_TURN_MARGIN))
        {
            next_set = PITCH_MIN + PITCH_TURN_MARGIN;
            pitch_scan_dir = 1;
        }
    }

    pitch_set = Float_Limit(next_set, PITCH_MIN, PITCH_MAX);
    pitch_mit_control(pitch_set);
}
