#include "drive_2006.h"
#include <math.h>
#include "can_config.h"
#include "fdcan.h"
#include "string.h"
#define ABS(x) (((x) < 0) ? -(x) : (x))
M2006_HandleTypeDef trigger_date;
void M2006_PIDInit(void)
{	
	memset(&trigger_date, 0, sizeof(M2006_HandleTypeDef));

	
	fp32 pid_position[3]={0.0f};
	fp32 pid_speed[3]={0.0f};
  fp32 pid_current[3]={0.0f};	
			
	pid_speed[0]=UP2006_SPEEDPID_POSITION_KP;
	pid_speed[1]=UP2006_SPEEDPID_POSITION_KI;
	pid_speed[2]=UP2006_SPEEDPID_POSITION_KD;
	
	pid_position[0]=UP2006_POSPID_POSITION_KP;
	pid_position[1]=UP2006_POSPID_POSITION_KI;
	pid_position[2]=UP2006_POSPID_POSITION_KD;

  PID_init(&trigger_date.position_control_data,PID_POSITION, pid_position, 16384,16384);
  PID_init(&trigger_date.speed_control_data,   PID_POSITION, pid_speed,    30000,16384);
	PID_init(&trigger_date.currrent_control_data,PID_POSITION, pid_current,  16384,16384);
}

void send_to_2006(int16_t vlaue)
{
	uint8_t data[8];

	data[0] = 0;
	data[1] = 0;
	data[2] = 0;
	data[3] = 0;
	data[4] = 0;
	data[5] = 0;
	data[6] = (uint8_t)(vlaue >> 8);;
	data[7] = vlaue;

	fdcanx_send_data(&shoot_can, 0x200, data, 8); 

}
void trigger_motor_control(int16_t trigger_rpm)
{
	float trigger_output=PID_Calc(&trigger_date.speed_control_data, trigger_date.basic_data.speed_rpm,trigger_rpm);
	
	send_to_2006(trigger_output);

}
void trigger_motor_angle(int16_t trigger_angle)
{
    trigger_date.basic_data.ref_angle = (trigger_date.basic_data.ecd / 8191.0f) * 360.0f;
    float output_angle = trigger_date.basic_data.ref_angle;

    float trigger_rpm = PID_Calc(&trigger_date.position_control_data, output_angle, trigger_angle);

    float trigger_output = PID_Calc(&trigger_date.speed_control_data,
                                    trigger_date.basic_data.speed_rpm,
                                    trigger_rpm);

    send_to_2006(trigger_output);
}

void trigger_motor_init(void)
{
    trigger_date.rotor_round     = 0;
    trigger_date.rotor_total_deg = 0.0f;
    trigger_date.last_ecd        = trigger_date.basic_data.ecd;
    trigger_date.ecd_inited      = 1;
}

void update_rotor_total_angle(void)
{
    uint16_t ecd = trigger_date.basic_data.ecd;

    if (!trigger_date.ecd_inited) {
        trigger_date.last_ecd        = ecd;
        trigger_date.rotor_round     = 0;
        trigger_date.rotor_total_deg = (ecd / 8191.0f) * 360.0f;
        trigger_date.ecd_inited      = 1;
        return;
    }

    int16_t delta = (int16_t)ecd - (int16_t)trigger_date.last_ecd;
    if (delta >  4096) delta -= 8192;
    if (delta < -4096) delta += 8192;

    trigger_date.rotor_total_deg += (delta / 8191.0f) * 360.0f;

    trigger_date.rotor_round = (int32_t)(trigger_date.rotor_total_deg / 360.0f);

    trigger_date.last_ecd = ecd;
}

void trigger_motor_angle2(float target_output_deg)
{
    update_rotor_total_angle();

    float target_rotor_deg = target_output_deg * 36.0f;

    float err = target_rotor_deg - trigger_date.rotor_total_deg;

    float trigger_rpm = PID_Calc(&trigger_date.position_control_data,
                                 trigger_date.rotor_total_deg,
                                 target_rotor_deg);

    float trigger_output = PID_Calc(&trigger_date.speed_control_data,
                                    trigger_date.basic_data.speed_rpm,
                                    trigger_rpm);

    send_to_2006(trigger_output);
}
#include "shoot_control.h"
void Shoot_TriggerWheelControl(int16_t trigger_rpm)
{
    int16_t trigger_target_rpm;

    int16_t trigger_output;

    /* 1. 设定目标转速：摩擦轮对转，拨弹直接赋值 */
    trigger_target_rpm = trigger_rpm;
    /* 3. 拨弹防堵转过滤 (一级) */
    trigger_target_rpm = Trigger_AntiBlockControl(trigger_rpm);

    trigger_output = PID_Calc(
            &trigger_date.speed_control_data,
            trigger_date.basic_data.speed_rpm,
            trigger_target_rpm);

   send_to_2006(trigger_output);
}
