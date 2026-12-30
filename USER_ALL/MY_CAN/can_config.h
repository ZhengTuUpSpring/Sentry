#ifndef _CAN_H
#define _CAN_H
#include "main.h"
#define fd_can FDCAN_HandleTypeDef

extern void fdcan1_filter(void);
extern void fdcan2_filter(void);
extern void fdcan3_filter(void);
#define shoot_can hfdcan1
#define yaw_can   hfdcan1
#define pitch_can  hfdcan1
#define SEND_DOWN_Board_can hfdcan3
/*摩擦轮id：已统一由 drive_3508.h 提供，此处不再重复定义*/
/*C620与C610电调标识符*/
#define STDID_1 0x200 /*对应ID0~4*/
#define STDID_2 0x1FF /*对应ID5~8*/

#define ID_6020Vflag1 0x1FF  /*对应ID0~4*/
#define ID_6020Vflag2 0x2FF  /*对应ID5~8*/

#define ID_6020Cflag1 0x1FE  /*对应ID0~4*/
#define ID_6020Cflag2 0x2FE  /*对应ID5~8*/

#define data_len 8

typedef enum
{ 
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,	
    CAN_TRIGGER_MOTOR_ID=0x204,
    CAN_YAW_ID=0x206,	
    CAN_PITCH_4310_ID=0x03,	// 达妙 DM4310 pitch 反馈ID
	  getDOWN_Board_message=0X500,
	  send_toNUC_nav=0x400,
	  AIM_CAN_REV_ID=0x105 ,
	  NAV_CAN_REV_ID=0x520,  //接收小电脑的CAN ID
	Send_to_DOWMBoard_NAV=0x110,
	Send_TO_BASEBOARD_IMU_ID=0x200,
	Send_TO_AIMflag=0x230,	
	Send_TO_BASEBOARD_RC_ID=0x300,	// 上板遥控器原始通道 → 下板底盘（RC_CAN_parse_to_RC_struct）
} can_msg_id_e;

#define AIM_FLAG_HAS_TARGET   1U   /* 视觉已给出目标，且没有断流超时 */
#define AIM_FLAG_NO_TARGET    2U   /* 丢目标 / 视觉断流 / 上电还没收到过帧 */

extern uint8_t fdcanx_send_data(fd_can *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
extern void send_to_shootmotor(int16_t motor1, int16_t motor2, int16_t trigger_motor);
extern void send_to_6020(int16_t cur_val);
extern void Aim_Signal_send_to_baseboard(uint16_t flag, int16_t bigyaw_angle);
#endif

