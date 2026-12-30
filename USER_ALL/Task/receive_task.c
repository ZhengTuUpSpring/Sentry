#include "receive_task.h"
#include "can_interrupt.h"
#include "can_config.h"
#include "motor_data.h"
#include "drive_3508.h"
#include "drive_4310.h"
#include "drive_6020.h"
#include "drive_2006.h"
#include "stdio.h"
#include "DT_remote.h"
#include "refereeSystem_task.h"
#include "auto_control.h"
#include "gimbal_task.h"          /* 只为拿 AUTO_AIM_TIMEOUT_MS */
#include "fdcan.h"
#include "auto_control.h"
osThreadId_t receive_task_handle;
osThreadId_t debug_task_handle;
osThreadId_t aim_flag_send_task_handle;
/* 3508/2006/6020 共用的 8 字节反馈解析：
   [0..1] ecd, [2..3] speed_rpm, [4..5] given_current, [6] temperate */
static void parse_dji_style_feedback(motor_measure_t *dst, const uint8_t *data)
{
    dst->last_ecd = dst->ecd;
    dst->ecd = (uint16_t)((data[0] << 8) | data[1]);
    dst->speed_rpm = (int16_t)((data[2] << 8) | data[3]);
    dst->given_current = (int16_t)((data[4] << 8) | data[5]);
    dst->temperate = data[6];
}

/* 按 ID 分发解析 */
static void dispatch_frame(const can_rx_frame_t *frame)
{
    if (frame->len != 8U)
    {
        return;
    }

    switch (frame->std_id)
    {
        case CAN_3508_M2_ID:       // 0x202 摩擦轮 L
            parse_dji_style_feedback(&friction_left.basic_data, frame->data);
            break;

        case CAN_3508_M3_ID:       // 0x203 摩擦轮 R
            parse_dji_style_feedback(&friction_right.basic_data, frame->data);
            break;

        case CAN_TRIGGER_MOTOR_ID: // 0x204 拨弹 2006
            parse_dji_style_feedback(&trigger_date.basic_data, frame->data);
            break;

        case CAN_YAW_ID:           // 0x205 yaw 6020
            parse_dji_style_feedback(&yaw_gimbal_motor.basic_data, frame->data);
				
					yaw_gimbal_motor.basic_data.ref_angle =
			   ((yaw_gimbal_motor.basic_data.ecd / 8192.0f) * 360.0f) - 180.0f;
            break;

        case CAN_PITCH_4310_ID:   
            dm_motor_fbdata(&pitch_4310_motor, (uint8_t *)frame->data);
            break;
				case getDOWN_Board_message:   
            parse_refereeSystem(&referSystem_data_get, (uint8_t *)frame->data);
            break;
				case AIM_CAN_REV_ID:   
            autoaim_message_get(&auto_aim, (uint8_t *)frame->data);
            break;
        case NAV_CAN_REV_ID:       // 0x520 小电脑导航数据 → 原样转发成 0x110 给下板
        {
					int16_t ctrl_mode = frame->data[0];
					int16_t point_x = (frame->data[2]<<8)|frame->data[3];
					int16_t point_y = (frame->data[4]<<8)|frame->data[5];
					int16_t point_z = (frame->data[6]<<8)|frame->data[7];
            NUC_speed_send_to_baseBoard(point_x, point_y, point_z, ctrl_mode);
            break;
        }
        default:
            break;
    }
}

/* 接收解析任务：从队列取帧，解析写入对应结构体 */
static void receive_task_entry(void *argument)
{
    can_rx_frame_t frame;

    (void)argument;

    for (;;)
    {
        if (osMessageQueueGet(can_rx_queue, &frame, NULL, osWaitForever) == osOK)
        {
            dispatch_frame(&frame);
					 
        }
    }
}

/* 创建接收解析任务 */
void receive_task_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "receive_task",
        .stack_size = 512 * 4,
        .priority   = osPriorityHigh,
    };
    receive_task_handle = osThreadNew(receive_task_entry, NULL, &attr);
}
void debug_task(void *argument)
{
	for (;;)
  {
//				 printf("%f,%f,%d\r\n",debugerr.yaw_target,yaw_gimbal_motor.basic_data.ref_angle,yaw_gimbal_motor.basic_data.given_current);
//		        printf("FRIC ff=%.2f, pid=%.2f ,send=%.2f, trpm=%.2f, rpm=%d\r\n",
//               debugerr.yaw_fir,          /* 摩擦前馈输出 */
//               debugerr.yaw_pid_current,  /* 速度环原始输出（补偿前） */
//               debugerr.yaw_send_current, /* 最终发送电流（补偿后） */
//               debugerr.yaw_speed,        /* 位置环目标转速(rpm) */
//               yaw_gimbal_motor.basic_data.speed_rpm);  /* 实际转速 */

		/* yaw 电流限幅调试：target_rpm, actual_rpm, 限幅前输出, 电流上限, 下发电流, 电调反馈电流 */
//		printf("%.2f,%d,%.1f,%.0f,%d,%d\r\n",
//		       (double)debugerr.yaw_speed,
//		       (int)yaw_gimbal_motor.basic_data.speed_rpm,
//		       (double)debugerr.yaw_pre_limit_current,
//		       (double)YAW_V2_MAX_CURRENT,
//		       (int)(int16_t)debugerr.yaw_send_current,
//		       (int)yaw_gimbal_motor.basic_data.given_current);
//		printf("%d,%d\r\n",friction_left.basic_data.speed_rpm,-friction_right.basic_data.speed_rpm);
//		printf("%f,%f,%f\r\n",auto_aim.datafloat.d_yaw,debugerr.yaw_target,yaw_gimbal_motor.basic_data.ref_angle);
					/* 原 yaw 打印（保留：angle, yaw_target, given_current）
					printf("%f,%f,%d\r\n",yaw_gimbal_motor.basic_data.ref_angle,debugerr.yaw_target,yaw_gimbal_motor.basic_data.given_current);
					*/
					/* yaw 死区/噪声诊断：angle, angle_error, actual_rpm, target_rpm,
					   pos_pid_raw, speed_Pout, speed_Iout, boost, send_current, flags(bit3=死区) */
					printf("%f,%f,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%u\r\n",
					       yaw_gimbal_motor.basic_data.ref_angle,
					       (double)debugerr.yaw_angle_error,
					       (int)yaw_gimbal_motor.basic_data.speed_rpm,
					       (double)debugerr.yaw_speed,
					       (double)debugerr.yaw_pos_pid_raw,
					       (double)debugerr.yaw_speed_pout,
					       (double)debugerr.yaw_speed_iout,
					       (double)debugerr.yaw_fir,
					       (int)debugerr.yaw_send_current,
					       (unsigned)debugerr.yaw_limit_flags);
		/*小yaw电机: actual_rpm,target_rpm,speed_error,Pout,Iout,friction_ff,target_current,final_current*/
//		printf("%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
//			yaw_gimbal_motor.basic_data.speed_rpm,
//			(double)debugerr.yaw_speed,
//			(double)(debugerr.yaw_speed - yaw_gimbal_motor.basic_data.speed_rpm),
//			(double)yaw_gimbal_motor.speed_control_data.Pout,
//			(double)yaw_gimbal_motor.speed_control_data.Iout,
//			(double)debugerr.yaw_fir,
//			(double)debugerr.yaw_pid_current,
//			(double)debugerr.yaw_send_current);
//		printf("%f,%f\r\n",debugerr.yaw_speed,debugerr.yaw_fir);
//	printf("%f,%f,%d,%f,%d\r\n",yaw_gimbal_motor.basic_data.ref_angle,
//	debugerr.yaw_target,yaw_gimbal_motor.basic_data.speed_rpm,
//	debugerr.yaw_speed,yaw_gimbal_motor.basic_data.given_current);
		/* yaw 调试：
		   angle_error, position_pid_raw, target_rpm, actual_rpm, speed_error,
		   speed_pid_Pout, speed_pid_Iout, yaw_fir, current_before_limit,
		   current_limit, given_current */
//	printf("%.2f,%.1f,%.1f,%d,%.1f,%.0f,%.0f,%.0f,%.1f,%.0f,%d\r\n",
//				 (double)debugerr.yaw_angle_error,
//				 (double)debugerr.yaw_pos_pid_raw,
//				 (double)debugerr.yaw_speed,
//				 (int)yaw_gimbal_motor.basic_data.speed_rpm,
//				 (double)debugerr.yaw_speed_error,
//				 (double)debugerr.yaw_speed_pout,
//				 (double)debugerr.yaw_speed_iout,
//				 (double)debugerr.yaw_fir,
//				 (double)debugerr.yaw_pre_limit_current,
//				 (double)YAW_V2_MAX_CURRENT,
//				 (int)yaw_gimbal_motor.basic_data.given_current);
//		 		printf("%f,%f,%f,%f\r\n",yaw_gimbal_motor.basic_data.ref_angle,debugerr.yaw_target,debugerr.pitch_target,pitch_4310_motor.para.pos);
//		printf("%d,%f\r\n",yaw_gimbal_motor.basic_data.ref_angle,debugerr.yaw_target);
		/*拨弹盘电机*/
//		printf("%f,%d\n",trigger_date.basic_data.ref_angle/36.0f,remoter.rc.ch[1]*5);
//		printf("%d\n",trigger_date.basic_data.speed_rpm);

		/* yaw 限幅/死区调试标志（需要时取消注释）：
		   flags 是位掩码，第 3 列，含义如下 ——
		     bit0(0x01) YAW_DBG_LIM_TARGET_CLAMP ：目标角被软限位钳制(超出 ±133°~-58°)
		     bit1(0x02) YAW_DBG_LIM_SPEED_CLAMP  ：位置环输出触发 ±70rpm 限速
		     bit2(0x04) YAW_DBG_LIM_CURRENT_CLAMP：电流触发 ±16384 限幅
		     bit3(0x08) YAW_DBG_LIM_POS_DEADBAND ：进入到位死区(速度环被清、电流=0)
		   打印列：actual_rpm, target_rpm, limit_flags */
//		printf("%d,%.2f,%u\r\n",
//		       yaw_gimbal_motor.basic_data.speed_rpm,
//		       (double)debugerr.yaw_speed,
//		       (unsigned)debugerr.yaw_limit_flags);
//		/*pitch电机：目标角(debugerr.pitch_target) + 实际角(pitch_4310_motor.para.pos)*/
//		printf("%f,%f,%f\r\n",debugerr.pitch_target,pitch_4310_motor.para.pos,debugerr.pitch_set);
//		printf("%2f,%2f\n",debugerr.pitch_speed,pitch_4310_motor.para.vel);
//printf("%2f,%2f\n",debugerr.pitch_target,pitch_4310_motor.para.pos);
//		printf("%d,%d\r\n",friction_left.basic_data.speed_rpm,-friction_right.basic_data.speed_rpm);

		osDelay(10);
	}
}
void debug_task_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "debug_task",
        .stack_size = 512 * 4,
        .priority   = osPriorityNormal,
    };
    debug_task_handle = osThreadNew(debug_task, NULL, &attr);
}

void NUC_speed_send_to_baseBoard(int16_t PointX, int16_t PointY, int16_t PointZ, int16_t Control_mode)
{
	uint8_t can_send_data[8] = {0};
	
	can_send_data[0] = PointX;
	can_send_data[1] = PointX >> 8;
	can_send_data[2] = PointY;
	can_send_data[3] = PointY >> 8;
	can_send_data[4] = PointZ;
	can_send_data[5] = PointZ >> 8;
	can_send_data[6] = Control_mode;
	can_send_data[7] = Control_mode >> 8;
	
  fdcanx_send_data(&SEND_DOWN_Board_can,Send_to_DOWMBoard_NAV,can_send_data,8);
}

/* ==================== 自瞄标志位周期发送（0x230 → 下板） ====================
   规则：只有"自瞄确实拿到目标"发 1，其余所有情况（没切自瞄 / 丢目标 /
   视觉断流 / 上电还没收到过帧）一律发 2。不看遥控器档位。

   状态直接由 auto_aim 的识别信号 + 接收时间戳推导，不引入共享变量，
   也就没有多任务写的竞争问题。周期发送天然满足"没更新就继续发上一个值"。 */

#define AIM_FLAG_SEND_PERIOD_MS   10U   /* 100Hz，丢一帧下一帧自动补上 */

static uint8_t Aim_Flag_Get(void)
{
    uint32_t now = HAL_GetTick();

    /* auto_aim.aim_signal 已经过 AIM_LOSE_DEBOUNCE_FRAMES 去抖；
       但视觉断流时它会被冻结在 AUTO_AIM_GET，所以必须再压一道接收超时。 */
    if ((auto_aim_last_rx_tick != 0U) &&
        ((now - auto_aim_last_rx_tick) <= AUTO_AIM_TIMEOUT_MS) &&
        (GetAutoAIM() == AUTO_AIM_GET))
    {
        return AIM_FLAG_HAS_TARGET;   /* 1：有目标 */
    }

    return AIM_FLAG_NO_TARGET;        /* 2：其余全部情况 */
}

void aim_flag_send_task(void *argument)
{
    (void)argument;

    for (;;)
    {
        Aim_Signal_send_to_baseboard(Aim_Flag_Get(),1);
        osDelay(AIM_FLAG_SEND_PERIOD_MS);
    }
}

void aim_flag_send_task_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "aim_flag_send",
        .stack_size = 256 * 4,
        .priority   = osPriorityNormal,   /* 纯 IO 动作，别抢 gimbal/receive 的时间片 */
    };
    aim_flag_send_task_handle = osThreadNew(aim_flag_send_task, NULL, &attr);
}


