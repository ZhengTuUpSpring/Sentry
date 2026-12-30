#include "shoot_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os2.h"
#include "can_config.h"
#include "shoot_control.h"
#include "DT_remote.h"
#include "drive_3508.h"
#include "auto_control.h"
osThreadId_t ShootTaskHandle;

void shoot_task_create(void)
{
    const osThreadAttr_t attr = {
        .name       = "ShootTask",
        .stack_size = 512 * 4,
        .priority   = osPriorityAboveNormal,   /* 高于 debug(Normal)，避免 printf 阻塞拖 500Hz 发射拍；低于 receive(High) */
    };
    ShootTaskHandle = osThreadNew(ShootTask, NULL, &attr);
}
void ShootTask(void *argument)
{
      /* 发射状态机归零 */
    Shoot_ResetFireState();
	
	for (;;)
	{

		if(remoter.rc.s1==1)
		{
			if(remoter.rc.s2==2){
				if(auto_aim.shoot_signal == AUTO_AIM_SHOOT_TURN_ON &&  
    auto_aim.aim_signal == AUTO_AIM_GET)
				{
			Shoot_Request(6000,3500);
				}
				else {
				 Shoot_Request(6000,0);				
				}
			}
		}
			else if(remoter.rc.s1==3){
				if(remoter.rc.s2==1){
				Shoot_Request(6000,4000);}
				else {
				Shoot_Request(0,0);
			}
		}
		else {Shoot_Request(0,0);}
	
		osDelay(2);
	}
}
/**
  * @brief  uint16 减法防溢出 — 保证结果不低于 0
  * @param  a  被减数
  * @param  b  减数
  * @retval a-b (不会下溢到65535)
  */
static uint16_t clamp_u16_sub(uint16_t a, uint16_t b)
{
    return (a > b) ? (uint16_t)(a - b) : 0u;
}

 void ammo_dial_anti_block_with_heat_limit(uint16_t heat, uint16_t rule_heat_limit, int16_t friction_speed, int16_t trigger_speed)
{
    static uint8_t heat_lock = 0; // 0=允许发射 1=热量锁定禁发
    uint16_t stop_threshold = clamp_u16_sub(rule_heat_limit, HEAT_MARGIN);
    /* 1) 更新热量锁定状态（带回差） */
    if (!heat_lock)
    {
        if (heat >= stop_threshold)
            heat_lock = 1;
    }
    else
    {
        if (heat < HEAT_RESUME_THRESHOLD)
            heat_lock = 0;
    }
    /* 2) 根据热量状态决定拨弹盘目标转速 */
    if (heat_lock)
    {
        /* 热量到上限：拨弹盘停转（摩擦轮是否停看你需求，这里保持 friction_speed） */
        Shoot_Request(friction_speed, 0);
    }
    else
    {
        /* 允许发射：走你原来的防卡逻辑 */
        Shoot_Request(friction_speed, trigger_speed);
    }
}
