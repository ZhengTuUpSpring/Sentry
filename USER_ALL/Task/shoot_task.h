#ifndef _SHOOT_H
#define _SHOOT_H
#include "main.h"

/* 发射限制 */
#define HEAT_MARGIN            30   /* 停发阈值 = 规则上限 - 30 */
#define HEAT_RESUME_THRESHOLD  40   /* 必须降到40以下才恢复 */
extern void shoot_task_create(void);
extern  void ammo_dial_anti_block_with_heat_limit(uint16_t heat, uint16_t rule_heat_limit, int16_t friction_speed, int16_t trigger_speed);
extern void ShootTask(void *argument);

#endif