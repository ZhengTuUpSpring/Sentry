#include "shoot_control.h"
#include "main.h"
#include "drive_2006.h"
#include "drive_3508.h"
#include "can_config.h"

/*==================== 状态机静态变量 ====================*/

static Shoot_FireState_e shoot_fire_state = FIRE_IDLE;  /* 当前发射状态 */
static uint32_t shoot_fire_state_tick = 0;               /* 进入当前状态的时间戳 */
static uint8_t shoot_fire_stop_immediate = 0;            /* 0=延时停火 1=立即停火 */
static int16_t shoot_last_friction_rpm = 0;              /* 最后一次非零摩擦轮转速请求 */
static int16_t shoot_last_trigger_rpm = 0;               /* 最后一次非零拨弹转速请求 */

/**
  * @brief  发射状态切换 — 仅在状态发生变化时切换并打时间戳
  * @param  new_state  目标状态 (Shoot_FireState_e 枚举)
  * @note   防重复切换，时间戳供 STOPPING 状态做延迟计时用
  */
static void Shoot_SetFireState(Shoot_FireState_e new_state)
{
    if (shoot_fire_state != new_state)
    {
        shoot_fire_state = new_state;
        shoot_fire_state_tick = HAL_GetTick();
    }
}
/*==================== 发射状态机 ====================*/

/**
  * @brief  重置发射状态机 — 回到 IDLE 并清零所有状态变量
  * @note   紧急停火或异常恢复时调用
  */
void Shoot_ResetFireState(void)
{
    shoot_fire_state = FIRE_IDLE;
    shoot_fire_state_tick = 0;
    shoot_fire_stop_immediate = 0;
    shoot_last_friction_rpm = 0;
    shoot_last_trigger_rpm = 0;
}

/**
  * @brief  获取当前发射状态
  * @retval 当前 Shoot_FireState_e 枚举值
  */
Shoot_FireState_e Shoot_GetFireState(void)
{
    return shoot_fire_state;
}
 /**
  * @brief  int16 取绝对值，供防堵转检测使用
  * @param  value  输入值
  * @retval 绝对值 (≥0)
  * @note   方向无关，堵转判定需要比较转速/电流的绝对值
  */
static int16_t Trigger_AbsInt16(int16_t value)
{
    return (value >= 0) ? value : (int16_t)(-value);
}
/* 拨弹盘转子累计角度 (tick, 8192/圈)。
   speed_rpm 和 ecd 都是转子端，减速比 36:1 在判定"退够角度没有"时才换算。 */
static int32_t  s_trigger_rotor_tick = 0;
static uint16_t s_trigger_last_ecd   = 0;

/* 上一帧实际下发的拨弹电流，由 Shoot_TriggerAndFrictionWheelControl 回写。
   用它而不是 given_current 判堵转：无 CAN 延迟、不受电调限流影响、与 Kp 解耦。 */
static int16_t  s_trigger_last_cmd   = 0;
/**
  * @brief  累加拨弹盘转子角度 — 必须在读完全电机反馈之后、任何 return 之前调用
  * @note   (int16_t)(ecd - last) 天然处理 8191→0 回绕：差值落在 ±8191 内，
  *         截成 int16 后符号与幅值都正确。
  */
static void Trigger_UpdateRotorAngle(void)
{
    uint16_t ecd = trigger_date.basic_data.ecd;
    s_trigger_rotor_tick += (int32_t)(int16_t)(ecd - s_trigger_last_ecd);
    s_trigger_last_ecd = ecd;
}
/**
  * @brief  int32 取绝对值 —— 转子累计角度差可能超出 int16 范围
  * @param  value  输入值
  * @retval 绝对值 (≥0)
  */
static int32_t Trigger_AbsInt32(int32_t value)
{
    return (value >= 0) ? value : (-value);
}

static TriggerAntiBlockState_e s_antiblock_state = TRIGGER_ANTIBLOCK_IDLE;
/**
  * @brief  反转排堵是否进行中 — 供摩擦轮联动用
  * @retval 1=正在反转排堵  0=其他
  */
uint8_t Trigger_AntiBlockIsReversing(void)
{
    return (s_antiblock_state == TRIGGER_ANTIBLOCK_REVERSE) ? 1U : 0U;
}
int16_t Trigger_AntiBlockControl(int16_t target_rpm)
{
    static TriggerAntiBlockState_e state = TRIGGER_ANTIBLOCK_IDLE;
    static uint8_t retry_count = 0;   /* 单轮内反转重试次数 */
    static uint8_t auto_recover_count = 0; /* STOP 自动恢复已用次数 */
    static uint32_t state_tick = 0;   /* 当前状态/堵转持续的起始时刻 */
    static uint32_t run_tick = 0;     /* 本次非零请求的起始时刻 (启动宽限期用) */
    static int32_t reverse_start_tick = 0; /* 进入 REVERSE 时的转子累计 tick */
    static uint32_t last_call_tick = 0;    /* 上一次被调用的时刻 (判停火用) */

    uint32_t now = HAL_GetTick();
    int16_t abs_target  = Trigger_AbsInt16(target_rpm);
    int16_t abs_speed   = Trigger_AbsInt16(trigger_date.basic_data.speed_rpm);
    int16_t abs_cmd     = Trigger_AbsInt16(s_trigger_last_cmd);
    int16_t reverse_rpm =
        (target_rpm >= 0) ? -TRIGGER_ANTIBLOCK_REVERSE_RPM : TRIGGER_ANTIBLOCK_REVERSE_RPM;

    if ((last_call_tick != 0U) &&
        ((now - last_call_tick) > TRIGGER_ANTIBLOCK_CALL_GAP_RESET_MS))
    {
        state = TRIGGER_ANTIBLOCK_IDLE;
        s_antiblock_state = TRIGGER_ANTIBLOCK_IDLE;
        retry_count = 0;
        auto_recover_count = 0;
        state_tick = 0;
        run_tick = 0;
        s_trigger_last_cmd = 0;
        PID_clear(&trigger_date.speed_control_data);
    }
    last_call_tick = now;

    /* 角度积分放在最前面，保证反转期间每一帧都有更新 */
    Trigger_UpdateRotorAngle();

    /* 外部复位信号：target_rpm=0 时清空一切状态 */
    if (target_rpm == 0)
    {
        state = TRIGGER_ANTIBLOCK_IDLE;
        s_antiblock_state = TRIGGER_ANTIBLOCK_IDLE;
        retry_count = 0;
        auto_recover_count = 0;   /* 人工停过火，自动恢复次数重新计 */
        state_tick = 0;
        run_tick = 0;
        PID_clear(&trigger_date.speed_control_data);
        return 0;
    }

    /* 目标由 0 变非 0 → 记录启动时刻，开始算宽限期 */
    if (run_tick == 0U)
    {
        run_tick = now;
    }

    switch (state)
    {
        case TRIGGER_ANTIBLOCK_IDLE:
            state = TRIGGER_ANTIBLOCK_MONITOR;
            retry_count = 0;
            state_tick = 0;
            break;

        case TRIGGER_ANTIBLOCK_REVERSE:
        {
            /* 反转期间累计退了多少角度（只看幅值，不看方向） */
            int32_t backed_tick =
                Trigger_AbsInt32(s_trigger_rotor_tick - reverse_start_tick);

            uint8_t reversed_ok =
                (backed_tick >= TRIGGER_ANTIBLOCK_REVERSE_TICK) ? 1U : 0U;

            if ((reversed_ok && (now - state_tick) >= TRIGGER_ANTIBLOCK_REVERSE_MIN_MS) ||
                ((now - state_tick) >= TRIGGER_ANTIBLOCK_REVERSE_TIMEOUT_MS))
            {
                state = TRIGGER_ANTIBLOCK_RELEASE;
                state_tick = now;
                PID_clear(&trigger_date.speed_control_data);
                s_antiblock_state = state;
                return 0;
            }
            s_antiblock_state = state;
            return reverse_rpm;
        }

        case TRIGGER_ANTIBLOCK_RELEASE:
            /* 短时释放等待 */
            if ((now - state_tick) < TRIGGER_ANTIBLOCK_RELEASE_MS)
            {
                s_antiblock_state = state;
                return 0;
            }
            state = TRIGGER_ANTIBLOCK_MONITOR;
            state_tick = 0;
            run_tick = now;   /* 反转后重新正转，重新给启动宽限期 */
            break;

        case TRIGGER_ANTIBLOCK_STOP:

            if ((now - state_tick) >= TRIGGER_ANTIBLOCK_STOP_AUTO_RECOVER_MS)
            {
                if (auto_recover_count < TRIGGER_ANTIBLOCK_AUTO_RECOVER_MAX)
                {
                    auto_recover_count++;

                    state = TRIGGER_ANTIBLOCK_MONITOR;
                    retry_count = 0;
                    state_tick = 0;
                    run_tick = now;   /* 重新给启动宽限 */
                    PID_clear(&trigger_date.speed_control_data);
                    s_antiblock_state = state;
                    break;            /* 掉进 MONITOR 检测段，本帧就开始正常输出 */
                }
            }
            s_antiblock_state = state;
            return 0;

        case TRIGGER_ANTIBLOCK_MONITOR:
        default:
            break;
    }

    s_antiblock_state = state;

    /* ===== MONITOR 状态：核心堵转检测逻辑 ===== */

    /* 目标转速太低，不启用堵转检测 */
    if (abs_target < TRIGGER_ANTIBLOCK_MIN_SET_RPM)
    {
        state_tick = 0;
        retry_count = 0;
        return target_rpm;
    }

    /* 启动宽限期：目标刚建立，转速还没爬上来，这段不许判堵转 */
    if ((now - run_tick) < TRIGGER_ANTIBLOCK_STARTUP_GUARD_MS)
    {
        state_tick = 0;
        return target_rpm;
    }

    {
        /* 允许的转速上限：目标越高放得越松，但不能超过绝对值上限 */
        int16_t stall_speed_limit =
            (int16_t)((float)abs_target * (1.0f - TRIGGER_ANTIBLOCK_ERR_RATIO));

        uint8_t stalled;

        if (stall_speed_limit > TRIGGER_ANTIBLOCK_MAX_STALL_RPM)
        {
            stall_speed_limit = TRIGGER_ANTIBLOCK_MAX_STALL_RPM;
        }

        stalled = (abs_speed <= stall_speed_limit) &&
                  (abs_cmd >= TRIGGER_ANTIBLOCK_MIN_CMD_CURRENT);

        if (stalled)
        {
            if (state_tick == 0)
            {
                state_tick = now;  /* 首次检测到，开始计时 */
            }
            else if ((now - state_tick) >= TRIGGER_ANTIBLOCK_CONFIRM_MS)
            {

                if (retry_count >= TRIGGER_ANTIBLOCK_MAX_RETRY)
                {
                    state = TRIGGER_ANTIBLOCK_STOP;
                    state_tick = now;
                    PID_clear(&trigger_date.speed_control_data);
                    s_antiblock_state = state;
                    return 0;
                }

                /* 持续堵转确认 → 触发反转排堵 */
                state = TRIGGER_ANTIBLOCK_REVERSE;
                state_tick = now;
                reverse_start_tick = s_trigger_rotor_tick;
                if (retry_count < 255)
                {
                    retry_count++;
                }
                PID_clear(&trigger_date.speed_control_data);
                s_antiblock_state = state;
                return reverse_rpm;
            }
        }
        else
        {

            state_tick = 0;

            if (abs_speed > stall_speed_limit)
            {
                retry_count = 0;
            }
        }
    }

    /* 正常输出 */
    return target_rpm;
}
/**
  * @brief  设置停火方式
  * @param  immediate_stop  0=延时停火(摩擦轮继续转120ms)  非0=立即停火
  * @note   强制进入 STOPPING 状态。延时停火用于短暂停枪后快速恢复
  */
void Shoot_SetFireStopMode(uint8_t immediate_stop)
{
    shoot_fire_stop_immediate = immediate_stop ? 1U : 0U;
    Shoot_SetFireState(FIRE_STOPPING);
}
/*==================== 发射状态机 — 辅助函数 ====================*/

/**
  * @brief  摩擦轮就绪检测 — 判断两个摩擦轮是否都达到发射所需转速
  * @retval 0=未就绪  1=就绪
  * @note   条件：①各自转速≥2000RPM  ②两轮速度差≤300RPM
  */
static uint8_t Shoot_FrictionReady(void)
{
    int16_t speed0 = Trigger_AbsInt16(friction_left.basic_data.speed_rpm);
    int16_t speed1 = Trigger_AbsInt16(friction_right.basic_data.speed_rpm);

    return (speed0 >= FIRE_FRICTION_READY_MIN_RPM) &&
           (speed1 >= FIRE_FRICTION_READY_MIN_RPM) &&
           (Trigger_AbsInt16(speed0 - speed1) <= FIRE_FRICTION_READY_MARGIN_RPM);
}

/**
  * @brief  摩擦轮同步限幅 — 两轮实际转速差超阈值时，快的降幅值、慢的升幅值
  * @param  left_target  [in/out] 左轮目标 (正方向)
  * @param  right_target [in/out] 右轮目标 (负方向)
  * @note   ①以滤波后的实际转速为基准，右轮取反统一到左轮坐标系后比较；
  *         ②死区 200rpm：差在 ±200 内不干预，超出部分两轮各承担一半；
  *         ③纯比例补偿(每帧按当前差重算)，不积分，不会累积发散；
  *         ④两轮目标同为 0(停火/反转排堵)时跳过。
  */
static void Friction_SyncLimit(int16_t *left_target, int16_t *right_target)
{
    int32_t left_speed;
    int32_t right_speed;
    int32_t diff;
    int32_t over;
    int16_t adj;

    int16_t left_amp;
    int16_t right_amp;

    /* 停火 / 反转排堵时两轮目标都为 0，不做同步 */
    if ((*left_target == 0) && (*right_target == 0))
    {
        return;
    }

    /* 统一到左轮正方向坐标系：右轮反馈取反后与左轮同向比较 */
    left_speed  = (int32_t)(int16_t)friction_left.basic_data.filtered_speed;
    right_speed = -(int32_t)(int16_t)friction_right.basic_data.filtered_speed;

    diff = left_speed - right_speed;        /* >0 左轮快，<0 右轮快 */

    left_amp  = *left_target;               /* 左轮目标幅值 (正) */
    right_amp = (int16_t)(-*right_target);  /* 右轮目标幅值 (正) */

    if (diff > FRICTION_SYNC_MAX_DIFF_RPM)        /* 左快右慢 */
    {
        over = diff - FRICTION_SYNC_MAX_DIFF_RPM;
        adj  = (int16_t)(over / 2);
        left_amp  -= adj;                   /* 左轮降幅值 */
        right_amp += adj;                   /* 右轮升幅值 */
    }
    else if (diff < -FRICTION_SYNC_MAX_DIFF_RPM)  /* 右快左慢 */
    {
        over = (-diff) - FRICTION_SYNC_MAX_DIFF_RPM;
        adj  = (int16_t)(over / 2);
        left_amp  += adj;                   /* 左轮升幅值 */
        right_amp -= adj;                   /* 右轮降幅值 */
    }

    /* 幅值下限保护，防止过度修正导致反向 */
    if (left_amp  < 0) left_amp  = 0;
    if (right_amp < 0) right_amp = 0;

    /* 回填方向 */
    *left_target  = left_amp;
    *right_target = (int16_t)(-right_amp);
}

/**
  * @brief  发射状态机核心调度 — 根据当前状态裁决输入/输出转速
  * @param  request_friction_rpm  调用者请求的摩擦轮转速 (>0正转 <0反转 0=停)
  * @param  request_trigger_rpm   调用者请求的拨弹转速
  * @param  fire_friction_rpm     [输出] 状态机裁定后的摩擦轮转速
  * @param  fire_trigger_rpm      [输出] 状态机裁定后的拨弹转速
  * @note
  *   状态流转:
  *     IDLE ──(请求摩擦≠0)──→ SPINUP
  *     SPINUP ──(就绪)──→ READY  ──(请求拨弹≠0)──→ SHOOT
  *     SPINUP ──(请求=0)──→ IDLE
  *     READY  ──(请求=0)──→ IDLE
  *     SHOOT  ──(任一归零)──→ STOPPING ──(120ms后)──→ IDLE / SPINUP / READY
  *   关键设计：shoot_last_* 记住最后一次非零请求，后续状态自动沿用
  */
static void Shoot_UpdateFireTargets(int16_t request_friction_rpm,
                                    int16_t request_trigger_rpm,
                                    int16_t *fire_friction_rpm,
                                    int16_t *fire_trigger_rpm)
{
    uint32_t now = HAL_GetTick();

    /* 空指针保护 */
    if ((fire_friction_rpm == NULL) || (fire_trigger_rpm == NULL))
    {
        return;
    }

    /* 记忆最后一次非零请求值 */
    if (request_friction_rpm != 0)
    {
        shoot_last_friction_rpm = request_friction_rpm;
    }
    if (request_trigger_rpm != 0)
    {
        shoot_last_trigger_rpm = request_trigger_rpm;
    }

    /* 默认输出为 0 */
    *fire_friction_rpm = 0;
    *fire_trigger_rpm = 0;

    switch (shoot_fire_state)
    {
        /* 空闲：等待摩擦轮启动指令 */
        case FIRE_IDLE:
            if (request_friction_rpm != 0)
            {
                Shoot_SetFireState(FIRE_SPINUP);
                *fire_friction_rpm = shoot_last_friction_rpm;
            }
            break;

        /* 摩擦轮加速中：持续输出转速，等待就绪 */
        case FIRE_SPINUP:
            *fire_friction_rpm = shoot_last_friction_rpm;
            if (request_friction_rpm == 0)
            {
                Shoot_ResetFireState();
                *fire_friction_rpm = 0;
            }
            else if (Shoot_FrictionReady())
            {
                Shoot_SetFireState(FIRE_READY);
            }
            break;

        /* 就绪待发：摩擦轮已到位，等待拨弹指令 */
        case FIRE_READY:
            *fire_friction_rpm = shoot_last_friction_rpm;
            if (request_friction_rpm == 0)
            {
                Shoot_ResetFireState();
                *fire_friction_rpm = 0;
            }
            else if (request_trigger_rpm != 0)
            {
                Shoot_SetFireState(FIRE_SHOOT);
                *fire_trigger_rpm = shoot_last_trigger_rpm;
            }
            break;

        /* 射击中：同时输出摩擦轮+拨弹 */
        case FIRE_SHOOT:
            *fire_friction_rpm = shoot_last_friction_rpm;
            *fire_trigger_rpm = shoot_last_trigger_rpm;
            /* 摩擦轮或拨弹任一归零 → 停火 */
            if ((request_friction_rpm == 0) || (request_trigger_rpm == 0))
            {
                Shoot_SetFireState(FIRE_STOPPING);
                *fire_trigger_rpm = 0;
            }
            break;

        /* 停火中：可选立即停止或延时关闭 */
        case FIRE_STOPPING:
            /* 紧急停火：立刻清空 */
            if (shoot_fire_stop_immediate != 0U)
            {
                Shoot_ResetFireState();
                shoot_last_friction_rpm = 0;
                shoot_last_trigger_rpm = 0;
                break;
            }

            if (shoot_fire_state_tick == 0U)
            {
                shoot_fire_state_tick = now;
            }

            /* 摩擦轮继续转，拨弹停 */
            *fire_friction_rpm = shoot_last_friction_rpm;
            *fire_trigger_rpm = 0;

            /* 延时到，根据当前请求决定去向 */
            if ((now - shoot_fire_state_tick) >= FIRE_STOPPING_DELAY_MS)
            {
                if (request_friction_rpm != 0)
                {
                    if (Shoot_FrictionReady())
                    {
                        Shoot_SetFireState(FIRE_READY);   /* 无缝恢复 */
                    }
                    else
                    {
                        Shoot_SetFireState(FIRE_SPINUP);  /* 重新加速 */
                    }
                    *fire_friction_rpm = shoot_last_friction_rpm;
                }
                else
                {
                    Shoot_ResetFireState();
                    shoot_last_friction_rpm = 0;
                    shoot_last_trigger_rpm = 0;
                    *fire_friction_rpm = 0;
                }
            }
            break;

        /* 未知状态：安全复位 */
        default:
            Shoot_ResetFireState();
            shoot_last_friction_rpm = 0;
            shoot_last_trigger_rpm = 0;
            break;
    }
}
void Shoot_TriggerAndFrictionWheelControl(int16_t friction_rpm, int16_t trigger_rpm)
{
    int16_t friction_target_rpm[2];
    int16_t trigger_target_rpm;

    int16_t friction_output[2];
    int16_t trigger_output;

    trigger_target_rpm = trigger_rpm;
    friction_target_rpm[0] =  friction_rpm;   /* 左轮 */
    friction_target_rpm[1] = -friction_rpm;   /* 右轮 (反向) */

    /* 3. 拨弹防堵转过滤 (一级) */
    trigger_target_rpm = Trigger_AntiBlockControl(trigger_rpm);

    if (Trigger_AntiBlockIsReversing())
    {
        friction_target_rpm[0] = 0;
        friction_target_rpm[1] = 0;
    }

    /* 4. 摩擦轮一阶低通滤波 (平滑转速，抑制测量噪声) */
    friction_left.basic_data.filtered_speed =
        LPF_FirstOrder(
            (float)friction_left.basic_data.speed_rpm,
            friction_left.basic_data.filtered_speed,
            SHOOT_SPEED_LPF_ALPHA
        );

    friction_right.basic_data.filtered_speed =
        LPF_FirstOrder(
            (float)friction_right.basic_data.speed_rpm,
            friction_right.basic_data.filtered_speed,
            SHOOT_SPEED_LPF_ALPHA
        );

    /* 4.5 摩擦轮同步限幅：快降慢升，两轮转速差限在 ±100rpm 内 */
    Friction_SyncLimit(&friction_target_rpm[0], &friction_target_rpm[1]);

    friction_output[0] = M3508_PID_Calc(
            &friction_left.speed_control_data,
            friction_left.basic_data.filtered_speed,
            friction_target_rpm[0]);

    friction_output[1] = M3508_PID_Calc(
            &friction_right.speed_control_data,
            friction_right.basic_data.filtered_speed,
            friction_target_rpm[1]);

    trigger_output = PID_Calc(
            &trigger_date.speed_control_data,
            trigger_date.basic_data.speed_rpm,
            trigger_target_rpm);
		s_trigger_last_cmd = trigger_output;
    send_to_shootmotor(
            friction_output[0],
            friction_output[1],
            trigger_output);
}
/**
  * @brief  射击统一入口 — 状态机裁决 + 防堵转过滤 + CAN 下发
  * @param  friction_rpm  摩擦轮目标转速
  * @param  trigger_rpm   拨弹目标转速
  * @note   内部流程: 读数据 → 状态机裁决 → 防堵转过滤 → PID → CAN
  */
void Shoot_Request(int16_t friction_rpm, int16_t trigger_rpm)
{
    int16_t fire_friction, fire_trigger;

    /* 状态机裁决：能不能开枪、摩擦轮要不要加速 */
    Shoot_UpdateFireTargets(friction_rpm, trigger_rpm,
                            &fire_friction, &fire_trigger);

    /* 执行下发（内部含一级防堵转 + 滤波 + PID + CAN） */
    Shoot_TriggerAndFrictionWheelControl(fire_friction, fire_trigger);
}
