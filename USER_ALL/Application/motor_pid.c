#include "motor_pid.h"
#include "main.h"
#include <math.h>

#define D_LPF_ALPHA  0.2f

void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout)
{
    uint8_t i;

    if (pid == NULL || PID == NULL)
    {
        return;
    }

    pid->mode = mode;

    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];

    pid->max_out = max_out;
    pid->max_iout = max_iout;

    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;

    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->Fout = 0.0f;
    pid->out = 0.0f;

    pid->set = 0.0f;
    pid->fdb = 0.0f;
    pid->front_K = 0.0f;
    pid->integral_valve = 100.0f;

    pid->d_filter_sum = 0.0f;
    pid->d_filter_index = 0;
    pid->d_filter_count = 0;
    pid->d_filter_enable = 1;

    for (i = 0; i < PID_D_FILTER_NUM; i++)
    {
        pid->d_filter_buf[i] = 0.0f;
    }
}
void PID_initwithkf(pid_type_def *pid, uint8_t mode, const fp32 PID[3],fp32 KF, fp32 max_out, fp32 max_iout)
{
    if (pid == NULL || PID == NULL)
    {
        return;
    }
    pid->mode = mode;
		pid->front_K=KF;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->error[0] = pid->error[1] = pid->error[2] = pid->Pout = pid->Iout = pid->Dout = pid->out = 0.0f;
	
	pid->integral_valve=0;
}
/**
  * @brief          pid计算
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  */
	/* pid计算函数 */
fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;

    if (pid->mode == PID_POSITION)
    {
        pid->Pout = pid->Kp * pid->error[0];
			
        if (pid->integral_valve > 0 && fabs(pid->error[0]) < pid->integral_valve)
        {
            pid->Iout += pid->Ki * pid->error[0];
        }
        else if (pid->integral_valve <= 0) // 如果不启用积分分离，或者误差过大
        {
             pid->Iout += pid->Ki * pid->error[0]; 
        }
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    else if (pid->mode == PID_DELTA)
    {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}


/**
  * @brief          pid 输出清除
  * @param[out]     pid: PID结构数据指针
  * @retval         none
  */
/* pid结构体数据清空 */
void PID_clear(pid_type_def *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    pid->fdb = pid->set = 0.0f;
}

int16_t PID_Calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    fp32 d_raw;
    fp32 d_filter;
    fp32 err_abs;

    if (pid == NULL)
    {
        return 0;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];

    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;

    pid->Fout = pid->front_K * pid->set;
    err_abs = (pid->error[0] >= 0.0f) ? pid->error[0] : -pid->error[0];

    if (pid->mode == PID_POSITION)
    {
        pid->Pout = pid->Kp * pid->error[0];

        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];

        d_raw = pid->error[0] - pid->error[1];
        d_filter = PID_D_AverageFilter(pid, d_raw);

        pid->Dbuf[0] = d_filter;
        pid->Dout = pid->Kd * pid->Dbuf[0];

        // 积分分离：误差小于阈值时才积分
        if (err_abs < pid->integral_valve)
        {
            fp32 candidate_iout = pid->Iout + pid->Ki * pid->error[0];
            fp32 candidate_out = pid->Pout + candidate_iout + pid->Dout + pid->Fout;

            /* 绉垎楗卞拰淇濇姢锛氳緭鍑哄凡鍒版/璐熼檺骞呮椂锛屽彧鍏佽绉垎椤瑰弽鍚戣В楗卞拰锛?
               绂佹缁х画娌块ケ鍜屾柟鍚戠Н绱�? */
            if (!((candidate_out > pid->max_out  && candidate_iout > pid->Iout) ||
                  (candidate_out < -pid->max_out && candidate_iout < pid->Iout)))
            {
                pid->Iout = candidate_iout;
            }
            LimitMax(pid->Iout, pid->max_iout);
        }

        pid->out = pid->Pout + pid->Iout + pid->Dout + pid->Fout;
        LimitMax(pid->out, pid->max_out);
    }
    else if (pid->mode == PID_DELTA)
    {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);

        // delta 模式下也可以选择只在误差较小时保留积分
        if (err_abs < pid->integral_valve)
        {
            pid->Iout = pid->Ki * pid->error[0];
        }
        else
        {
            pid->Iout = 0.0f;
        }

        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];

        d_raw = pid->error[0] - 2.0f * pid->error[1] + pid->error[2];
        d_filter = PID_D_AverageFilter(pid, d_raw);

        pid->Dbuf[0] = d_filter;
        pid->Dout = pid->Kd * pid->Dbuf[0];

        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    else
    {
        pid->out = 0.0f;
    }

    return (int16_t)pid->out;
}

/**
  * @brief  yaw 6020 速度环专用 PID（积分项乘 dt + 积分保护 + 外层控制）
  * @param  pid      : PID 结构体指针(6020 速度环)
  * @param  ref      : 反馈转速 (RPM)
  * @param  set      : 目标转速 (RPM)
  * @param  dt       : 控制周期 (s)，yaw 用 YAW_CTRL_PERIOD_S = 0.005f
  * @param  i_enable : 积分使能，1=正常积分，0=本拍不累积积分(保留当前 Iout)
  * @param  i_reset  : 积分清零，1=本拍 Iout 置 0（优先级高于 i_enable）
  * @param  i_gain   : 积分增益缩放(0~1)，用于"弱积分破静摩擦"场景(B=0.3/C=1.0)
  * @param  i_limit  : 本拍 I 项限幅(独立于 max_iout)，场景 B 用小值限制积分堆叠
  * @retval PID 输出(电流指令,已按 max_out 限幅)
  * @note   积分保护：
  *          1. 积分项乘 dt：Iout += Ki * error * dt * i_gain
  *          2. I 项限幅：LimitMax(Iout, i_limit)（外层按场景传入）
  *          3. 输出饱和时停止向饱和方向积分（退饱和放行）
  *          4. 误差窗口门：误差过大且非退饱和方向时冻结积分
  */
int16_t YawSpeed_PID_Calc(pid_type_def *pid, fp32 ref, fp32 set, fp32 dt,
                          uint8_t i_enable, uint8_t i_reset,
                          fp32 i_gain, fp32 i_limit)
{
    fp32 d_raw;
    fp32 d_filter;
    fp32 err_abs;
    fp32 d_iout;        /* 本拍积分增量 */

    if (pid == NULL)
    {
        return 0;
    }

    /* 误差历史更新 */
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;

    /* 前馈(6020 速度环当前 front_K=0,即无效) */
    pid->Fout = pid->front_K * pid->set;
    err_abs = (pid->error[0] >= 0.0f) ? pid->error[0] : -pid->error[0];

    if (pid->mode == PID_POSITION)
    {
        pid->Pout = pid->Kp * pid->error[0];

        /* ===== 外层控制：i_reset 优先，直接清零积分 ===== */
        if (i_reset != 0)
        {
            pid->Iout = 0.0f;
        }
        /* ===== 外层控制：i_enable=0 时不累积积分，保留当前 Iout ===== */
        else if (i_enable != 0)
        {
            /* 本拍积分增量(带 dt + 外层增益缩放) */
            d_iout = pid->Ki * pid->error[0] * dt * i_gain;

            /* 是否允许本拍积分：默认放行，遇保护条件则冻结 */
            {
                fp32 candidate_iout = pid->Iout + d_iout;
                fp32 candidate_out  = pid->Pout + candidate_iout + pid->Dout + pid->Fout;
                uint8_t allow = 1;

                /* ===== 积分保护：输出饱和时停止向饱和方向积分 =====
                   预测输出已越正/负限幅、且积分增量与当前 Iout 同向(继续顶饱和)，
                   则冻结；反向(退饱和方向)仍放行，保证能退出饱和不死锁。 */
                if ((candidate_out >  pid->max_out && d_iout > 0.0f) ||
                    (candidate_out < -pid->max_out && d_iout < 0.0f))
                {
                    allow = 0;
                }

                /* ===== 积分保护：误差窗口门 =====
                   仅当误差在窗口内，或"积分方向与误差相反"(需要退出饱和)时放行。 */
                if (!((err_abs < pid->integral_valve) ||
                      ((pid->Iout * pid->error[0]) < 0.0f)))
                {
                    allow = 0;
                }

                if (allow != 0)
                {
                    pid->Iout = candidate_iout;
                }
            }

            /* ===== 积分保护：I 项限幅（外层按场景传入独立限幅） ===== */
            LimitMax(pid->Iout, i_limit);
        }

        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];

        d_raw = pid->error[0] - pid->error[1];
        d_filter = PID_D_AverageFilter(pid, d_raw);

        pid->Dbuf[0] = d_filter;
        pid->Dout = pid->Kd * pid->Dbuf[0];

        pid->out = pid->Pout + pid->Iout + pid->Dout + pid->Fout;
        LimitMax(pid->out, pid->max_out);
    }
    else if (pid->mode == PID_DELTA)
    {
        /* 增量式:积分项不做累加,不存在冻结问题,逻辑与 M3508 保持一致 */
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);

        if (err_abs < pid->integral_valve)
        {
            pid->Iout = pid->Ki * pid->error[0];
        }
        else
        {
            pid->Iout = 0.0f;
        }

        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];

        d_raw = pid->error[0] - 2.0f * pid->error[1] + pid->error[2];
        d_filter = PID_D_AverageFilter(pid, d_raw);

        pid->Dbuf[0] = d_filter;
        pid->Dout = pid->Kd * pid->Dbuf[0];

        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    else
    {
        pid->out = 0.0f;
    }

    return (int16_t)pid->out;
}
 	 fp32 PID_D_AverageFilter(pid_type_def *pid, fp32 d_raw)
{
    fp32 d_filter;

    if (pid == NULL)
    {
        return 0.0f;
    }

    if (pid->d_filter_enable == 0)
    {
        return d_raw;
    }
		//先把当前位置上“最旧的那个值”从总和里减掉
    //再把新的 d_raw 放进去
    //再把新的值加到总和里
    pid->d_filter_sum -= pid->d_filter_buf[pid->d_filter_index];
    pid->d_filter_buf[pid->d_filter_index] = d_raw;
    pid->d_filter_sum += d_raw;
		 //缓存区是一个“环形队列”
    pid->d_filter_index++;
    if (pid->d_filter_index >= PID_D_FILTER_NUM)
    {
        pid->d_filter_index = 0;
    }

    if (pid->d_filter_count < PID_D_FILTER_NUM)
    {
        pid->d_filter_count++;
    }

    d_filter = pid->d_filter_sum / (fp32)pid->d_filter_count;

    return d_filter;
}
/**
  * @brief  3508 专用速度环 PID(带退饱和放行,消除积分冻结死锁)
  * @param  pid: PID 结构体指针(3508 速度环)
  * @param  ref: 反馈转速 (RPM)
  * @param  set: 目标转速 (RPM)
  * @retval PID 输出(电流指令,已按 max_out 限幅)
  * @note
  *   与通用 PID_Calc 的唯一区别在积分门:
  *     原版: if (err_abs < integral_valve) 才积分 -> 大误差时 Iout 被“冻结”,
  *           若稳态需要的 P 补量 (I_load - Iout)/Kp 大于 integral_valve,
  *           系统会锁死在超速点上,永远进不了积分窗口(右轮 Kp=3 即此故障)。
  *     本版: 窗口内正常积分;窗口外但“积分方向与误差相反”(即需要退出饱和)时
  *           也放行 -> Iout 永远能退回来,不会死锁。
  *   其余(P/I/D/前馈/D 平均滤波/DELTA 分支)与 PID_Calc 完全一致。
  */
int16_t M3508_PID_Calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    fp32 d_raw;
    fp32 d_filter;
    fp32 err_abs;

    if (pid == NULL)
    {
        return 0;
    }

    /* 误差历史更新 */
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;

    /* 前馈(3508 当前 front_K=0,即无效) */
    pid->Fout = pid->front_K * pid->set;
    err_abs = (pid->error[0] >= 0.0f) ? pid->error[0] : -pid->error[0];

    if (pid->mode == PID_POSITION)
    {
        pid->Pout = pid->Kp * pid->error[0];

        /* 积分门:窗口内正常积分;窗口外仅“退饱和方向”放行 */
        if ((err_abs < pid->integral_valve) ||
            ((pid->Iout * pid->error[0]) < 0.0f))
        {
            pid->Iout += pid->Ki * pid->error[0];
            LimitMax(pid->Iout, pid->max_iout);
        }

        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];

        d_raw = pid->error[0] - pid->error[1];
        d_filter = PID_D_AverageFilter(pid, d_raw);

        pid->Dbuf[0] = d_filter;
        pid->Dout = pid->Kd * pid->Dbuf[0];

        pid->out = pid->Pout + pid->Iout + pid->Dout + pid->Fout;
        LimitMax(pid->out, pid->max_out);
    }
    else if (pid->mode == PID_DELTA)
    {
        /* 增量式:积分项不做累加,不存在冻结问题,逻辑与 PID_Calc 保持一致 */
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);

        if (err_abs < pid->integral_valve)
        {
            pid->Iout = pid->Ki * pid->error[0];
        }
        else
        {
            pid->Iout = 0.0f;
        }

        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];

        d_raw = pid->error[0] - 2.0f * pid->error[1] + pid->error[2];
        d_filter = PID_D_AverageFilter(pid, d_raw);

        pid->Dbuf[0] = d_filter;
        pid->Dout = pid->Kd * pid->Dbuf[0];

        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    else
    {
        pid->out = 0.0f;
    }

    return (int16_t)pid->out;
}
