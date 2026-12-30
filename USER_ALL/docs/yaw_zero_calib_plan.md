# Yaw 世界零点改造清单

> 2026-12-06 讨论定稿。**本文档只描述方案，代码未改动。**
> 涉及文件：`USER_ALL/application/chassis_control.c/.h`、`USER_ALL/Task/chasis_task.c`、`USER_ALL/Task/receive_Task.c/.h`

---

# 第一部分：原理

## 1. 三个角度各自是什么

| 量 | 来源 | 物理含义 | 符号 | 周期 |
|---|---|---|---|---|
| `yaw` | 上板 IMU（CAN2 `0x200`） | 上半身在**地球**坐标系里的**绝对**朝向 | 左正 | 一圈 360°，±180 回绕 |
| `gimbal_rel` | `-pos * RAD2DEG` | 上半身**相对底盘**的转角 | 左正 | 一圈 360°，±180 回绕 |
| `c_angle` | 上面两个相减 | 底盘在**地球**坐标系里的**绝对**朝向 | 左正 | 一圈 360° |

推导只有一步：

```
上半身世界角 = 底盘世界角 + 上半身相对底盘角
        yaw  =   c_angle   +    gimbal_rel
      c_angle =   yaw - gimbal_rel
```

因为固件 PMAX 已改成 ±3.14、与代码 `P_MAX` 一致，`pos` 与物理角 1:1，
所以 `yaw` 和 `gimbal_rel` 都是「左正、一圈 360°」，相减不需要任何系数。
**`GIMBAL_GEAR_RATIO`（3.822）是 PMAX = 12.5 时代的口径补偿，彻底作废。**

## 2. 为什么上电时 `c_angle` 不是 0

`yaw` 的参考系是**地球**，不是「上电车头」。所以上电那一瞬间：

```
c_angle(上电) = 上电时底盘相对 IMU 绝对零位的夹角
```

这个值是个**任意数**，取决于你当时把车摆成什么朝向。你量到的 19°，就是这一次摆位对应的值。

## 3. 19° 为什么会变成「方向偏」

`ChassisGyro_Task(worldX, worldY, spin, c_angle)` 做的事：

```
世界速度矢量 → 按 c_angle 旋转 → 车体系矢量 → 麦轮解算
```

如果 `c_angle` 里带着 19° 的绝对角，你以为在推「世界 +x」，车体解算出来却是「相对车头 +19°」的方向
→ 你看到车斜着走 19°。

于是 `deviation_angle = 19` 把它减掉，等于**强行把「上电时的车头朝向」定义成世界 +x**。
从效果上看是对的，但它是**硬编码的一个测量值**。

## 4. 为什么「等上电一会儿再存 yaw」无效

`YawImu_Unwrap_Deg` 的数学：

```
yaw_unwrapped(t) = yaw_first + Σ delta
                 = yaw_first + (raw_yaw(t) - raw_yaw_first)
                 = raw_yaw(t) + 360·n
```

**`yaw_first` 那一项被后面所有增量完全抵消了。** `pos_first` 同理。

所以：

- `yaw_unwrapped` 永远等于当前的 `raw_yaw`（连续展开版）
- 首帧什么时候锁，对它的**数值没有任何影响**
- 只影响折叠了几圈（`n`），而 `Normalize_Angle180` 之后连圈数都看不见

**结论：把锁存推迟到上电后 10 秒，`c_angle` 算出来一模一样。**
这不是「值存早了」，是这个值根本不存在。

## 5. 为什么死常数 19 迟早出问题

19° = 那一次上电的绝对角。所以：

- 每次上电都摆同一个朝向 → 19 一直有效，看起来没问题
- **换一个摆放朝向 → 绝对角变了 → 19 立刻失效**

失效的症状和现在**一模一样**：方向偏一个固定角，而且偏的量正好等于新摆位的绝对角。
而做导航时，车每次上电的位置和朝向本来就不同。

## 6. 正确做法：把零点做成动态的

```
上电、数据收敛后：  boot_off = c_angle        // 只记一次
之后每一拍：        c_angle -= boot_off        // 世界 +x 恒等于上电朝向
```

好处：

- 与摆位无关，不用维护任何魔数
- 不关心上板 IMU 的绝对参考到底指向哪
- 「世界 +x」的含义变得确定：**上电那一刻的车头方向**

这时候「等稳定再存」才有真正的意义 —— 要等的是 **`c_angle` 不抖了**，不是等 `yaw`。

## 7. 同时上电带来的真实风险（与 19° 无关，但更危险）

下板与上板同时上电时：

1. 上板刚启动，头几帧 `yaw` 可能是 **0 / 半初始化值 / 未算完的数**
2. `YAWImu_IsValid()` 只判断「50ms 内收到过帧」，**不判断内容**
3. 这些脏值会污染两处：
   - `YawImu_Unwrap_Deg` 的起点（影响有限，会被增量抵消）
   - **`gimbal_lock_target_yaw`**（`chassis_control.c:248`）—— 这个致命
4. 而 `gimbal_lock_inited` 一旦置 1 **永不复位**：
   - `chassis_yaw_mode_reset()` 在 `chasis_task.c:99` 被注释掉
   - `chassis_yaw_lock_reset()` 在 `chassis_control.h` 里**只有 `extern` 声明、没有实现**
5. 结果：整场云台锁在错误的世界朝向上，且无法纠正

---

# 第二部分：改造清单

按依赖顺序排列，前一项是后一项的前提。

## [ ] A. 新增零点状态变量

位置：`chassis_control.c` 的 static 区（现 `:201-202` 附近）

```c
static float   g_yaw_boot_off   = 0.0f;   /* 上电零点偏置 */
static uint8_t g_yaw_boot_ready  = 0;     /* 1 = 零点已标定 */
static float   g_yaw_conv_ref    = 0.0f;  /* 收敛判据的上一次采样 */
static uint16_t g_yaw_conv_cnt   = 0;     /* 连续稳定帧计数 */
```

## [ ] B. 写一个收敛判据函数

位置：`chassis_control.c`，供 yaw 任务调用

```c
/* 返回 1 表示「yaw 已经稳定」，可以标零点 */
static uint8_t yaw_converged(float yaw_now)
{
    const float  THRESH = 0.5f;   /* 单帧变化阈值(度) */
    const uint16_t NEED = 50;     /* 连续稳定帧数, 10ms 任务 → 约 0.5s */

    if (!YAWImu_IsValid()) {           /* 没数据 → 直接清零重来 */
        g_yaw_conv_cnt = 0;
        g_yaw_conv_ref = yaw_now;
        return 0;
    }

    float d = yaw_now - g_yaw_conv_ref;
    g_yaw_conv_ref = yaw_now;

    if (d >  180.0f) d -= 360.0f;      /* 跨 ±180 时不算抖动 */
    if (d < -180.0f) d += 360.0f;

    if (fabsf(d) < THRESH) {
        if (++g_yaw_conv_cnt >= NEED) return 1;
    } else {
        g_yaw_conv_cnt = 0;            /* 有人推车 / 底盘在动 → 重新计时 */
    }
    return 0;
}
```

**阈值取值说明**：静止时 IMU 噪声在 0.1~0.3° 量级，0.5° 能滤掉抖动又不至于卡太久。
`NEED = 50` 在下板 10ms 采样下约 0.5 秒。如果上板是 100Hz，下板每 10ms 采样一次只会取到最新值，
所以实际稳定窗口是 0.5 秒。

## [ ] C. 在 yaw 任务里标定零点

位置：`chasis_task.c` 的 `chassis_Yaw_task`（`:120-136`），**每拍都调，且只在这里调**

```c
if (!g_yaw_boot_ready) {
    if (yaw_converged(YAWImuReceiveData.yaw)) {
        float g = DM4310_Pos_Unwrap_Deg(DM_4310.para.pos);
        float y = YawImu_Unwrap_Deg(YAWImuReceiveData.yaw);
        g_yaw_boot_off  = y - g;      /* 此刻的 c_angle 就是上电朝向 */
        g_yaw_boot_ready = 1;
    }
}
```

⚠ **标定必须在同一个函数里，且只做一次。**
`chassis_nav_auto` 和 `chassis_spin_counter` 都会调 `c_angle`，
如果两处各自判断收敛，会互相打乱计数。

## [ ] D. 统一 c_angle 的计算，并把零点减掉

现状不一致：

```c
chassis_control.c:232 (chassis_spin_counter)
    c_angle = Normalize_Angle180(yaw_unwrap - gimbal_rel);              // 无 deviation

chassis_control.c:286 (chassis_nav_auto)
    c_angle = Normalize_Angle180(yaw_unwrap - gimbal_rel) - deviation_angle;  // 有 -19
```

**两个函数差 19°，切模式会跳一下。抽成一个函数，两处都调：**

```c
/* 返回底盘世界角(度, 左正)，以上电朝向为 0 */
float chassis_world_angle(void)
{
    float y = YawImu_Unwrap_Deg(YAWImuReceiveData.yaw);
    float g = DM4310_Pos_Unwrap_Deg(DM_4310.para.pos);

    float c = y - g;
    if (g_yaw_boot_ready) c -= g_yaw_boot_off;

    return Normalize_Angle180(c);
}
```

注意：**先减零点再归一化**，不要写两次 `Normalize_Angle180`（`- deviation` 在归一化之后再减会跨边界出错）。

## [ ] E. `deviation_angle` 归零并重新标定

改完 A~D 之后：

1. 把 `deviation_angle`（`chassis_control.h:28`）先置 **0.0f**
2. 摆正车，推前进，看轨迹
3. 若仍偏，偏的量就是**真正的机械残余偏角**（麦轮安装角、重心偏、轮径不一致）
4. 把这个值写回 `deviation_angle`，**它和上电朝向就无关了，是纯粹机械量**

从此 `deviation_angle` 只表示机械误差，`g_yaw_boot_off` 表示摆放朝向。两者不再混在一起。

## [ ] F. 恢复零点重锁能力

现状：`gimbal_lock_inited` 永不复位，`chassis_yaw_lock_reset()` 未实现。

1. 实现 `chassis_yaw_lock_reset()`：

```c
void chassis_yaw_lock_reset(void)
{
    gimbal_lock_inited = 0;
    g_yaw_boot_ready    = 0;      /* 同时允许重标零点 */
    g_yaw_conv_cnt      = 0;
}
```

2. 调用点：`chasis_task.c:99` 那行被注释的 `chassis_yaw_mode_reset();` 恢复，
   或者映射到某个明确的动作（例如 s1 从 0 切到 3 时）。

⚠ **重锁时车必须静止**，否则零点标在运动中的一个点上。

## [ ] G. `gimbal_lock_target_yaw` 也用同一个 ready 标志

现状（`chassis_control.c:247-250`）：

```c
if (!gimbal_lock_inited) {
    gimbal_lock_target_yaw = YAWImuReceiveData.yaw;   /* 同时上电时可能还没收敛 */
    gimbal_lock_inited = 1;
}
```

改为 **`if (!gimbal_lock_inited && g_yaw_boot_ready)`**，让云台世界目标和车身零点在同一时刻锁定。

## [ ] H. `chassis_nav_auto` 补 `YAWImu_IsValid()` 保护

现在 `chassis_spin_counter` / `chassis_yaw_lock_control` 都有无效分支，
**只有 `chassis_nav_auto`（`:281`）没有**。上板掉线超过 50ms 后：

- `yaw` 变成陈旧值 → `c_angle` 假漂 → 车朝错误方向走

建议与另外两个函数保持一致的降级：喂 0 速度、停下。

---

# 第三部分：验证步骤

按顺序做，每一步都能否证前面的假设。

## 步骤 1：静态符号验证（先做这个，不用自旋）

```
spin = 0，云台世界锁定，车静止
用手把底盘转过 45°（上半身跟着不动）
推前进
```

| 观察 | 结论 |
|---|---|
| 车沿**上电时的世界方向**走 | `c_angle` 符号、标度都对 |
| 车沿**当前车头方向**走 | `c_angle` 没生效 |
| 车朝**镜像方向**走 | `c_angle` 符号反了 |

## 步骤 2：摆位无关性验证（验证 A~E 是否真的解决了问题）

```
连续 5 次上电，每次把车摆成不同朝向
每次：等收敛（不动约 1 秒），推前进，看走的方向
```

- 每次都沿「本次上电的车头方向」走 → 成功，19° 这个魔数可以删了
- 某几次偏 → 零点没标上（收敛判据被运动打断 / `YAWImu_IsValid` 判早了）

## 步骤 3：自旋验证（验证 c_angle 正确 + 排除打滑）

```
spin = 3000，世界锁定，推前进
```

- 车保持直线、方向不随自旋漂 → `c_angle` 完全正确
- 仍走弧线 → 分两种：
  - 方向盘**随自旋转动** → 符号/旋转矩阵问题，回步骤 1
  - 方向对但**轨迹打滑漂移** → 麦轮抓地力不足，这是机械问题，不是代码

---

# 第四部分：风险与注意

1. **零点不能在运动时标。** 判据里的 `NEED = 50` 就是为了挡这个；上电时不要推车。
2. **上板掉线后 `c_angle` 会假漂。** `YAWIMU_TIMEOUT_MS = 50`，超时后 `yaw` 是陈旧值。
   必须靠 `YAWImu_IsValid()` 拦住（清单 H）。
3. **重锁时清 `gimbal_lock_inited` 和 `g_yaw_boot_ready` 要一起清**，只清一个会出现
   「车身零点重标了、云台目标还是旧的」这种半新半旧状态。
4. **`deviation_angle` 归零前先备份当前值**，万一机械残余和原来 19° 接近，可以对照。
5. **不要在 `chassis_nav_auto` 里再写一份收敛判断。** 两个函数各自计数会互相清零。
6. **`gimbal_lock_target_yaw` 锁的是 `yaw` 的原始值（±180 回绕）**，不是展开值。
   它后面有 `Normalize_Angle360`，PID 也按 360 处理，目前能跑；但如果改成展开值，
   记得同步改 `DM_PositionLoopPIDController` 的输入口径。
