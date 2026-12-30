#include "rc_unified.h"
#include "DT_remote.h"

/* DT7 语义挡位宏（与 remoter.s1/s2 的 1/2/3 对齐） */
#define RC_SW_UP    1U
#define RC_SW_DOWN  2U
#define RC_SW_MID   3U

/* ── 内部槽：每个源一个，单写者 ───────────────────────────────────── */

typedef struct
{
    volatile uint32_t seq;
    rc_raw_t  raw;
    volatile uint32_t tick;
    volatile uint8_t  seen;
} rc_slot_t;

static rc_slot_t s_dt7_slot;
static rc_slot_t s_vtm_slot;

static rc_source_e s_cur_source = RC_SOURCE_NONE;

/* ── 工具 ─────────────────────────────────────────────────────────── */

static inline int16_t rc_clamp_ch(int16_t v)
{
    if (v > RC_UNIFIED_CH_RANGE)  return  RC_UNIFIED_CH_RANGE;
    if (v < -RC_UNIFIED_CH_RANGE) return -RC_UNIFIED_CH_RANGE;
    return v;
}

static inline uint8_t rc_slot_online(const rc_slot_t *slot, uint32_t now)
{
    return (slot->seen != 0U) &&
           ((now - slot->tick) <= RC_UNIFIED_TIMEOUT_MS);
}

static void rc_slot_fill(rc_slot_t *dst, const rc_raw_t *src, uint32_t now)
{
    dst->seq++;                      /* 奇数：写入中 */

    dst->raw.ch0    = rc_clamp_ch(src->ch0);
    dst->raw.ch1    = rc_clamp_ch(src->ch1);
    dst->raw.ch2    = rc_clamp_ch(src->ch2);
    dst->raw.ch3    = rc_clamp_ch(src->ch3);
    dst->raw.roller = rc_clamp_ch(src->roller);
    dst->raw.s1     = src->s1;
    dst->raw.s2     = src->s2;
    dst->raw.mouse_x = src->mouse_x;
    dst->raw.mouse_y = src->mouse_y;
    dst->raw.mouse_z = src->mouse_z;
    dst->raw.mouse_l = src->mouse_l;
    dst->raw.mouse_r = src->mouse_r;

    dst->tick = now;
    dst->seen = 1U;

    dst->seq++;                      /* 偶数：写入完成 */
}

static uint8_t rc_slot_snapshot(const rc_slot_t *slot, rc_raw_t *out, uint32_t *tick)
{
    uint32_t s1 = slot->seq;

    if ((s1 & 1U) != 0U) return 0U;

    out->ch0    = slot->raw.ch0;
    out->ch1    = slot->raw.ch1;
    out->ch2    = slot->raw.ch2;
    out->ch3    = slot->raw.ch3;
    out->roller = slot->raw.roller;
    out->s1     = slot->raw.s1;
    out->s2     = slot->raw.s2;
    out->mouse_x   = slot->raw.mouse_x;
    out->mouse_y   = slot->raw.mouse_y;
    out->mouse_z   = slot->raw.mouse_z;
    out->mouse_l   = slot->raw.mouse_l;
    out->mouse_r   = slot->raw.mouse_r;
    *tick = slot->tick;

    __DMB();
    return (s1 == slot->seq) ? 1U : 0U;
}

/* ── driver 入口 ──────────────────────────────────────────────────── */

void RC_Unified_FeedDt7(const rc_raw_t *raw)
{
    if (raw == NULL) return;
    rc_slot_fill(&s_dt7_slot, raw, HAL_GetTick());
}

void RC_Unified_FeedVtm(const rc_raw_t *raw)
{
    if (raw == NULL) return;
    rc_slot_fill(&s_vtm_slot, raw, HAL_GetTick());
}

/* ── 仲裁 ─────────────────────────────────────────────────────────── */

/**
 * 选源策略（滞回）：
 *   1. 当前源仍在线 → 维持，不切
 *   2. 当前源离线 → 切到另一个在线源
 *   3. 都离线 → NONE
 *   4. 冷启动（NONE）且两个都在线 → 优先 DT7
 */
static rc_source_e rc_pick_source(uint32_t now)
{
    uint8_t dt7_ok = rc_slot_online(&s_dt7_slot, now);
    uint8_t vtm_ok = rc_slot_online(&s_vtm_slot, now);

    if (s_cur_source == RC_SOURCE_DT7   && dt7_ok) return RC_SOURCE_DT7;
    if (s_cur_source == RC_SOURCE_VTM03 && vtm_ok) return RC_SOURCE_VTM03;

    if (dt7_ok) return RC_SOURCE_DT7;
    if (vtm_ok) return RC_SOURCE_VTM03;
    return RC_SOURCE_NONE;
}

void RC_Unified_Arbitrate(void)
{
    uint32_t now = HAL_GetTick();
    rc_source_e src = rc_pick_source(now);

    if (src == RC_SOURCE_NONE)
    {
        s_cur_source = RC_SOURCE_NONE;
        /* 都离线：摇杆归中，s1/s2 写 0（无有效遥控器）。
           s1==0 不会命中 gimbal 的 s1==1(自瞄)/s1==3(遥控直控) 分支，
           落到 else 归中，保证没开遥控器时云台处于安全停发态。 */
        remoter.rc.ch[0] = 0;
        remoter.rc.ch[1] = 0;
        remoter.rc.ch[2] = 0;
        remoter.rc.ch[3] = 0;
        remoter.rc.ch[4] = 0;
        remoter.rc.s1 = 0U;
        remoter.rc.s2 = 0U;
        remoter.online = 0U;
        return;
    }

    rc_slot_t *slot =
        (src == RC_SOURCE_DT7) ? &s_dt7_slot : &s_vtm_slot;

    rc_raw_t snap;
    uint32_t snap_tick = 0;

    if (rc_slot_snapshot(slot, &snap, &snap_tick) == 0U)
    {
        return;   /* 撕裂，本拍保持上一拍输出 */
    }

    s_cur_source = src;

    /* 归一化写回 remoter —— 消费者零改动 */
    remoter.rc.ch[0] = snap.ch0;
    remoter.rc.ch[1] = snap.ch1;
    remoter.rc.ch[2] = snap.ch2;
    remoter.rc.ch[3] = snap.ch3;
    remoter.rc.ch[4] = snap.roller;
    remoter.rc.s1 = snap.s1;
    remoter.rc.s2 = snap.s2;
    remoter.mouse.x = snap.mouse_x;
    remoter.mouse.y = snap.mouse_y;
    remoter.mouse.z = snap.mouse_z;
    remoter.mouse.press_l = snap.mouse_l;
    remoter.mouse.press_r = snap.mouse_r;
    remoter.online = 1U;
}

uint8_t RC_Unified_IsOnline(void)
{
    return (s_cur_source != RC_SOURCE_NONE) ? 1U : 0U;
}

rc_source_e RC_Unified_Source(void)
{
    return s_cur_source;
}

/**
 * VTM03 挡位映射
 *
 *   VTM rc_s1 │ 按键            │ RC s1 │ RC s2
 *   ──────────┼─────────────────┼───────┼───────
 *       1     │ rc_left_key(1)  │  1    │  1
 *       1     │ rc_right_key(2) │  1    │  2
 *       1     │ rc_stop(3)      │  1    │  3
 *       2     │ rc_left_key     │  2    │  1
 *       2     │ rc_right_key    │  2    │  2
 *       2     │ rc_stop         │  2    │  3
 *       0     │ rc_left_key     │  3    │  1
 *       0     │ rc_right_key    │  3    │  2
 *       0     │ rc_stop         │  3    │  3
 *       3     │ —               │ 整帧丢弃
 */
uint8_t RC_VtmSwMap(uint8_t vtm_s1, uint8_t keys_s2,
                    uint8_t *out_s1, uint8_t *out_s2)
{
    if ((out_s1 == NULL) || (out_s2 == NULL)) return 0U;

    /* s2 认 1（左键）/ 2（右键）/ 3（暂停键），其它回落到 1 */
    uint8_t s2_out = ((keys_s2 >= RC_SW_UP) && (keys_s2 <= RC_SW_MID))
                     ? keys_s2 : RC_SW_UP;

    switch (vtm_s1 & 0x03U)
    {
        case 0U:  *out_s1 = RC_SW_MID;  break;   /* 挡位 0 → MID(3) */
        case 1U:  *out_s1 = RC_SW_UP;   break;   /* 挡位 1 → UP(1) */
        case 2U:  *out_s1 = RC_SW_DOWN; break;   /* 挡位 2 → DOWN(2) */
        default:  return 0U;                      /* 挡位 3：无效，丢弃 */
    }

    *out_s2 = s2_out;
    return 1U;
}
