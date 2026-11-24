/**
 * @file    protocol.c
 * @brief   T5a 通信协议层实现（见 protocol.h）
 */
#include "protocol.h"
#include <string.h>

/* ---------- CRC8 ---------- */
uint8_t Proto_CRC8(const uint8_t *buf, uint32_t len)
{
    uint8_t crc = 0x00U;
    while (len--)
    {
        crc ^= *buf++;
        for (int i = 0; i < 8; i++)
        {
            crc = (crc & 0x80U) ? (uint8_t)((uint8_t)(crc << 1) ^ 0x07U)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* ---------- 状态帧打包 ---------- */
uint16_t Proto_BuildStatus(uint8_t *out,
                           const int16_t q_act[4],
                           const int16_t q_tgt[4],
                           int16_t pitch,
                           uint8_t status)
{
    uint16_t i;
    uint16_t idx = 0U;

    out[idx++] = PROTO_SOF;
    out[idx++] = PROTO_MSG_STATUS;
    out[idx++] = PROTO_STATUS_LEN;   /* 19 */

    /* 8 个 int16: q1_act..q4_act, q1_tgt..q4_tgt —— 全部小端 */
    for (i = 0U; i < 4U; i++)
    {
        out[idx++] = (uint8_t)(q_act[i] & 0xFFU);
        out[idx++] = (uint8_t)((uint16_t)q_act[i] >> 8);
    }
    for (i = 0U; i < 4U; i++)
    {
        out[idx++] = (uint8_t)(q_tgt[i] & 0xFFU);
        out[idx++] = (uint8_t)((uint16_t)q_tgt[i] >> 8);
    }
    /* pitch int16 */
    out[idx++] = (uint8_t)(pitch & 0xFFU);
    out[idx++] = (uint8_t)((uint16_t)pitch >> 8);
    /* status uint8 —— 载荷第 18 字节 */
    out[idx++] = status;

    /* CRC8 覆盖第 0 字节到此（共 3+19=22 字节）
     * 注意：不可写成 out[idx++] = CRC8(out, idx)——同一表达式内读改 idx 是未定义行为 */
    {
        uint8_t crc = Proto_CRC8(out, (uint32_t)idx);
        out[idx++] = crc;
    }

    return idx;   /* 应为 23 */
}

/* ---------- 下行指令解析 ---------- */
static Proto_Callbacks_t s_cb;   /* 零初始化：未注册的回调指针为 NULL */

void Proto_RegisterCallbacks(const Proto_Callbacks_t *cb)
{
    if (cb != (const Proto_Callbacks_t *)0)
    {
        s_cb = *cb;
    }
}

/**
 * 校验并分派一帧完整载荷。
 * @param type    帧类型
 * @param payload 载荷首址（不含头/类型/长度/CRC）
 * @param len     载荷长度 N
 */
static void Proto_Dispatch(uint8_t type, const uint8_t *payload, uint8_t len)
{
    switch (type)
    {
    case PROTO_MSG_TARGET:
        if ((len >= 11U) && (s_cb.on_target != (void (*)(const int16_t *, uint16_t, uint8_t))0))
        {
            int16_t q[4];
            uint16_t duration;
            uint8_t profile;
            for (uint8_t i = 0U; i < 4U; i++)
            {
                q[i] = (int16_t)((uint16_t)payload[i * 2U]
                               | ((uint16_t)payload[i * 2U + 1U] << 8));
            }
            duration = (uint16_t)((uint16_t)payload[8U] | ((uint16_t)payload[9U] << 8));
            profile  = payload[10U];
            s_cb.on_target(q, duration, profile);
        }
        break;

    case PROTO_MSG_MODE:
        if ((len >= 1U) && (s_cb.on_mode != (void (*)(uint8_t))0))
        {
            s_cb.on_mode(payload[0]);
        }
        break;

    case PROTO_MSG_ESTOP:
        if ((len >= 1U) && (s_cb.on_estop != (void (*)(uint8_t))0))
        {
            s_cb.on_estop(payload[0]);
        }
        break;

    case PROTO_MSG_HEARTBEAT:
        if ((len >= 1U) && (s_cb.on_heartbeat != (void (*)(uint8_t))0))
        {
            s_cb.on_heartbeat(payload[0]);
        }
        break;

    case PROTO_MSG_VERSION:
        if (s_cb.on_version != (void (*)(void))0)
        {
            s_cb.on_version();
        }
        break;

    default:
        /* 未知类型：丢弃 */
        break;
    }
}

/* ---------- 流式接收状态机 ----------
 * 状态: 0=找帧头, 1=收类型, 2=收长度, 3=收载荷, 4=收CRC
 * 按帧头同步, 长度字段切包, CRC 错误整帧丢弃。
 */
#define PROTO_MAX_PAYLOAD  32U

static uint8_t s_state   = 0U;
static uint8_t s_type    = 0U;
static uint8_t s_len     = 0U;
static uint8_t s_payload[PROTO_MAX_PAYLOAD];
static uint8_t s_idx     = 0U;
/* 组帧缓冲：用于 CRC 计算（头+类型+长度+载荷） */
static uint8_t s_frame[3U + PROTO_MAX_PAYLOAD];
static uint8_t s_frame_len = 0U;

void Proto_FeedBytes(const uint8_t *buf, uint32_t len)
{
    while (len--)
    {
        uint8_t b = *buf++;

        switch (s_state)
        {
        case 0U:   /* 找帧头 */
            if (b == PROTO_SOF)
            {
                s_frame[0] = b;
                s_frame_len = 1U;
                s_state = 1U;
            }
            break;

        case 1U:   /* 类型 */
            s_type = b;
            s_frame[s_frame_len++] = b;
            s_state = 2U;
            break;

        case 2U:   /* 长度 */
            s_len = b;
            s_frame[s_frame_len++] = b;
            if (s_len == 0U)
            {
                /* 零载荷帧：直接等 CRC */
                s_state = 4U;
            }
            else if (s_len <= PROTO_MAX_PAYLOAD)
            {
                s_idx = 0U;
                s_state = 3U;
            }
            else
            {
                /* 非法长度：重新同步（但当前字节可能是新帧头，回退到找帧头）*/
                s_state = (b == PROTO_SOF) ? 1U : 0U;
                if (s_state == 1U)
                {
                    s_frame[0] = b;
                    s_frame_len = 1U;
                }
            }
            break;

        case 3U:   /* 载荷 */
            s_payload[s_idx++] = b;
            s_frame[s_frame_len++] = b;
            if (s_idx >= s_len)
            {
                s_state = 4U;
            }
            break;

        case 4U:   /* CRC */
        {
            uint8_t crc_calc = Proto_CRC8(s_frame, s_frame_len);
            if (crc_calc == b)
            {
                /* 校验通过：分派 */
                Proto_Dispatch(s_type, s_payload, s_len);
            }
            /* 否则丢弃该帧，不回复（任务书要求） */
            s_state = 0U;   /* 回到找帧头 */
            break;
        }

        default:
            s_state = 0U;
            break;
        }
    }
}
