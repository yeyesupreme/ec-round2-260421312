/**
 * @file    protocol.h
 * @brief   T5a 通信协议层：帧封装(0xA5)、CRC8、状态上报与下行指令解析
 * @note    任务书第 3~7 节。传输层走 USB CDC 字节流。
 *          帧格式: [0xA5][type][len N][payload N][CRC8]
 *          CRC8 对第 0 字节到 (3+N-1) 字节逐字节计算, 多项式 0x07, 初值 0, 不反射。
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- 消息类型 ---------- */
#define PROTO_MSG_STATUS       0x10U   /* 状态上报   设备->上位机 */
#define PROTO_MSG_TARGET       0x20U   /* 目标角度   上位机->设备 */
#define PROTO_MSG_MODE         0x21U   /* 模式切换   上位机->设备 */
#define PROTO_MSG_ESTOP        0x22U   /* 急停       上位机->设备 */
#define PROTO_MSG_HEARTBEAT    0x23U   /* 心跳       双向 */
#define PROTO_MSG_VERSION      0x24U   /* 版本查询   双向 */

#define PROTO_SOF              0xA5U   /* 帧头 */
#define PROTO_STATUS_LEN       19U     /* 0x10 载荷字节数 */

/* ---------- status 位定义（与任务书一致） ---------- */
#define PROTO_STS_MANUAL       0x01U   /* bit0: 1=自动, 0=手动 */
#define PROTO_STS_HOMING       0x02U   /* bit1: 正在回零 */
#define PROTO_STS_FAULT        0x04U   /* bit2: 故障态 */
#define PROTO_STS_MOVING       0x08U   /* bit3: 正在运动 */
#define PROTO_STS_I2C_FAIL     0x10U   /* bit4: I2C 传感器失效 */
#define PROTO_STS_CMD_TIMEOUT  0x20U   /* bit5: 指令超时 */
#define PROTO_STS_LIMIT        0x40U   /* bit6: 软限位钳位（T3：目标越界被钳位后置位，清故障后清除） */

/** @brief CRC8: poly 0x07, init 0x00, 不反射, 输出不异或 */
uint8_t Proto_CRC8(const uint8_t *buf, uint32_t len);

/**
 * @brief 打包状态上报帧 0x10（19 字节载荷 + 4 字节头尾 = 23 字节）
 * @param out      输出缓冲区，至少 PROTO_FRAME_MAX 字节
 * @param q_act    四路实际角度(0.1°)，数组长度 4
 * @param q_tgt    四路目标角度(0.1°)，数组长度 4
 * @param pitch    末端实测俯仰角(0.1°)
 * @param status   状态字节
 * @retval 打包后的帧总字节数
 */
#define PROTO_FRAME_MAX  32U
uint16_t Proto_BuildStatus(uint8_t *out,
                           const int16_t q_act[4],
                           const int16_t q_tgt[4],
                           int16_t pitch,
                           uint8_t status);

/* ---------- 下行指令回调（由 main.c 实现） ---------- */
typedef struct {
    /* 0x20 目标角度: 单位 0.1°，duration ms，profile 0阶跃/1梯形/2 S曲线 */
    void (*on_target)(const int16_t q[4], uint16_t duration, uint8_t profile);
    /* 0x21 模式切换: 0手动 1自动 2回零 3清除故障 */
    void (*on_mode)(uint8_t mode);
    /* 0x22 急停: 1=急停 */
    void (*on_estop)(uint8_t stop);
    /* 0x23 心跳: 原样回发序号 */
    void (*on_heartbeat)(uint8_t seq);
    /* 0x24 版本查询 */
    void (*on_version)(void);
} Proto_Callbacks_t;

/** @brief 注册下行指令回调 */
void Proto_RegisterCallbacks(const Proto_Callbacks_t *cb);

/**
 * @brief 流式喂入接收字节（在 CDC_Receive_FS 中调用）
 * @note  内部用状态机按帧头同步、按长度切包、校验 CRC；错误帧丢弃不回调。
 */
void Proto_FeedBytes(const uint8_t *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_H */
