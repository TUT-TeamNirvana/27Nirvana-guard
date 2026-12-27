#ifndef DC1_PROTOCOL_H
#define DC1_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "CRC8_CRC16.h"
#include "dc1.h"

/* 上位机决策节点静默重启会话复位窗口（ms）：非活跃态静默超过该时长允许重建序号基线。 */
#define DC1_SESSION_RESET_MS 1000U

/* 决策下行接收器（上板使用，维护单调序号防重放与 200ms 看门狗）。 */
typedef struct {
    bool has_seq;
    uint32_t last_seq;
    bool active;
    uint32_t last_rx_ms;
    Dc1Command cmd;

    /* 验收统计计数 */
    uint32_t dc1_frames;
    uint32_t dc1_revoke_frames;
    uint32_t dc1_crc_errors;
    uint32_t dc1_rejected;
} Dc1Receiver;

static inline bool dc1_seq_is_newer(uint32_t seq, uint32_t last_seq)
{
    const uint32_t delta = (uint32_t)(seq - last_seq);
    return delta >= 1U && delta <= 0x7FFFFFFFU;
}

static inline void dc1_rx_init(Dc1Receiver *rx)
{
    if (rx == NULL) return;
    memset(rx, 0, sizeof(*rx));
}

static inline void dc1_rx_reset(Dc1Receiver *rx)
{
    dc1_rx_init(rx);
}

static inline void dc1_rx_revoke(Dc1Receiver *rx)
{
    if (rx == NULL) return;
    rx->active = false;
    memset(&rx->cmd, 0, sizeof(rx->cmd));
}

/* 处理一帧完整 16B DC1 帧：验 RM CRC16 + 字节范围 + 单调序号。
 * 返回 1=合法接受（含 valid=0 安全撤控），-1=拒绝或 CRC 错误。 */
static inline int dc1_rx_feed_frame(Dc1Receiver *rx, const uint8_t frame[DC1_SIZE],
                                    uint32_t now_ms)
{
    if (rx == NULL || frame == NULL) return -1;
    if (!verify_CRC16_check_sum((uint8_t *)frame, DC1_SIZE)) {
        ++rx->dc1_crc_errors;
        return -1;
    }
    Dc1Command cmd;
    if (!dc1_decode(frame, &cmd)) {
        ++rx->dc1_rejected;
        dc1_rx_revoke(rx);
        return -1;
    }
    if (rx->active && (uint32_t)(now_ms - rx->last_rx_ms) >= DC1_TIMEOUT_MS) {
        dc1_rx_revoke(rx);
    }
    if (!rx->active && rx->has_seq &&
        (uint32_t)(now_ms - rx->last_rx_ms) >= DC1_SESSION_RESET_MS) {
        /* 决策节点重启并静默 >= 1000ms 后重置序号基线，避免永久拒收新会话。 */
        rx->has_seq = false;
    }
    if (rx->has_seq && !dc1_seq_is_newer(cmd.sequence, rx->last_seq)) {
        ++rx->dc1_rejected;
        return -1;
    }
    rx->has_seq = true;
    rx->last_seq = cmd.sequence;
    rx->last_rx_ms = now_ms;
    ++rx->dc1_frames;
    if (cmd.valid == 0U) {
        ++rx->dc1_revoke_frames;
        dc1_rx_revoke(rx);
        return 1;
    }
    rx->active = true;
    rx->cmd = cmd;
    return 1;
}

/* 读取当前有效 DC1 指令；超时 >= DC1_TIMEOUT_MS (200ms) 自动撤控清零并返回 0。 */
static inline int dc1_rx_read(Dc1Receiver *rx, uint32_t now_ms, Dc1Command *out)
{
    if (out != NULL) memset(out, 0, sizeof(*out));
    if (rx == NULL || !rx->active) return 0;
    if ((uint32_t)(now_ms - rx->last_rx_ms) >= DC1_TIMEOUT_MS) {
        dc1_rx_revoke(rx);
        return 0;
    }
    if (out != NULL) *out = rx->cmd;
    return 1;
}

/* 编码 26B DR1 上行帧并附加 RM CRC16。 */
static inline bool dc1_build_dr1_frame(const Dr1Status *status, uint8_t out[DR1_SIZE])
{
    if (status == NULL || out == NULL) return false;
    if (!dr1_encode(status, out)) return false;
    append_CRC16_check_sum(out, DR1_SIZE);
    return true;
}

#endif /* DC1_PROTOCOL_H */
