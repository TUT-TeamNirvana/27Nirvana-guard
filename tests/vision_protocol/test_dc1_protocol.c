/* 独立单元测试：验证 DC1 16B / DR1 26B 编解码、与 CRC8_CRC16 一致性、
 * SP(29B)+NV1(34B)+DC1(16B) 全字节切分混流分流、坏 CRC 隔离与 200ms 看门狗。 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "CRC8_CRC16.h"
#include "dc1_protocol.h"
#include "nv1_protocol.h"

static unsigned sp_count;
static unsigned dc1_count;
static Dc1Receiver dc1_rx;
static uint32_t test_now_ms;

static void OnSp(const uint8_t frame[NV1_SP_FRAME_BYTES])
{
    assert(frame[0] == 'S' && frame[1] == 'P');
    ++sp_count;
}

static void OnDc1(const uint8_t frame[NV1_DC1_FRAME_BYTES])
{
    assert(dc1_rx_feed_frame(&dc1_rx, frame, test_now_ms) == 1);
    ++dc1_count;
}

static void BuildSp29(uint8_t out[NV1_SP_FRAME_BYTES], uint8_t mode)
{
    memset(out, 0, NV1_SP_FRAME_BYTES);
    out[0] = 'S';
    out[1] = 'P';
    out[2] = mode;
    append_CRC16_check_sum(out, NV1_SP_FRAME_BYTES);
}

static void BuildNv34(uint8_t out[NV1_FRAME_BYTES], uint32_t seq)
{
    memset(out, 0, NV1_FRAME_BYTES);
    out[0] = 'N';
    out[1] = 'V';
    out[2] = NV1_VERSION;
    out[3] = 0U; /* valid=0 安全撤销 */
    dc1_write_u32_le(out + 4, seq);
    const uint64_t stamp = 1000000ULL + seq;
    memcpy(out + 8, &stamp, 8);
    append_CRC16_check_sum(out, NV1_FRAME_BYTES);
}

static void CheckMixedThreeWayStream(void)
{
    uint8_t sp[NV1_SP_FRAME_BYTES];
    uint8_t nv[NV1_FRAME_BYTES];
    uint8_t dc[DC1_SIZE];
    BuildSp29(sp, SP_VISION_AIM);
    BuildNv34(nv, 1U);

    Dc1Command cmd = {
        .valid = 1U,
        .sequence = 10U,
        .chassis_mode = DC1_CHASSIS_SPIN,
        .gimbal_mode = DC1_GIMBAL_PATROL_AIM,
        .cap_boost_req = 1U,
        .decision_state = DC1_STATE_GO_POST,
        .spin_vel_mrad_s = 12500,
    };
    assert(dc1_encode_frame(&cmd, dc));
    assert(verify_CRC16_check_sum(dc, DC1_SIZE));

    uint8_t stream[NV1_SP_FRAME_BYTES + NV1_FRAME_BYTES + DC1_SIZE];
    memcpy(stream, sp, sizeof(sp));
    memcpy(stream + sizeof(sp), nv, sizeof(nv));
    memcpy(stream + sizeof(sp) + sizeof(nv), dc, sizeof(dc));

    for (size_t split = 0; split <= sizeof(stream); ++split) {
        Nv1Receiver rx;
        nv1_init(&rx);
        dc1_rx_init(&dc1_rx);
        sp_count = 0U;
        dc1_count = 0U;
        test_now_ms = 1000U;
        unsigned nv_count = 0U;

        for (size_t i = 0; i < split; ++i) {
            int rc = nv1_feed_with_dc1(&rx, stream[i], 1000ULL, 1000ULL, OnSp, OnDc1);
            assert(rc >= 0);
            if (rc == 1) ++nv_count;
        }
        for (size_t i = split; i < sizeof(stream); ++i) {
            int rc = nv1_feed_with_dc1(&rx, stream[i], 1000ULL, 1000ULL, OnSp, OnDc1);
            assert(rc >= 0);
            if (rc == 1) ++nv_count;
        }
        assert(sp_count == 1U && nv_count == 1U && dc1_count == 1U && rx.used == 0U);
        Dc1Command got = {0};
        assert(dc1_rx_read(&dc1_rx, 1050U, &got) == 1);
        assert(got.sequence == 10U && got.cap_boost_req == 1U && got.spin_vel_mrad_s == 12500);
    }

    /* 坏 CRC 的 DC1 不得撤销当前有效 NV1，且滑窗可重同步恢复后续 SP 帧 */
    Nv1Receiver rx;
    nv1_init(&rx);
    dc1_rx_init(&dc1_rx);
    rx.active = true;
    rx.active_local_deadline_us = 100000ULL;
    uint8_t bad_dc[DC1_SIZE];
    memcpy(bad_dc, dc, sizeof(dc));
    bad_dc[10] ^= 0x01U;
    sp_count = 0U;
    dc1_count = 0U;
    for (size_t i = 0; i < sizeof(bad_dc); ++i) {
        (void)nv1_feed_with_dc1(&rx, bad_dc[i], 1000ULL, 1000ULL, OnSp, OnDc1);
    }
    assert(dc1_count == 0U && rx.dc1_crc_errors == 1U && rx.active);
    for (size_t i = 0; i < sizeof(sp); ++i) {
        (void)nv1_feed_with_dc1(&rx, sp[i], 1000ULL, 1000ULL, OnSp, OnDc1);
    }
    assert(sp_count == 1U);
}

static void CheckWatchdogSeqAndDr1(void)
{
    Dc1Receiver rx;
    dc1_rx_init(&rx);
    uint8_t frame[DC1_SIZE];

    Dc1Command c1 = {
        .valid = 1U,
        .sequence = 0xFFFFFFFEU,
        .chassis_mode = DC1_CHASSIS_SPIN,
        .gimbal_mode = DC1_GIMBAL_PATROL_AIM,
        .cap_boost_req = 1U,
        .decision_state = DC1_STATE_GO_POST,
        .spin_vel_mrad_s = -9500,
    };
    assert(dc1_encode_frame(&c1, frame));
    assert(dc1_rx_feed_frame(&rx, frame, 100U) == 1);

    /* 重复序号必须被拒绝 */
    assert(dc1_rx_feed_frame(&rx, frame, 150U) == -1);
    assert(rx.dc1_rejected == 1U);

    /* 200ms 看门狗超时自动归零撤销 */
    Dc1Command out = {0};
    assert(dc1_rx_read(&rx, 299U, &out) == 1);
    assert(dc1_rx_read(&rx, 300U, &out) == 0);
    assert(out.valid == 0U && out.cap_boost_req == 0U);

    /* 32 位序号回绕允许推进 */
    Dc1Command c2 = c1;
    c2.sequence = 2U;
    assert(dc1_encode_frame(&c2, frame));
    assert(dc1_rx_feed_frame(&rx, frame, 310U) == 1);
    assert(dc1_rx_read(&rx, 320U, &out) == 1);

    /* valid==0 安全撤控帧立即撤销 */
    Dc1Command rev = {.valid = 0U, .sequence = 3U};
    assert(dc1_encode_frame(&rev, frame));
    assert(dc1_rx_feed_frame(&rx, frame, 330U) == 1);
    assert(dc1_rx_read(&rx, 331U, &out) == 0);
    assert(rx.dc1_revoke_frames == 1U);

    /* valid==0 且 gimbal_mode==1 必须在编解码与接收层全部拒绝 */
    Dc1Command bad_rev = {
        .valid = 0U,
        .sequence = 4U,
        .chassis_mode = DC1_CHASSIS_LOCK,
        .gimbal_mode = DC1_GIMBAL_PATROL_AIM,
        .cap_boost_req = 0U,
        .decision_state = DC1_STATE_WAIT_START,
        .spin_vel_mrad_s = 0,
    };
    assert(!dc1_encode_frame(&bad_rev, frame));
    uint8_t forged[DC1_SIZE];
    memset(forged, 0, sizeof(forged));
    forged[0] = DC1_HEAD_0;
    forged[1] = DC1_HEAD_1;
    forged[2] = DC1_VERSION;
    forged[3] = 0U; /* valid=0 */
    dc1_write_u32_le(forged + 4, 4U);
    forged[8] = DC1_CHASSIS_LOCK;
    forged[9] = DC1_GIMBAL_PATROL_AIM; /* 非法：valid==0 时 gimbal_mode 必须为 0 */
    append_CRC16_check_sum(forged, DC1_SIZE);
    Dc1Command bad_out = {0};
    assert(!dc1_decode_frame(forged, &bad_out));
    assert(dc1_rx_feed_frame(&rx, forged, 340U) == -1);

    /* 静默 < 1000ms 内仍禁止旧序号重放（即使当前处于非活跃态） */
    Dc1Command restart_cmd = {
        .valid = 1U,
        .sequence = 1U,
        .chassis_mode = DC1_CHASSIS_NAV,
        .gimbal_mode = DC1_GIMBAL_PATROL_AIM,
        .cap_boost_req = 0U,
        .decision_state = DC1_STATE_GO_POST,
        .spin_vel_mrad_s = 0,
    };
    assert(dc1_encode_frame(&restart_cmd, frame));
    assert(dc1_rx_feed_frame(&rx, frame, 330U + DC1_SESSION_RESET_MS - 1U) == -1);

    /* 静默 >= 1000ms 后允许上位机重启重建序号基线（从 seq=1 重新起算） */
    assert(dc1_rx_feed_frame(&rx, frame, 330U + DC1_SESSION_RESET_MS) == 1);
    assert(dc1_rx_read(&rx, 330U + DC1_SESSION_RESET_MS + 10U, &out) == 1);
    assert(out.sequence == 1U && out.chassis_mode == DC1_CHASSIS_NAV);
    /* 新基线建立后立即重放 seq=1 仍被拒绝，递增 seq=2 正常接受 */
    assert(dc1_rx_feed_frame(&rx, frame, 330U + DC1_SESSION_RESET_MS + 20U) == -1);
    restart_cmd.sequence = 2U;
    assert(dc1_encode_frame(&restart_cmd, frame));
    assert(dc1_rx_feed_frame(&rx, frame, 330U + DC1_SESSION_RESET_MS + 30U) == 1);

    /* 未经中间 dc1_rx_read 轮询但静默 >= 1000ms 时，同样自动过期并允许重建新会话 */
    Dc1Command restart_cmd2 = restart_cmd;
    restart_cmd2.sequence = 1U;
    assert(dc1_encode_frame(&restart_cmd2, frame));
    assert(dc1_rx_feed_frame(&rx, frame, 330U + 2U * DC1_SESSION_RESET_MS + 30U) == 1);
    assert(dc1_rx_read(&rx, 330U + 2U * DC1_SESSION_RESET_MS + 40U, &out) == 1);
    assert(out.sequence == 1U);

    /* DR1 26B 往返编解码与 CRC8_CRC16 一致性 */
    Dr1Status dr1 = {
        .game_progress = 4U,
        .robot_id = 107U,
        .power_tier = DC1_POWER_TIER_RECHARGE,
        .cap_energy_pct = 28U,
        .timestamp_ms = 54321U,
        .stage_remain_time = 180U,
        .current_hp = 220U,
        .maximum_hp = 400U,
        .allowance_17mm = 512U,
        .status_bits = DC1_STATUS_SUPPLY_RFID | DC1_STATUS_REFEREE_ONLINE | DC1_STATUS_CHASSIS_POWER,
        .control_degree_self = 300U,
    };
    uint8_t dr1_raw[DR1_SIZE];
    assert(dc1_build_dr1_frame(&dr1, dr1_raw));
    assert(verify_CRC16_check_sum(dr1_raw, DR1_SIZE));
    Dr1Status dr1_dec = {0};
    assert(dr1_decode_frame(dr1_raw, &dr1_dec));
    assert(dr1_dec.robot_id == 107U && dr1_dec.cap_energy_pct == 28U &&
           dr1_dec.current_hp == 220U && dr1_dec.status_bits == dr1.status_bits);
}

int main(void)
{
    CheckMixedThreeWayStream();
    CheckWatchdogSeqAndDr1();
    puts("PASS dc1_protocol: SP29+NV34+DC16 79 splits, bad-CRC isolation, seq wrap, 200ms watchdog, DR26 CRC");
    return 0;
}
