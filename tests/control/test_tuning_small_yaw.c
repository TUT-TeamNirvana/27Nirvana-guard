#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "rm_tuning.h"
#include "gimbal_ctrl.h"

/* 轻量内存环回 IO：验证协议解码、写参钳位、NaN/Inf 拦截、扫频限位与 200ms 断流保护。 */
typedef struct {
    uint8_t rx_buf[4096];
    size_t rx_len;
    size_t rx_pos;
    uint8_t tx_buf[4096];
    size_t tx_len;
} MockIo_t;

static size_t MockRead(void *user, uint8_t *dst, size_t max_len)
{
    MockIo_t *m = (MockIo_t *)user;
    size_t avail = m->rx_len - m->rx_pos;
    if (avail == 0u) return 0u;
    if (avail > max_len) avail = max_len;
    memcpy(dst, m->rx_buf + m->rx_pos, avail);
    m->rx_pos += avail;
    return avail;
}

static size_t MockWrite(void *user, const uint8_t *src, size_t len)
{
    MockIo_t *m = (MockIo_t *)user;
    if (m->tx_len + len > sizeof(m->tx_buf)) return 0u;
    memcpy(m->tx_buf + m->tx_len, src, len);
    m->tx_len += len;
    return len;
}

static void SendCmd(MockIo_t *io, uint16_t boot_id, uint32_t seq, uint32_t now_ms,
                    uint8_t msg_type, const uint8_t *payload, size_t payload_len)
{
    rm_rtt_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.version = RM_RTT_VERSION;
    frame.msg_type = msg_type;
    frame.boot_id = boot_id;
    frame.seq = seq;
    frame.mcu_ms = now_ms;
    frame.payload_len = payload_len;
    if (payload_len > 0u) memcpy(frame.payload, payload, payload_len);
    uint8_t wire[RM_RTT_MAX_WIRE];
    size_t n = rm_rtt_frame_encode(&frame, wire, sizeof(wire));
    assert(n > 0u);
    assert(io->rx_len + n <= sizeof(io->rx_buf));
    memcpy(io->rx_buf + io->rx_len, wire, n);
    io->rx_len += n;
}

static void PutF32(uint8_t *p, float v)
{
    uint32_t u;
    memcpy(&u, &v, 4u);
    p[0] = (uint8_t)(u & 0xFFu);
    p[1] = (uint8_t)((u >> 8) & 0xFFu);
    p[2] = (uint8_t)((u >> 16) & 0xFFu);
    p[3] = (uint8_t)((u >> 24) & 0xFFu);
}

static void PutU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static float last_exc_nm;
static void OnExc(void *user, float tau_nm)
{
    *(float *)user = tau_nm;
}

static void RegisterAll18(rm_tuning_t *bench, float p[18])
{
    static const struct {
        uint16_t id;
        const char *name;
        const char *unit;
        float init, lo, hi;
    } defs[18] = {
        {1,  "kp_pos",             "1/s",       12.0f,  0.0f,   120.0f},
        {2,  "ki_pos",             "1/s^2",     0.0f,   0.0f,   200.0f},
        {3,  "kd_pos",             "1",         0.0f,   0.0f,   5.0f},
        {4,  "kp_vel",             "N*m*s/rad", 0.25f,  0.0f,   5.0f},
        {5,  "ki_vel",             "N*m/rad",   0.20f,  0.0f,   20.0f},
        {6,  "mit_kp",             "N*m/rad",   0.0f,   0.0f,   100.0f},
        {7,  "mit_kd",             "N*m*s/rad", 0.0f,   0.0f,   5.0f},
        {8,  "omega_n",            "rad/s",     35.0f,  5.0f,   300.0f},
        {9,  "J",                  "kg*m^2",    0.041f, 0.001f, 0.50f},
        {10, "b",                  "N*m*s/rad", 0.02f,  0.0f,   1.50f},
        {11, "tau_c",              "N*m",       0.05f,  0.0f,   1.50f},
        {12, "g_cos",              "N*m",       0.0f,   -3.0f,  3.0f},
        {13, "g_sin",              "N*m",       0.0f,   -3.0f,  3.0f},
        {14, "enable_td",          "1",         1.0f,   0.0f,   1.0f},
        {15, "enable_gravity_ff",  "1",         0.0f,   0.0f,   1.0f},
        {16, "enable_inertial_ff", "1",         0.0f,   0.0f,   1.0f},
        {17, "enable_damping_ff",  "1",         0.0f,   0.0f,   1.0f},
        {18, "enable_friction_ff", "1",         0.0f,   0.0f,   1.0f},
    };
    for (int i = 0; i < 18; ++i) {
        p[i] = defs[i].init;
        assert(rm_tuning_register_param_f32(bench, defs[i].id, defs[i].name,
                                            defs[i].unit, &p[i], defs[i].lo, defs[i].hi) >= 0);
    }
}

static void TestSweepBounds(void)
{
    MockIo_t io = {0};
    rm_tuning_t bench;
    rm_rtt_io_t ops = {&io, MockRead, MockWrite};
    float theta = 0.0f;
    rm_tuning_early_init(&bench, 0x1234u, ops);

    /* Pitch 实际机械软限位 [-0.380, +0.320] rad < ±0.4 rad，SDK 必须拒绝绑定扫频。 */
    assert(rm_rtt_bind_sweep_axis(&bench, &theta, -0.380f, 0.320f, 1.50f, OnExc, &last_exc_nm) < 0);
    /* 小 Yaw [-1.05, +1.05] rad > ±0.4 rad，必须接受。 */
    assert(rm_rtt_bind_sweep_axis(&bench, &theta, -1.05f, 1.05f, 1.50f, OnExc, &last_exc_nm) == 0);
}

static void TestParamSafetyAndWatchdog(void)
{
    MockIo_t io = {0};
    rm_tuning_t bench;
    rm_rtt_io_t ops = {&io, MockRead, MockWrite};
    float p[18];
    float theta = 0.0f;
    const uint16_t boot = 0x5678u;
    uint32_t seq = 1u;

    rm_tuning_early_init(&bench, boot, ops);
    assert(rm_rtt_set_vehicle(&bench.link, "Sentry SmallYaw SIL") != 0);
    assert(rm_rtt_set_board_role(&bench.link, RM_RTT_BOARD_GIMBAL) != 0);
    RegisterAll18(&bench, p);
    assert(rm_rtt_bind_sweep_axis(&bench, &theta, -1.05f, 1.05f, 1.50f, OnExc, &last_exc_nm) == 0);

    /* 握手：请求清单 */
    SendCmd(&io, boot, seq++, 10u, MSG_CMD_GET_MANIFEST, NULL, 0u);
    rm_tuning_poll(&bench, 10u);
    assert(bench.link.announced == 1u);

    /* 验证 NaN / Inf 被拒收，原值保持不变 */
    uint8_t payload[6];
    PutU16(payload, 1u);
    PutF32(payload + 2, NAN);
    SendCmd(&io, boot, seq++, 20u, MSG_CMD_SET_PARAM, payload, 6u);
    rm_tuning_poll(&bench, 20u);
    assert(fabsf(p[0] - 12.0f) < 1e-6f);

    PutF32(payload + 2, INFINITY);
    SendCmd(&io, boot, seq++, 21u, MSG_CMD_SET_PARAM, payload, 6u);
    rm_tuning_poll(&bench, 21u);
    assert(fabsf(p[0] - 12.0f) < 1e-6f);

    /* 验证超限钳位（kp_pos 上限 120.0f） */
    PutF32(payload + 2, 999.0f);
    SendCmd(&io, boot, seq++, 22u, MSG_CMD_SET_PARAM, payload, 6u);
    rm_tuning_poll(&bench, 22u);
    assert(fabsf(p[0] - 120.0f) < 1e-6f);

    /* 验证 omega_n 覆盖 Optuna 搜索上限 255.0 rad/s */
    PutU16(payload, 8u);
    PutF32(payload + 2, 255.0f);
    SendCmd(&io, boot, seq++, 23u, MSG_CMD_SET_PARAM, payload, 6u);
    rm_tuning_poll(&bench, 23u);
    assert(fabsf(p[7] - 255.0f) < 1e-6f);

    /* 验证恢复上电基线 */
    SendCmd(&io, boot, seq++, 24u, MSG_CMD_RESET_PARAMS, NULL, 0u);
    rm_tuning_poll(&bench, 24u);
    assert(fabsf(p[0] - 12.0f) < 1e-6f);
    assert(fabsf(p[7] - 35.0f) < 1e-6f);

    /* 心跳 + 启动扫频（幅值 0.5 N*m） */
    SendCmd(&io, boot, seq++, 100u, MSG_CMD_HEARTBEAT, NULL, 0u);
    rm_tuning_poll(&bench, 100u);
    uint8_t amp[4];
    PutF32(amp, 0.5f);
    SendCmd(&io, boot, seq++, 101u, MSG_CMD_SWEEP_START, amp, 4u);
    rm_tuning_poll(&bench, 101u);
    assert(bench.sweep_active == 1u);

    /* 进入动态扫频段（+6100 ms），期间每 100 ms 保持心跳，应有非零激励 */
    float tau = 0.0f;
    for (uint32_t t = 200u; t <= 6200u; t += 100u) {
        SendCmd(&io, boot, seq++, t, MSG_CMD_HEARTBEAT, NULL, 0u);
        rm_tuning_poll(&bench, t);
    }
    assert(rm_rtt_step_sweep(&bench, 6200u, 0.0f, &tau) == 1);
    assert(fabsf(tau) > 0.0f);
    assert(fabsf(last_exc_nm - tau) < 1e-6f);

    /* 断流 > 200 ms：必须当拍清零激励并终止扫频 */
    assert(rm_rtt_step_sweep(&bench, 6405u, 0.0f, &tau) == 0);
    assert(fabsf(tau) < 1e-9f);
    assert(fabsf(last_exc_nm) < 1e-9f);
    assert(bench.sweep_active == 0u);

    /* 再次启动扫频后越限：必须立即中止并清零激励 */
    SendCmd(&io, boot, seq++, 7000u, MSG_CMD_HEARTBEAT, NULL, 0u);
    rm_tuning_poll(&bench, 7000u);
    SendCmd(&io, boot, seq++, 7001u, MSG_CMD_SWEEP_START, amp, 4u);
    rm_tuning_poll(&bench, 7001u);
    assert(bench.sweep_active == 1u);
    assert(rm_rtt_step_sweep(&bench, 7050u, 1.10f, &tau) == 0);
    assert(fabsf(tau) < 1e-9f);
    assert(fabsf(last_exc_nm) < 1e-9f);
    assert(bench.sweep_active == 0u);
}

static void TestSilControllerSmoke(void)
{
    gimbal_ctrl_ctx_t ctx;
    gimbal_params_t p;
    memset(&p, 0, sizeof(p));
    p.J = 0.041; p.b = 0.02; p.tau_c = 0.05;
    p.td.omega_n = 35.0; p.td.zeta = 1.0; p.td.omega_limit = 8.0; p.td.alpha_limit = 60.0;
    p.kp_pos = 12.0; p.kp_vel = 0.25; p.ki_vel = 0.20;
    p.i_limit = 0.6; p.kb_antiwindup = 5.0;
    p.tau_limit = 1.50; p.theta_min = -1.05; p.theta_max = 1.05; p.dt_max_s = 0.01;
    p.enable_td = 1u;

    assert(gimbal_ctrl_init(&ctx, &p) == 0);
    assert(gimbal_ctrl_reset(&ctx, 0.0) == 0);
    gimbal_ctrl_input_t in = {0.2, 0.0, 0.0, 0.0, 0.0, 0.001};
    gimbal_ctrl_output_t out;
    assert(gimbal_ctrl_step(&ctx, &in, &out) == 0);
    assert(out.fault_invalid_input == 0u);
    assert(isfinite(out.tau_cmd) && fabs(out.tau_cmd) <= 1.50 + 1e-9);
}

int main(void)
{
    TestSweepBounds();
    TestParamSafetyAndWatchdog();
    TestSilControllerSmoke();
    printf("PASS: test_tuning_small_yaw\n");
    return 0;
}
