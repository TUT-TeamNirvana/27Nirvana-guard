/* Pitch 无死区、无积分纯比例独立单元测试（不修改既有历史测试）。
 * 覆盖：
 *   1. 非视觉静止目标下微小误差 0.002 rad (0.11 deg) 首拍即响应（无死区）；
 *   2. 恒定误差 0.010 rad 持续 200 拍 -> rate_cmd 恒等于 angle_kp * 0.010（无积分累积）；
 *   3. 软限位缓冲衰减与硬限位出界速度/前馈清零；
 *   4. NaN 故障保护清零。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "world_pitch.h"

static WorldPitchConfig base_cfg(void)
{
    return (WorldPitchConfig){
        .calibrated = true,
        .angle_kp = 22.0f,
        .world_rate_max = 6.5f,
        .world_accel_max = 30.0f,
        .imu_min = -0.320f,
        .imu_max = 0.380f,
        .joint_margin = 0.080f,
        .j_pitch = 0.026f,
    };
}

static WorldPitchInput base_in(uint32_t now_ms)
{
    return (WorldPitchInput){
        .now_ms = now_ms,
        .received_ms = now_ms,
        .frame = now_ms,
        .dt = 0.002f,
        .angle = 0.0f,
        .rate = 0.0f,
        .accel = 0.0f,
        .imu_pitch = 0.0f,
        .imu_pitch_rate = 0.0f,
        .command_valid = true,
        .feedback_valid = true,
        .vision = false,
    };
}

static void TestZeroDeadbandTinyErrorRespondsImmediately(void)
{
    WorldPitchConfig cfg = base_cfg();
    WorldPitchState st = {0};
    WorldPitchOutput out;
    WorldPitchInput in = base_in(100U);
    in.angle = 0.002f;
    in.imu_pitch = 0.0f;
    for (unsigned i = 0; i < 3U; ++i) {
        in.now_ms = in.received_ms = in.frame = 100U + i * 2U;
        WorldPitchStep(&st, &cfg, &in, &out);
    }
    assert(out.valid && out.tracking);
    assert(out.imu_error > 0.0019f);
    assert(fabsf(out.rate_cmd - cfg.angle_kp * 0.002f) < 1e-4f);
    printf("PASS zero deadband: 0.002 rad -> rate_cmd=%.4f rad/s\n", out.rate_cmd);
}

static void TestNoIntegralAccumulation(void)
{
    WorldPitchConfig cfg = base_cfg();
    WorldPitchState st = {0};
    WorldPitchOutput out;
    const float expected = cfg.angle_kp * 0.010f;
    for (unsigned k = 0; k < 200U; ++k) {
        WorldPitchInput in = base_in(100U + k * 2U);
        in.angle = 0.010f;
        in.imu_pitch = 0.0f;
        WorldPitchStep(&st, &cfg, &in, &out);
    }
    assert(out.valid && out.tracking);
    assert(fabsf(out.rate_cmd - expected) < 1e-4f);
    printf("PASS no integral windup: constant 0.010 rad -> steady rate_cmd=%.4f rad/s\n",
           out.rate_cmd);
}

static void TestSoftLimitScaleAndHardStop(void)
{
    WorldPitchConfig cfg = base_cfg();
    WorldPitchState st = {0};
    WorldPitchOutput out;
    /* 软限位缓冲带内（距 imu_max 仅 0.040 < joint_margin 0.080）速度必须衰减 */
    for (unsigned k = 0; k < 20U; ++k) {
        WorldPitchInput in = base_in(100U + k * 2U);
        in.angle = cfg.imu_max;
        in.imu_pitch = cfg.imu_max - 0.040f;
        WorldPitchStep(&st, &cfg, &in, &out);
    }
    assert(out.valid && out.limited);
    assert(out.rate_cmd < cfg.angle_kp * 0.040f * 0.55f);

    /* 硬限位出界方向速度与前馈必须归零 */
    WorldPitchInput hs = base_in(300U);
    hs.angle = cfg.imu_max;
    hs.rate = 1.0f;
    hs.accel = 5.0f;
    hs.imu_pitch = cfg.imu_max;
    WorldPitchStep(&st, &cfg, &hs, &out);
    assert(out.valid && out.limited);
    assert(out.rate_cmd <= 1e-6f);
    assert(out.torque_ff <= 1e-6f);
    printf("PASS soft-limit scaling & hard-stop outbound zero\n");
}

static void TestNanGuard(void)
{
    WorldPitchConfig cfg = base_cfg();
    WorldPitchState st = {0};
    WorldPitchOutput out;
    WorldPitchInput bad = base_in(100U);
    bad.imu_pitch = NAN;
    WorldPitchStep(&st, &cfg, &bad, &out);
    assert(!out.valid);
    assert(out.rate_cmd == 0.0f);
    printf("PASS NaN guard resets pitch output\n");
}

static void TestBrakingExtrapolationDoesNotReverse(void)
{
    WorldPitchConfig cfg = base_cfg();
    WorldPitchState st = {0};
    WorldPitchOutput out;
    WorldPitchInput in = base_in(100U);
    in.angle = 0.19f;
    in.rate = -0.30f;
    in.accel = 25.0f;
    in.imu_pitch = 0.19f;
    for (unsigned i = 0; i < 3U; ++i) {
        in.now_ms = in.received_ms = in.frame = 100U + i * 2U;
        WorldPitchStep(&st, &cfg, &in, &out);
    }
    assert(out.valid && out.tracking);

    /* age = 25 ms > t_stop = 0.30 / 25.0 = 12 ms：减速段外推必须停在速度为 0，不能倒车。 */
    in.frame = 106U;
    in.received_ms = 106U;
    in.now_ms = 131U;
    WorldPitchStep(&st, &cfg, &in, &out);
    assert(out.valid && out.tracking);
    assert(fabsf(out.rate_reference) < 1e-5f);
    assert(out.angle_reference < 0.19f);
    printf("PASS braking extrapolation clamps at zero velocity (angle_ref=%.5f, rate_ref=%.6f)\n",
           out.angle_reference, out.rate_reference);
}

int main(void)
{
    TestZeroDeadbandTinyErrorRespondsImmediately();
    TestNoIntegralAccumulation();
    TestSoftLimitScaleAndHardStop();
    TestNanGuard();
    TestBrakingExtrapolationDoesNotReverse();
    printf("ALL PASS: test_pitch_zero_deadband_ki\n");
    return 0;
}
