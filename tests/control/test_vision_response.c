#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define PC_LINK_ENABLE 1
#define DOUBLE_YAW_DIAG_LOG 0
#include "hardware.h"
#include "../../application/gimbal/double_yaw_control.c"

uint32_t DWT_GetCycleCount(void) { return 0; }
float DWT_GetDeltaT(uint32_t *value) { (void)value; return 0.002f; }
uint32_t HAL_GetTick(void) { return double_yaw.now; }
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }

static void init(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    big_yaw.debug.ready = true;
    double_yaw.rc_online = double_yaw.init_complete = double_yaw.active = true;
    double_yaw.rc.rc.s[RC_SW_LEFT] = RC_SW_MID;
    double_yaw.pc.online = double_yaw.pc.command_valid = true;
    double_yaw.pc.command.mode = SP_VISION_AIM;
    double_yaw.world_pose_valid = true;
    double_yaw.world_pose.joint_jacobian = 1;
    double_yaw.dt = 0.002f;
}

static void frame(void)
{
    double_yaw.now += 10;
    double_yaw.pc.command_received_ms = double_yaw.feedback.received_ms = double_yaw.now;
    ++double_yaw.pc.command_count;
    assert(ApplyVisionCommand());
}

static void bounds(float sign)
{
    init();
    double_yaw.pc.command.yaw_acc = sign * 90;
    double_yaw.pc.command.pitch_acc = sign * 90;
    frame(); frame(); frame();
    assert(double_yaw.world_output.tracking && double_yaw.world_pitch_output.tracking);
    assert(double_yaw.world_output.accel_reference == sign * 42);
    assert(double_yaw.world_pitch_output.accel_reference == sign * 40);
    assert(!double_yaw.world_output.fire_allowed);
    double_yaw.now += 5;
    double_yaw.feedback.received_ms = double_yaw.now;
    assert(ApplyVisionCommand());
    assert(fabsf(double_yaw.world_output.angle_reference - sign * 0.000525f) < 1e-6f);
    assert(fabsf(double_yaw.world_pitch_output.angle_reference - sign * 0.0005f) < 1e-6f);
    double_yaw.now += 30;
    double_yaw.feedback.received_ms = double_yaw.now;
    assert(ApplyVisionCommand());
    assert(double_yaw.world_output.holding && double_yaw.world_pitch_output.holding);
    assert(!double_yaw.world_output.fire_allowed);
}

#if DOUBLE_YAW_SMALL_USE_CURRENT_MODE
/* 单刚体、理想电流环、无摩擦或总线延迟。用于前馈 A/B，不能替代带载实测。 */
static double follow(float hz, float ka, double *rms)
{
    init();
    double_yaw.world_selected = true;
    WorldYawConfig cfg = double_yaw_world_config;
    cfg.j_yaw = ka;
    const float w = 6.283185307f * hz, amplitude = 0.09f;
    const float dt = double_yaw.dt;
    float angle = 0, rate = 0;
    double si = 0, co = 0, error2 = 0;
    for (unsigned i = 0; i < 6000; ++i) {
        const float t = i * dt, sample = (i - i % 5) * dt;
        const WorldYawInput input = {
            .now_ms = 2*i, .received_ms = 2*(i-i%5), .frame = i/5, .dt = dt,
            .angle = amplitude*cosf(w*sample), .rate = -amplitude*w*sinf(w*sample),
            .accel = -amplitude*w*w*cosf(w*sample),
            .joint_angle = angle, .joint_rate = rate, .command_valid = true, .feedback_valid = true,
            .pose = {.joint_jacobian=1, .yaw=angle, .yaw_rate=rate}
        };
        const float old_i = double_yaw.world.speed_pid.Iout;
        WorldYawStep(&double_yaw.world, &cfg, &input, &double_yaw.world_output);
        assert(double_yaw.world_output.valid);
        GuardWorldYawIntegral(old_i);
        double_yaw.encoder_angle = angle;
        GimbalConsole();
        assert(isfinite(double_yaw.output) && fabsf(double_yaw.output) <= cfg.voltage_max);
        if (i >= 1000) {
            const double e = angle - amplitude*cosf(w*t);
            error2 += e*e;
            si += angle*sinf(w*t);
            co += angle*cosf(w*t);
        }
        rate += double_yaw.output * (3.0f/16384.0f) * 0.741f / 0.0412074f * dt;
        angle += rate * dt;
    }
    *rms = sqrt(error2/5000.0)*57.29578;
    const double lag = 1000.0*atan2(si,co)/w;
    printf("%.0f Hz Ka=%.0f lag=%.2f ms RMS=%.3f deg amplitude ratio=%.3f\n",
           hz, ka, lag, *rms, 2*hypot(si,co)/(5000*amplitude));
    return lag;
}
#endif

int main(void)
{
#if DOUBLE_YAW_SMALL_USE_CURRENT_MODE
    for (int hz = 1; hz <= 3; ++hz) {
        double base_rms, new_rms;
        double base_lag = follow(hz, 5, &base_rms);
        double new_lag = follow(hz, double_yaw_world_config.j_yaw, &new_rms);
        assert(new_lag > 0 && new_lag < base_lag && new_rms < base_rms);
    }
#else
    assert(double_yaw_world_config.j_yaw == 5.0f);
#endif
    bounds(1); bounds(-1);
    init();
    double_yaw.pc.command.pitch = 0.003f;
    frame(); frame(); frame();
    assert(fabsf(double_yaw.world_pitch_output.rate_cmd - 0.036f) < 1e-6f);
    RunWorldPitchCommand(0.003f, 0, 0, true, false);
    assert(double_yaw.world_pitch_output.rate_cmd == 0);
    assert(PitchTorqueStep(0.66f, -0.88f, 0.002f) == 0);
    assert(PitchTorqueStep(-0.66f, 0.88f, 0.002f) == 0);
    assert(PitchTorqueStep(-0.66f, 0, 0.002f) == 0);
    assert(fabsf(PitchTorqueStep(0, -0.88f, 0.002f) + 0.02f) < 1e-6f);
    init();
    frame(); frame(); frame();
    double_yaw.world.speed_pid.Iout = 1;
    double_yaw.world_output.voltage = 900;
    GuardWorldYawIntegral(0.9f);
    assert(double_yaw.world.speed_pid.Iout == 0.9f);
    GuardWorldYawIntegral(1);
    assert(double_yaw.world.speed_pid.Iout == 0.9f);
    double_yaw.world_output.voltage = 400;
    GuardWorldYawIntegral(0.8f);
    assert(double_yaw.world.speed_pid.Iout == 0.9f);
    double_yaw.pc.command.pitch_acc = INFINITY;
    double_yaw.pc.command.yaw_acc = NAN;
    frame();
    assert(!double_yaw.world_output.valid && !double_yaw.world_pitch_output.valid);
    puts("PASS vision bounds, extrapolation, stale hold, fine pitch, reversal, anti-windup, invalid data");
}
