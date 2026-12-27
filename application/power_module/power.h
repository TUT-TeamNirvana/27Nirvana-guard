#ifndef APPLICATION_POWER_MODULE_POWER_H
#define APPLICATION_POWER_MODULE_POWER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define POWER_MOTOR_COUNT 4U

#define POWER_M3508_REDUCTION_RATIO_DEFAULT      19.2f
#define POWER_M3508_TORQUE_CONSTANT_DEFAULT      0.30f  /* 已含 19.2:1 减速箱的 M3508 输出轴转矩常数 (N·m/A) */
#define POWER_M3508_CURRENT_AMP_MAX_DEFAULT      20.0f
#define POWER_M3508_CURRENT_COMMAND_MAX_DEFAULT  16384

#ifndef POWER_ENERGY_CAP_SURVIVAL_RAW
/* 0x051 cap_energy raw value: at/below this point no extra cap power is allowed (~23.5%). */
#define POWER_ENERGY_CAP_SURVIVAL_RAW 60U
#endif
#ifndef POWER_ENERGY_CAP_FULL_RAW
/* High-energy target which leaves headroom for regenerative energy (~90%). */
#define POWER_ENERGY_CAP_FULL_RAW 230U
#endif
#ifndef POWER_ENERGY_MAX_CAP_DISCHARGE_W
/* Maximum power added above the referee/base chassis power limit. */
#define POWER_ENERGY_MAX_CAP_DISCHARGE_W 200.0f
#endif
#ifndef POWER_ENERGY_BUFFER_BOOST_MAX_W
/* Extra power allowed from referee energy buffer when supercap is unavailable. */
#define POWER_ENERGY_BUFFER_BOOST_MAX_W 40.0f
#endif
#ifndef POWER_ENERGY_BUFFER_HARD_GUARD_J
/* Hard anti-HP-loss guard: below/at this buffer, clamp power <= base * guard_coeff. */
#define POWER_ENERGY_BUFFER_HARD_GUARD_J 20.0f
#endif
#ifndef POWER_ENERGY_BUFFER_SOFT_GUARD_J
/* Soft guard start: linearly taper extra power between HARD_GUARD and SOFT_GUARD. */
#define POWER_ENERGY_BUFFER_SOFT_GUARD_J 40.0f
#endif
#ifndef POWER_ENERGY_BUFFER_GUARD_COEFF
#define POWER_ENERGY_BUFFER_GUARD_COEFF 0.85f
#endif
#ifndef POWER_ENERGY_CAP_PRECHARGE_ENTER_RAW
/* 0x051 cap_energy <= 64 (~25%) 进入预充保护，限制底盘功率给超电留出稳定充电电流。 */
#define POWER_ENERGY_CAP_PRECHARGE_ENTER_RAW 64U
#endif
#ifndef POWER_ENERGY_CAP_PRECHARGE_EXIT_RAW
/* 0x051 cap_energy >= 115 (~45%) 解除预充保护，恢复满额超电放电（迟滞防反复横跳）。 */
#define POWER_ENERGY_CAP_PRECHARGE_EXIT_RAW 115U
#endif
#ifndef POWER_ENERGY_CAP_PRECHARGE_COEFF
/* 预充保护期底盘功率上限系数（100 W 裁判时限 65 W，至少留 35 W 给超电充电）。 */
#define POWER_ENERGY_CAP_PRECHARGE_COEFF 0.65f
#endif
#ifndef POWER_ENERGY_CAP_BOOST_EXIT_RAW
/* 0x051 cap_energy < 77 (约 30%) 时自动退出超电爆发并进入蓄能挡。 */
#define POWER_ENERGY_CAP_BOOST_EXIT_RAW 77U
#endif
#ifndef POWER_ENERGY_CAP_RECHARGE_ENTER_RAW
/* 蓄能挡进入阈值：cap_energy < 77 (<= 76, 约 29.8% < 30%) 进入蓄能快充。 */
#define POWER_ENERGY_CAP_RECHARGE_ENTER_RAW 77U
#endif
#ifndef POWER_ENERGY_CAP_RECHARGE_EXIT_RAW
/* 蓄能挡退出阈值：cap_energy > 178 (>= 179, 约 70.2% > 70%) 退出蓄能回到普通挡。 */
#define POWER_ENERGY_CAP_RECHARGE_EXIT_RAW 178U
#endif
#ifndef POWER_ENERGY_CAP_RECHARGE_COEFF
/* 蓄能挡底盘功率上限系数（100 W 裁判时限 65 W，至少留 35 W 给超电快充）。 */
#define POWER_ENERGY_CAP_RECHARGE_COEFF 0.65f
#endif

typedef enum
{
    POWER_TIER_RECHARGE = 0U, /* 蓄能挡：<30% 进、>70% 出，底盘限功 65% 快充 */
    POWER_TIER_NORMAL   = 1U, /* 普通挡：吃满 100% 裁判功率上限 */
    POWER_TIER_BOOST    = 2U  /* 爆发挡：裁判上限 + 超电放电（300 W） */
} PowerEnergyTier_e;

/* 在线 RLS 辨识门控与物理夹紧参数。 */
#ifndef POWER_RLS_INIT_DELTA
#define POWER_RLS_INIT_DELTA 1.0e-5f
#endif
#ifndef POWER_RLS_LAMBDA
#define POWER_RLS_LAMBDA 0.9999f
#endif
#ifndef POWER_RLS_K1_MIN
#define POWER_RLS_K1_MIN 0.05f
#endif
#ifndef POWER_RLS_K1_MAX
#define POWER_RLS_K1_MAX 0.80f
#endif
#ifndef POWER_RLS_K2_MIN
#define POWER_RLS_K2_MIN 0.30f
#endif
#ifndef POWER_RLS_K2_MAX
#define POWER_RLS_K2_MAX 3.00f
#endif
#ifndef POWER_RLS_MIN_MEASURED_POWER_W
#define POWER_RLS_MIN_MEASURED_POWER_W 15.0f
#endif
#ifndef POWER_RLS_MAX_POWER_STEP_W
#define POWER_RLS_MAX_POWER_STEP_W 15.0f
#endif
#ifndef POWER_RLS_MIN_LOSS_W
#define POWER_RLS_MIN_LOSS_W 0.0f
#endif
#ifndef POWER_RLS_MAX_LOSS_W
#define POWER_RLS_MAX_LOSS_W 150.0f
#endif

typedef struct
{
    /* P = tau*w + k1*abs(w) + k2*tau^2 + p0/4. */
    float k1;
    float k2;
    float p0;
    float power_limit_w;
    float reduction_ratio;
    float torque_constant_nm_per_a;
    float motor_current_max_a;
    int16_t current_command_max;
    /* Current-command units per motor-rpm error. */
    float speed_kp[POWER_MOTOR_COUNT];
    float error_proportional_threshold_rad_s;
    float error_full_threshold_rad_s;
} PowerControllerConfig;

typedef struct
{
    float target_rpm[POWER_MOTOR_COUNT];
    float speed_rpm[POWER_MOTOR_COUNT];
    int16_t current_command[POWER_MOTOR_COUNT];
} PowerControllerInput;

typedef struct
{
    int16_t current_command[POWER_MOTOR_COUNT];
    float motor_power_w[POWER_MOTOR_COUNT];
    float power_before_w;
    float power_after_w;
    float target_scale;
    float scaled_target_rpm[POWER_MOTOR_COUNT];
    float quadratic_a;
    float quadratic_b;
    float quadratic_c;
    float discriminant;
    float motor_quadratic_a[POWER_MOTOR_COUNT];
    float motor_quadratic_b[POWER_MOTOR_COUNT];
    float motor_quadratic_c[POWER_MOTOR_COUNT];
    float motor_discriminant[POWER_MOTOR_COUNT];
    float command_power_w[POWER_MOTOR_COUNT];
    float allocated_power_w[POWER_MOTOR_COUNT];
    float power_weight[POWER_MOTOR_COUNT];
    float error_confidence;
    float allocatable_power_w;
    uint8_t limited;
    uint8_t feasible;
} PowerControllerOutput;

typedef struct
{
    float referee_power_limit_w;
    float requested_power_w;
    float power_upper_limit_w;
    float full_max_power_w;
    float base_max_power_w;
    float final_power_limit_w;
    float energy_feedback;
    float measured_chassis_power_w;
    float base_pd_output_w;
    float full_pd_output_w;
    uint16_t referee_energy_buffer;
    uint16_t cap_reported_power_limit_w;
    uint8_t cap_energy;
    uint8_t cap_status_flags;
    uint8_t cap_feedback_valid;
    uint8_t referee_feedback_valid;
    uint8_t using_cap_energy;
    uint8_t boost_enabled;
    uint8_t cap_precharge_guard;
    uint8_t power_tier; /* PowerEnergyTier_e: 0=蓄能, 1=普通, 2=爆发 */
    float rls_k1;
    float rls_k2;
    uint32_t rls_update_count;
} PowerEnergyStatus;

typedef float (*PowerPidCalculateFn)(
    void *context, size_t motor_index, float feedback_rpm, float scaled_target_rpm);

void PowerControllerConfigDefault(PowerControllerConfig *config);
float PowerRpmToOutputRadPerSec(const PowerControllerConfig *config, float motor_rpm);
float PowerCurrentCommandToTorque(const PowerControllerConfig *config, int16_t current_command);
float PowerComputeSingleMotor(
    const PowerControllerConfig *config, int16_t current_command, float motor_rpm);
float PowerComputeTotal(
    const PowerControllerConfig *config,
    const int16_t current_command[POWER_MOTOR_COUNT],
    const float motor_rpm[POWER_MOTOR_COUNT]);
void PowerControllerApply(
    const PowerControllerConfig *config,
    const PowerControllerInput *input,
    PowerPidCalculateFn pid_calculate,
    void *pid_context,
    PowerControllerOutput *output);

typedef struct
{
    float lambda;
    float covariance[2][2];
    float parameter[2];
} PowerRls;

void PowerRlsInit(PowerRls *rls, float delta, float lambda, float k1, float k2);
void PowerRlsReset(PowerRls *rls, float delta, float k1, float k2);
void PowerRlsUpdate(PowerRls *rls, const float sample[2], float measured_loss_w);
uint8_t PowerRlsTryUpdate(
    PowerRls *rls,
    PowerControllerConfig *config,
    const int16_t feedback_current[POWER_MOTOR_COUNT],
    const float feedback_rpm[POWER_MOTOR_COUNT],
    float measured_power_w,
    uint8_t has_previous_power,
    float previous_measured_power_w,
    uint8_t feedback_valid);

/* Anti-HP-loss referee energy buffer guard (applies with or without supercap). */
float PowerEnergyApplyBufferGuard(
    float requested_limit_w,
    float base_power_w,
    uint16_t energy_buffer_j,
    uint8_t referee_valid);

/* Hysteresis precharge/low-energy guard for supercap: limits chassis power while charging. */
uint8_t PowerEnergyUpdatePrechargeGuard(
    uint8_t *guard_active,
    uint8_t *ever_ready,
    uint8_t cap_energy,
    uint8_t cap_valid);

/* Three-tier recharge hysteresis state machine: enter <30% (<77), exit >70% (>178). */
uint8_t PowerEnergyUpdateRechargeTier(
    uint8_t *recharge_active,
    uint8_t cap_energy,
    uint8_t cap_valid);

/* Project adapter. Called after ChassisConsole() and before ChassisSendCmd(). */
void ChassisPowerLimit(void);
const PowerControllerOutput *PowerLimitGetDebug(void);
const PowerEnergyStatus *PowerEnergyGetDebug(void);
/* Enabled by default. Disable to request referee/base power except when draining a full cap. */
void PowerEnergySetBoostEnabled(uint8_t enabled);

#ifdef __cplusplus
}
#endif

#endif
