/* Pitch LOCKED 40ms/1000ms 死锁修复与限频故障清除单元测试（独立新建，不动既有测试与主干）。
 * 覆盖：
 *   1. 运行中触发 CAN Bus-Off 或瞬时故障进 LOCKED 后，即使每 40ms 持续发送停机保活帧，
 *      只要总线/故障恢复，满 1000ms 锁定等待 + 300ms 中位保持即可自动解锁重新使能到 RUNNING；
 *   2. 上电/运行中带 fault=0x10 时，限频 1000ms 发送 clear_fault=1（最多 3 次）：
 *      若第 2 次清除成功则顺利使能并清零尝试计数；若 3 次后仍报真硬件故障则永久保持 LOCKED 安全失能。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "hardware.h"
#include "../../application/robot_cmd/CAN_cmd_lingzu.c"

static CAN_Regs regs1, regs2;
CAN_HandleTypeDef hcan1 = {&regs1}, hcan2 = {&regs2};
static uint32_t tick = 1000U;
static unsigned enable_frames, stop_no_clear_frames, stop_clear_frames, gain_frames;
static float last_kp, drive_position;
static uint8_t drive_mode;
static bool simulate_drive, drive_enabled;
static uint8_t clear_on_attempt = 0U;

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
int SEGGER_RTT_printf(unsigned channel, const char *format, ...)
{
    (void)channel;
    (void)format;
    return 0;
}

void MotorInit(Motor_s *m, uint8_t id, uint8_t can, MotorType_e type,
               int8_t direction, float ratio, uint16_t mode)
{
    memset(m, 0, sizeof(*m));
    m->id = id;
    m->can = can;
    m->type = type;
    m->direction = direction;
    m->reduction_ratio = ratio;
    m->mode = mode;
    m->offline = true;
}

static uint8_t sim_drive_faults = 0U;

static void EmitFeedback(void)
{
    const uint16_t angle = pack_u16(drive_position, LINGZU_POSITION_MIN, LINGZU_POSITION_MAX);
    const uint8_t data[8] = {(uint8_t)(angle >> 8), (uint8_t)angle, 0x80U, 0U};
    LingzuPitchReceive(&hcan1, (2U << 24) |
        ((uint32_t)(drive_enabled ? RUN_MODE : RESET_MODE) << 22) |
        ((uint32_t)(sim_drive_faults & 0x3FU) << 16) |
        ((uint32_t)GIMBAL_DIRECT_PITCH_ID << 8) | LINGZU_MASTER_ID, data);
}

HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *p)
{
    const uint32_t type = p->tx_header.ExtId >> 24;
    if (type == 4U) {
        drive_enabled = false;
        if (p->tx_data[0] == 1U) {
            stop_clear_frames++;
            if (clear_on_attempt > 0U && stop_clear_frames >= clear_on_attempt) {
                sim_drive_faults = 0U;
            }
        } else {
            stop_no_clear_frames++;
        }
    }
    if (type == 18U && p->tx_data[0] == 5U) drive_mode = p->tx_data[4];
    if (type == 3U) { enable_frames++; drive_enabled = true; }
    if (type == 1U) {
        const uint16_t kp = ((uint16_t)p->tx_data[4] << 8) | p->tx_data[5];
        last_kp = (float)kp * ((LINGZU_KP_MAX - LINGZU_KP_MIN) / 65535.0f) + LINGZU_KP_MIN;
        if (kp != 0U) {
            gain_frames++;
            drive_position = GIMBAL_EL05_PITCH_ZERO_RAD;
        }
    }
    if (simulate_drive && (type == 1U || type == 3U || type == 4U)) EmitFeedback();
    return HAL_OK;
}

static void StepMs(uint32_t dt_ms)
{
    tick += dt_ms;
    if (simulate_drive) EmitFeedback();
    LingzuPitchStep(true, true, 0);
}

static void TestTransientBusOffUnlocksDespite40msStop(void)
{
    tick = 1000U;
    regs1.ESR = 0U;
    sim_drive_faults = 0U;
    clear_on_attempt = 0U;
    enable_frames = stop_no_clear_frames = stop_clear_frames = gain_frames = 0U;
    last_kp = 0.0f;
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD;
    simulate_drive = true;

    LingzuPitchInit();
    LingzuPitchSetLinkOnline(true);
    for (unsigned i = 0; i < 100U && gain_frames == 0U; ++i) StepMs(10U);
    assert(state == RUNNING && gain_frames > 0U);

    /* 瞬时 CAN Bus-Off 打入 LOCKED */
    regs1.ESR = CAN_ESR_BOFF;
    StepMs(2U);
    assert(state == LOCKED && last_kp == 0.0f);

    /* 总线恢复，但每 40ms 不断发停机帧；满 1000ms 前必须仍保持 LOCKED */
    regs1.ESR = 0U;
    const unsigned no_clear_before = stop_no_clear_frames;
    for (unsigned i = 0; i < 90U; ++i) StepMs(10U); /* +900ms < 1000ms */
    assert(stop_no_clear_frames > no_clear_before + 15U);
    assert(state == LOCKED);

    /* 跨过 1000ms 锁定等待 + 300ms 中位保持，必须解锁并重新跑到 RUNNING */
    const unsigned gains_before = gain_frames;
    for (unsigned i = 0; i < 150U && gain_frames == gains_before; ++i) StepMs(10U);
    assert(state == RUNNING && gain_frames > gains_before);
    printf("PASS transient Bus-Off LOCKED recovery: stop_frames=%u, recovered to RUNNING\n",
           stop_no_clear_frames - no_clear_before);
}

static void TestRateLimitedFaultClearAndPermanentLock(void)
{
    /* 场景 A：上电带 fault=0x10，第 2 次限频清错（约 1s 间隔）清掉后顺利使能 */
    tick = 5000U;
    regs1.ESR = 0U;
    sim_drive_faults = 0x10U;
    clear_on_attempt = 2U;
    enable_frames = stop_no_clear_frames = stop_clear_frames = gain_frames = 0U;
    last_kp = 0.0f;
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD;
    simulate_drive = true;

    LingzuPitchInit();
    LingzuPitchSetLinkOnline(true);
    for (unsigned i = 0; i < 300U && gain_frames == 0U; ++i) StepMs(10U);
    assert(state == RUNNING && gain_frames > 0U);
    assert(stop_clear_frames >= 2U && fault_clear_attempts == 0U);

    /* 场景 B：运行中遭遇真硬件故障（永不清除），LOCKED 后最多尝试 3 次清错（间隔>=1s）然后彻底静默锁定 */
    sim_drive_faults = 0x10U;
    clear_on_attempt = 0U;
    StepMs(2U);
    assert(state == LOCKED && last_kp == 0.0f);

    const unsigned clear_at_lock = stop_clear_frames;
    /* 前 900ms 内不得发送清错帧 */
    for (unsigned i = 0; i < 90U; ++i) StepMs(10U);
    assert(stop_clear_frames == clear_at_lock);

    /* 再跑 5s：最多发送 FAULT_CLEAR_MAX_ATTEMPTS(3) 次清错，且始终保持 LOCKED，kp=0 */
    for (unsigned i = 0; i < 500U; ++i) {
        StepMs(10U);
        assert(state == LOCKED && last_kp == 0.0f);
    }
    assert(stop_clear_frames - clear_at_lock == FAULT_CLEAR_MAX_ATTEMPTS);
    printf("PASS fault=0x10 limited clear & permanent LOCKED safety (attempts=%u)\n",
           stop_clear_frames - clear_at_lock);
}

int main(void)
{
    TestTransientBusOffUnlocksDespite40msStop();
    TestRateLimitedFaultClearAndPermanentLock();
    puts("ALL PITCH LOCKED RECOVERY TESTS PASSED");
    return 0;
}
