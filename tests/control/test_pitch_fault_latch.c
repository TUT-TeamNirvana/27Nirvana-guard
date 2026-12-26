/* Pitch 历史故障码持久锁存单元测试（独立新建，不动既有测试与主干）。
 * 覆盖：
 *   1. 正常遥控失能再使能（Stop(now, NULL)）不会误计故障次数，lf/c 保持 0；
 *   2. 运行中非零关节角出现电机本体故障 fault=0x10 进 LOCKED 并自动清错恢复 RUNNING 后，
 *      replies.faults 已归零，但 last_fault_code(0x10)、fault_trip_count(1)、last_trip_code、
 *      last_fault_pos_mrad、last_fault_ms 仍持久保留；
 *   3. 运行中模拟驱动掉电复位（motor_state 跌回 RESET_MODE，fault=0）触发 rearm_trip_count=1
 *      且 last_trip_code=PITCH_TRIP_FEEDBACK_OR_STOP，同时保留先前锁存的 last_fault_code=0x10；
 *   4. 重新使能后遭遇 CAN_ESR_BOFF，触发 fault_trip_count=2、last_trip_code=PITCH_TRIP_BUS_OFF、
 *      last_fault_esr=CAN_ESR_BOFF，同时保留先前锁存的 last_fault_code=0x10。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hardware.h"
#include "../../application/robot_cmd/CAN_cmd_lingzu.c"

static CAN_Regs regs1, regs2;
CAN_HandleTypeDef hcan1 = {&regs1}, hcan2 = {&regs2};
static uint32_t tick = 1000U;
static unsigned enable_frames, stop_clear_frames, gain_frames;
static float drive_position;
static bool drive_enabled;
static uint8_t sim_drive_faults;
static uint8_t clear_on_attempt;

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
        }
    }
    if (type == 3U) { enable_frames++; drive_enabled = true; }
    if (type == 1U) {
        const uint16_t kp = ((uint16_t)p->tx_data[4] << 8) | p->tx_data[5];
        if (kp != 0U) gain_frames++;
    }
    if (type == 1U || type == 3U || type == 4U) EmitFeedback();
    return HAL_OK;
}

static void StepMs(uint32_t dt_ms, bool online, bool control_allowed)
{
    tick += dt_ms;
    EmitFeedback();
    LingzuPitchStep(online, control_allowed, 0);
}

int main(void)
{
    tick = 1000U;
    regs1.ESR = 0U;
    sim_drive_faults = 0U;
    clear_on_attempt = 0U;
    enable_frames = stop_clear_frames = gain_frames = 0U;
    drive_enabled = false;
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD;

    LingzuPitchInit();
    LingzuPitchSetLinkOnline(true);

    /* Case 1: 上电使能 -> 正常遥控失能 -> 再恢复使能，不得产生故障计数 */
    for (unsigned i = 0; i < 100U && gain_frames == 0U; ++i) StepMs(10U, true, true);
    assert(state == RUNNING && gain_frames > 0U);
    StepMs(10U, false, false);
    assert(state == WAIT_NEUTRAL);
    const unsigned gains_after_disarm = gain_frames;
    for (unsigned i = 0; i < 100U && gain_frames == gains_after_disarm; ++i) StepMs(10U, true, true);
    assert(state == RUNNING && gain_frames > gains_after_disarm);
    assert(fault_trip_count == 0U && rearm_trip_count == 0U);
    assert(last_trip_code == PITCH_TRIP_NONE && last_fault_code == 0U);
    printf("PASS Case 1: normal disarm/rearm does not increment fault counters\n");

    /* Case 2: 非零角度触发 fault=0x10，自动清错恢复到 RUNNING 后历史故障码仍保留 */
    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD + 0.30f;
    StepMs(2U, true, true); /* 更新 pitch_position 到新角度 */
    sim_drive_faults = 0x10U;
    stop_clear_frames = 0U;
    clear_on_attempt = 1U;
    StepMs(2U, true, true);
    assert(state == LOCKED);
    assert(last_fault_code == 0x10U);
    assert(fault_trip_count == 1U && rearm_trip_count == 0U);
    assert(last_trip_code == PITCH_TRIP_MOTOR_FAULT);
    assert(abs((int)last_fault_pos_mrad) >= 250);
    assert(last_fault_ms == tick);

    drive_position = GIMBAL_EL05_PITCH_ZERO_RAD;
    const unsigned gains_before_recover = gain_frames;
    for (unsigned i = 0; i < 300U && gain_frames == gains_before_recover; ++i) StepMs(10U, true, true);
    assert(state == RUNNING && replies.faults == 0U);
    assert(last_fault_code == 0x10U && fault_trip_count == 1U && rearm_trip_count == 0U);
    assert(last_trip_code == PITCH_TRIP_MOTOR_FAULT);
    assert(abs((int)last_fault_pos_mrad) >= 250 && last_fault_ms > 0U);
    printf("PASS Case 2: fault=0x10 cleared & recovered, latched lf=0x%x pos=%d mrad\n",
           (unsigned)last_fault_code, (int)last_fault_pos_mrad);

    /* Case 3: 运行中驱动板突然复位到 RESET_MODE（fault=0），记入 rearm_trip_count 且不冲掉 last_fault_code */
    drive_enabled = false;
    tick += 10U;
    EmitFeedback();
    LingzuPitchStep(true, true, 0);
    assert(state == WAIT_NEUTRAL);
    assert(rearm_trip_count == 1U && fault_trip_count == 1U);
    assert(last_trip_code == PITCH_TRIP_FEEDBACK_OR_STOP);
    assert(last_fault_code == 0x10U);
    printf("PASS Case 3: brownout reset latched rearm=%lu, preserved lf=0x%x\n",
           (unsigned long)rearm_trip_count, (unsigned)last_fault_code);

    /* 重新使能后 Case 4: 注入 CAN_ESR_BOFF */
    const unsigned gains_before_boff = gain_frames;
    for (unsigned i = 0; i < 200U && gain_frames == gains_before_boff; ++i) StepMs(10U, true, true);
    assert(state == RUNNING);
    regs1.ESR = CAN_ESR_BOFF;
    StepMs(2U, true, true);
    assert(state == LOCKED);
    assert(fault_trip_count == 2U && last_trip_code == PITCH_TRIP_BUS_OFF);
    assert(last_fault_esr == CAN_ESR_BOFF && last_fault_code == 0x10U);
    printf("PASS Case 4: CAN Bus-Off latched esr=0x%lx, trip=%lu, preserved lf=0x%x\n",
           (unsigned long)last_fault_esr, (unsigned long)fault_trip_count,
           (unsigned)last_fault_code);

    puts("ALL PITCH FAULT LATCH TESTS PASSED");
    return 0;
}
