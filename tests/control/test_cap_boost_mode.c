/* 独立单元测试：超电放电加速抽象标志位（C 键锁存 + <=30% 自动退出）与 CAN2 协议标志位编解码验证。
 * 编译运行：
 *   gcc -std=c11 -O2 -Wall -Wextra -Werror -DROBOT_BOARD_ROLE=1 \
 *       -Itests/control/stubs -Iapplication -Iapplication/robot_cmd -Iapplication/typedef \
 *       -Iapplication/other -Iapplication/power_module \
 *       tests/control/test_cap_boost_mode.c application/robot_cmd/dual_yaw_can.c -lm \
 *       -o build/host-control/cap-boost-mode.exe
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bsp_can.h"
#include "dual_yaw_can.h"
#include "power.h"

/* 最小 stub 供 dual_yaw_can.c 链接（仅测纯编解码函数） */
hcan_t hcan1, hcan2;
uint32_t HAL_GetTick(void) { return 1000U; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t mask) { (void)mask; }
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *p) { (void)p; return HAL_OK; }

static bool StepCapBoost(bool cur, bool key_c, bool *prev_c, bool cap_ok)
{
    const bool rising = key_c && !(*prev_c);
    *prev_c = key_c;
    if (!cap_ok) return false;
    if (rising) return true;
    return cur;
}

int main(void)
{
    /* 1. C 键上升沿锁存开启，松开 C 键保持开启 */
    bool prev_c = false;
    bool boost = false;
    boost = StepCapBoost(boost, false, &prev_c, true);
    assert(!boost);
    boost = StepCapBoost(boost, true, &prev_c, true);
    assert(boost);
    boost = StepCapBoost(boost, false, &prev_c, true);
    assert(boost);

    /* 2. 超电释放到 <= 30% (77/255) -> cap_ok 变 false -> 自动退回普通模式 */
    assert(POWER_ENERGY_CAP_BOOST_EXIT_RAW == 77U);
    boost = StepCapBoost(boost, false, &prev_c, false);
    assert(!boost);

    /* 3. 电量 <= 30% 期间按 C 键不允许开启 */
    boost = StepCapBoost(boost, true, &prev_c, false);
    assert(!boost);
    boost = StepCapBoost(boost, false, &prev_c, false);
    assert(!boost);

    /* 4. 充回 > 30% 后再次按 C 键可重新开启 */
    boost = StepCapBoost(boost, true, &prev_c, true);
    assert(boost);

    /* 5. CAN2 编解码验证：CHASSIS_READY_CAP_BOOST_OK (bit3) */
    uint8_t frame[8] = {0};
    BoardChassisReadiness_t r_tx = {
        .flags = CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE |
                 CHASSIS_READY_IMU | CHASSIS_READY_CAP_BOOST_OK,
        .seq = 12U,
    };
    BoardChassisReadiness_t r_rx = {0};
    assert(BoardLinkPackChassisReadiness(&r_tx, frame));
    assert(BoardLinkUnpackChassisReadiness(frame, &r_rx));
    assert(r_rx.flags == r_tx.flags && r_rx.seq == 12U);

    /* 6. CAN2 编解码验证：UPPER_CAP_BOOST_ENABLED (bit5) */
    BoardUpperState_t u_tx = {
        .small_yaw_angle_rad = 0.25f,
        .pitch_angle_rad = -0.10f,
        .bullet_freq_hz = 12.0f,
        .flags = UPPER_STATE_VALID | UPPER_PITCH_ONLINE | UPPER_CAP_BOOST_ENABLED,
        .valid = true,
        .seq = 33U,
    };
    BoardUpperState_t u_rx = {0};
    assert(BoardLinkPackUpperState(&u_tx, frame));
    assert(BoardLinkUnpackUpperState(frame, &u_rx));
    assert((u_rx.flags & UPPER_CAP_BOOST_ENABLED) != 0U);
    assert(u_rx.flags == u_tx.flags && u_rx.seq == 33U);

    printf("PASS cap boost mode: C-latch, <=30%%(%u/255) auto-exit, CAN2 flags OK\n",
           (unsigned)POWER_ENERGY_CAP_BOOST_EXIT_RAW);
    return 0;
}
