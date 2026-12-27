/* 独立单元测试：超电三态挡位状态机（蓄能 <30% 进 / >70% 出、普通、爆发）与 CAN2 标志位打包解包验证。
 * 编译运行：
 *   gcc -std=c11 -O2 -Wall -Wextra -Werror -DPOWER_MODULE_STANDALONE -DROBOT_BOARD_ROLE=1 \
 *       -Itests/control/stubs -Iapplication -Iapplication/robot_cmd -Iapplication/typedef \
 *       -Iapplication/other -Iapplication/power_module \
 *       tests/control/test_cap_three_tier.c application/power_module/power.c \
 *       application/robot_cmd/dual_yaw_can.c -lm -o build/host-control/cap-three-tier.exe
 */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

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

/* 与 double_yaw_control.c 一致的 C 键上升沿锁存 + 三态裁决逻辑 */
static bool UpdateCapBoostFlag(bool current_enabled, bool key_c_pressed,
                               bool *prev_key_c_pressed, bool cap_boost_ok)
{
    const bool rising_edge = key_c_pressed && prev_key_c_pressed != NULL && !(*prev_key_c_pressed);
    if (prev_key_c_pressed != NULL) *prev_key_c_pressed = key_c_pressed;
    if (!cap_boost_ok) return false;
    if (rising_edge) return true;
    return current_enabled;
}

static uint8_t ResolveTier(bool cap_boost_enabled, bool cap_recharge_active)
{
    if (cap_recharge_active) return POWER_TIER_RECHARGE;
    if (cap_boost_enabled) return POWER_TIER_BOOST;
    return POWER_TIER_NORMAL;
}

int main(void)
{
    uint8_t recharge = 0U;
    bool boost = false;
    bool prev_c = false;

    /* 1. 电量充足 (80% -> e=204)：处于普通挡，允许按 C 键进入爆发挡 */
    assert(PowerEnergyUpdateRechargeTier(&recharge, 204U, 1U) == 0U);
    assert(ResolveTier(boost, recharge != 0U) == POWER_TIER_NORMAL);

    boost = UpdateCapBoostFlag(boost, true, &prev_c, recharge == 0U);
    assert(boost == true);
    assert(ResolveTier(boost, recharge != 0U) == POWER_TIER_BOOST);

    /* 松开 C 键仍保持爆发挡 */
    boost = UpdateCapBoostFlag(boost, false, &prev_c, recharge == 0U);
    assert(boost == true);

    /* 2. 边界检查：e=77 (30.2% >= 30%) 还不进入蓄能挡 */
    assert(PowerEnergyUpdateRechargeTier(&recharge, 77U, 1U) == 0U);
    boost = UpdateCapBoostFlag(boost, false, &prev_c, recharge == 0U);
    assert(boost == true);
    assert(ResolveTier(boost, recharge != 0U) == POWER_TIER_BOOST);

    /* 3. 跌破 30% (e=76, 29.8% < 30%)：立即进入蓄能挡，并自动清除爆发标志 */
    assert(PowerEnergyUpdateRechargeTier(&recharge, 76U, 1U) == 1U);
    boost = UpdateCapBoostFlag(boost, false, &prev_c, recharge == 0U);
    assert(boost == false);
    assert(ResolveTier(boost, recharge != 0U) == POWER_TIER_RECHARGE);

    /* 4. 迟滞区检查：回充到 50% (e=128) 与 69.8% (e=178 <= 70%) 仍锁定蓄能挡，按 C 无法开启爆发 */
    assert(PowerEnergyUpdateRechargeTier(&recharge, 128U, 1U) == 1U);
    assert(PowerEnergyUpdateRechargeTier(&recharge, 178U, 1U) == 1U);
    boost = UpdateCapBoostFlag(boost, true, &prev_c, recharge == 0U);
    assert(boost == false);
    assert(ResolveTier(boost, recharge != 0U) == POWER_TIER_RECHARGE);
    boost = UpdateCapBoostFlag(boost, false, &prev_c, recharge == 0U);

    /* 5. 充到 > 70% (e=179, 70.2%)：退出蓄能挡回到普通挡，此时再按 C 才允许重新爆发 */
    assert(PowerEnergyUpdateRechargeTier(&recharge, 179U, 1U) == 0U);
    assert(ResolveTier(boost, recharge != 0U) == POWER_TIER_NORMAL);
    boost = UpdateCapBoostFlag(boost, true, &prev_c, recharge == 0U);
    assert(boost == true);
    assert(ResolveTier(boost, recharge != 0U) == POWER_TIER_BOOST);

    /* 6. 超电掉线兜底：即使电量显示 10%，掉线时不锁死蓄能挡，退回普通挡并关闭爆发 */
    assert(PowerEnergyUpdateRechargeTier(&recharge, 25U, 0U) == 0U);
    boost = UpdateCapBoostFlag(boost, false, &prev_c, false);
    assert(boost == false);
    assert(ResolveTier(boost, recharge != 0U) == POWER_TIER_NORMAL);

    /* 7. CAN2 就绪帧 CHASSIS_READY_CAP_RECHARGE 与 CHASSIS_READY_CAP_BOOST_OK 打包/解包 */
    uint8_t raw[8] = {0};
    BoardChassisReadiness_t tx_r = {
        .flags = CHASSIS_READY_INITIALIZED | CHASSIS_READY_MOTORS_ONLINE |
                 CHASSIS_READY_IMU | CHASSIS_READY_CAP_RECHARGE,
        .seq = 9U
    };
    BoardChassisReadiness_t rx_r = {0};
    assert(BoardLinkPackChassisReadiness(&tx_r, raw));
    assert(BoardLinkUnpackChassisReadiness(raw, &rx_r));
    assert((rx_r.flags & CHASSIS_READY_CAP_RECHARGE) != 0U);
    assert((rx_r.flags & CHASSIS_READY_CAP_BOOST_OK) == 0U);
    assert(rx_r.seq == 9U);

    /* 校验蓄能挡功率上限系数：100 W 裁判下限 65 W */
    assert(fabsf(100.0f * POWER_ENERGY_CAP_RECHARGE_COEFF - 65.0f) < 1e-3f);

    printf("PASS cap three-tier: enter<%u (<30%%), exit>%u (>70%%), recharge=65W, CAN2 OK\n",
           (unsigned)POWER_ENERGY_CAP_RECHARGE_ENTER_RAW,
           (unsigned)POWER_ENERGY_CAP_RECHARGE_EXIT_RAW);
    return 0;
}
