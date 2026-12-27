/* 独立单元测试：超电预充/低电量迟滞保护状态机验证。
 * 编译运行：
 *   gcc -std=c11 -O2 -Wall -Wextra -Werror -DPOWER_MODULE_STANDALONE \
 *       -Iapplication/power_module tests/control/test_chassis_power_precharge_guard.c \
 *       application/power_module/power.c -lm -o build/host-control/power-precharge-guard.exe
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "power.h"

int main(void)
{
    uint8_t guard = 0U;
    uint8_t ever_ready = 0U;

    /* 1. 刚上电低电量 (10% -> e=25 < 115)：进入预充保护 */
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 25U, 1U) == 1U);
    assert(guard == 1U && ever_ready == 0U);

    /* 2. 充到中间区间 (35% -> e=90，仍在 115 以下)：保持预充保护 */
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 90U, 1U) == 1U);
    assert(guard == 1U && ever_ready == 0U);

    /* 3. 充到 >= 45% (e=115)：解除预充保护并置 ever_ready=1 */
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 115U, 1U) == 0U);
    assert(guard == 0U && ever_ready == 1U);

    /* 4. 迟滞区验证：正常使用掉到 35% (e=90 > 64)，不误触发保护 */
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 90U, 1U) == 0U);
    assert(guard == 0U);

    /* 5. 跌破 25% (e=64)：重新进入预充保护 */
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 64U, 1U) == 1U);
    assert(guard == 1U);

    /* 6. 回充到 35% (e=90 < 115)：保持保护直到充过 45%，防反复横跳 */
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 90U, 1U) == 1U);
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 115U, 1U) == 0U);

    /* 7. 超电掉线/故障：立即退出预充保护（交给纯裁判+缓冲逻辑），且重连低电时会重新预充 */
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 10U, 0U) == 0U);
    assert(guard == 0U && ever_ready == 0U);
    assert(PowerEnergyUpdatePrechargeGuard(&guard, &ever_ready, 80U, 1U) == 1U);

    /* 8. 校验系数：100 W 裁判下预充限额为 65 W */
    assert(fabsf(100.0f * POWER_ENERGY_CAP_PRECHARGE_COEFF - 65.0f) < 1e-3f);

    printf("PASS power precharge guard: enter=%u (~25%%), exit=%u (~45%%), coeff=%.2f\n",
           (unsigned)POWER_ENERGY_CAP_PRECHARGE_ENTER_RAW,
           (unsigned)POWER_ENERGY_CAP_PRECHARGE_EXIT_RAW,
           POWER_ENERGY_CAP_PRECHARGE_COEFF);
    return 0;
}
