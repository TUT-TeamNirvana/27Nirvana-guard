/* 独立单元测试：底盘裁判缓冲能量防扣血护栏与超电联合功率上限验证。
 * 编译运行：
 *   gcc -std=c11 -O2 -Wall -Wextra -Werror -DPOWER_MODULE_STANDALONE \
 *       -Iapplication/power_module tests/control/test_chassis_power_energy_guard.c \
 *       application/power_module/power.c -lm -o build/host-control/power-energy-guard.exe
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "power.h"

int main(void)
{
    const float base = 100.0f;
    const float safe_floor = base * POWER_ENERGY_BUFFER_GUARD_COEFF; /* 85.0 W */

    /* 1. 缓冲 >= 40 J：全额放行 300 W（100 W 裁判 + 200 W 超电） */
    assert(fabsf(PowerEnergyApplyBufferGuard(300.0f, base, 60U, 1U) - 300.0f) < 1e-3f);
    assert(fabsf(PowerEnergyApplyBufferGuard(300.0f, base, 40U, 1U) - 300.0f) < 1e-3f);

    /* 2. 缓冲 20~40 J：线性平滑收缩，30 J 恰为中点 (85 + 300)/2 = 192.5 W */
    const float mid = PowerEnergyApplyBufferGuard(300.0f, base, 30U, 1U);
    assert(fabsf(mid - (safe_floor + 0.5f * (300.0f - safe_floor))) < 1e-3f);
    const float low = PowerEnergyApplyBufferGuard(300.0f, base, 25U, 1U);
    assert(low > safe_floor && low < mid);

    /* 3. 缓冲 <= 20 J（20 / 10 / 0 J）：硬钳位到 <= 85 W，确保回血不扣血 */
    assert(fabsf(PowerEnergyApplyBufferGuard(300.0f, base, 20U, 1U) - safe_floor) < 1e-3f);
    assert(fabsf(PowerEnergyApplyBufferGuard(300.0f, base, 10U, 1U) - safe_floor) < 1e-3f);
    assert(fabsf(PowerEnergyApplyBufferGuard(300.0f, base, 0U, 1U) - safe_floor) < 1e-3f);

    /* 4. 已低于 safe_floor 的请求不被反向拉高 */
    assert(fabsf(PowerEnergyApplyBufferGuard(60.0f, base, 15U, 1U) - 60.0f) < 1e-3f);

    /* 5. 裁判无效或 NaN/Inf 输入安全降额/拦截 */
    assert(fabsf(PowerEnergyApplyBufferGuard(300.0f, base, 60U, 0U) - safe_floor) < 1e-3f);
    assert(fabsf(PowerEnergyApplyBufferGuard(NAN, base, 60U, 1U) - safe_floor) < 1e-3f);
    assert(fabsf(PowerEnergyApplyBufferGuard(300.0f, NAN, 60U, 1U)) < 1e-6f);

    /* 6. 校验参数边界符合预期：生存电量 60 (~23.5%)、额外放电 200 W */
    assert(POWER_ENERGY_CAP_SURVIVAL_RAW == 60U);
    assert(fabsf(POWER_ENERGY_MAX_CAP_DISCHARGE_W - 200.0f) < 1e-3f);

    printf("PASS power energy guard: buf60=%.1fW, buf30=%.1fW, buf20=%.1fW, buf0=%.1fW\n",
           PowerEnergyApplyBufferGuard(300.0f, base, 60U, 1U),
           mid,
           PowerEnergyApplyBufferGuard(300.0f, base, 20U, 1U),
           PowerEnergyApplyBufferGuard(300.0f, base, 0U, 1U));
    return 0;
}
