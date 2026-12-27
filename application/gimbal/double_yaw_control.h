#ifndef STANDARDROBOTPP_MASTER_DOUBLE_YAW_CONTROL_H
#define STANDARDROBOTPP_MASTER_DOUBLE_YAW_CONTROL_H

/* 双Yaw控制器只负责控制计算；板间协议接口位于dual_yaw_can.h / CAN_communication.h。 */

#include "dual_yaw_can.h"

typedef enum {
    CHASSIS_POWER_TIER_RECHARGE = 0U, /* 蓄能挡：<30% 进、>70% 出，低速省电快充 */
    CHASSIS_POWER_TIER_NORMAL   = 1U, /* 普通挡：100 W 巡航 */
    CHASSIS_POWER_TIER_BOOST    = 2U  /* 爆发挡：300 W 超电放电加速 */
} ChassisPowerTier_e;

bool GimbalReadUpperState(BoardUpperState_t *out);
bool GimbalVisionFireAllowed(void);
void GimbalSetCapBoostEnabled(bool enabled);
bool GimbalCapBoostEnabled(void);
ChassisPowerTier_e GimbalPowerTier(void);

#endif  // STANDARDROBOTPP_MASTER_DOUBLE_YAW_CONTROL_H
