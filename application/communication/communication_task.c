#include "communication_task.h"

#include "CAN_communication.h"
#include "cmsis_os.h"
#include "dual_yaw_can.h"
#include "main.h"
#include "double_yaw_control.h"
#include "bsp_log.h"
#include "bsp_can.h"
#include "robot_param.h"

#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
#include "chassis_omni.h"
#include "power.h"
#include "referee.h"
#else
#include "gimbal.h"
#include "pc_usb_link.h"
#include "shoot_fric_trigger.h"
#endif

// 任务相关时间（2 ms 轮询步进，内部按各帧独立周期与相位错峰发送）
#define BOARD_COMMUNICATION_TASK_INIT_TIME 100U
#define BOARD_COMMUNICATION_TASK_TIME_MS   2U

#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
/* 收集下板（底盘）运行状态与裁判系统热量/弹速快照，写入板间链路发送缓存。 */
static void PublishLowerBoardSnapshots(void)
{
    BoardControlStatus_t value = {0};        /* index = 0: 控制状态（下板 -> 上板，10 ms） */
    RC_ctrl_t rc = {0};
    ChassisStatus_t chassis_status = {0};

    if (RC_ReadSnapshot(&rc)) value.flags |= BOARD_RC_ONLINE;
    value.pitch_channel = rc.rc.ch[RC_CH_RIGHT_VERTICAL];
    if (ChassisReadStatus(&chassis_status)) {
        if (chassis_status.initialized) value.flags |= BOARD_CHASSIS_INITIALIZED;
        if (chassis_status.armed) {
            value.flags |= BOARD_CHASSIS_ARMED;
            value.mode = chassis_status.mode == CHASSIS_SPIN ? BOARD_MODE_SPIN : BOARD_MODE_NORMAL;
        }
    }
    const bool referee_online = !GetRefereeOffline();
    if (referee_online) value.flags |= BOARD_REFEREE_ONLINE;
    if (GetRefereeGimbalPowerAllowed()) value.flags |= BOARD_GIMBAL_POWER_ALLOWED;
    BoardLinkPublishStatus(&value);

    /* index = 2: 裁判系统枪口热量与弹丸初速（下板 -> 上板，20 ms 错峰发送） */
    RefereeShootSnapshot_t referee = {0};
    const bool shoot_data_valid = GetRefereeShootSnapshot(&referee);
    BoardRefereeState_t referee_state = {
        .shooter_heat = (float)referee.heat,
        .shooter_heat_limit = (float)referee.heat_limit,
        .bullet_speed_m_s = referee.bullet_speed_m_s,
        .team_color = referee.team_color,
        .valid = shoot_data_valid,
        .shooter_power_off = referee.shooter_power_off,
    };
    BoardLinkPublishRefereeState(&referee_state);

    /* 决策裁判摘要 A/B（100ms 低频错峰发送，供上板封装 DR1 26B 上行帧）。
     * 裁判离线或未收到 0x0201 时清零快照并置未知控制度，避免发布陈旧血量/RFID 字段。 */
    CanRefereePartA_t ref_a = {0};
    CanRefereePartB_t ref_b = {0};
    if (!GetRefereeDecisionSnapshot(&ref_a, &ref_b)) {
        memset(&ref_a, 0, sizeof(ref_a));
        memset(&ref_b, 0, sizeof(ref_b));
        ref_b.control_degree_self = DC1_CONTROL_DEGREE_UNKNOWN;
    }
    BoardLinkPublishDecisionReferee(&ref_a, &ref_b);

    /* index = 3: 底盘就绪（初始化 + 轮电机编码器在线 + 底盘 IMU 就绪 + 超电可加速标志）。 */
    BoardChassisReadiness_t readiness = {0};
    if (ChassisReadStatus(&chassis_status)) {
        if (chassis_status.initialized) readiness.flags |= CHASSIS_READY_INITIALIZED;
        if (chassis_status.motors_online) readiness.flags |= CHASSIS_READY_MOTORS_ONLINE;
        if (chassis_status.imu_ready) readiness.flags |= CHASSIS_READY_IMU;
    }
    const PowerEnergyStatus *energy = PowerEnergyGetDebug();
    if (energy != NULL && energy->cap_feedback_valid) {
        readiness.cap_energy_valid = true;
        readiness.cap_energy_pct = (uint8_t)(((uint32_t)energy->cap_energy * 100U + 127U) / 255U);
        if (readiness.cap_energy_pct > 100U) readiness.cap_energy_pct = 100U;
        if (energy->power_tier == POWER_TIER_RECHARGE) {
            readiness.flags |= CHASSIS_READY_CAP_RECHARGE;
        } else {
            readiness.flags |= CHASSIS_READY_CAP_BOOST_OK;
        }
    }
    BoardLinkPublishChassisReadiness(&readiness);

    /* 同步上板下发的超电加速使能标志位到下板能量环。 */
    BoardUpperState_t upper = {0};
    const bool upper_valid = BoardLinkGetUpperState(&upper);
    PowerEnergySetBoostEnabled(
        (upper_valid && (upper.flags & UPPER_CAP_BOOST_ENABLED) != 0U) ? 1U : 0U);
}
#else
/* 收集上板（云台+发射机构）状态快照，写入板间链路发送缓存（index = 2，20 ms 错峰发送）。 */
static void PublishUpperBoardSnapshots(void)
{
    BoardUpperState_t state = {0};
    (void)GimbalReadUpperState(&state);
#if (SHOOT_TYPE == SHOOT_FRIC_TRIGGER)
    const Shoot_s *shoot_state = ShootGetState();
    if (shoot_state != NULL) {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        state.bullet_freq_hz = shoot_state->reference.bullet_frequency;
        if (shoot_state->runtime.enabled) state.flags |= UPPER_SHOOT_ENABLED;
        if (shoot_state->runtime.fric_at_speed) state.flags |= UPPER_FRIC_READY;
        __set_PRIMASK(mask);
    }
#endif
    BoardLinkPublishUpperState(&state);

    /* 打包 DR1 26B 决策状态帧交由 USB 任务以 10Hz 穿插上行。 */
    CanRefereePartA_t ref_a = {0};
    CanRefereePartB_t ref_b = {0};
    const bool ref_ok = BoardLinkGetDecisionReferee(&ref_a, &ref_b);
    BoardChassisReadiness_t readiness = {0};
    const bool ready_ok = BoardLinkGetChassisReadiness(&readiness);
    Dr1Status dr1 = {0};
    dr1.game_progress = ref_ok ? ref_a.game_progress : 0U;
    dr1.robot_id = ref_ok ? ref_a.robot_id : 0U;
    dr1.power_tier = (uint8_t)GimbalPowerTier();
    if (dr1.power_tier > DC1_POWER_TIER_BOOST) dr1.power_tier = DC1_POWER_TIER_NORMAL;
    dr1.cap_energy_pct = (ready_ok && readiness.cap_energy_valid)
        ? readiness.cap_energy_pct : DC1_CAP_ENERGY_OFFLINE;
    dr1.timestamp_ms = HAL_GetTick();
    dr1.stage_remain_time = ref_ok ? ref_a.stage_remain_time : 0U;
    dr1.current_hp = ref_ok ? ref_a.current_hp : 0U;
    dr1.maximum_hp = ref_ok ? ref_a.maximum_hp : 0U;
    dr1.allowance_17mm = ref_ok ? ref_b.allowance_17mm : 0U;
    dr1.status_bits = ref_ok ? (uint16_t)(ref_b.status_bits & ~DC1_STATUS_RESERVED_MASK) : 0U;
    dr1.control_degree_self = ref_ok ? ref_b.control_degree_self : DC1_CONTROL_DEGREE_UNKNOWN;
    PcUsbSetDecisionStatus(&dr1);

    /* 将上位机 DC1 指令同步给下板；cap_boost_enabled 由云台任务本地维护，避免跨任务写竞争。 */
    PcUsbSnapshot pc_snap = {0};
    PcUsbRead(&pc_snap);
    CanDecisionCmd_t dcmd = {0};
    if (pc_snap.dc1_valid) {
        dcmd.chassis_mode = pc_snap.dc1.chassis_mode;
        dcmd.spin_vel_mrad_s = pc_snap.dc1.spin_vel_mrad_s;
        dcmd.decision_state = pc_snap.dc1.decision_state;
        BoardLinkPublishDecisionCmd(&dcmd, true);
    } else {
        BoardLinkPublishDecisionCmd(&dcmd, false);
    }
}
#endif

static void LogBoardLink(void)
{
    static uint32_t last_ms;
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_ms) < 1000U) return;
    last_ms = now;
    BoardLinkTxDiagnostics_t tx;
    BoardLinkReadTxDiagnostics(&tx);
#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
    BoardUpperState_t upper = {0};
    const bool upper_valid = BoardLinkGetUpperState(&upper);
    CanDecisionCmd_t dcmd = {0};
    const bool dcmd_valid = BoardLinkGetDecisionCmd(&dcmd);
    LOGINFO("[board] peer=%u tx=%lu busy=%lu err=%lu exp=%lu upper=%u flags=%u freq=%ld yaw=%ld pitch=%ld dc=%u/%u/%u",
        (unsigned)BoardLinkPeerOnline(), (unsigned long)tx.accepted,
        (unsigned long)tx.busy, (unsigned long)tx.errors,
        (unsigned long)can2_tx_expired, (unsigned)upper_valid,
        (unsigned)upper.flags, (long)(upper.bullet_freq_hz * 1000.0f),
        (long)(upper.small_yaw_angle_rad * 1000.0f), (long)(upper.pitch_angle_rad * 1000.0f),
        (unsigned)dcmd_valid, (unsigned)dcmd.chassis_mode, (unsigned)dcmd.decision_state);
#else
    BoardRefereeState_t referee = {0};
    const bool referee_valid = BoardLinkGetRefereeState(&referee);
    LOGINFO("[board] peer=%u tx=%lu busy=%lu err=%lu exp=%lu referee=%u heat=%ld limit=%ld speed=%ld",
        (unsigned)BoardLinkPeerOnline(), (unsigned long)tx.accepted,
        (unsigned long)tx.busy, (unsigned long)tx.errors,
        (unsigned long)can2_tx_expired, (unsigned)referee_valid,
        (long)referee.shooter_heat, (long)referee.shooter_heat_limit,
        (long)(referee.bullet_speed_m_s * 1000.0f));
#endif
}

void board_communication_task(void const * pvParameters)
{
    (void)pvParameters;
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
    bool rc_send_initialized = false;
    uint32_t last_rc_send_ms = 0U;
    uint8_t rc_pending = 0U;
#endif
    vTaskDelay(BOARD_COMMUNICATION_TASK_INIT_TIME);
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        CAN1_ServiceTx();
        CAN2_ServiceTx();
#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
        PublishLowerBoardSnapshots();
#else
        PublishUpperBoardSnapshots();
#endif
        /* 执行双 Yaw 板间协议分频错峰发送，返回本轮已占用的 CAN2 发送邮箱数 */
        const uint8_t tx_used = BoardLinkSendLoop();

#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
        const uint32_t now = HAL_GetTick();
        if (!rc_send_initialized) {
            last_rc_send_ms = now - CHASSIS_BOARD_SEND_PERIOD_MS + DUAL_YAW_RC_PHASE_MS;
            rc_send_initialized = true;
        }
        /* 按剩余预算转发；失败帧下一拍重新读取最新遥控器数据后重试。 */
        if (rc_pending == 0U &&
            (uint32_t)(now - last_rc_send_ms) >= CHASSIS_BOARD_SEND_PERIOD_MS)
            rc_pending = 3U;
        uint8_t budget = DUAL_YAW_MAX_TX_PER_STEP - tx_used;
        for (uint8_t index = 0U; index < 2U && budget > 0U; ++index) {
            if (!(rc_pending & (1U << index))) continue;
            if (CanSendRcDataToBoard(CHASSIS_BOARD_CAN, CHASSIS_PEER_BOARD_ID, index) != HAL_OK)
                break;
            rc_pending &= (uint8_t)~(1U << index);
            budget--;
            if (rc_pending == 0U) last_rc_send_ms = now;
        }
#else
        (void)tx_used;
#endif
        LogBoardLink();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BOARD_COMMUNICATION_TASK_TIME_MS));
    }
}
