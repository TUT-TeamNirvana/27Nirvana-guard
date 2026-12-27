/* 独立单元测试：验证决策裁判摘要 A/B、决策命令、cap_energy_pct、shooter_power_off
 * 在 dual_yaw_can 中的编解码、相位调度与 250ms 超时语义。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "bsp_can.h"
#include "../../application/robot_cmd/dual_yaw_can.c"

CAN_HandleTypeDef hcan2;
static uint32_t now_ms;
static CanCtrlData_s sent[64];
static unsigned sent_count;

uint32_t HAL_GetTick(void) { return now_ms; }
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *packet)
{
    assert(sent_count < sizeof(sent) / sizeof(sent[0]));
    sent[sent_count++] = *packet;
    return HAL_OK;
}

static void CheckCodecs(void)
{
    uint8_t bytes[8];

    BoardChassisReadiness_t r_tx = {
        .flags = CHASSIS_READY_INITIALIZED | CHASSIS_READY_CAP_BOOST_OK,
        .cap_energy_pct = 87U,
        .cap_energy_valid = true,
        .seq = 3U,
    };
    BoardChassisReadiness_t r_rx = {0};
    assert(BoardLinkPackChassisReadiness(&r_tx, bytes));
    assert(BoardLinkUnpackChassisReadiness(bytes, &r_rx));
    assert(r_rx.cap_energy_valid && r_rx.cap_energy_pct == 87U && r_rx.flags == r_tx.flags);

    r_tx.cap_energy_pct = 101U;
    assert(!BoardLinkPackChassisReadiness(&r_tx, bytes));

    BoardRefereeState_t ref_tx = {
        .shooter_heat = 50.0f,
        .shooter_heat_limit = 260.0f,
        .bullet_speed_m_s = 22.5f,
        .team_color = 0U,
        .valid = true,
        .shooter_power_off = true,
    };
    BoardRefereeState_t ref_rx = {0};
    assert(BoardLinkPackRefereeState(&ref_tx, bytes));
    assert(BoardLinkUnpackRefereeState(bytes, &ref_rx));
    assert(ref_rx.valid && ref_rx.shooter_power_off);

    CanRefereePartA_t a_tx = {
        .game_progress = 4U,
        .robot_id = 7U,
        .stage_remain_time = 240U,
        .current_hp = 350U,
        .maximum_hp = 400U,
    };
    CanRefereePartA_t a_rx = {0};
    assert(BoardLinkPackDecisionRefA(&a_tx, bytes));
    assert(BoardLinkUnpackDecisionRefA(bytes, &a_rx));
    assert(memcmp(&a_tx, &a_rx, sizeof(a_tx)) == 0);

    CanRefereePartB_t b_tx = {
        .allowance_17mm = 650U,
        .shooter_heat_margin = 120U,
        .status_bits = DC1_STATUS_SUPPLY_RFID | DC1_STATUS_REFEREE_ONLINE | DC1_STATUS_UNDER_ATTACK,
        .control_degree_self = 400U,
    };
    CanRefereePartB_t b_rx = {0};
    assert(BoardLinkPackDecisionRefB(&b_tx, bytes));
    assert(BoardLinkUnpackDecisionRefB(bytes, &b_rx));
    assert(memcmp(&b_tx, &b_rx, sizeof(b_tx)) == 0);
    b_tx.status_bits |= 0x2000U;
    assert(!BoardLinkPackDecisionRefB(&b_tx, bytes));

    CanDecisionCmd_t c_tx = {
        .chassis_mode = DC1_CHASSIS_SPIN,
        .spin_vel_mrad_s = -12000,
        .decision_state = DC1_STATE_GO_HOME,
    };
    CanDecisionCmd_t c_rx = {0};
    bool valid = false;
    uint8_t seq = 0U;
    assert(BoardLinkPackDecisionCmd(&c_tx, true, 9U, bytes));
    assert(BoardLinkUnpackDecisionCmd(bytes, &c_rx, &valid, &seq));
    assert(valid && seq == 9U && c_rx.chassis_mode == DC1_CHASSIS_SPIN &&
           c_rx.spin_vel_mrad_s == -12000 && c_rx.decision_state == DC1_STATE_GO_HOME);

    /* 校验 DC1_CHASSIS_LOCK 编解码及 DC1 valid==0 时禁止非零 gimbal_mode */
    CanDecisionCmd_t lock_tx = {
        .chassis_mode = DC1_CHASSIS_LOCK,
        .spin_vel_mrad_s = 0,
        .decision_state = DC1_STATE_WAIT_START,
    };
    CanDecisionCmd_t lock_rx = {0};
    assert(BoardLinkPackDecisionCmd(&lock_tx, true, 10U, bytes));
    assert(BoardLinkUnpackDecisionCmd(bytes, &lock_rx, &valid, &seq));
    assert(valid && seq == 10U && lock_rx.chassis_mode == DC1_CHASSIS_LOCK);

    uint8_t dc1_buf[DC1_SIZE];
    Dc1Command bad_dc1 = {
        .valid = 0U,
        .sequence = 1U,
        .chassis_mode = DC1_CHASSIS_LOCK,
        .gimbal_mode = DC1_GIMBAL_PATROL_AIM,
        .cap_boost_req = 0U,
        .decision_state = DC1_STATE_WAIT_START,
        .spin_vel_mrad_s = 0,
    };
    assert(!dc1_encode_frame(&bad_dc1, dc1_buf));
}

static void CheckRoleRxAndTimeout(void)
{
    uint8_t d0[8];
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
    uint8_t d1[8];
    CanRefereePartA_t a = {.game_progress = 4U, .robot_id = 7U, .current_hp = 380U, .maximum_hp = 400U};
    CanRefereePartB_t b = {.allowance_17mm = 700U, .status_bits = DC1_STATUS_REFEREE_ONLINE, .control_degree_self = 0xFFFFU};
    assert(BoardLinkPackDecisionRefA(&a, d0));
    assert(BoardLinkPackDecisionRefB(&b, d1));
    const uint16_t base = 0x400U | (DUAL_YAW_STATE_TYPE << 6) | (BOARD_SELF_ID << 3);
    now_ms = 100U;
    assert(BoardLinkHandleRx((uint16_t)(base | DUAL_YAW_STATE_IDX_DECISION_REF_A), d0));
    assert(BoardLinkHandleRx((uint16_t)(base | DUAL_YAW_STATE_IDX_DECISION_REF_B), d1));
    CanRefereePartA_t got_a;
    CanRefereePartB_t got_b;
    assert(BoardLinkGetDecisionReferee(&got_a, &got_b));
    assert(got_a.current_hp == 380U && got_b.allowance_17mm == 700U);
    now_ms = 350U;
    assert(!BoardLinkGetDecisionReferee(&got_a, &got_b));
#else
    CanDecisionCmd_t cmd = {.chassis_mode = DC1_CHASSIS_SPIN, .spin_vel_mrad_s = 9500, .decision_state = DC1_STATE_GO_POST};
    assert(BoardLinkPackDecisionCmd(&cmd, true, 1U, d0));
    const uint16_t base = 0x400U | (DUAL_YAW_COMMAND_TYPE << 6) | (BOARD_SELF_ID << 3);
    now_ms = 100U;
    assert(BoardLinkHandleRx((uint16_t)(base | DUAL_YAW_CMD_IDX_DECISION), d0));
    CanDecisionCmd_t got_cmd;
    assert(BoardLinkGetDecisionCmd(&got_cmd));
    assert(got_cmd.spin_vel_mrad_s == 9500);
    now_ms = 350U;
    assert(!BoardLinkGetDecisionCmd(&got_cmd));
#endif
}

int main(void)
{
    CheckCodecs();
    CheckRoleRxAndTimeout();
    printf("PASS decision board link role %d: codecs, cap_energy, shooter_power_off, 250ms timeout\n",
           ROBOT_BOARD_ROLE);
    return 0;
}
