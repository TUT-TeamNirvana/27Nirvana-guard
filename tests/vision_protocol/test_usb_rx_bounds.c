/* 独立单元测试：验证 usb_task.c 中旧底盘 USB 接收解析器 UsbReceiveData()
 * 的边界检查、半包保留、粘包解析、len 重置与异常帧长防越界。 */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "CRC8_CRC16.h"
#include "struct_typedef.h"
#include "attribute_typedef.h"

/* 屏蔽与 UsbReceiveData 无关的外设/任务头文件，仅保留真实 usb_typdef.h 与 usb_task.c。 */
#define BOARD_ROLE_CHASSIS 1
#define BOARD_ROLE_GIMBAL  2
#define ROBOT_BOARD_ROLE   BOARD_ROLE_CHASSIS
#define PC_LINK_ENABLE     0
#define __DEVELOP          0
#define MOTOR_TEST_MODE    0
#define MOTOR_TEST_DM_J4310_NATIVE_SPEED 99
#define GIMBAL_POSITION_HOLD_TEST_ENABLE 0
#define PITCH_LIMIT_TEST_ENABLE          0
#define CHASSIS_TYPE 0
#define GIMBAL_TYPE  0
#define SHOOT_TYPE   0
#define MECHANICAL_ARM_TYPE 0
#define IMU_NAME "imu"
#define CHASSIS_FDB_SPEED_NAME "chassis"
#define ROBOT_CMD_DATA_NAME "robot_cmd"
#define USB_OFFLINE_NAME "usb_offline"
#define VIRTUAL_RC_NAME "virtual_rc"

#define PC_USB_LINK_H
#define PITCH_TEST_H
#define __CMSIS_OS_H
#define __DATA_EXCHANGE_H
#define DEVELOP_TASK_H
#define MACRO_TYPEDEF_H
#define MOVE_TEST_H
#define ROBOT_PARAM_H
#define SUPCAP_TEST_H
#define USB_DEBUG_H
#define __USB_DEVICE__H__
#define __USBD_CDC_IF_H__
#define __USBD_CONF__H__
#define USB_H
#define GIMBAL_H
#define IMU_H
#define REMOTE_CONTROL_H

typedef struct {
    struct { int16_t ch[5]; char s[2]; } __packed__ rc;
    struct { int16_t x; int16_t y; int16_t z; uint8_t press_l; uint8_t press_r; } __packed__ mouse;
    struct { uint16_t v; } __packed__ key;
} __packed__ RC_ctrl_t;

#include "usb_typdef.h"

typedef struct { float yaw, pitch, roll, yaw_vel, pitch_vel, roll_vel; } Imu_t;
typedef struct { float vx, vy, wz; } ChassisSpeedVector_t;
typedef struct { uint8_t game_type : 4, game_progress : 4; uint16_t stage_remain_time; uint64_t SyncTimeStamp; } game_status_t;
typedef struct { uint16_t ally_1_robot_HP, ally_2_robot_HP, ally_3_robot_HP, ally_4_robot_HP, reserved, ally_7_robot_HP, ally_outpost_HP, ally_base_HP; } game_robot_HP_t;
typedef struct { uint32_t event_data; } event_data_t;
typedef struct { uint8_t level, offending_robot_id, count; } referee_warning_t;
typedef struct {
    uint8_t robot_id, robot_level;
    uint16_t current_HP, maximum_HP, shooter_barrel_cooling_value, shooter_barrel_heat_limit, chassis_power_limit;
    uint8_t power_management_gimbal_output : 1, power_management_chassis_output : 1, power_management_shooter_output : 1;
} robot_status_t;
typedef struct { float x, y, angle; } robot_pos_t;
typedef struct { uint8_t recovery_buff; uint16_t cooling_buff; uint8_t defence_buff, vulnerability_buff; uint16_t attack_buff; uint8_t remaining_energy; } buff_t;
typedef struct { uint8_t armor_id : 4, HP_deduction_reason : 4; } hurt_data_t;
typedef struct { uint8_t bullet_type, shooter_number, launching_frequency; float initial_speed; } shoot_data_t;
typedef struct { uint16_t projectile_allowance_17mm, projectile_allowance_42mm, remaining_gold_coin, projectile_allowance_fortress; } projectile_allowance_t;
typedef struct { uint32_t rfid_status; uint8_t rfid_status_2; } rfid_status_t;
typedef struct { float hero_x, hero_y, engineer_x, engineer_y, standard_3_x, standard_3_y, standard_4_x, standard_4_y, reserved1, reserved2; } ground_robot_position_t;

typedef struct {
    struct { float vx, vy, wz; } speed_vector;
    struct { float yaw, pitch, roll, leg_length; } chassis;
    struct { float yaw, pitch; } gimbal;
    struct { uint8_t fire, fric_on; } shoot;
    struct { bool tracking; } tracking;
} RobotCmdData_t;

enum { AX_X = 0, AX_Y = 1, AX_Z = 2, AX_ROLL = 0, AX_PITCH = 1, AX_YAW = 2 };

static game_status_t game_status;
static game_robot_HP_t game_robot_HP;
static event_data_t field_event;
static referee_warning_t referee_warning;
static robot_status_t robot_status;
static robot_pos_t robot_pos;
static buff_t buff;
static hurt_data_t hurt_data;
static shoot_data_t shoot_data;
static projectile_allowance_t projectile_allowance;
static rfid_status_t rfid_status;
static ground_robot_position_t ground_robot_position;

static uint32_t mock_tick = 100U;
static uint32_t HAL_GetTick(void) { return mock_tick; }
static void MX_USB_DEVICE_Init(void) {}
static void vTaskDelay(uint32_t ms) { (void)ms; }
static const void *Subscribe(const char *name) { (void)name; return NULL; }
static uint8_t Publish(void *addr, const char *name) { (void)addr; (void)name; return 1U; }
static float GetImuAngle(uint8_t a) { (void)a; return 0.0f; }
static float GetImuVelocity(uint8_t a) { (void)a; return 0.0f; }
static float CmdGimbalJointState(uint8_t a) { (void)a; return 0.0f; }
static uint8_t USB_Transmit(uint8_t *buf, uint16_t len) { (void)buf; (void)len; return 0; }

/* 模拟 USB_Receive 分片喂入队列 */
static uint8_t feed_chunk[256];
static uint32_t feed_len = 0U;
static uint32_t last_requested_len = 0U;

static int8_t USB_Receive(uint8_t *buf, uint32_t *len)
{
    last_requested_len = *len;
    uint32_t n = feed_len < *len ? feed_len : *len;
    if (n > 0U) {
        memcpy(buf, feed_chunk, n);
    }
    *len = n;
    feed_len = 0U;
    return 0;
}

#include "usb_task.c"

static void BuildRobotCmdFrame(ReceiveDataRobotCmd_s *out, uint32_t ts, float vx, float vy)
{
    memset(out, 0, sizeof(*out));
    out->frame_header.sof = RECEIVE_SOF;
    out->frame_header.len = (uint8_t)(sizeof(ReceiveDataRobotCmd_s) - 6U);
    out->frame_header.id = ROBOT_CMD_DATA_RECEIVE_ID;
    append_CRC8_check_sum((uint8_t *)&out->frame_header, sizeof(out->frame_header));
    out->time_stamp = ts;
    out->data.speed_vector.vx = vx;
    out->data.speed_vector.vy = vy;
    append_CRC16_check_sum((uint8_t *)out, sizeof(*out));
}

static void FeedAndStep(const uint8_t *data, size_t len)
{
    assert(len <= sizeof(feed_chunk));
    if (len > 0U) memcpy(feed_chunk, data, len);
    feed_len = (uint32_t)len;
    UsbReceiveData();
}

int main(void)
{
    ReceiveDataRobotCmd_s pkt1, pkt2, pkt3;
    BuildRobotCmdFrame(&pkt1, 10U, 1.25f, -0.5f);
    BuildRobotCmdFrame(&pkt2, 20U, 2.50f, 0.75f);
    BuildRobotCmdFrame(&pkt3, 30U, -1.00f, 0.25f);

    /* 1. 先喂入 0 字节，验证静态 len 不会被锁死为 0；随后完整包可正常解析。 */
    FeedAndStep(NULL, 0U);
    assert(last_requested_len == USB_RECEIVE_LEN);
    FeedAndStep((const uint8_t *)&pkt1, sizeof(pkt1));
    assert(last_requested_len == USB_RECEIVE_LEN);
    assert(RECEIVE_ROBOT_CMD_DATA.time_stamp == 10U);
    assert(fabsf(RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vx - 1.25f) < 1e-6f);
    assert(LATEST_RX_TIMESTAMP == 10U);

    /* 2. 半包拆分测试（在载荷中间拆成两半）：首包保留在尾部，次包拼齐并解析。 */
    const size_t split_mid = 12U;
    FeedAndStep((const uint8_t *)&pkt2, split_mid);
    assert(RECEIVE_ROBOT_CMD_DATA.time_stamp == 10U); /* 尚未成帧 */
    FeedAndStep(((const uint8_t *)&pkt2) + split_mid, sizeof(pkt2) - split_mid);
    assert(RECEIVE_ROBOT_CMD_DATA.time_stamp == 20U);
    assert(fabsf(RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vx - 2.50f) < 1e-6f);

    /* 3. 半包拆分在 4 字节帧头内部（仅 2 字节 + 剩余字节）。 */
    FeedAndStep((const uint8_t *)&pkt3, 2U);
    assert(RECEIVE_ROBOT_CMD_DATA.time_stamp == 20U);
    FeedAndStep(((const uint8_t *)&pkt3) + 2U, sizeof(pkt3) - 2U);
    assert(RECEIVE_ROBOT_CMD_DATA.time_stamp == 30U);
    assert(fabsf(RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vx - (-1.00f)) < 1e-6f);

    /* 4. 噪声 + 伪造超大 data_len=255 (frame_len=261 > 256) 的合法 CRC8 头 + 紧随其后的合法帧：
     *    不应越界或卡死，紧随的合法帧应正常解出。 */
    uint8_t bad_hdr[4] = {RECEIVE_SOF, 255U, ROBOT_CMD_DATA_RECEIVE_ID, 0U};
    append_CRC8_check_sum(bad_hdr, sizeof(bad_hdr));
    ReceiveDataRobotCmd_s pkt4;
    BuildRobotCmdFrame(&pkt4, 40U, 0.5f, 1.5f);
    uint8_t combined[sizeof(bad_hdr) + sizeof(pkt4)];
    memcpy(combined, bad_hdr, sizeof(bad_hdr));
    memcpy(combined + sizeof(bad_hdr), &pkt4, sizeof(pkt4));
    FeedAndStep(combined, sizeof(combined));
    assert(RECEIVE_ROBOT_CMD_DATA.time_stamp == 40U);
    assert(fabsf(RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vy - 1.5f) < 1e-6f);

    /* 5. 粘包（两个完整帧连发）一次全解析。 */
    ReceiveDataRobotCmd_s pkt5, pkt6;
    BuildRobotCmdFrame(&pkt5, 50U, 0.1f, 0.2f);
    BuildRobotCmdFrame(&pkt6, 60U, 0.3f, 0.4f);
    uint8_t sticky[sizeof(pkt5) + sizeof(pkt6)];
    memcpy(sticky, &pkt5, sizeof(pkt5));
    memcpy(sticky + sizeof(pkt5), &pkt6, sizeof(pkt6));
    FeedAndStep(sticky, sizeof(sticky));
    assert(RECEIVE_ROBOT_CMD_DATA.time_stamp == 60U);
    assert(fabsf(RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vx - 0.3f) < 1e-6f);

    puts("test_usb_rx_bounds: PASS");
    return 0;
}
