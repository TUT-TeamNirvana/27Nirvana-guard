/* 独立单元测试：验证 CAN_receive.c 的 DJI 索引边界、开机未见帧离线保护、
 * 以及 DJI/DM/LK 反馈读取关中断原子快照保护。 */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hardware.h"
#include "struct_typedef.h"

/* 屏蔽不相关任务/板级宏，直接编译真实 CAN_receive.c 与真实 motor.h */
#define SUP_CAP_ENABLE 0
#define GIMBAL_YAW_DOUBLE_ENABLE 0
#define MOTOR_TEST_MODE 0
#define MOTOR_TEST_DM_J4310_NATIVE_SPEED 99
#define GIMBAL_TYPE 0
#define GIMBAL_DOUBLE_YAW 99
#define ROBOT_BOARD_ROLE 1
#define BOARD_ROLE_GIMBAL 2
#define __CONTROL_LINK_RC 0
#define CL_RC_CAN 1
#define __SELF_BOARD_ID 1

#define CAN_CMD_LINGZU_H
#define LINGZU_NUM 127U
#define LINGZU_POSITION_LIMIT 12.57f
#define LINGZU_FEEDBACK_SPEED_LIMIT 50.0f
#define LINGZU_TORQUE_LIMIT 6.0f

#define DUAL_YAW_CAN_H
#define BSP_CAN_H
#define CAN_TYPEDEF_H
#define ROBOT_PARAM_H
#define GIMBAL_YAW_DOUBLE_H
#define MOVE_TEST_H
#define USB_DEBUG_H
#define SUPCAP_H
#define REMOTE_CONTROL_H
#define PID_H

typedef CAN_HandleTypeDef hcan_t;
CAN_HandleTypeDef hcan1, hcan2;

typedef struct { float kp; } pid_type_def;
typedef struct { uint8_t dummy; } SupCapMeasure_s;
typedef struct {
    struct { int16_t ch[5]; char s[2]; } rc;
    struct { int16_t x, y, z; uint8_t press_l, press_r; } mouse;
    struct { uint16_t v; } key;
} RC_ctrl_t;

typedef struct {
    struct {
        union {
            struct { uint8_t offline; } packed;
            struct { uint8_t data[8]; } raw;
        } rc;
        RC_ctrl_t rc_unpacked;
    } rc_data;
    struct {
        union {
            struct { uint8_t data[8]; } raw;
        } gimbal;
    } gimbal_data;
} CanBoardCommunicate_t;

#define CAN_STD_ID_PACK_BASE 0x400U
#define CAN_STD_ID_ANY_BASE  0x600U
#define TYPE_ID_OFFSET       6U
#define TARGET_ID_OFFSET     3U
#define CAN_STD_ID_Test      0U
#define CAN_STD_ID_Rc        1U
#define CAN_STD_ID_Gimbal    2U

static uint32_t mock_tick = 0U;
static uint32_t irq_disable_count = 0U;
static uint32_t irq_restore_count = 0U;

uint32_t HAL_GetTick(void) { return mock_tick; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) { ++irq_disable_count; }
void __set_PRIMASK(uint32_t mask) { (void)mask; ++irq_restore_count; }

static bool BoardLinkHandleRx(uint16_t std_id, const uint8_t data[8])
{
    (void)std_id;
    (void)data;
    return false;
}
static bool RC_DataValid(const RC_ctrl_t *rc) { (void)rc; return true; }
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    const float span = x_max - x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + x_min;
}

static CAN_RxHeaderTypeDef pending_hdr;
static uint8_t pending_data[8];
static bool pending_valid = false;

HAL_StatusTypeDef HAL_CAN_GetRxMessage(
    CAN_HandleTypeDef *hcan, uint32_t fifo, CAN_RxHeaderTypeDef *hdr, uint8_t *data)
{
    (void)hcan;
    (void)fifo;
    if (!pending_valid) return HAL_ERROR;
    *hdr = pending_hdr;
    memcpy(data, pending_data, 8U);
    pending_valid = false;
    return HAL_OK;
}

#include "motor.h"
#include "CAN_receive.c"

static void InjectStdFrame(CAN_HandleTypeDef *bus, uint32_t std_id, const uint8_t data[8])
{
    pending_hdr = (CAN_RxHeaderTypeDef){
        .StdId = std_id,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = 8U,
    };
    memcpy(pending_data, data, 8U);
    pending_valid = true;
    HAL_CAN_RxFifo0MsgPendingCallback(bus);
}

int main(void)
{
    /* 1. DJI 索引边界：i=10 有效，i=11 不越界而是回落到 &CAN1_DJI_MEASURE[1]。 */
    assert(GetDjiMotorMeasurePoint(1, 10) == &CAN1_DJI_MEASURE[10]);
    assert(GetDjiMotorMeasurePoint(2, 10) == &CAN2_DJI_MEASURE[10]);
    assert(GetDjiMotorMeasurePoint(1, 11) == &CAN1_DJI_MEASURE[1]);
    assert(GetDjiMotorMeasurePoint(2, 11) == &CAN1_DJI_MEASURE[1]);

    /* 2. 开机 0..5ms 内（< MOTOR_STABLE_RUNNING_TIME=10ms），未收到反馈的电机必须报 offline。 */
    mock_tick = 5U;
    Motor_s m_dji = {.id = 1, .can = 1, .type = DJI_M3508};
    Motor_s m_6020 = {.id = 1, .can = 1, .type = DJI_M6020};
    Motor_s m_dm = {.id = 1, .can = 2, .type = DM_4310};
    Motor_s m_lk = {.id = 1, .can = 1, .type = MF_9025};
    Motor_s m_lz = {.id = 1, .can = 1, .type = LINGZU_MOTOR};

    GetMotorMeasure(&m_dji);
    GetMotorMeasure(&m_6020);
    GetMotorMeasure(&m_dm);
    GetMotorMeasure(&m_lk);
    GetMotorMeasure(&m_lz);
    assert(m_dji.offline == true);
    assert(m_6020.offline == true);
    assert(m_dm.offline == true);
    assert(m_lk.offline == true);
    assert(m_lz.offline == true);

    /* 3. 收到合法 CAN 帧后应转为 online，并验证读取过程经过了关中断原子快照。 */
    const uint8_t dji_frame[8] = {0x10, 0x00, 0x00, 0x64, 0x01, 0x00, 35, 0}; /* ecd=4096, rpm=100, curr=256 */
    InjectStdFrame(&hcan1, DJI_M1_ID, dji_frame);
    const uint32_t before_dis = irq_disable_count;
    const uint32_t before_res = irq_restore_count;
    GetMotorMeasure(&m_dji);
    assert(irq_disable_count == before_dis + 1U);
    assert(irq_restore_count == before_res + 1U);
    assert(m_dji.offline == false);
    assert(m_dji.fdb.ecd == 4096U);
    assert(fabsf(m_dji.fdb.pos) < 1e-4f);

    /* DM4310 帧 */
    const uint8_t dm_frame[8] = {0x11, 0x80, 0x00, 0x80, 0x08, 0x00, 40, 42};
    InjectStdFrame(&hcan2, DM_M1_ID, dm_frame);
    GetMotorMeasure(&m_dm);
    assert(m_dm.offline == false);
    assert(m_dm.fdb.state == 1U);

    /* 4. 超过 MOTOR_STABLE_RUNNING_TIME (10ms) 后应重新判为 offline。 */
    mock_tick = 5U + MOTOR_STABLE_RUNNING_TIME + 1U;
    GetMotorMeasure(&m_dji);
    GetMotorMeasure(&m_dm);
    assert(m_dji.offline == true);
    assert(m_dm.offline == true);

    /* 5. 非法 ID (id=0 或 GM6020 id=8 -> idx=11) 不越界且判为 offline。 */
    Motor_s m_bad_id = {.id = 0, .can = 1, .type = DJI_M3508};
    Motor_s m_bad_6020 = {.id = 8, .can = 1, .type = DJI_M6020};
    GetMotorMeasure(&m_bad_id);
    GetMotorMeasure(&m_bad_6020);
    assert(m_bad_id.offline == true);
    assert(m_bad_6020.offline == true);

    puts("test_can_receive_safety: PASS");
    return 0;
}
