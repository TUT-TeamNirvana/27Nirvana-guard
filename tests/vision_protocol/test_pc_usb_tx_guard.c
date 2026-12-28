/* 独立单元测试：验证 PcUsbTaskStep() 在 USB CDC 异步发送在途 (TxState != 0) 时
 * 不会覆盖静态 TX 缓冲区 tx，且在空闲后正常发送最新 SP 姿态帧。 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "CRC8_CRC16.h"

#define PC_LINK_ENABLE 1
#define LOGINFO(...) ((void)0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __DMB() ((void)0)
#define DWT_Init() ((void)0)

static uint64_t mock_now_us = 10000ULL;
#define DWT_GetTimeline_us() mock_now_us
#define HAL_GetTick() ((uint32_t)(mock_now_us / 1000ULL))

typedef struct { float q[4]; } IMUAttitude_t;
#define IMU_ReadAttitude(a) ((void)(a), 0)

typedef struct { void *pClassData; int dev_state; } USBD_HandleTypeDef;
typedef struct { uint32_t TxState; } USBD_CDC_HandleTypeDef;
USBD_HandleTypeDef hUsbDeviceFS;
enum { USBD_OK = 0, USBD_BUSY = 1, USBD_STATE_CONFIGURED = 3 };

static const uint8_t *last_tx_ptr = NULL;
static uint16_t last_tx_len = 0U;
static uint32_t tx_call_count = 0U;

static uint8_t MockCdcTransmit(uint8_t *buf, uint16_t len)
{
    USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || cdc == NULL) return 2U;
    if (cdc->TxState != 0U) return USBD_BUSY;
    last_tx_ptr = buf;
    last_tx_len = len;
    ++tx_call_count;
    cdc->TxState = 1U;
    return USBD_OK;
}
#define CDC_Transmit_FS(data, len) MockCdcTransmit((data), (len))

#include "pc_usb_link.c"

static SpGimbalState MakeState(float yaw, uint16_t bullet_count)
{
    SpGimbalState s = {0};
    s.mode = SP_VISION_AIM;
    s.q[0] = 1.0f;
    s.yaw = yaw;
    s.pitch = 0.1f;
    s.bullet_speed = 24.0f;
    s.bullet_count = bullet_count;
    return s;
}

int main(void)
{
    USBD_CDC_HandleTypeDef cdc = {.TxState = 0U};
    hUsbDeviceFS.pClassData = &cdc;
    hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;

    PcUsbInit();

    /* 1. 首次空闲发送：记录在途 tx 缓冲区内容。 */
    SpGimbalState s1 = MakeState(0.25f, 1U);
    PcUsbSetState(&s1);
    mock_now_us = 20000ULL;
    PcUsbTaskStep();
    assert(tx_call_count == 1U);
    assert(last_tx_ptr == tx);
    assert(last_tx_len == SP_VISION_TX_BYTES);
    assert(cdc.TxState == 1U);

    uint8_t in_flight_copy[SP_VISION_TX_BYTES];
    memcpy(in_flight_copy, tx, sizeof(in_flight_copy));
    assert(verify_CRC16_check_sum(in_flight_copy, SP_VISION_TX_BYTES));

    /* 2. USB TX 仍在途 (TxState == 1) 时更新姿态并推进 > 2ms：
     *    必须统计 tx_busy，且不得修改在途缓冲区 tx 的任何字节。 */
    SpGimbalState s2 = MakeState(-1.25f, 99U);
    PcUsbSetState(&s2);
    mock_now_us = 25000ULL;
    PcUsbTaskStep();
    assert(tx_call_count == 1U);
    assert(g_pc_usb_debug.tx_busy == 1U);
    assert(memcmp(tx, in_flight_copy, sizeof(in_flight_copy)) == 0);

    /* 3. 上一帧传输完成后 (TxState == 0)，下一周期应发送最新状态 s2。 */
    cdc.TxState = 0U;
    mock_now_us = 30000ULL;
    PcUsbTaskStep();
    assert(tx_call_count == 2U);
    assert(verify_CRC16_check_sum(tx, SP_VISION_TX_BYTES));
    assert(memcmp(tx, in_flight_copy, sizeof(in_flight_copy)) != 0);

    uint8_t expected_s2[SP_VISION_TX_BYTES];
    assert(SpVisionEncodeState(&s2, expected_s2));
    assert(memcmp(tx, expected_s2, sizeof(expected_s2)) == 0);

    puts("test_pc_usb_tx_guard: PASS");
    return 0;
}
