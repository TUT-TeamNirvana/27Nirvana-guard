#include "sp_vision_protocol.h"
#include "CRC8_CRC16.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void BuildRxFrame(uint8_t out[SP_VISION_RX_BYTES], uint8_t mode,
                         float yaw, float yaw_vel, float yaw_acc,
                         float pitch, float pitch_vel, float pitch_acc)
{
    const float vals[6] = {yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc};
    memset(out, 0, SP_VISION_RX_BYTES);
    out[0] = 'S';
    out[1] = 'P';
    out[2] = mode;
    for (size_t i = 0; i < 6U; ++i) {
        uint32_t bits;
        memcpy(&bits, &vals[i], sizeof(bits));
        out[3U + i * 4U + 0U] = (uint8_t)bits;
        out[3U + i * 4U + 1U] = (uint8_t)(bits >> 8);
        out[3U + i * 4U + 2U] = (uint8_t)(bits >> 16);
        out[3U + i * 4U + 3U] = (uint8_t)(bits >> 24);
    }
    append_CRC16_check_sum(out, SP_VISION_RX_BYTES);
}

static const uint8_t state_frame[SP_VISION_TX_BYTES] = {
    0x53,0x50,0x01,0x00,0x00,0x80,0x3f,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x80,0x3e,0x00,0x00,0x00,
    0x00,0xcd,0xcc,0xcc,0xbd,0x00,0x00,0x00,0x00,0x00,0x00,0xc0,0x41,
    0x01,0x00,0x0b,0x31,
};

int main(void)
{
    uint8_t stop_frame[SP_VISION_RX_BYTES];
    uint8_t aim_frame[SP_VISION_RX_BYTES];
    uint8_t fire_frame[SP_VISION_RX_BYTES];
    uint8_t mode3_frame[SP_VISION_RX_BYTES];
    BuildRxFrame(stop_frame, SP_VISION_IDLE, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    BuildRxFrame(aim_frame, SP_VISION_AIM, 0.10f, 0.20f, 0.30f, -0.05f, 0.0f, 0.0f);
    BuildRxFrame(fire_frame, SP_VISION_AIM_FIRE, 0.15f, -0.10f, 0.0f, -0.02f, 0.0f, 0.0f);
    BuildRxFrame(mode3_frame, 3U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

    SpVisionParser parser;
    SpVisionParserInit(&parser);
    const uint8_t noise[] = {0x00, 'S', 0x00, 0x7f};
    SpVisionParserFeed(&parser, noise, sizeof(noise), 10U);
    SpVisionParserFeed(&parser, aim_frame, 9U, 20U);
    SpVisionParserFeed(&parser, aim_frame + 9U, sizeof(aim_frame) - 9U, 20U);
    SpVisionCommand command;
    assert(SpVisionCommandRead(&parser, 20U, &command));
    assert(command.mode == SP_VISION_AIM);
    assert(fabsf(command.yaw - 0.10f) < 1e-6f);
    assert(fabsf(command.pitch + 0.05f) < 1e-6f);
    assert(fabsf(command.yaw_vel - 0.20f) < 1e-6f);
    assert(fabsf(command.yaw_acc - 0.30f) < 1e-6f);
    assert(!SpVisionCommandRead(&parser, 220U, &command));

    SpVisionParserFeed(&parser, fire_frame, sizeof(fire_frame), 221U);
    assert(SpVisionCommandRead(&parser, 221U, &command));
    assert(command.mode == SP_VISION_AIM_FIRE);
    SpVisionParserFeed(&parser, stop_frame, sizeof(stop_frame), 222U);
    assert(SpVisionCommandRead(&parser, 222U, &command));
    assert(command.mode == SP_VISION_IDLE);

    uint8_t corrupt[SP_VISION_RX_BYTES];
    memcpy(corrupt, aim_frame, sizeof(corrupt));
    corrupt[8] ^= 0x80U;
    const uint32_t accepted = parser.command_count;
    SpVisionParserFeed(&parser, corrupt, sizeof(corrupt), 223U);
    assert(parser.command_count == accepted);
    assert(parser.crc_errors != 0U);

    /* 已废弃的 mode=3 必须被拒收并计入 invalid_frames。 */
    SpVisionParserFeed(&parser, mode3_frame, sizeof(mode3_frame), 223U);
    assert(parser.command_count == accepted && parser.invalid_frames == 1U);

    /* NaN/Inf 字段必须被拒收。 */
    uint8_t invalid[SP_VISION_RX_BYTES];
    memcpy(invalid, aim_frame, sizeof(invalid));
    const float nan_value = NAN;
    memcpy(invalid + 11, &nan_value, sizeof(nan_value));
    append_CRC16_check_sum(invalid, sizeof(invalid));
    SpVisionParserFeed(&parser, invalid, sizeof(invalid), 224U);
    assert(parser.command_count == accepted && parser.invalid_frames == 2U);
    const float inf_value = INFINITY;
    memcpy(invalid + 11, &inf_value, sizeof(inf_value));
    append_CRC16_check_sum(invalid, sizeof(invalid));
    SpVisionParserFeed(&parser, invalid, sizeof(invalid), 225U);
    assert(parser.command_count == accepted && parser.invalid_frames == 3U);

    uint8_t joined[2 * SP_VISION_RX_BYTES];
    memcpy(joined, stop_frame, SP_VISION_RX_BYTES);
    memcpy(joined + SP_VISION_RX_BYTES, aim_frame, SP_VISION_RX_BYTES);
    SpVisionParserFeed(&parser, joined, sizeof(joined), 226U);
    assert(parser.command_count == accepted + 2U && parser.command.mode == SP_VISION_AIM);

    const SpGimbalState state = {
        .mode = SP_VISION_AIM,
        .q = {1.0f, 0.0f, 0.0f, 0.0f},
        .yaw = 0.25f,
        .pitch = -0.10f,
        .bullet_speed = 24.0f,
        .bullet_count = 1U,
    };
    uint8_t encoded[SP_VISION_TX_BYTES];
    assert(SpVisionEncodeState(&state, encoded));
    assert(memcmp(encoded, state_frame, sizeof(encoded)) == 0);
    puts("PASS sp_vision_25: 29B RX, 43B TX, split/noise/CRC/watchdog/mode3-reject");
    return 0;
}
