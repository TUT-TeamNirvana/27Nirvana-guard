/* 复用现有上板夹具，仅替代 CAN 和 RTT 外设。 */
#define GIMBAL_ID_RTT 1
#include "hardware.h"
#include "motor.h"
const DjiMotorMeasure_t *GetDjiMotorMeasurePoint(uint8_t, uint8_t);
#define main response_main
#include "test_vision_response.c"
#undef main
static DjiMotorMeasure_t sample;
const DjiMotorMeasure_t *GetDjiMotorMeasurePoint(uint8_t bus, uint8_t idx)
{
    assert(bus == DOUBLE_YAW_SMALL_CAN && idx == DOUBLE_YAW_SMALL_ID+3);
    return &sample;
}
PitchIdSample LingzuPitchReadId(void)
{
    return (PitchIdSample){4,4,32768,32769,true};
}
static unsigned count;
unsigned SEGGER_RTT_Write(unsigned ch, const void *data, unsigned n)
{
    assert(ch == 2 && n == strlen(data));
    if (++count == 1) {
        assert(!strcmp(data,"ID1,1,4,4,0,4,4,4,1,1,-17,-18,32768,32769,0,0,0,0,0,0,1000000\n"));
        return 0;
    }
    assert(strstr(data,"ID1,3,12,") == data);
    assert(strstr(data,",0,0,-17,-18,"));
    return n;
}
int main(void)
{
    init();
    assert(double_yaw_world_config.angle_kp==8 && double_yaw_world_config.speed_kp==4600);
    assert(double_yaw_world_config.j_yaw==150 && double_yaw_world_pitch_config.j_pitch==.026f);
    assert(GIMBAL_PITCH_MOTION_KD==5);
    id_ready = double_yaw.world_selected = double_yaw.pitch_imu_cmd_active = true;
    double_yaw.world_output.tracking = double_yaw.world_output.valid = true;
    double_yaw.world_pitch_output.tracking = double_yaw.world_pitch_output.valid = true;
    double_yaw.attitude.q[0] = 1;
    double_yaw.now = double_yaw.attitude.sample_ms = sample.last_fdb_time = 4;
    sample.given_current = -18;
    PublishAxisId(true,-17);
    double_yaw.now=6; PublishAxisId(true,-17);
    double_yaw.now=8; double_yaw.world_pose.pitch=NAN; PublishAxisId(true,-17);
    double_yaw.world_pose.pitch=0;
    double_yaw.world_pitch_output.limited=true;
    double_yaw.now=12; PublishAxisId(false,-17);
    assert(count==2);
    puts("PASS ID1 RTT");
}
