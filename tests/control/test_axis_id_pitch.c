#define GIMBAL_ID_RTT 1
#define main gravity_main
#include "test_pitch_imu_gravity.c"
#undef main
int main(void)
{
    motor.direction = GIMBAL_DIRECT_PITCH_DIRECTION;
    home_reached = true;
    tick = 123;
    state = RUNNING;
    motor.id = GIMBAL_DIRECT_PITCH_ID;
    motor.can = GIMBAL_DIRECT_PITCH_CAN;
    motor.type = GIMBAL_DIRECT_PITCH_MOTOR_TYPE;
    expect_torque(0, 0);
    const uint32_t id = (2U<<24) | (RUN_MODE<<22) | (GIMBAL_DIRECT_PITCH_ID<<8) | LINGZU_MASTER_ID;
    const uint8_t bytes[8] = {0,0,0x81,2,0xab,0xcd,0,0};
    CAN_HandleTypeDef *bus = GIMBAL_DIRECT_PITCH_CAN==1 ? &hcan1 : &hcan2;
    LingzuPitchReceive(bus,id,bytes);
    PitchIdSample r=LingzuPitchReadId();
    assert(r.valid && r.rx_ms==tick && r.velocity_raw==0x8102 && r.torque_raw==0xabcd);
    LingzuPitchReceive(bus,id | (1U<<16),bytes);
    assert(!LingzuPitchReadId().valid);
    puts("PASS EL05 ID feedback");
    return 0;
}
