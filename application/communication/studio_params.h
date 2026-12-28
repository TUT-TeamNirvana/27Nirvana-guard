#ifndef STUDIO_PARAMS_H
#define STUDIO_PARAMS_H

/* 真实运行中控制参数快照（仅由 studio_rtt.c 只读采集；
 * 写入接口仅在独立整定目标定义 RM_RTT_TUNING_ONLINE 时存在）。 */
typedef struct {
    float small_yaw_man_ang_kp;
    float small_yaw_man_ang_kd;
    float small_yaw_man_vel_kp;
    float small_yaw_man_vel_ki;
    float small_yaw_wld_ang_kp;
    float small_yaw_wld_vel_kp;
    float small_yaw_wld_vel_ki;
    float small_yaw_wld_j;
    float pitch_wld_ang_kp;
    float pitch_wld_j;
    float pitch_mit_kp;
    float pitch_mit_kd;
    float pitch_grav_cos;
    float pitch_grav_sin;
    float big_yaw_ang_kp;
    float big_yaw_vel_kd;
    float big_yaw_vel_kp;
    float big_yaw_vel_ki;
    float big_yaw_vel_ff;
} GimbalPidSnapshot_t;

void StudioReadGimbalPids(GimbalPidSnapshot_t *out);

#ifdef RM_RTT_TUNING_ONLINE
void TuningApplyGimbalPids(const GimbalPidSnapshot_t *in);
void TuningApplyShootPids(float fric_kp, float fric_ki, float trig_kp, float trig_ki);
#endif

#endif /* STUDIO_PARAMS_H */
