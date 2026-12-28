#!/bin/zsh
# macOS 主机回归，不连接硬件。
set -eu
cd "${0:A:h}/../.."
flags=(-std=c11 -O2 -Wall -Wextra -Werror -Wno-macro-redefined
       -Itests/control/stubs -Iapplication
       -Iapplication/{chassis,typedef,other,IMU,gimbal,robot_cmd,shoot,app_test,communication}
       -Ibsp/boards -Icomponents/controller -Icomponents/support
       -DROBOT_BOARD_ROLE=1 -Wl,-dead_strip)
exe=$(mktemp "${TMPDIR:-/tmp}/axis-id.XXXXXXXX")
trap 'rm -f "$exe"' EXIT
for t in test_axis_id test_vision_response test_axis_id_pitch test_pitch_imu_gravity \
         test_world_yaw test_world_pitch test_world_pitch_limits; do
    extra=()
    # 复用夹具时原 main 被重命名，C 的 main 默认返回规则不再适用。
    if [[ $t == test_axis_id* ]]; then extra+=(-Wno-return-type); fi
    clang $flags $extra tests/control/$t.c application/gimbal/world_{yaw,pitch}.c \
        components/controller/pid.c application/IMU/imu_heading.c -lm -o "$exe"
    "$exe"
done
"${PYTHON:-python3}" -B tests/control/test_axis_id.py
