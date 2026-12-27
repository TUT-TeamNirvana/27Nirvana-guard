#include "dc1_protocol.h"

/* 保留编译单元供 CMakeLists.txt 统一注册；实现位于 dc1_protocol.h 的 static inline，
 * 以便独立宿主测试（如 test_nv1_rx.c）在不改动既有脚本的前提下直接复用。 */
typedef int dc1_protocol_tu_anchor_t;
