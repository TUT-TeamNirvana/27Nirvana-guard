#ifndef RM_DECISION_DC1_H
#define RM_DECISION_DC1_H

/* 纯 C99 同源协议头文件：上位机 ROS 2 决策包、sp_vision_25 与 STM32 下位机共用。
 * 约定：小端序（Little-Endian），显式字节编解码，无未对齐指针强转，无动态内存。
 * 与既有 'S','P' (43B/29B) 及 'N','V',1 (34B) 帧头完全正交。 */

#include <stddef.h>
#include <stdint.h>

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && \
    (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "DC1/DR1 protocol requires little-endian target"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define DC1_DR1_HEAD_0             ((uint8_t)'D')
#define DC1_DR1_HEAD_1             ((uint8_t)'R')
#define DC1_DR1_VERSION            ((uint8_t)1U)

#define DC1_HEAD_0                 ((uint8_t)'D')
#define DC1_HEAD_1                 ((uint8_t)'C')
#define DC1_VERSION                ((uint8_t)1U)

enum {
  DR1_BODY = 24,
  DR1_SIZE = 26,
  DC1_BODY = 14,
  DC1_SIZE = 16
};

#define DC1_SPIN_VEL_MAX_MRAD_S    ((int16_t)12500)
#define DC1_CAP_ENERGY_OFFLINE     ((uint8_t)0xFFU)
#define DC1_CONTROL_DEGREE_UNKNOWN ((uint16_t)0xFFFFU)
#define DC1_TIMEOUT_MS             ((uint32_t)200U)

/* status_bits (uint16_t) 位定义：bit 12..15 保留置 0 */
#define DC1_STATUS_SUPPLY_RFID     ((uint16_t)(1U << 0))
#define DC1_STATUS_HIGHLAND_SELF   ((uint16_t)(1U << 1))
#define DC1_STATUS_CENTER_CTRL     ((uint16_t)(1U << 2))
#define DC1_STATUS_HIGHLAND_ENEMY  ((uint16_t)(1U << 3))
#define DC1_STATUS_TUNNEL_SELF     ((uint16_t)(1U << 4))
#define DC1_STATUS_CHASSIS_POWER   ((uint16_t)(1U << 5))
#define DC1_STATUS_SHOOTER_POWER   ((uint16_t)(1U << 6))
#define DC1_STATUS_UNDER_ATTACK    ((uint16_t)(1U << 7))
#define DC1_STATUS_HURT_ARMOR_SHIFT 8U
#define DC1_STATUS_HURT_ARMOR_MASK ((uint16_t)(0x07U << DC1_STATUS_HURT_ARMOR_SHIFT))
#define DC1_STATUS_REFEREE_ONLINE  ((uint16_t)(1U << 11))
#define DC1_STATUS_RESERVED_MASK   ((uint16_t)0xF000U)

/* 超电三态挡位（与下板 power.h / 上板 double_yaw_control.h 一致） */
typedef enum {
  DC1_POWER_TIER_RECHARGE = 0, /* 蓄能挡（65W） */
  DC1_POWER_TIER_NORMAL   = 1, /* 普通挡（100W） */
  DC1_POWER_TIER_BOOST    = 2  /* 爆发挡（300W） */
} Dc1PowerTier_e;

/* 决策请求底盘模式 */
typedef enum {
  DC1_CHASSIS_LOCK = 0, /* 锁车零速 */
  DC1_CHASSIS_NAV  = 1, /* 正常导航移动 */
  DC1_CHASSIS_SPIN = 2  /* 边走边小陀螺 / 原地小陀螺 */
} Dc1ChassisMode_e;

/* 决策请求云台模式 */
typedef enum {
  DC1_GIMBAL_IDLE        = 0, /* 失能 / 归中 */
  DC1_GIMBAL_PATROL_AIM  = 1  /* 巡逻扫描 + 自瞄接管 */
} Dc1GimbalMode_e;

/* 4 状态决策机枚举 */
typedef enum {
  DC1_STATE_WAIT_START = 0,
  DC1_STATE_GO_POST    = 1,
  DC1_STATE_DEAD       = 2,
  DC1_STATE_GO_HOME    = 3
} Dc1DecisionState_e;

/* 板间 CAN 结构体（与既有 dual_yaw_can.h 帧槽位配合） */
#pragma pack(push, 1)
typedef struct {
  uint8_t  game_progress;       /* 0x0001: 4 = 比赛中 */
  uint8_t  robot_id;            /* 0x0201: 红 7 / 蓝 107 (0 = 未就绪) */
  uint16_t stage_remain_time;   /* 0x0001: 剩余秒数 (0~300) */
  uint16_t current_hp;          /* 0x0201: 当前血量 (0~400) */
  uint16_t maximum_hp;          /* 0x0201: 上限血量 (400) */
} CanRefereePartA_t;

typedef struct {
  uint16_t allowance_17mm;      /* 0x0208: 剩余允许发弹量 (0~750) */
  uint16_t shooter_heat_margin; /* max(0, 热量上限 - 当前热量) */
  uint16_t status_bits;         /* DC1_STATUS_* 位图 */
  uint16_t control_degree_self; /* 己方控制度 (0~600; 未下发填 0xFFFF) */
} CanRefereePartB_t;

typedef struct {
  uint8_t chassis_mode;         /* Dc1ChassisMode_e */
  int16_t spin_vel_mrad_s;      /* 期望小陀螺角速度 (mrad/s) */
  uint8_t decision_state;       /* Dc1DecisionState_e */
} CanDecisionCmd_t;
#pragma pack(pop)

/* 编译期尺寸断言（兼容 C99 与 C++17） */
#ifdef __cplusplus
static_assert(sizeof(CanRefereePartA_t) == 8, "CanRefereePartA_t must be 8 bytes");
static_assert(sizeof(CanRefereePartB_t) == 8, "CanRefereePartB_t must be 8 bytes");
static_assert(sizeof(CanDecisionCmd_t) == 4, "CanDecisionCmd_t must be 4 bytes");
#else
typedef char dc1_assert_ref_a_size_[(sizeof(CanRefereePartA_t) == 8) ? 1 : -1];
typedef char dc1_assert_ref_b_size_[(sizeof(CanRefereePartB_t) == 8) ? 1 : -1];
typedef char dc1_assert_cmd_size_[(sizeof(CanDecisionCmd_t) == 4) ? 1 : -1];
#endif

/* DR1 上行决策状态结构体（上板 -> 上位机，10Hz，26B） */
typedef struct {
  uint8_t  game_progress;
  uint8_t  robot_id;
  uint8_t  power_tier;          /* Dc1PowerTier_e: 0..2 */
  uint8_t  cap_energy_pct;      /* 0..100, 掉线填 0xFF */
  uint32_t timestamp_ms;
  uint16_t stage_remain_time;
  uint16_t current_hp;
  uint16_t maximum_hp;
  uint16_t allowance_17mm;
  uint16_t status_bits;         /* bit 12..15 必须为 0 */
  uint16_t control_degree_self; /* 0..600 或 0xFFFF */
} Dr1Status;

/* DC1 下行决策指令结构体（上位机 -> 上板，20Hz，16B） */
typedef struct {
  uint8_t  valid;               /* 0 = 安全撤控, 1 = 有效 */
  uint32_t sequence;            /* 递增包序号 */
  uint8_t  chassis_mode;        /* Dc1ChassisMode_e: 0..2 */
  uint8_t  gimbal_mode;         /* Dc1GimbalMode_e: 0..1 */
  uint8_t  cap_boost_req;       /* 0 = 普通, 1 = 请求爆发 */
  uint8_t  decision_state;      /* Dc1DecisionState_e: 0..3 */
  int16_t  spin_vel_mrad_s;     /* [-12500, 12500] */
} Dc1Command;

/* 显式小端序读写工具 */
static inline uint16_t dc1_read_u16_le(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline int16_t dc1_read_i16_le(const uint8_t *p) {
  return (int16_t)dc1_read_u16_le(p);
}

static inline uint32_t dc1_read_u32_le(const uint8_t *p) {
  return (uint32_t)p[0] |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

static inline void dc1_write_u16_le(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void dc1_write_i16_le(uint8_t *p, int16_t v) {
  dc1_write_u16_le(p, (uint16_t)v);
}

static inline void dc1_write_u32_le(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
  p[2] = (uint8_t)((v >> 16) & 0xFFU);
  p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

/* RM 标准 CRC16（与 sp_vision_25/tools/crc.cpp 及 CRC8_CRC16.c 完全一致） */
static inline uint16_t dc1_crc16(const uint8_t *data, size_t len) {
  static const uint16_t k_table[256] = {
    0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
    0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
    0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
    0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
    0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
    0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
    0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
    0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
    0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
    0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
    0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
    0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
    0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
    0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
    0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
    0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
    0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
    0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
    0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
    0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
    0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
    0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
    0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
    0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
    0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
    0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
    0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
    0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
    0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
    0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
    0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
    0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78
  };
  uint16_t crc = 0xFFFFU;
  if (data == NULL) return crc;
  for (size_t i = 0; i < len; ++i) {
    crc = (uint16_t)((crc >> 8) ^ k_table[(crc ^ data[i]) & 0x00FFU]);
  }
  return crc;
}

static inline int dr1_encode(const Dr1Status *in, uint8_t out[DR1_BODY]) {
  if (in == NULL || out == NULL) return 0;
  if (in->power_tier > DC1_POWER_TIER_BOOST) return 0;
  if (in->cap_energy_pct > 100U && in->cap_energy_pct != DC1_CAP_ENERGY_OFFLINE) return 0;
  if ((in->status_bits & DC1_STATUS_RESERVED_MASK) != 0U) return 0;

  out[0] = DC1_DR1_HEAD_0;
  out[1] = DC1_DR1_HEAD_1;
  out[2] = DC1_DR1_VERSION;
  out[3] = in->game_progress;
  out[4] = in->robot_id;
  out[5] = in->power_tier;
  out[6] = in->cap_energy_pct;
  out[7] = 0U;
  dc1_write_u32_le(out + 8, in->timestamp_ms);
  dc1_write_u16_le(out + 12, in->stage_remain_time);
  dc1_write_u16_le(out + 14, in->current_hp);
  dc1_write_u16_le(out + 16, in->maximum_hp);
  dc1_write_u16_le(out + 18, in->allowance_17mm);
  dc1_write_u16_le(out + 20, in->status_bits);
  dc1_write_u16_le(out + 22, in->control_degree_self);
  return 1;
}

static inline int dr1_decode(const uint8_t b[DR1_BODY], Dr1Status *out) {
  Dr1Status s;
  if (b == NULL || out == NULL) return 0;
  if (b[0] != DC1_DR1_HEAD_0 || b[1] != DC1_DR1_HEAD_1 || b[2] != DC1_DR1_VERSION) return 0;
  if (b[5] > DC1_POWER_TIER_BOOST) return 0;
  if (b[6] > 100U && b[6] != DC1_CAP_ENERGY_OFFLINE) return 0;
  if (b[7] != 0U) return 0;

  s.game_progress       = b[3];
  s.robot_id            = b[4];
  s.power_tier          = b[5];
  s.cap_energy_pct      = b[6];
  s.timestamp_ms        = dc1_read_u32_le(b + 8);
  s.stage_remain_time   = dc1_read_u16_le(b + 12);
  s.current_hp          = dc1_read_u16_le(b + 14);
  s.maximum_hp          = dc1_read_u16_le(b + 16);
  s.allowance_17mm      = dc1_read_u16_le(b + 18);
  s.status_bits         = dc1_read_u16_le(b + 20);
  s.control_degree_self = dc1_read_u16_le(b + 22);
  if ((s.status_bits & DC1_STATUS_RESERVED_MASK) != 0U) return 0;

  *out = s;
  return 1;
}

static inline int dr1_encode_frame(const Dr1Status *in, uint8_t out[DR1_SIZE]) {
  if (!dr1_encode(in, out)) return 0;
  dc1_write_u16_le(out + DR1_BODY, dc1_crc16(out, DR1_BODY));
  return 1;
}

static inline int dr1_decode_frame(const uint8_t b[DR1_SIZE], Dr1Status *out) {
  if (b == NULL || out == NULL) return 0;
  if (dc1_crc16(b, DR1_BODY) != dc1_read_u16_le(b + DR1_BODY)) return 0;
  return dr1_decode(b, out);
}

static inline int dc1_encode(const Dc1Command *in, uint8_t out[DC1_BODY]) {
  if (in == NULL || out == NULL) return 0;
  if (in->valid > 1U) return 0;
  if (in->chassis_mode > DC1_CHASSIS_SPIN) return 0;
  if (in->gimbal_mode > DC1_GIMBAL_PATROL_AIM) return 0;
  if (in->cap_boost_req > 1U) return 0;
  if (in->decision_state > DC1_STATE_GO_HOME) return 0;
  if (in->spin_vel_mrad_s < -DC1_SPIN_VEL_MAX_MRAD_S ||
      in->spin_vel_mrad_s > DC1_SPIN_VEL_MAX_MRAD_S) return 0;
  if (in->valid == 0U &&
      (in->chassis_mode != 0U || in->gimbal_mode != 0U ||
       in->cap_boost_req != 0U || in->spin_vel_mrad_s != 0)) {
    return 0;
  }

  out[0] = DC1_HEAD_0;
  out[1] = DC1_HEAD_1;
  out[2] = DC1_VERSION;
  out[3] = in->valid;
  dc1_write_u32_le(out + 4, in->sequence);
  out[8] = in->chassis_mode;
  out[9] = in->gimbal_mode;
  out[10] = in->cap_boost_req;
  out[11] = in->decision_state;
  dc1_write_i16_le(out + 12, in->spin_vel_mrad_s);
  return 1;
}

static inline int dc1_decode(const uint8_t b[DC1_BODY], Dc1Command *out) {
  Dc1Command c;
  if (b == NULL || out == NULL) return 0;
  if (b[0] != DC1_HEAD_0 || b[1] != DC1_HEAD_1 || b[2] != DC1_VERSION) return 0;
  if (b[3] > 1U || b[8] > DC1_CHASSIS_SPIN || b[9] > DC1_GIMBAL_PATROL_AIM ||
      b[10] > 1U || b[11] > DC1_STATE_GO_HOME) return 0;

  c.valid           = b[3];
  c.sequence        = dc1_read_u32_le(b + 4);
  c.chassis_mode    = b[8];
  c.gimbal_mode     = b[9];
  c.cap_boost_req   = b[10];
  c.decision_state  = b[11];
  c.spin_vel_mrad_s = dc1_read_i16_le(b + 12);

  if (c.spin_vel_mrad_s < -DC1_SPIN_VEL_MAX_MRAD_S ||
      c.spin_vel_mrad_s > DC1_SPIN_VEL_MAX_MRAD_S) return 0;
  if (c.valid == 0U &&
      (c.chassis_mode != 0U || c.gimbal_mode != 0U ||
       c.cap_boost_req != 0U || c.spin_vel_mrad_s != 0)) {
    return 0;
  }

  *out = c;
  return 1;
}

static inline int dc1_encode_frame(const Dc1Command *in, uint8_t out[DC1_SIZE]) {
  if (!dc1_encode(in, out)) return 0;
  dc1_write_u16_le(out + DC1_BODY, dc1_crc16(out, DC1_BODY));
  return 1;
}

static inline int dc1_decode_frame(const uint8_t b[DC1_SIZE], Dc1Command *out) {
  if (b == NULL || out == NULL) return 0;
  if (dc1_crc16(b, DC1_BODY) != dc1_read_u16_le(b + DC1_BODY)) return 0;
  return dc1_decode(b, out);
}

#ifdef __cplusplus
}  /* extern "C" */
#endif

#endif  /* RM_DECISION_DC1_H */
