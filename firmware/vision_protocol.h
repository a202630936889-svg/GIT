#ifndef ROBOMINI_VISION_PROTOCOL_H
#define ROBOMINI_VISION_PROTOCOL_H
/* Proposed wire protocol V1. Little-endian IEEE754 float32.
 * Transport helpers only; integrate interlocks and watchdog in MCU firmware.
 * Header: A5 5A 01 type len_lo len_hi seq_lo seq_hi; payload; CRC_lo CRC_hi.
 * CRC covers bytes [2,8+payload_len). Total bytes=payload_len+10.
 */
#include <stdint.h>
#include <stddef.h>
#pragma pack(push,1)
typedef struct {
  uint8_t mode; /* 0 idle, 1 aim, 2 one shot (new sequence only) */
  float yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc;
} VisionCommandV1; /* 25 bytes */
typedef struct {
  uint8_t mode; /* 0 idle/interlock, 1 auto permitted */
  float qw,qx,qy,qz,yaw,yaw_vel,pitch,pitch_vel,bullet_speed;
  uint16_t bullet_count;
} GimbalFeedbackV1; /* 39 bytes */
#pragma pack(pop)
static inline uint16_t vision_crc16(const uint8_t *p,size_t n) {
  uint16_t crc=0xffff;
  while(n--) {crc^=*p++;for(unsigned j=0;j<8;j++)crc=(crc>>1)^((crc&1)?0xa001:0);}
  return crc;
}
/* MCU requirements:
 * - Reject incorrect version/type/length/CRC, NaN/Inf and out-of-range goals.
 * - Use memcpy for unaligned float fields; convert explicitly on big endian.
 * - Accept forward sequence deltas 1..32767 (uint16 wrap), ignore duplicates.
 * - After MCU boot/disconnect, require idle handshake before arming motion.
 * - Clear fire on link timeout <=150ms, mode0, local manual mode or E-stop.
 * - Process mode2 once per sequence; enforce independent <=3Hz rate limit.
 * - Clamp mechanical limits; retain physical E-stop independent of the PC.
 * - Never interpret a CRC-valid frame as permission to bypass local interlocks.
 */
#endif
