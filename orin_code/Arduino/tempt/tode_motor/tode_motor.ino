#include <Arduino.h>

/************* 一键调参（按需改大/改小） *************/
// 下面这些是“32位值”（单位按你的驱动器手册）
// 例：100000 = 0x000186A0 → 高:0x0001, 低:0x86A0
const uint32_t PROFILE_VEL32   = 120000;   // F040 轮廓速度（更大）
const uint32_t MAX_PROFILE_V32 = 180000;   // F03C 最大轮廓速度（≥ PROFILE_VEL32）
const uint32_t ACC_DEC32       = 200000;   // F044/F046 加/减速度（更陡）
const int32_t  TARGET_STEP     = 5000000; // 每次位移步长更大
const uint16_t FRAME_GAP_MS    = 50;        // 帧间延时（可再减）
/*****************************************************/

/* -------- CRC16(Modbus) ---------- */
uint16_t Modbus_CRC16(const uint8_t *buf, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else              crc >>= 1;
    }
  }
  return crc;
}
void appendCRC(uint8_t *frame, uint8_t lenNoCRC) {
  uint16_t crc = Modbus_CRC16(frame, lenNoCRC);
  frame[lenNoCRC]   = crc & 0xFF;           // CRC Lo
  frame[lenNoCRC+1] = (crc >> 8) & 0xFF;    // CRC Hi
}
static inline void putU16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = v & 0xFF; }
static inline void putU32_hi_lo(uint8_t *pHi, uint8_t *pLo, uint32_t v) {
  putU16(pHi, (uint16_t)(v >> 16));
  putU16(pLo, (uint16_t)(v & 0xFFFF));
}

/* 目标位置（F02F，2寄存器） */
void sendTargetPosition(int32_t pos) {
  uint16_t hi = (uint16_t)((pos >> 16) & 0xFFFF);
  uint16_t lo = (uint16_t)( pos        & 0xFFFF);
  uint8_t frame[13] = {0x01,0x10,0xF0,0x2F,0x00,0x02,0x04, 0,0, 0,0, 0,0}; // +CRC
  putU16(&frame[7], hi);
  putU16(&frame[9], lo);
  appendCRC(frame, 11);
  Serial.write(frame, 13);
}

/* -------- 全局目标位置（正负来回） ---------- */
int32_t targetPos = 0;
int8_t  direction = +1;

void setup() {
  // 如需 8E1：Serial.begin(115200, SERIAL_8E1);
  Serial.begin(115200);
  delay(300);

  // 1) 失能 F002=0x0006
  { uint8_t f[] = {0x01,0x06,0xF0,0x02,0x00,0x06}; appendCRC(f,6); Serial.write(f,8); }
  delay(FRAME_GAP_MS);

  // 2) 设置 位置模式 F009=0x0001
  { uint8_t f[] = {0x01,0x06,0xF0,0x09,0x00,0x01}; appendCRC(f,6); Serial.write(f,8); }
  delay(FRAME_GAP_MS);

  // 3) 写入更大的 32 位速度/加速度参数
  // F040 Profile Velocity (高16在前、低16在后)
  {
    uint8_t f[] = {0x01,0x10,0xF0,0x40,0x00,0x02,0x04, 0,0, 0,0, 0,0};
    putU32_hi_lo(&f[7], &f[9], PROFILE_VEL32);
    appendCRC(f,11); Serial.write(f,13);
  }
  delay(FRAME_GAP_MS);

  // F03C Max Profile Velocity
  {
    uint8_t f[] = {0x01,0x10,0xF0,0x3C,0x00,0x02,0x04, 0,0, 0,0, 0,0};
    putU32_hi_lo(&f[7], &f[9], MAX_PROFILE_V32);
    appendCRC(f,11); Serial.write(f,13);
  }
  delay(FRAME_GAP_MS);

  // F044 Acc
  {
    uint8_t f[] = {0x01,0x10,0xF0,0x44,0x00,0x02,0x04, 0,0, 0,0, 0,0};
    putU32_hi_lo(&f[7], &f[9], ACC_DEC32);
    appendCRC(f,11); Serial.write(f,13);
  }
  delay(FRAME_GAP_MS);

  // F046 Dec
  {
    uint8_t f[] = {0x01,0x10,0xF0,0x46,0x00,0x02,0x04, 0,0, 0,0, 0,0};
    putU32_hi_lo(&f[7], &f[9], ACC_DEC32);
    appendCRC(f,11); Serial.write(f,13);
  }
  delay(FRAME_GAP_MS);

  // 4) 使能 F002=0x000F
  { uint8_t f[] = {0x01,0x06,0xF0,0x02,0x00,0x0F}; appendCRC(f,6); Serial.write(f,8); }
  delay(200);
}

void loop() {
  // 大步进位移（往返防止超行程）
  targetPos += direction * TARGET_STEP;
  const int32_t LIMIT = 100000000; // 自行按行程设定更大范围
  if (targetPos >  LIMIT) { targetPos = LIMIT; direction = -1; }
  if (targetPos < -LIMIT) { targetPos = -LIMIT; direction = +1; }

  // 写目标位置 + 启动运行
  sendTargetPosition(targetPos);
  delay(FRAME_GAP_MS);

  { uint8_t f[] = {0x01,0x06,0xF0,0x02,0x00,0x3F}; appendCRC(f,6); Serial.write(f,8); }

  // 运动间隔可再缩短（越短越“猛”，但要看驱动应答/行程安全）
  delay(250);
}
