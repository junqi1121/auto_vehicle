#include <Arduino.h>

// CRC16(Modbus) 计算
uint16_t Modbus_CRC16(uint8_t *buf, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

// 在帧尾部自动补充CRC
void appendCRC(uint8_t *frame, uint8_t len) {
  uint16_t crc = Modbus_CRC16(frame, len);
  frame[len]   = crc & 0xFF;       // CRC低字节
  frame[len+1] = crc >> 8;         // CRC高字节
}

long targetPos = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);

  // 1. 失能电机 (Controlword = 0x0006, 地址0xF002)
  uint8_t disableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x06};
  appendCRC(disableMotor, 6);
  Serial.write(disableMotor, 8);
  //delay(100);
  delay(5000); //调试用 重启失能断电

  // 2. 设置模式：位置模式 (1, 地址0xF009)
  uint8_t setMode[] = {0x01, 0x06, 0xF0, 0x09, 0x00, 0x01};
  appendCRC(setMode, 6);
  Serial.write(setMode, 8);
  delay(100);

  // 3. 设置运动参数
  uint32_t velocity = 2184533;    // 1000 RPM -> 脉冲/秒
  uint32_t accDec = 6553600;      // 3000 RPM -> 脉冲/秒²  131072

  // Profile Velocity (0xF040)
  uint8_t profileVel[] = {0x01, 0x10, 0xF0, 0x40, 0x00, 0x02, 0x04,
                          (uint8_t)(velocity >> 24), (uint8_t)(velocity >> 16),
                          (uint8_t)(velocity >> 8), (uint8_t)(velocity & 0xFF)};
  appendCRC(profileVel, 11);
  Serial.write(profileVel, 13);
  delay(100);

  // Max Profile Velocity (0xF03C)
  uint8_t maxVel[] = {0x01, 0x10, 0xF0, 0x3C, 0x00, 0x02, 0x04,
                      (uint8_t)(velocity >> 24), (uint8_t)(velocity >> 16),
                      (uint8_t)(velocity >> 8), (uint8_t)(velocity & 0xFF)};
  appendCRC(maxVel, 11);
  Serial.write(maxVel, 13);
  delay(100);

  // Acceleration (0xF044)
  uint8_t acc[] = {0x01, 0x10, 0xF0, 0x44, 0x00, 0x02, 0x04,
                   (uint8_t)(accDec >> 24), (uint8_t)(accDec >> 16),
                   (uint8_t)(accDec >> 8), (uint8_t)(accDec & 0xFF)};
  appendCRC(acc, 11);
  Serial.write(acc, 13);
  delay(100);

  // Deceleration (0xF046)
  uint8_t dec[] = {0x01, 0x10, 0xF0, 0x46, 0x00, 0x02, 0x04,
                   (uint8_t)(accDec >> 24), (uint8_t)(accDec >> 16),
                   (uint8_t)(accDec >> 8), (uint8_t)(accDec & 0xFF)};
  appendCRC(dec, 11);
  Serial.write(dec, 13);
  delay(100);

  // 4. 使能电机 (Controlword = 0x000F)
  uint8_t enableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x0F};
  appendCRC(enableMotor, 6);
  Serial.write(enableMotor, 8);
  delay(200);
}

void loop() {
  // 目标位置每次 +600000
  targetPos += 60000;

  // 拆分32位目标位置
  uint16_t hi = (targetPos >> 16) & 0xFFFF;
  uint16_t lo = targetPos & 0xFFFF;

  // 写目标位置 Target Position (0xF02F, 2寄存器)
  uint8_t targetFrame[] = {0x01, 0x10, 0xF0, 0x2F, 0x00, 0x02, 0x04,
                           (uint8_t)(hi >> 8), (uint8_t)(hi & 0xFF),
                           (uint8_t)(lo >> 8), (uint8_t)(lo & 0xFF)};
  appendCRC(targetFrame, 11);
  Serial.write(targetFrame, 13);
  delay(100);

  // 启动运行 (Controlword = 0x003F)
  uint8_t startMove[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x3F};
  appendCRC(startMove, 6);
  Serial.write(startMove, 8);

  // 等待运动完成 (延时替代)
  delay(2000);

  // 失能电机 (停顿)
  uint8_t disableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x06};
  appendCRC(disableMotor, 6);
  Serial.write(disableMotor, 8);

  delay(3000); // 停顿3秒

  // 重新使能电机
  uint8_t enableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x0F};
  appendCRC(enableMotor, 6);
  Serial.write(enableMotor, 8);

  delay(500); // 给驱动器反应时间
  targetPos += 10000;  // 不带寄存器 131072转一圈，现在是+10000  转 65536 感觉和寄存器的最大值有关，不过我们如果加上减速器之后，应该是3276800
                                    //发布topic,然后来通过手柄 low_control控制绝对位置的改变

}
