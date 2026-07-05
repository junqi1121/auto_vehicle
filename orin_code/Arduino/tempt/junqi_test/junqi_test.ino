/**************** RS485 通讯自检 - Arduino Mega 2560 ****************
 * 接线:
 *   TX1(D18) -> RS485.DI
 *   RX1(D19) <- RS485.RO
 *   D2       -> RS485.RE 与 RS485.DE（两脚短接后一起接 D2）
 *   5V/GND   -> RS485.VCC/GND（共地）
 *   A<->A, B<->B（不通时可对调 A/B 测试）
 ********************************************************************/

// ======== 可调参数 ========
#define BAUDRATE        57600          // 根据驱动器手册修改
#define USE_REDE        true           // 若是自动收发模块可改为 false
#define REDE_PIN        2              // 控制 RE+DE 的数字引脚
#define SEND_PERIOD_MS  1000           // 发送周期
#define RX_TIMEOUT_MS   150            // 每次发送后的接收超时窗口

// 切换串口帧格式：初始用 8N1，如无回包，改用 8E1 再试
// #define SERIAL_MODE SERIAL_8N1
#define SERIAL_MODE SERIAL_8E1

#include <Arduino.h>

#define RS485 Serial1

// 板载LED用于指示发送
const int LED_PIN = 13;

// 简单测试帧（原始字节模式）
const uint8_t PING_FRAME[] = { 0x55, 0xAA, 0x00, 0xFF, 0x33, 0xCC };

// 示例：Modbus RTU 读保持寄存器(frame不含CRC, 程序内会自动补CRC)
// 设备地址=0x01, 功能码=0x03, 起始寄存器=0x0000, 寄存器数量=0x0002
uint8_t MODBUS_READ_HOLDING[] = { 0x01, 0x03, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00 };

// ========== CRC16 (Modbus) ==========     
uint16_t modbus_crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x0001) { crc >>= 1; crc ^= 0xA001; }
      else              { crc >>= 1; }
    }
  }
  return crc;
}

void rs485TxOn() {
  if (USE_REDE) digitalWrite(REDE_PIN, HIGH);  // 发送: DE=1, RE=1
  digitalWrite(LED_PIN, HIGH);
}
void rs485RxOn() {
  if (USE_REDE) digitalWrite(REDE_PIN, LOW);   // 接收: DE=0, RE=0
  digitalWrite(LED_PIN, LOW);
}

void printHex(const char* prefix, const uint8_t* buf, size_t len) {
  Serial.print(prefix);
  for (size_t i = 0; i < len; i++) {
    if (i) Serial.print(' ');
    if (buf[i] < 0x10) Serial.print('0');
    Serial.print(buf[i], HEX);
  }
  Serial.println();
}

// 发送一帧原始字节并在指定超时内抓收
void sendRawAndReceive(const uint8_t* tx, size_t tx_len, uint16_t rx_timeout_ms) {
  // 切到发送
  rs485TxOn();
  RS485.write(tx, tx_len);
  RS485.flush();       // 等待发送完成
  // 切回接收
  rs485RxOn();

  // 接收窗口
  uint32_t t0 = millis();
  uint8_t rxbuf[128];
  size_t  idx = 0;

  while (millis() - t0 < rx_timeout_ms) {
    while (RS485.available()) {
      int c = RS485.read();
      if (c >= 0 && idx < sizeof(rxbuf)) rxbuf[idx++] = (uint8_t)c;
    }
  }
  if (idx > 0) {
    printHex("RX:", rxbuf, idx);
  } else {
    Serial.println("RX: <no response>");
  }
}

// 发送一帧Modbus（会自动补CRC）并接收
void sendModbusAndReceive(uint8_t* pdu, size_t pdu_len_no_crc, uint16_t rx_timeout_ms) {
  // 在末尾附加 CRC 低字节、CRC 高字节
  uint16_t crc = modbus_crc16(pdu, pdu_len_no_crc - 2); // 数组最后两字节预留给CRC
  pdu[pdu_len_no_crc - 2] = crc & 0xFF;
  pdu[pdu_len_no_crc - 1] = (crc >> 8) & 0xFF;

  printHex("TX(Modbus):", pdu, pdu_len_no_crc);
  sendRawAndReceive(pdu, pdu_len_no_crc, rx_timeout_ms);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  if (USE_REDE) {
    pinMode(REDE_PIN, OUTPUT);
    rs485RxOn(); // 上电默认接收
  }

  Serial.begin(115200); // 调试口（USB）
  delay(50);

  // 配置 RS485 串口：按需要选择 8N1 或 8E1（见顶部 SERIAL_MODE）
  RS485.begin(BAUDRATE, SERIAL_MODE);

  Serial.println(F("=== RS485 Link Self-Test (Arduino Mega) ==="));
  Serial.print(F("Serial1 mode: "));
  #if (SERIAL_MODE == SERIAL_8E1)
    Serial.println(F("8E1"));
  #else
    Serial.println(F("8N1 (or other)"));
  #endif
  Serial.print(F("BAUD: ")); Serial.println(BAUDRATE);
  Serial.print(F("RE/DE control: ")); Serial.println(USE_REDE ? F("ON") : F("OFF (auto-direction expected)"));
  Serial.println(F("Wiring: TX1->DI, RX1<-RO, D2->RE&DE, A<->A, B<->B, GND common"));
  Serial.println(F("Sending every 1s: RAW ping + Modbus(0x01 03 0000 0002) ..."));
}

uint32_t last_send = 0;

void loop() {
  // 持续打印任何异步到来的字节（防止丢包）
  while (RS485.available()) {
    int c = RS485.read();
    if (c >= 0) {
      Serial.print(F("RX(live): 0x"));
      if (c < 0x10) Serial.print('0');
      Serial.println(c, HEX);
    }
  }

  // 周期性发送
  if (millis() - last_send >= SEND_PERIOD_MS) {
    last_send = millis();

    // 1) 发送简单RAW帧（检查物理连通/回环/对端是否会回显）
    printHex("TX(RAW):", PING_FRAME, sizeof(PING_FRAME));
    sendRawAndReceive(PING_FRAME, sizeof(PING_FRAME), RX_TIMEOUT_MS);

    // 2) 发送示例Modbus帧（若对端为站号1的设备，且支持0x03，可能会回包）
    sendModbusAndReceive(MODBUS_READ_HOLDING, sizeof(MODBUS_READ_HOLDING), RX_TIMEOUT_MS);

    Serial.println(F("------------------------------------------------"));
  }
}
