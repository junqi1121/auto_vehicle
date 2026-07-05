#include <SoftwareSerial.h>

#define RS485_DE_RE 4  // Driver Enable / Receiver Enable pin

// Motor parameters
#define MOTOR_ID 0x01          // Motor slave address
#define STEPS_PER_REV 200      // Steps per revolution (adjust for your motor)
#define STEPS_180_DEG (STEPS_PER_REV / 2)  // Steps for 180 degrees

void setup() {
  Serial.begin(57600);
  Serial1.begin(57600);
  
  Serial.println("无DE/RE控制的RS485测试");
  Serial.println("连接: GND-GND, RXD-Pin19, TXD-Pin18, 5V-5V");
  delay(2000);
}

void loop() {
  Serial.println("=== 发送测试数据 ===");
  
  // 发送连续的测试模式
  for(int i = 0; i < 20; i++) {
    Serial1.write(0x55);  // 01010101模式，便于观察
    Serial.print("发送: 0x55 #");
    Serial.println(i+1);
    delay(100);
  }
  
  Serial.println("现在测量A+和B-之间电压差");
  delay(3000);
  
  // 发送不同的测试模式
  Serial.println("=== 发送不同模式 ===");
  
  // 全0模式
  for(int i = 0; i < 10; i++) {
    Serial1.write(0x00);
    delay(50);
  }
  
  // 全1模式  
  for(int i = 0; i < 10; i++) {
    Serial1.write(0xFF);
    delay(50);
  }
  
  // 交替模式
  for(int i = 0; i < 10; i++) {
    Serial1.write(0xAA);  // 10101010
    delay(50);
  }
  
  Serial.println("发送完成，等待5秒后重复");
  delay(5000);
}

// 如果上面测试仍无电压变化，试试这个连续发送测试
void continuousTest() {
  Serial.println("连续发送测试 - 30秒");
  unsigned long startTime = millis();
  
  while(millis() - startTime < 30000) {  // 连续发送30秒
    Serial1.write(0x55);
    delayMicroseconds(100);  // 高频发送
  }
  
  Serial.println("连续发送结束");
}
