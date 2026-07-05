// RS485硬件调试代码 - 逐步检查各个环节
// 用于诊断Arduino + TTL-to-RS485 + 电机驱动器连接问题

#define RS485_DE_RE 4

void setup() {
  Serial.begin(9600);
  Serial1.begin(9600);
  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);
  
  Serial.println("=== RS485硬件调试开始 ===");
  delay(2000);
}

void loop() {
  // 显示调试菜单
  showDebugMenu();
  
  // 等待用户输入
  while (!Serial.available()) {
    delay(100);
  }
  
  char choice = Serial.read();
  Serial.read(); // 清除换行符
  
  switch(choice) {
    case '1':
      testArduinoPins();
      break;
    case '2':
      testRS485Direction();
      break;
    case '3':
      testDataTransmission();
      break;
    case '4':
      testLoopback();
      break;
    case '5':
      scanModbusDevices();
      break;
    case '6':
      testMotorCommands();
      break;
    default:
      Serial.println("无效选择，请重试");
      break;
  }
  
  delay(1000);
}

void showDebugMenu() {
  Serial.println("\n=== 调试选项 ===");
  Serial.println("1. 测试Arduino引脚输出");
  Serial.println("2. 测试RS485方向控制");
  Serial.println("3. 测试数据发送");
  Serial.println("4. 测试RS485回环");
  Serial.println("5. 扫描Modbus设备");
  Serial.println("6. 测试电机命令");
  Serial.println("请选择 (1-6): ");
}

// 第1步：测试Arduino引脚基本功能
void testArduinoPins() {
  Serial.println("\n--- 第1步：测试Arduino引脚 ---");
  Serial.println("测试DE/RE控制引脚...");
  
  for(int i = 0; i < 5; i++) {
    digitalWrite(RS485_DE_RE, HIGH);
    Serial.println("DE/RE = HIGH (3.3V) - 用万用表测量Pin 4");
    delay(2000);
    
    digitalWrite(RS485_DE_RE, LOW);
    Serial.println("DE/RE = LOW (0V) - 用万用表测量Pin 4");
    delay(2000);
  }
  
  Serial.println("测试TX1引脚...");
  Serial.println("现在发送测试数据到TX1，用示波器观察Pin 18");
  
  for(int i = 0; i < 10; i++) {
    Serial1.print("TEST");
    Serial.println("已发送 'TEST' 到TX1");
    delay(500);
  }
}

// 第2步：测试RS485方向控制
void testRS485Direction() {
  Serial.println("\n--- 第2步：测试RS485方向控制 ---");
  Serial.println("观察TTL-to-RS485模块上的LED指示灯变化");
  
  for(int i = 0; i < 10; i++) {
    // 切换到发送模式
    digitalWrite(RS485_DE_RE, HIGH);
    Serial.println("切换到发送模式 - 观察模块LED");
    delay(1000);
    
    // 切换到接收模式
    digitalWrite(RS485_DE_RE, LOW);
    Serial.println("切换到接收模式 - 观察模块LED");
    delay(1000);
  }
}

// 第3步：测试数据发送
void testDataTransmission() {
  Serial.println("\n--- 第3步：测试数据发送 ---");
  Serial.println("发送测试数据，用示波器观察RJ45 A/B线电压");
  
  uint8_t testData[] = {0x01, 0x06, 0x00, 0x01, 0x00, 0x64, 0x19, 0xCA};
  
  for(int i = 0; i < 5; i++) {
    Serial.print("发送测试帧 #");
    Serial.println(i + 1);
    
    digitalWrite(RS485_DE_RE, HIGH);
    delayMicroseconds(10);
    
    for(int j = 0; j < sizeof(testData); j++) {
      Serial1.write(testData[j]);
      Serial.print("0x");
      Serial.print(testData[j], HEX);
      Serial.print(" ");
    }
    Serial.println();
    
    Serial1.flush();
    delayMicroseconds(10);
    digitalWrite(RS485_DE_RE, LOW);
    
    delay(2000);
  }
}

// 第4步：测试RS485回环（如果支持）
void testLoopback() {
  Serial.println("\n--- 第4步：测试RS485回环 ---");
  Serial.println("注意：需要将RJ45的A和B线短接进行回环测试");
  Serial.println("按任意键继续，或输入's'跳过...");
  
  while(!Serial.available()) delay(100);
  if(Serial.read() == 's') {
    Serial.println("跳过回环测试");
    return;
  }
  
  uint8_t testByte = 0xAA;
  
  for(int i = 0; i < 5; i++) {
    Serial.print("回环测试 #");
    Serial.println(i + 1);
    
    // 发送数据
    digitalWrite(RS485_DE_RE, HIGH);
    delayMicroseconds(10);
    Serial1.write(testByte);
    Serial1.flush();
    delayMicroseconds(10);
    digitalWrite(RS485_DE_RE, LOW);
    
    // 等待接收
    delay(100);
    if(Serial1.available()) {
      uint8_t received = Serial1.read();
      Serial.print("发送: 0x");
      Serial.print(testByte, HEX);
      Serial.print(", 接收: 0x");
      Serial.println(received, HEX);
      
      if(received == testByte) {
        Serial.println("✓ 回环测试成功！");
      } else {
        Serial.println("✗ 回环测试失败！");
      }
    } else {
      Serial.println("✗ 没有接收到数据");
    }
    
    testByte++;
    delay(1000);
  }
}

// 第5步：扫描Modbus设备
void scanModbusDevices() {
  Serial.println("\n--- 第5步：扫描Modbus设备 ---");
  Serial.println("扫描地址 1-247...");
  
  for(uint8_t addr = 1; addr <= 10; addr++) {  // 先扫描1-10
    Serial.print("测试地址: ");
    Serial.println(addr);
    
    // 发送简单的读保持寄存器命令
    uint8_t command[] = {addr, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00};
    
    // 计算CRC
    uint16_t crc = calculateCRC(command, 6);
    command[6] = crc & 0xFF;
    command[7] = (crc >> 8) & 0xFF;
    
    // 发送命令
    digitalWrite(RS485_DE_RE, HIGH);
    delayMicroseconds(10);
    
    for(int i = 0; i < 8; i++) {
      Serial1.write(command[i]);
    }
    
    Serial1.flush();
    delayMicroseconds(10);
    digitalWrite(RS485_DE_RE, LOW);
    
    // 等待响应
    delay(100);
    if(Serial1.available()) {
      Serial.print("✓ 地址 ");
      Serial.print(addr);
      Serial.print(" 有响应: ");
      
      while(Serial1.available()) {
        Serial.print("0x");
        Serial.print(Serial1.read(), HEX);
        Serial.print(" ");
      }
      Serial.println();
    }
    
    delay(200);
  }
}

// 第6步：测试电机特定命令
void testMotorCommands() {
  Serial.println("\n--- 第6步：测试电机命令 ---");
  Serial.println("请输入你的电机驱动器地址 (1-247): ");
  
  while(!Serial.available()) delay(100);
  uint8_t motorAddr = Serial.parseInt();
  Serial.read(); // 清除换行符
  
  Serial.print("测试电机地址: ");
  Serial.println(motorAddr);
  
  // 测试不同的电机命令
  testMotorCommand(motorAddr, "读设备信息", 0x03, 0x00, 0x00, 0x00, 0x01);
  delay(1000);
  testMotorCommand(motorAddr, "读状态寄存器", 0x03, 0x00, 0x10, 0x00, 0x01);
  delay(1000);
  testMotorCommand(motorAddr, "位置命令", 0x06, 0x00, 0x01, 0x00, 0x64);
  delay(1000);
}

void testMotorCommand(uint8_t addr, String desc, uint8_t func, uint8_t regH, uint8_t regL, uint8_t dataH, uint8_t dataL) {
  Serial.print("发送命令: ");
  Serial.println(desc);
  
  uint8_t command[] = {addr, func, regH, regL, dataH, dataL, 0x00, 0x00};
  
  // 计算CRC
  uint16_t crc = calculateCRC(command, 6);
  command[6] = crc & 0xFF;
  command[7] = (crc >> 8) & 0xFF;
  
  // 发送命令
  digitalWrite(RS485_DE_RE, HIGH);
  delayMicroseconds(10);
  
  Serial.print("发送: ");
  for(int i = 0; i < 8; i++) {
    Serial1.write(command[i]);
    Serial.print("0x");
    Serial.print(command[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
  
  Serial1.flush();
  delayMicroseconds(10);
  digitalWrite(RS485_DE_RE, LOW);
  
  // 等待响应
  delay(200);
  if(Serial1.available()) {
    Serial.print("响应: ");
    while(Serial1.available()) {
      Serial.print("0x");
      Serial.print(Serial1.read(), HEX);
      Serial.print(" ");
    }
    Serial.println();
  } else {
    Serial.println("无响应");
  }
}

// CRC16计算函数
uint16_t calculateCRC(uint8_t* data, int length) {
  uint16_t crc = 0xFFFF;
  
  for (int i = 0; i < length; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}
