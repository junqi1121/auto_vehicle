#include "PinChangeInterrupt.h"
#include <Arduino.h>
#include <math.h>

//ROS Includes
#include <ros.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Empty.h>

//MCP4725 Includes
#include <Adafruit_MCP4725.h>

// Debouncing Params
long debouncing_time = 1000; //Debouncing Time in Milliseconds
volatile unsigned long last_millis;

// ##### Pinouts #####

// Mode Buttons
#define manualButtonPin 10
#define joyButtonPin 11
#define pauseButtonPin 12
#define autoButtonPin 50

// Mode LEDs
#define manualLedPin 22
#define joyLedPin 23
#define pauseLedPin 24
#define autoLedPin 25

// Throttle Relays
#define throttleWiperDBW 26 
#define throttleWiperMAN 27
#define throttleEnableDBW 28
#define throttleEnableMAN 29

//relay pin
#define throttleEnablePin 7


// States of mode
volatile int state = 0;
volatile bool state_changed = true;
volatile bool brake_motor_enabled = false;
volatile bool steer_motor_enabled = false;


//the x d z for brake motor when mode are not manual and joy
float _pause_x = 0;
float _pause_z = 0;

// Global Variables about motor
long _cmdBrakePos = 0;
long _prevBrakePos = 0;
int flag = 1;
float _global_x = 0;
float _global_z = 0;
bool _enableThrottle = false;
const long BRAKE_MAX_POS = -100000;//-211365
const long BRAKE_MIN_POS = -250000;//-500000

// Accelerator Voltage Variables
Adafruit_MCP4725 MCP4725;  //DAC模块
const float MIN_VOLTAGE = 0.0;    // 油门的最小电压
const float MAX_VOLTAGE = 3.0;    //油门的最大电压
const float VOLTAGE_RANGE = MAX_VOLTAGE - MIN_VOLTAGE;
float current_voltage = 0.0;

// Steering Variables
long _cmdSteerPos = 0;
long _prevSteerPos = 0;
long STEER_DIRECTION = -1;   // left is negitive ,right is positive
const long STEER_MAX_POS = 4915200;
const long STEER_CENTRE = 0;
const long STEER_MIN_POS = -4915200;
const float MAX_STEER_ANGLE = 45;
const float STEER_RATIO = (STEER_MAX_POS-STEER_CENTRE)/MAX_STEER_ANGLE;


//Global ROS node
ros::NodeHandle nh;
// brake ros msg
std_msgs::Int32 cmd_brake_position_msg;
ros::Publisher cmd_brake_position_pub("cmd_brake_position", &cmd_brake_position_msg);
std_msgs::Int32 brake_position_msg;
ros::Publisher brake_position_pub("brake_position", &brake_position_msg);

//steer ros msg
std_msgs::Int32 cmd_steer_position_msg;
ros::Publisher cmd_steer_position_pub("cmd_steer_position", &cmd_steer_position_msg);
std_msgs::Int32 steer_position_msg;
ros::Publisher steer_position_pub("steer_poisition", &steer_position_msg);

std_msgs::Empty heartbeat_low_level_msg;
ros::Publisher heartbeat_low_level("heartbeat_low_level", &heartbeat_low_level_msg);//TODO

//state ros msg
std_msgs::Int32 state_msgs;
ros::Publisher state_msgs_pub("mode_state", &state_msgs);

//ROS
void cmdLowLevelCB(const geometry_msgs::Twist& msg){
  _global_x = msg.linear.x;
  _global_z = msg.angular.z;
}

//Modbus Stuff
int16_t ModbusCRC16(uint8_t *buf, uint8_t len) {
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

void appendCRC(uint8_t *frame, uint8_t len) {
  uint16_t crc = ModbusCRC16(frame, len);
  frame[len]   = crc & 0xFF;       // CRC Low
  frame[len+1] = crc >> 8;         // CRC High
}

//Brake
void brakeMotorInit(){
  // Disable
  uint8_t disableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x06};
  appendCRC(disableMotor, 6);
  Serial1.write(disableMotor, 8);
  delay(100);

  // Set Position Mode
  uint8_t setMode[] = {0x01, 0x06, 0xF0, 0x09, 0x00, 0x01};
  appendCRC(setMode, 6);
  Serial1.write(setMode, 8);
  delay(50);

  // Speed and 
  uint32_t velocity = 3000000;
  uint32_t accDec   = 50000000;//3000000000000;

  // Velocity
  uint8_t profileVel[] = {0x01, 0x10, 0xF0, 0x40, 0x00, 0x02, 0x04,
                          (uint8_t)(velocity >> 24), (uint8_t)(velocity >> 16),
                          (uint8_t)(velocity >> 8), (uint8_t)(velocity & 0xFF)};
  appendCRC(profileVel, 11);
  Serial1.write(profileVel, 13);
  delay(50);

  uint8_t maxProfileVel[] = {0x01, 0x10, 0xF0, 0x3C, 0x00, 0x02, 0x04,
                          (uint8_t)(velocity >> 24), (uint8_t)(velocity >> 16),
                          (uint8_t)(velocity >> 8), (uint8_t)(velocity & 0xFF)};
  appendCRC(maxProfileVel, 11);
  Serial1.write(maxProfileVel, 13);
  delay(50);

  // Acceleration
  uint8_t acc[] = {0x01, 0x10, 0xF0, 0x44, 0x00, 0x02, 0x04,
                   (uint8_t)(accDec >> 24), (uint8_t)(accDec >> 16),
                   (uint8_t)(accDec >> 8), (uint8_t)(accDec & 0xFF)};
  appendCRC(acc, 11);
  Serial1.write(acc, 13);
  delay(50);

  // Deceleration
  uint8_t dec[] = {0x01, 0x10, 0xF0, 0x46, 0x00, 0x02, 0x04,
                   (uint8_t)(accDec >> 24), (uint8_t)(accDec >> 16),
                   (uint8_t)(accDec >> 8), (uint8_t)(accDec & 0xFF)};
  appendCRC(dec, 11);
  Serial1.write(dec, 13);
  delay(50);

  // Enable
  uint8_t enableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x0F};
  appendCRC(enableMotor, 6);
  Serial1.write(enableMotor, 8);
  delay(50);

  brake_motor_enabled = true;
}

long calcBrakeMotorPos(float brakePercentage){
  float brakeOffset = (1-(brakePercentage/100)) * (BRAKE_MAX_POS - BRAKE_MIN_POS);
  long brakePosition = (long) brakeOffset + BRAKE_MIN_POS;
  if(brakePosition > BRAKE_MAX_POS) brakePosition = BRAKE_MAX_POS;
  if(brakePosition < BRAKE_MIN_POS) brakePosition = BRAKE_MIN_POS;
  return brakePosition;
}

void sendBrakeMotorPosition(long brakePosition){
  uint8_t stop[] = {0x01, 0x06, 0xF0, 0x02, 0x01, 0x3F};
  appendCRC(stop, 6);

  uint8_t prepare[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x0F};
  appendCRC(prepare, 6);
  Serial1.write(prepare, 8);
  delay(10);  

  uint16_t hi = (brakePosition >> 16) & 0xFFFF;
  uint16_t lo = brakePosition & 0xFFFF;
  uint8_t brakePositionFrame[] = {0x01, 0x10, 0xF0, 0x2F, 0x00, 0x02, 0x04,
                          (uint8_t)(hi >> 8), (uint8_t)(hi & 0xFF),
                          (uint8_t)(lo >> 8), (uint8_t)(lo & 0xFF)};
  appendCRC(brakePositionFrame, 11);
  Serial1.write(brakePositionFrame, 13);
  delay(10);
  
  uint8_t startMove[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x3F};
  appendCRC(startMove, 6);
  Serial1.write(startMove, 8);
  delay(10);  
}

void brakeLoop(){
  float cmdBrakePercentage;
  if(_global_x > 0){
    cmdBrakePercentage = 0;
  } else {
    cmdBrakePercentage = -_global_x;
  }
  
  _cmdBrakePos = calcBrakeMotorPos(cmdBrakePercentage);
  //if(_cmdBrakePos != _prevBrakePos){
    cmd_brake_position_msg.data = _cmdBrakePos;
    cmd_brake_position_pub.publish(&cmd_brake_position_msg);
    sendBrakeMotorPosition(_cmdBrakePos);
    _prevBrakePos = _cmdBrakePos;
  //}
}

void brakePositionFeedback(){
  // while(Serial1.available()){
  //   Serial1.read();
  // }
  uint8_t readBrakePosition[] = {0x01, 0x03, 0xF0, 0x10, 0x00, 0x02};
  appendCRC(readBrakePosition, 6);
  Serial1.write(readBrakePosition, 8);
  delay(10);

  uint8_t data[4];
  int idx_data = 0;
  while(Serial1.available() && idx_data < 7){

    data[idx_data-3] = Serial1.read();
    idx_data += 1;
  }
  uint32_t brakeValue = 0;
  brakeValue = ((uint32_t)data[0] << 24) |
                  ((uint32_t)data[1] << 16) |
                  ((uint32_t)data[2] << 8)  |
                  ((uint32_t)data[3]);

  brake_position_msg.data = brakeValue;
  brake_position_pub.publish(&brake_position_msg);
}

//Steer

void steerMotorInit(){
  // Disable
  uint8_t steer_disableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x06};
  appendCRC(steer_disableMotor, 6);
  Serial2.write(steer_disableMotor, 8);
  delay(100);

  // Set Position Mode
  uint8_t steer_setMode[] = {0x01, 0x06, 0xF0, 0x09, 0x00, 0x01};
  appendCRC(steer_setMode, 6);
  Serial2.write(steer_setMode, 8);
  delay(50);

  // Speed and 
  uint32_t velocity = 2000000;
  uint32_t accDec   = 30000000;
  uint32_t accDec2  = 30000000;

  // Velocity
  uint8_t steer_profileVel[] = {0x01, 0x10, 0xF0, 0x40, 0x00, 0x02, 0x04,
                          (uint8_t)(velocity >> 24), (uint8_t)(velocity >> 16),
                          (uint8_t)(velocity >> 8), (uint8_t)(velocity & 0xFF)};
  appendCRC(steer_profileVel, 11);
  Serial2.write(steer_profileVel, 13);
  delay(50);

  uint8_t steer_maxProfileVel[] = {0x01, 0x10, 0xF0, 0x3C, 0x00, 0x02, 0x04,
                          (uint8_t)(velocity >> 24), (uint8_t)(velocity >> 16),
                          (uint8_t)(velocity >> 8), (uint8_t)(velocity & 0xFF)};
  appendCRC(steer_maxProfileVel, 11);
  Serial2.write(steer_maxProfileVel, 13);
  delay(50);

  // Acceleration
  uint8_t steer_acc[] = {0x01, 0x10, 0xF0, 0x44, 0x00, 0x02, 0x04,
                   (uint8_t)(accDec >> 24), (uint8_t)(accDec >> 16),
                   (uint8_t)(accDec >> 8), (uint8_t)(accDec & 0xFF)};
  appendCRC(steer_acc, 11);
  Serial2.write(steer_acc, 13);
  delay(50);

  // Deceleration
  uint8_t steer_dec[] = {0x01, 0x10, 0xF0, 0x46, 0x00, 0x02, 0x04,
                   (uint8_t)(accDec2 >> 24), (uint8_t)(accDec2 >> 16),
                   (uint8_t)(accDec2 >> 8), (uint8_t)(accDec2 & 0xFF)};
  appendCRC(steer_dec, 11);
  Serial2.write(steer_dec, 13);
  delay(50);

  // Enable
  uint8_t steer_enableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x0F};
  appendCRC(steer_enableMotor, 6);
  Serial2.write(steer_enableMotor, 8);
  delay(50);

  steer_motor_enabled = true;
}

long calcSteerMotorPos(float steerAngle){
  float steerOffset = steerAngle * STEER_RATIO * STEER_DIRECTION;
  long steerPosition = (long) steerOffset + STEER_CENTRE;
  if(steerPosition > STEER_MAX_POS) steerPosition = STEER_MAX_POS;
  if(steerPosition < STEER_MIN_POS) steerPosition = STEER_MIN_POS;
  return steerPosition;
}

void sendSteerMotorPosition(long steerPosition){
  uint8_t steerStop[] = {0x01, 0x06, 0xF0, 0x02, 0x01, 0x3F};
  appendCRC(steerStop, 6);
  //Serial2.write(stop, 8);
  //delay(10);

  uint8_t steerPrepare[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x0F};
  appendCRC(steerPrepare, 6);
  Serial2.write(steerPrepare, 8);
  delay(10);  

  uint16_t hi = (steerPosition >> 16) & 0xFFFF;
  uint16_t lo = steerPosition & 0xFFFF;
  uint8_t steerPositionFrame[] = {0x01, 0x10, 0xF0, 0x2F, 0x00, 0x02, 0x04,
                          (uint8_t)(hi >> 8), (uint8_t)(hi & 0xFF),
                          (uint8_t)(lo >> 8), (uint8_t)(lo & 0xFF)};
  appendCRC(steerPositionFrame, 11);
  Serial2.write(steerPositionFrame, 13);
  //Serial3.write(steerPositionFrame, 13);
  delay(10);
  
  uint8_t steerStartMove[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x3F};
  appendCRC(steerStartMove, 6);
  Serial2.write(steerStartMove, 8);
  //Serial3.write(steerStartMove, 8);
  delay(10);
}

void steerLoop(){
    _cmdSteerPos = calcSteerMotorPos(_global_z);
    // if(_cmdSteerPos != -0.1){
      // cmd_steer_position_msg.data = _cmdSteerPos;
      // cmd_steer_position_pub.publish(&cmd_steer_position_msg);
      sendSteerMotorPosition(_cmdSteerPos);
      // _prevSteerPos = _cmdSteerPos;
    // }
}

void steeringWheelPositionFeedback(){
  uint8_t readSteerPosition[] = {0x01, 0x03, 0xF0, 0x10, 0x00, 0x02};
  appendCRC(readSteerPosition, 6);
  Serial2.write(readSteerPosition, 8);
  delay(10);

  uint8_t data[7];
  int idx_data = 0;
  while(Serial2.available() && idx_data < 7){
    data[idx_data] = Serial2.read();
    idx_data += 1;
  }
  uint32_t steerValue = 0;
  steerValue = ((uint32_t)data[6] << 24) |
                  ((uint32_t)data[5] << 16) |
                  ((uint32_t)data[4] << 8)  |
                  ((uint32_t)data[3]);

  steer_position_msg.data = steerValue;
  steer_position_pub.publish(& steer_position_msg);
}

//Throttle
void DacInit(){
  Wire.begin();
  MCP4725.begin(0x60);

  pinMode(A8, OUTPUT);
  digitalWrite(A8, LOW);

  uint32_t init_dac_value = (MIN_VOLTAGE / 5.0) * 4095;
  MCP4725.setVoltage(init_dac_value, false);
  current_voltage = MIN_VOLTAGE;

  //拉低A8作为油门enable
  pinMode(A8, OUTPUT);
  digitalWrite(A8, LOW); 
}

void accLoop(){
//  float accelerator_value = constrain(_global_x, 0.0, 100.0);
//  float target_voltage = MIN_VOLTAGE + (accelerator_value / 100.0) * VOLTAGE_RANGE;
//
//  uint32_t dac_value = (target_voltage / 5.0) * 4095;
//  dac_value = constrain(dac_value, 0, 4095);
//
//  MCP4725.setVoltage(dac_value, false);
//  current_voltage = target_voltage;
//  digitalWrite(A8, HIGH);

  float accelerator_value = constrain(_global_x, 0.0, 100.0);
  float t = accelerator_value / 100.0;   // t ∈ [0, 1]s
  // float accelerator_value = constrain(_global_x, 0.0, 100.0);
  const float k = 2.0;   
  float f = 1.0 - pow(1.0 - t, k);   // f ∈ [0, 1],越靠近0增长越快
  float target_voltage = MIN_VOLTAGE + f* VOLTAGE_RANGE;

  uint32_t dac_value = (target_voltage / 5.0) * 4095;
  dac_value = constrain(dac_value, 0, 4095);

  MCP4725.setVoltage(dac_value, false);
  current_voltage = target_voltage;
  digitalWrite(A8, HIGH);
}

void accDisable(){
  MCP4725.setVoltage(MIN_VOLTAGE, false);
  current_voltage = MIN_VOLTAGE;
  digitalWrite(A8, LOW);
}

// ROS Subscribers
ros::Subscriber<geometry_msgs::Twist> cmd_low_level_sub("cmd_ll_ctrl", &cmdLowLevelCB);

// it  wkorks when manual mode, all motors need to be disabled
void disableBrakeAndSteer(){
  delay(10);
  uint8_t stop[] = {0x01, 0x06, 0xF0, 0x02, 0x01, 0x3F};
  appendCRC(stop, 6);
  Serial1.write(stop,8);
  delay(10);  
  Serial2.write(stop,8);
  delay(10);
  brake_motor_enabled = false;

  uint8_t disableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x06};
  appendCRC(disableMotor, 6);
  Serial1.write(disableMotor, 8);
  delay(10);
  Serial2.write(disableMotor,8);
  delay(10);
  steer_motor_enabled = false;
}

void enableBrakeAndSteer(){
    delay(10);
    brakeMotorInit();
    delay(10);
    steerMotorInit();
    delay(10);
}

//work when pause mode, 
//the numebr_x:global_x-->-100
//throttleEnable-->LOW
//the steer is keep
void pause_mode(){
  if(_pause_x >= -100){
    _pause_x = _pause_x - 10;
  }
  if (_pause_x < -70){
    _pause_x = -70;
  }
  if (_pause_x > 0){
    _pause_x = -1;
  }
  //brake and acc control
  setThrottleEnableRelay(LOW);
  accDisable();

  long _cmdPauseBrake = calcBrakeMotorPos(max(-_pause_x, -100));
  delay(10);
  sendBrakeMotorPosition(_cmdPauseBrake);
  delay(10);
  sendSteerMotorPosition(calcSteerMotorPos(_pause_z));
  delay(10);
}

// brake 100% ,steer:disabled, the throttle relay is setted low
void EStop(){
  float cmdBrakePercentage=100;

  // take brake 100%
  long eStopBrakePoisition = calcBrakeMotorPos(cmdBrakePercentage);
  cmd_brake_position_msg.data = eStopBrakePoisition;
  cmd_brake_position_pub.publish(&cmd_brake_position_msg);
  sendBrakeMotorPosition(eStopBrakePoisition);

  // steer disabled
  uint8_t disableMotor[] = {0x01, 0x06, 0xF0, 0x02, 0x00, 0x06};
  appendCRC(disableMotor, 6);
  Serial2.write(disableMotor,8);
  delay(10);
}

//setup throttle enable high-to-50v
void setThrottleEnableRelay(bool state) {
  digitalWrite(throttleEnablePin, state ? HIGH : LOW);
}

//Button Interrupts
void manualButtonPress() {
  if((long)(millis() - last_millis) >= debouncing_time) {
    switchManual();
    last_millis = millis();
  }
}

void joyButtonPress() {
  if((long)(millis() - last_millis) >= debouncing_time) {
    switchJoy();
    last_millis = millis();
  }
}

void pauseButtonPress() {
  if((long)(millis() - last_millis) >= debouncing_time) {
    switchPause();
    last_millis = millis();
  }
}

void autoButtonPress() {
  if((long)(millis() - last_millis) >= debouncing_time) {
    switchAuto();
    last_millis = millis();
  }
}

//Switch Modes
void switchManual() {
  if(state == 1 || state == 2 || state == 3){
    state = 0;
    state_changed = true;
  }
}

void switchJoy() {
  if(state == 0 || state == 2 || state == 3){
    state = 1;
    state_changed = true;
  }
}

void switchPause() {
  if(state == 0 || state == 1 || state == 3){
    state = 2;
    state_changed = true;
  }
}

void switchAuto() {
  if(state == 2){
    state = 3;
    state_changed = true;
  }
}

void mode_switch(){
  state_msgs.data=state;
  state_msgs_pub.publish(&state_msgs);
  if(state_changed){
    switch(state){
      case 0:
      Serial.println("Manual Mode");
      digitalWrite(manualLedPin, HIGH);
      digitalWrite(joyLedPin, LOW);
      digitalWrite(pauseLedPin, LOW);
      digitalWrite(autoLedPin, LOW);
      digitalWrite(throttleWiperDBW, LOW);
      digitalWrite(throttleEnableDBW, LOW);
      digitalWrite(throttleWiperMAN, LOW);
      digitalWrite(throttleEnableMAN, LOW);
      setThrottleEnableRelay(LOW);
      if(steer_motor_enabled == true || brake_motor_enabled == true){
        disableBrakeAndSteer();
      }
      state_changed = false;
      break;

      case 1:
      Serial.println("Joy Mode");
      digitalWrite(manualLedPin, LOW);
      digitalWrite(joyLedPin, HIGH);
      digitalWrite(pauseLedPin, LOW);
      digitalWrite(autoLedPin, LOW);
      digitalWrite(throttleWiperMAN, HIGH);
      digitalWrite(throttleEnableMAN, HIGH);
      digitalWrite(throttleWiperDBW, HIGH);
      digitalWrite(throttleEnableDBW, HIGH);
      enableBrakeAndSteer();
      state_changed = false;
      break;
      
      case 2:
      Serial.println("Pause Mode");
      digitalWrite(manualLedPin, LOW);
      digitalWrite(joyLedPin, LOW);
      digitalWrite(pauseLedPin, HIGH);
      digitalWrite(autoLedPin, LOW);
      digitalWrite(throttleWiperMAN, HIGH);
      digitalWrite(throttleEnableMAN, HIGH);
      digitalWrite(throttleWiperDBW, HIGH);
      digitalWrite(throttleEnableDBW, HIGH);
      enableBrakeAndSteer();
      state_changed = false;
      break;

      case 3:
      Serial.println("Auto Mode");
      digitalWrite(manualLedPin, LOW);
      digitalWrite(joyLedPin, LOW);
      digitalWrite(pauseLedPin, LOW);
      digitalWrite(autoLedPin, HIGH);
      digitalWrite(throttleWiperMAN, HIGH);
      digitalWrite(throttleEnableMAN, HIGH);
      digitalWrite(throttleWiperDBW, HIGH);
      digitalWrite(throttleEnableDBW, HIGH);
      enableBrakeAndSteer();
      state_changed = false;
      break;

      default:
      digitalWrite(manualLedPin, LOW);
      digitalWrite(joyLedPin, LOW);
      digitalWrite(pauseLedPin, LOW);
      digitalWrite(autoLedPin, LOW);
      digitalWrite(throttleWiperMAN, LOW);
      digitalWrite(throttleEnableMAN, LOW);
      digitalWrite(throttleWiperDBW, LOW);
      digitalWrite(throttleEnableDBW, LOW);
      state_changed = false;
      disableBrakeAndSteer();
      break;
    }
  }
}

void setup() {
  // 4 LED Pins
  pinMode(manualLedPin, OUTPUT);
  pinMode(joyLedPin, OUTPUT);
  pinMode(pauseLedPin, OUTPUT);
  pinMode(autoLedPin, OUTPUT);

  // 4 Throttle Relays
  pinMode(throttleWiperDBW, OUTPUT);
  pinMode(throttleWiperMAN, OUTPUT);
  pinMode(throttleEnableDBW, OUTPUT);
  pinMode(throttleEnableMAN, OUTPUT);
  
  // Setup Button Interrupt Pins
  pinMode(manualButtonPin, INPUT_PULLUP);
  pinMode(joyButtonPin, INPUT_PULLUP);
  pinMode(pauseButtonPin, INPUT_PULLUP);
  pinMode(autoButtonPin, INPUT_PULLUP);

  // Setup Interrupts
  attachPCINT(digitalPinToPCINT(manualButtonPin), manualButtonPress, FALLING);
  attachPCINT(digitalPinToPCINT(joyButtonPin), joyButtonPress, FALLING);
  attachPCINT(digitalPinToPCINT(pauseButtonPin), pauseButtonPress, FALLING);
  attachPCINT(digitalPinToPCINT(autoButtonPin), autoButtonPress, FALLING);

  // Setup relay
  pinMode(throttleEnablePin, OUTPUT);  // 将引脚设置为输出模式
  digitalWrite(throttleEnablePin, LOW); // 初始状态设为关闭

   //ROS Inits
  Serial.begin(230400);
  nh.getHardware()->setBaud(230400);
  nh.initNode();
  nh.subscribe(cmd_low_level_sub);
  nh.advertise(cmd_brake_position_pub);
  //nh.advertise(brake_position_pub);
  nh.advertise(cmd_steer_position_pub);
  nh.advertise(state_msgs_pub);
  nh.advertise(steer_position_pub);

  // Motor Inits
  Serial1.begin(115200);
  Serial2.begin(115200);
  brakeMotorInit();
  steerMotorInit();
  DacInit();
  pinMode(LED_BUILTIN, OUTPUT);

  delay(1000);

}

void loop() {
  nh.spinOnce();
  delay(10);
  // check and change the state of mode
  mode_switch();
  // steer control
  // delay(10);
  if(state==1 || state==3){
    _cmdSteerPos = calcSteerMotorPos(_global_z);
    sendSteerMotorPosition(_cmdSteerPos);
    delay(10);
  }
  // operation for different mode
  if(state==0){
    // manual mode 
    //disable motors and switch signal of relay
  }else if(state==1 || state==3){
    setThrottleEnableRelay(HIGH);
    steeringWheelPositionFeedback();
    //joy and autonomous mode
    //brake and acc control
    if(_global_x < 0){
      //setThrottleEnableRelay(LOW);
      delay(10);
      accDisable();
      brakeLoop();
    } else if (_global_x > 0) {
      //setThrottleEnableRelay(HIGH);
      delay(10);
      brakeLoop();
      accLoop();
    } else{
      //setThrottleEnableRelay(HIGH);
      delay(10);
      brakeLoop();
      accLoop();
    }
    _pause_x=_global_x;
    _pause_z=_global_z;

    if(flag==1){
      flag=-1;
      _cmdSteerPos = calcSteerMotorPos(_global_z);
      sendSteerMotorPosition(_cmdSteerPos);
    }else if(flag == -1){
      flag=1;
      _cmdSteerPos = calcSteerMotorPos(_global_z);
      sendSteerMotorPosition(_cmdSteerPos);
    }

  }else{
    //pause mode
    pause_mode();
  }
}
