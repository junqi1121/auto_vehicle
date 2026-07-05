// #include <Arduino.h>

// ========= 引脚（对应 LIV_handhold 硬件）=========
const uint8_t PIN_PPS  = 8;    // -> TTL2RS485(DI) -> Avia Sync
const uint8_t PIN_TRIG = 9;    // -> Camera OPTO_IN
const uint8_t PIN_LED  = 13;   // 心跳灯
const uint8_t PIN_LED_LIDAR = 3;
const uint8_t PIN_LED_CAMERA = 4;

// ========= 参数 =========
const uint16_t CAM_HZ = 10;
const uint16_t TRIG_MS = 2;
const uint16_t PPS_MS  = 100;

// ========= 内部计数（1ms tick）=========
volatile uint32_t tick_ms = 0;
volatile uint16_t trig_countdown = 0;
volatile uint16_t pps_countdown  = 0;

// ======== 给 loop 用的标志与秒计数 ========
volatile bool gprmc_pending = false;        // ISR 置位，loop 发送
volatile uint32_t sec_counter = 0;          // “第几秒”（从开机开始数）

// ======== NEW: base time/date from PC (UTC) ========
volatile uint32_t base_sec_of_day = 0;   // seconds since 00:00:00 at sync time
char base_date_ddmmyy[7] = "010100";     // ddmmyy, fallback
volatile bool time_synced = false;

// ======== NMEA 校验和计算（XOR）========
static uint8_t nmea_checksum(const char* s) {
  uint8_t cs = 0;
  for (; *s; ++s) cs ^= (uint8_t)(*s);
  return cs;
}

// ======== NEW: parse "SYNC,hhmmss,ddmmyy\r\n" from Serial ========
static bool try_read_time_sync_line() {
  if (!Serial.available()) return false;

  static char line[64];
  static uint8_t idx = 0;

  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '\n') {
      line[idx] = '\0';
      idx = 0;

      // trim optional '\r'
      size_t n = strlen(line);
      if (n > 0 && line[n - 1] == '\r') line[n - 1] = '\0';

      // Expect: SYNC,hhmmss,ddmmyy
      if (strncmp(line, "SYNC,", 5) != 0) return false;

      char *p = line + 5;
      char *comma = strchr(p, ',');
      if (!comma) return false;
      *comma = '\0';
      const char *hhmmss = p;
      const char *ddmmyy = comma + 1;

      if (strlen(hhmmss) != 6 || strlen(ddmmyy) != 6) return false;

      int hh = (hhmmss[0]-'0')*10 + (hhmmss[1]-'0');
      int mm = (hhmmss[2]-'0')*10 + (hhmmss[3]-'0');
      int ss = (hhmmss[4]-'0')*10 + (hhmmss[5]-'0');
      if (hh < 0 || hh > 23 || mm < 0 || mm > 59 || ss < 0 || ss > 59) return false;

      // Save base time and reset second counter atomically
      noInterrupts();
      base_sec_of_day = (uint32_t)hh * 3600UL + (uint32_t)mm * 60UL + (uint32_t)ss;
      sec_counter = 0;
      time_synced = true;
      interrupts();

      strncpy(base_date_ddmmyy, ddmmyy, 6);
      base_date_ddmmyy[6] = '\0';

      return true;
    }

    // accumulate char
    if (idx < sizeof(line) - 1) {
      line[idx++] = c;
    } else {
      idx = 0; // overflow -> reset
    }
  }
  return false;
}

// ======== 生成并发送 GPRMC（字段齐全 + 正确 checksum）========
static void send_gprmc(uint32_t sec_cnt) {
  // Use PC-synced base time if available; otherwise base_sec_of_day stays 0 (starts at 00:00:00)
  uint32_t base = base_sec_of_day;
  uint32_t t = (base + sec_cnt) % 86400UL;

  uint8_t hh = t / 3600;
  uint8_t mm = (t % 3600) / 60;
  uint8_t ss = t % 60;

  char body[140];
  snprintf(body, sizeof(body),
           "GPRMC,%02u%02u%02u.00,A,2237.496474,N,11356.089515,E,0.0,225.5,%s,2.3,W,A",
           hh, mm, ss, base_date_ddmmyy);

  uint8_t cs = nmea_checksum(body);

  char msg[160];
  snprintf(msg, sizeof(msg), "$%s*%02X\r\n", body, cs);

  Serial.print(msg);
}

// Timer1 中断：每 1ms 调用一次
ISR(TIMER1_COMPA_vect) {
  tick_ms++;

  // ---- 1) 相机触发 ----
  static uint16_t cam_period_ms = 0;
  static uint16_t cam_phase = 0;

  if (cam_period_ms == 0) {
    cam_period_ms = 1000 / CAM_HZ;
    if (cam_period_ms == 0) cam_period_ms = 1;
  }

  cam_phase++;
  if (cam_phase >= cam_period_ms) {
    cam_phase = 0;
    digitalWrite(PIN_TRIG, HIGH);
    digitalWrite(PIN_LED_CAMERA, HIGH);
    trig_countdown = TRIG_MS;
  }

  if (trig_countdown > 0) {
    trig_countdown--;
    if (trig_countdown == 0) {
      digitalWrite(PIN_TRIG, LOW);
      digitalWrite(PIN_LED_CAMERA, LOW);
    }
  }

  // ---- 2) PPS：每 1000ms 一次 ----
  if ((tick_ms % 1000) == 0) {
    digitalWrite(PIN_LED, HIGH);
    digitalWrite(PIN_LED_LIDAR, HIGH);
    digitalWrite(PIN_PPS, HIGH);
    pps_countdown = PPS_MS;

    sec_counter++;
    gprmc_pending = true;
  }

  if (pps_countdown > 0) {
    pps_countdown--;
    if (pps_countdown == 0) {
      digitalWrite(PIN_PPS, LOW);
      digitalWrite(PIN_LED_LIDAR, LOW);
      digitalWrite(PIN_LED, LOW);
    }
  }
}

void setupTimer1_1kHz() {
  cli();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;

  TCCR1B |= (1 << WGM12);
  TCCR1B |= (1 << CS11) | (1 << CS10);

  OCR1A = 249;              // 1ms tick
  TIMSK1 |= (1 << OCIE1A);  // enable interrupt
  sei();
}

void setup() {
  pinMode(PIN_PPS, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_LED_LIDAR, OUTPUT);
  pinMode(PIN_LED_CAMERA, OUTPUT);

  digitalWrite(PIN_PPS, LOW);
  digitalWrite(PIN_TRIG, LOW);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_LED_LIDAR, LOW);
  digitalWrite(PIN_LED_CAMERA, LOW);

  Serial.begin(9600);

  digitalWrite(PIN_LED, HIGH);
  while (true) {
    if (try_read_time_sync_line()) {
      digitalWrite(PIN_LED, LOW);
      break;
    }
  }

  setupTimer1_1kHz();
}

void loop() {
  // Optional: allow re-sync at runtime if PC sends another SYNC
  // try_read_time_sync_line();

  if (gprmc_pending) {
    noInterrupts();
    bool do_send = gprmc_pending;
    uint32_t sc = sec_counter;
    gprmc_pending = false;
    interrupts();

    if (do_send) {
      send_gprmc(sc);
    }
  }
}
