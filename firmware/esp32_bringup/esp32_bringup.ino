// TileGuard — ESP32-S3 N16R8 bench bring-up (motors, IMU, bus servo, LED)
// Board: ESP32-S3-DevKitC-1 N16R8 (16MB flash, 8MB octal PSRAM) or clone
// Radio disabled; camera/SLAM deferred.
//
// SAFETY: lift the wheels off the bench before running motor tests.
// Power the DRV8833 VM rail from a separate battery (common GND); never from
// the ESP32 3V3/5V pins.

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_ILI9341.h>
#include <math.h>

// ---------------- Pin map (keep in sync with docs/ESP32_BRINGUP.md) ----------
// I2C (MPU6050, 0x68 with AD0->GND)
static const int PIN_I2C_SDA = 8;
static const int PIN_I2C_SCL = 9;

// DRV8833 #1: FL (AIN1/AIN2), FR (BIN1/BIN2)
static const int PIN_FL_IN1 = 5;
static const int PIN_FL_IN2 = 6;
static const int PIN_FR_IN1 = 7;
static const int PIN_FR_IN2 = 15;
// DRV8833 #2: RL, RR
static const int PIN_RL_IN1 = 16;
static const int PIN_RL_IN2 = 17;
static const int PIN_RR_IN1 = 18;
static const int PIN_RR_IN2 = 21;

// Serial bus servo on UART1 (through half-duplex adapter)
static const int PIN_SERVO_TX = 14;
static const int PIN_SERVO_RX = 47;
static const uint32_t SERVO_BAUD = 1000000;   // verify against your servo model

// TFT (SPI) — reserved for the display test / later firmware
static const int PIN_TFT_SCK = 12;
static const int PIN_TFT_MOSI = 11;
static const int PIN_TFT_MISO = 13;   // optional
static const int PIN_TFT_CS = 10;
static const int PIN_TFT_DC = 38;
static const int PIN_TFT_RST = 39;
static const int PIN_TFT_BL = 40;

// LEDs
static const int PIN_LED_EXT = 2;     // external WS2812 data via level shifter
static const int PIN_LED_ONBOARD = 48; // DevKitC-1 onboard WS2812

// TFT driver state (initialised on demand by the 'tft' command)
static Adafruit_ST7735 *tft7735 = nullptr;
static Adafruit_ILI9341 *tft9341 = nullptr;
static Adafruit_GFX *tft = nullptr;

struct MotorPins { const char *name; int in1; int in2; };
static const MotorPins MOTORS[] = {
  {"FL", PIN_FL_IN1, PIN_FL_IN2},
  {"FR", PIN_FR_IN1, PIN_FR_IN2},
  {"RL", PIN_RL_IN1, PIN_RL_IN2},
  {"RR", PIN_RR_IN1, PIN_RR_IN2},
};
static const int MOTOR_COUNT = sizeof(MOTORS) / sizeof(MOTORS[0]);

// MPU6050 registers
static const uint8_t MPU_ADDR = 0x68;
static const uint8_t REG_WHO_AM_I = 0x75;
static const uint8_t REG_PWR_MGMT_1 = 0x6B;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;

// ---------------------------------------------------------------------------

static void stopAllMotors() {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    analogWrite(MOTORS[i].in1, 0);
    analogWrite(MOTORS[i].in2, 0);
  }
}

// speed: -255..255
static void setMotor(const char *name, int speed) {
  speed = constrain(speed, -255, 255);
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (strcasecmp(name, MOTORS[i].name) == 0) {
      if (speed >= 0) {
        analogWrite(MOTORS[i].in1, speed);
        analogWrite(MOTORS[i].in2, 0);
      } else {
        analogWrite(MOTORS[i].in1, 0);
        analogWrite(MOTORS[i].in2, -speed);
      }
      return;
    }
  }
  Serial.print("unknown motor: "); Serial.println(name);
}

static void setAllMotors(int speed) {
  for (int i = 0; i < MOTOR_COUNT; i++) setMotor(MOTORS[i].name, speed);
}

static void printHelp() {
  Serial.println();
  Serial.println("=== TileGuard ESP32-S3 bring-up menu ===");
  Serial.println("  help                 this list");
  Serial.println("  scan                 I2C scan (expects 0x68 MPU6050)");
  Serial.println("  imu [n]              read n MPU6050 samples (default 5)");
  Serial.println("  sample (s)           one IMU sample for dashboard polling");
  Serial.println("  m <FL|FR|RL|RR|ALL> <fwd|rev|stop> [0-255]");
  Serial.println("  mt                   run automatic motor test (all wheels, ramp)");
  Serial.println("  ss                   scan bus-servo IDs 1..20 (Feetech/STS ping)");
  Serial.println("  spos <id>            read servo position (STS addr 0x38)");
  Serial.println("  sload <id>           read servo load (STS addr 0x3C)");
  Serial.println("  led <r> <g> <b>      onboard RGB (0-255 each; 0 0 0 = off)");
  Serial.println("  ledext <r> <g> <b>   external WS2812 on GPIO2 (needs 5V + shifter)");
  Serial.println("  tft st7735 [tab]     TFT test pattern: tab=black|green|red|144");
  Serial.println("  tft ili9341          TFT test pattern (ILI9341 240x320)");
  Serial.println("  tft off              clear display");
  Serial.println("  stop                 stop all motors immediately");
  Serial.println("=======================================");
}

// ---------------------------- I2C / MPU6050 --------------------------------

static void i2cScan() {
  Serial.println("I2C scan (SDA=8, SCL=9)...");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("  found 0x"); 
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      found++;
    }
  }
  if (!found) Serial.println("  no devices found (check wiring / 3V3 / pull-ups)");
}

static bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x01);           // wake, PLL with X gyro
  if (Wire.endTransmission() != 0) return false;
  delay(50);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);           // CONFIG
  Wire.write(0x03);           // DLPF ~44 Hz
  Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x19);           // SMPLRT_DIV
  Wire.write(0x09);           // ~100 Hz
  Wire.endTransmission();
  return true;
}

static void mpuReadRaw(int16_t &ax, int16_t &ay, int16_t &az,
                       int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom((int)MPU_ADDR, 14);
  if (Wire.available() < 14) { ax = ay = az = gx = gy = gz = 0; return; }
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  int16_t temp = (Wire.read() << 8) | Wire.read();
  (void)temp;
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
}

static void imuInfo() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_WHO_AM_I);
  if (Wire.endTransmission(false) != 0) {
    Serial.println("MPU6050 not responding at 0x68 (run 'scan')");
    return;
  }
  Wire.requestFrom((int)MPU_ADDR, 1);
  uint8_t who = Wire.available() ? Wire.read() : 0;
  Serial.print("MPU6050 WHO_AM_I = 0x"); Serial.println(who, HEX);
  if (!mpuInit()) { Serial.println("MPU6050 init failed"); return; }
  Serial.println("MPU6050 init ok");
}

static void imuSample(int n) {
  if (!mpuInit()) { Serial.println("MPU6050 init failed"); return; }
  for (int i = 0; i < n; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpuReadRaw(ax, ay, az, gx, gy, gz);
    float axg = ax / 16384.0f, ayg = ay / 16384.0f, azg = az / 16384.0f;
    float pitch = atan2f(-axg, sqrtf(ayg * ayg + azg * azg)) * 57.2958f;
    float roll  = atan2f( ayg, azg) * 57.2958f;
    Serial.print("accel(g) ");
    Serial.print(axg, 2); Serial.print(" "); Serial.print(ayg, 2); Serial.print(" "); Serial.print(azg, 2);
    Serial.print("  gyro(dps) ");
    Serial.print(gx / 131.0f, 1); Serial.print(" "); Serial.print(gy / 131.0f, 1); Serial.print(" "); Serial.print(gz / 131.0f, 1);
    Serial.print("  pitch "); Serial.print(pitch, 1);
    Serial.print(" roll "); Serial.println(roll, 1);
    delay(100);
  }
}

// ------------------------- Serial bus servo (Feetech STS) --------------------

static uint8_t servoChecksum(const uint8_t *pkt, int len) {
  int sum = 0;
  for (int i = 0; i < len; i++) sum += pkt[i];
  return (uint8_t)(~(sum & 0xFF));
}

// Returns true if a status packet (error byte) was received.
static bool servoPing(uint8_t id, uint32_t timeout_ms) {
  uint8_t pkt[6] = {0xFF, 0xFF, id, 0x02, 0x01, 0x00};
  pkt[5] = servoChecksum(pkt, 5);
  while (Serial1.available()) Serial1.read();
  Serial1.write(pkt, sizeof(pkt));
  unsigned long start = millis();
  uint8_t buf[16];
  int n = 0;
  while (millis() - start < timeout_ms) {
    while (Serial1.available()) {
      if (n < (int)sizeof(buf)) buf[n++] = Serial1.read();
      if (n >= 6) {
        for (int i = 0; i + 5 < n; i++) {
          if (buf[i] == 0xFF && buf[i + 1] == 0xFF && buf[i + 2] == id &&
              buf[i + 3] == 0x02 && buf[i + 4] == 0x00 &&
              buf[i + 5] == servoChecksum(&buf[i], 5)) {
            return true;
          }
        }
      }
    }
  }
  return false;
}

static bool servoReadWord(uint8_t id, uint8_t addr, uint16_t &value) {
  uint8_t pkt[8] = {0xFF, 0xFF, id, 0x04, 0x02, addr, 0x02, 0x00};
  pkt[7] = servoChecksum(pkt, 7);
  while (Serial1.available()) Serial1.read();
  Serial1.write(pkt, sizeof(pkt));
  unsigned long start = millis();
  uint8_t buf[24];
  int n = 0;
  while (millis() - start < 40) {
    while (Serial1.available()) {
      if (n < (int)sizeof(buf)) buf[n++] = Serial1.read();
      for (int i = 0; i + 7 < n; i++) {
        if (buf[i] == 0xFF && buf[i + 1] == 0xFF && buf[i + 2] == id &&
            buf[i + 3] == 0x04 && buf[i + 4] == 0x00 &&
            buf[i + 7] == servoChecksum(&buf[i], 7)) {
          value = (uint16_t)buf[i + 5] | ((uint16_t)buf[i + 6] << 8);
          return true;
        }
      }
    }
  }
  return false;
}

static void servoScan() {
  Serial.println("Scanning bus servo IDs 1..20 (Feetech/STS protocol, 1 Mbit)...");
  int found = 0;
  for (uint8_t id = 1; id <= 20; id++) {
    if (servoPing(id, 30)) {
      Serial.print("  servo found: ID "); Serial.println(id);
      found++;
    }
  }
  if (!found) Serial.println("  no servo replies (check adapter, baud, servo power, common GND)");
}

// ------------------------------- Serial CLI ---------------------------------

static void printMotors() {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    Serial.print(MOTORS[i].name);
    Serial.print(": IN1="); Serial.print(MOTORS[i].in1);
    Serial.print(" IN2="); Serial.println(MOTORS[i].in2);
  }
}

static void motorTestAll() {
  Serial.println("Motor auto-test: each wheel forward 1.2s, stop, reverse 1.2s, stop, ramp.");
  const char *order[] = {"FL", "FR", "RL", "RR"};
  for (int i = 0; i < 4; i++) {
    Serial.print("  "); Serial.println(order[i]);
    setMotor(order[i], 150); delay(1200);
    setMotor(order[i], 0); delay(300);
    setMotor(order[i], -150); delay(1200);
    setMotor(order[i], 0); delay(300);
  }
  Serial.println("Ramp all motors 0 -> 200 -> 0:");
  for (int s = 0; s <= 200; s += 20) { setAllMotors(s); delay(100); }
  delay(300);
  for (int s = 200; s >= 0; s -= 20) { setAllMotors(s); delay(100); }
  stopAllMotors();
  Serial.println("Motor auto-test done.");
}

// --------------------------------- TFT --------------------------------------

static void tftDrawTest(Adafruit_GFX *g, int w, int h, const char *driver) {
  g->fillScreen(ST77XX_RED);   delay(350);
  g->fillScreen(ST77XX_GREEN); delay(350);
  g->fillScreen(ST77XX_BLUE);  delay(350);
  g->fillScreen(ST77XX_BLACK);
  g->setTextColor(ST77XX_WHITE);
  g->setTextSize(2);
  g->setCursor(8, 16);
  g->println("TileGuard");
  g->setTextSize(1);
  g->setCursor(8, 42);
  g->print("TFT OK: ");
  g->println(driver);
  g->print("SPI pins SCK12 MOSI11 MISO13 CS10 DC38 RST39 BL40");
  g->drawRect(0, 0, w, h, ST77XX_CYAN);
  g->drawLine(0, 0, w, h, ST77XX_YELLOW);
  g->drawLine(w, 0, 0, h, ST77XX_MAGENTA);
}

static bool tftStartST7735(const String &tab) {
  if (!tft7735) tft7735 = new Adafruit_ST7735(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
  uint8_t init = INITR_BLACKTAB;
  const char *tabName = "black";
  if (tab == "green") { init = INITR_GREENTAB; tabName = "green"; }
  else if (tab == "red") { init = INITR_REDTAB; tabName = "red"; }
  else if (tab == "144") { init = INITR_144GREENTAB; tabName = "144-green"; }
  tft7735->initR(init);
  tft7735->setRotation(1);
  tft = tft7735;
  tftDrawTest(tft, tft7735->width(), tft7735->height(), "ST7735");
  Serial.print("tft: ST7735 init + test pattern drawn (tab=");
  Serial.print(tabName); Serial.println("; 128x160)");
  return true;
}

static bool tftStartILI9341() {
  if (!tft9341) tft9341 = new Adafruit_ILI9341(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
  tft9341->begin();
  tft9341->setRotation(1);
  tft = tft9341;
  tftDrawTest(tft, tft9341->width(), tft9341->height(), "ILI9341");
  Serial.println("tft: ILI9341 init + test pattern drawn (240x320)");
  return true;
}

static void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  // tokenise on spaces
  String tok[5];
  int ntok = 0;
  int start = 0;
  while (start < (int)line.length() && ntok < 5) {
    int sp = line.indexOf(' ', start);
    if (sp < 0) { tok[ntok++] = line.substring(start); break; }
    if (sp > start) tok[ntok++] = line.substring(start, sp);
    start = sp + 1;
  }
  if (ntok == 0) return;
  String cmd = tok[0];
  cmd.toLowerCase();

  if (cmd == "help") { printHelp(); return; }
  if (cmd == "stop") { stopAllMotors(); Serial.println("all stop"); return; }
  if (cmd == "scan") { i2cScan(); return; }
  if (cmd == "imu") {
    if (ntok >= 2) imuSample(atoi(tok[1].c_str()));
    else { imuInfo(); imuSample(5); }
    return;
  }
  if (cmd == "sample" || cmd == "s") {
    if (!mpuInit()) { Serial.println("MPU6050 init failed"); return; }
    int16_t ax, ay, az, gx, gy, gz;
    mpuReadRaw(ax, ay, az, gx, gy, gz);
    float axg = ax / 16384.0f, ayg = ay / 16384.0f, azg = az / 16384.0f;
    float pitch = atan2f(-axg, sqrtf(ayg * ayg + azg * azg)) * 57.2958f;
    float roll  = atan2f( ayg, azg) * 57.2958f;
    Serial.print("accel(g) ");
    Serial.print(axg, 2); Serial.print(" "); Serial.print(ayg, 2); Serial.print(" "); Serial.print(azg, 2);
    Serial.print("  gyro(dps) ");
    Serial.print(gx / 131.0f, 1); Serial.print(" "); Serial.print(gy / 131.0f, 1); Serial.print(" "); Serial.print(gz / 131.0f, 1);
    Serial.print("  pitch "); Serial.print(pitch, 1);
    Serial.print(" roll "); Serial.println(roll, 1);
    return;
  }
  if (cmd == "m" || cmd == "motor") {
    if (ntok < 3) { Serial.println("usage: m <FL|FR|RL|RR|ALL> <fwd|rev|stop> [0-255]"); return; }
    String who = tok[1]; who.toUpperCase();
    String dir = tok[2]; dir.toLowerCase();
    int duty = (ntok >= 4) ? atoi(tok[3].c_str()) : 150;
    duty = constrain(duty, 0, 255);
    if (dir == "stop") {
      if (who == "ALL") stopAllMotors(); else setMotor(who.c_str(), 0);
      Serial.println("stopped");
    } else if (dir == "fwd") {
      if (who == "ALL") setAllMotors(duty); else setMotor(who.c_str(), duty);
    } else if (dir == "rev") {
      if (who == "ALL") setAllMotors(-duty); else setMotor(who.c_str(), -duty);
    } else {
      Serial.println("direction must be fwd|rev|stop");
    }
    return;
  }
  if (cmd == "mt") { motorTestAll(); return; }
  if (cmd == "ss") { servoScan(); return; }
  if (cmd == "spos" || cmd == "sload") {
    if (ntok < 2) { Serial.println("usage: spos <id> | sload <id>"); return; }
    uint8_t id = (uint8_t)atoi(tok[1].c_str());
    uint8_t addr = (cmd == "spos") ? 0x38 : 0x3C;  // Feetech STS: position/load
    uint16_t val = 0;
    if (servoReadWord(id, addr, val)) {
      Serial.print(cmd == "spos" ? "position raw = " : "load raw = ");
      Serial.println(val);
    } else {
      Serial.println("no reply / bad checksum (check ID, model memory map, adapter)");
    }
    return;
  }
  if (cmd == "led" || cmd == "ledext") {
    if (ntok < 4) { Serial.println("usage: led <r> <g> <b>"); return; }
    int r = constrain(atoi(tok[1].c_str()), 0, 255);
    int g = constrain(atoi(tok[2].c_str()), 0, 255);
    int b = constrain(atoi(tok[3].c_str()), 0, 255);
    int pin = (cmd == "led") ? PIN_LED_ONBOARD : PIN_LED_EXT;
    neopixelWrite(pin, r, g, b);
    Serial.print("wrote RGB to GPIO"); Serial.println(pin);
    return;
  }
  if (cmd == "tft") {
    if (ntok < 2) {
      Serial.println("usage: tft st7735 [black|green|red|144] | tft ili9341 | tft off");
      return;
    }
    String kind = tok[1]; kind.toLowerCase();
    String tab = (ntok >= 3) ? tok[2] : String("");
    tab.toLowerCase();
    if (kind == "off") {
      if (tft) tft->fillScreen(0);
      Serial.println("tft cleared");
    } else if (kind == "st7735") {
      tftStartST7735(tab);
    } else if (kind == "ili9341") {
      tftStartILI9341();
    } else {
      Serial.println("unknown tft driver (st7735 | ili9341 | off)");
    }
    return;
  }
  if (cmd == "pins") { printMotors(); return; }
  Serial.print("unknown command: "); Serial.println(line);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  // Make sure nothing moves at boot.
  for (int i = 0; i < MOTOR_COUNT; i++) {
    pinMode(MOTORS[i].in1, OUTPUT);
    pinMode(MOTORS[i].in2, OUTPUT);
    analogWrite(MOTORS[i].in1, 0);
    analogWrite(MOTORS[i].in2, 0);
  }
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);   // 100 kHz is safer with MPU6050 clones
  Serial1.begin(SERVO_BAUD, SERIAL_8N1, PIN_SERVO_RX, PIN_SERVO_TX);

  // TFT pins idle: CS high, backlight on, SPI bus mapped to our pins
  pinMode(PIN_TFT_CS, OUTPUT); digitalWrite(PIN_TFT_CS, HIGH);
  pinMode(PIN_TFT_DC, OUTPUT);
  pinMode(PIN_TFT_RST, OUTPUT); digitalWrite(PIN_TFT_RST, HIGH);
  pinMode(PIN_TFT_BL, OUTPUT); digitalWrite(PIN_TFT_BL, HIGH);
  SPI.begin(PIN_TFT_SCK, PIN_TFT_MISO, PIN_TFT_MOSI, PIN_TFT_CS);

  neopixelWrite(PIN_LED_ONBOARD, 0, 0, 20);  // dim blue = booted
  Serial.println();
  Serial.println("TileGuard ESP32-S3 N16R8 bring-up booted.");
  Serial.println("Lift the wheels off the bench before motor tests.");
  printHelp();
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    handleLine(line);
  }
  delay(10);
}
