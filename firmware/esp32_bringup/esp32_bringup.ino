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
#include <Adafruit_PWMServoDriver.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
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

// ------------------------------- Bluetooth ----------------------------------
// Nordic UART Service (NUS) BLE bridge: the dashboard server connects as a
// BLE central and exchanges the same line-based commands as the serial menu.
static const char *NUS_SVC = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char *NUS_RX  = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
static const char *NUS_TX  = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

static bool bleConnected = false;
static volatile bool bleNeedAdv = false;
static BLECharacteristic *bleTxChar = nullptr;
static void bleEmitByte(uint8_t c);
static void handleLine(String line);

class TeePrint : public Print {
 public:
  size_t write(uint8_t c) override {
    Serial.write(c);
    if (bleConnected) bleEmitByte(c);
    return 1;
  }
  size_t write(const uint8_t *buffer, size_t size) override {
    Serial.write(buffer, size);
    if (bleConnected) for (size_t i = 0; i < size; i++) bleEmitByte(buffer[i]);
    return size;
  }
};
static TeePrint Log;

static char bleOutBuf[200];
static size_t bleOutLen = 0;

static void bleFlushOut() {
  if (bleTxChar && bleConnected && bleOutLen > 0) {
    for (size_t i = 0; i < bleOutLen; i += 20) {
      size_t n = bleOutLen - i;
      if (n > 20) n = 20;
      bleTxChar->setValue((uint8_t *)(bleOutBuf + i), n);
      bleTxChar->notify();
      delay(2);
    }
  }
  bleOutLen = 0;
}

static void bleEmitByte(uint8_t c) {
  bleOutBuf[bleOutLen++] = (char)c;
  if (c == '\n' || bleOutLen >= sizeof(bleOutBuf) - 1) bleFlushOut();
}

static portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
static char bleRxBuf[128];
static size_t bleRxLen = 0;
static char bleCmdQ[4][128];
static int bleQHead = 0;
static int bleQCount = 0;

class BleRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String v = c->getValue();
    for (size_t i = 0; i < v.length(); i++) {
      char ch = v[i];
      if (ch == '\r') continue;
      portENTER_CRITICAL(&bleMux);
      if (ch == '\n') {
        if (bleRxLen > 0 && bleQCount < 4) {
          int idx = (bleQHead + bleQCount) % 4;
          memcpy(bleCmdQ[idx], bleRxBuf, bleRxLen);
          bleCmdQ[idx][bleRxLen] = 0;
          bleQCount++;
        }
        bleRxLen = 0;
      } else if (bleRxLen < sizeof(bleRxBuf) - 1) {
        bleRxBuf[bleRxLen++] = ch;
      }
      portEXIT_CRITICAL(&bleMux);
    }
  }
};

class BleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    bleConnected = true;
    bleNeedAdv = false;
    Log.println("BLE connected");
  }
  void onDisconnect(BLEServer *s) override {
    bleConnected = false;
    bleNeedAdv = true;   // loop restarts advertising after the stack settles
    Log.println("BLE disconnected");
  }
};

static void bleSetup() {
  BLEDevice::init("TileGuard");
  BLEDevice::setMTU(185);
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new BleServerCallbacks());
  BLEService *svc = server->createService(NUS_SVC);
  bleTxChar = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  bleTxChar->addDescriptor(new BLE2902());
  BLECharacteristic *rx = svc->createCharacteristic(
      NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new BleRxCallbacks());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SVC);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();
  Log.println("BLE advertising as TileGuard (NUS UART)");
}

static void blePollCommands() {
  char cmd[128];
  bool has = false;
  portENTER_CRITICAL(&bleMux);
  if (bleQCount > 0) {
    memcpy(cmd, bleCmdQ[bleQHead], sizeof(cmd));
    bleQHead = (bleQHead + 1) % 4;
    bleQCount--;
    has = true;
  }
  portEXIT_CRITICAL(&bleMux);
  if (has) handleLine(String(cmd));
}

struct MotorPins { const char *name; int in1; int in2; };
static const MotorPins MOTORS[] = {
  {"FL", PIN_FL_IN1, PIN_FL_IN2},
  {"FR", PIN_FR_IN1, PIN_FR_IN2},
  {"RL", PIN_RL_IN1, PIN_RL_IN2},
  {"RR", PIN_RR_IN1, PIN_RR_IN2},
};
static const int MOTOR_COUNT = sizeof(MOTORS) / sizeof(MOTORS[0]);

// Wheel output mode: false = DRV8833/TB6612 H-bridge (analogWrite, default now
// that the DC drivers are fitted); true = 360-deg servos on PCA9685 ch0-3
// (fallback: direct GPIO5/7/16/18 at 50 Hz). Switch with 'wheels servo|dc'.
static bool wheelServoMode = false;
static int wheelTrimUs[MOTOR_COUNT] = {0, 0, 0, 0};

// PCA9685 16-ch PWM driver (default I2C 0x40): servo channels 0..3 = FL,FR,RL,RR.
// If the PCA9685 is not found, wheels fall back to direct GPIO LEDC PWM on IN1 pins.
static Adafruit_PWMServoDriver wheelPwm(0x40);
static bool pcaReady = false;
static bool servoPwmDirect = false;

// MPU6050 registers
static const uint8_t MPU_ADDR = 0x68;
static const uint8_t REG_WHO_AM_I = 0x75;
static const uint8_t REG_PWR_MGMT_1 = 0x6B;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;

// ---------------------------------------------------------------------------

static uint32_t servoPulseDuty(int us) {
  us = constrain(us, 500, 2500);
  return (uint32_t)us * 65536UL / 20000UL;   // 50 Hz period = 20 ms
}

static bool pcaInit() {
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) {
    pcaReady = false;
    return false;
  }
  wheelPwm.begin();
  wheelPwm.setPWMFreq(50);
  pcaReady = true;
  if (servoPwmDirect) {
    for (int i = 0; i < MOTOR_COUNT; i++) ledcDetach(MOTORS[i].in1);
    servoPwmDirect = false;
  }
  Log.println("PCA9685 ready at 0x40: servo ch0=FL ch1=FR ch2=RL ch3=RR");
  return true;
}

static void servoWriteWheel(int i, int speed) {
  int us = 1500 + wheelTrimUs[i];   // 1500 us = stop for these 360 servos
  if (speed > 0) us += 50 + (speed * (2400 - 1550)) / 255;         // 1550..2400 us
  else if (speed < 0) us -= 50 + ((-speed) * (1450 - 600)) / 255;  // 1450..600 us
  us = constrain(us, 600, 2400);
  if (pcaReady) {
    wheelPwm.setPWM(i, 0, (uint16_t)((uint32_t)us * 4096UL / 20000UL));
  } else {
    ledcWrite(MOTORS[i].in1, servoPulseDuty(us));
  }
}

static void stopAllMotors() {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (wheelServoMode) {
      servoWriteWheel(i, 0);          // 1500 us = stop/neutral
    } else {
      analogWrite(MOTORS[i].in1, 0);
      analogWrite(MOTORS[i].in2, 0);
    }
  }
}

// speed: -255..255
static void setMotor(const char *name, int speed) {
  speed = constrain(speed, -255, 255);
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (strcasecmp(name, MOTORS[i].name) == 0) {
      if (wheelServoMode) {
        servoWriteWheel(i, speed);
      } else if (speed >= 0) {
        analogWrite(MOTORS[i].in1, speed);
        analogWrite(MOTORS[i].in2, 0);
      } else {
        analogWrite(MOTORS[i].in1, 0);
        analogWrite(MOTORS[i].in2, -speed);
      }
      return;
    }
  }
  Log.print("unknown motor: "); Log.println(name);
}

static void setWheelMode(bool servos) {
  if (servos == wheelServoMode) {
    Log.println(servos ? "wheel mode already: 360 servos" : "wheel mode already: DC H-bridge");
    return;
  }
  stopAllMotors();
  wheelServoMode = servos;
  if (servos && !pcaReady) pcaInit();
  for (int i = 0; i < MOTOR_COUNT; i++) {
    pinMode(MOTORS[i].in1, OUTPUT);
    pinMode(MOTORS[i].in2, OUTPUT);
    if (servos) {
      if (!pcaReady) { ledcAttach(MOTORS[i].in1, 50, 16); servoPwmDirect = true; }
    } else {
      ledcDetach(MOTORS[i].in1);
      analogWrite(MOTORS[i].in1, 0);
      analogWrite(MOTORS[i].in2, 0);
    }
  }
  stopAllMotors();
  Log.println(servos ? (pcaReady ? "wheel mode: 360-deg servos on PCA9685 ch0-3 (50 Hz)"
                                  : "wheel mode: 360-deg servos (direct GPIO 50 Hz PWM)")
                     : "wheel mode: DC H-bridge (analogWrite)");
}

static void setAllMotors(int speed) {
  for (int i = 0; i < MOTOR_COUNT; i++) setMotor(MOTORS[i].name, speed);
}

static void printHelp() {
  Log.println();
  Log.println("=== TileGuard ESP32-S3 bring-up menu ===");
  Log.println("  help                 this list");
  Log.println("  scan                 I2C scan (expects 0x68 MPU6050)");
  Log.println("  imu [n]              read n MPU6050 samples (default 5)");
  Log.println("  sample (s)           one IMU sample for dashboard polling");
  Log.println("  m <FL|FR|RL|RR|ALL> <fwd|rev|stop> [0-255]");
  Log.println("  drive <dir> [0-255]  mecanum move: fwd/back/left/right/fwd_left/fwd_right/");
  Log.println("                       back_left/back_right/spin_left/spin_right/stop");
  Log.println("  wheels [dc|servo]    wheel output mode (default dc = DRV8833 H-bridge)");
  Log.println("  trim <FL|FR|RL|RR|ALL> <us>  servo neutral trim offset (-100..100)");
  Log.println("  pca                  re-probe PCA9685 at 0x40 (servo ch0-3)");
  Log.println("  mt                   run automatic motor test (all wheels, ramp)");
  Log.println("  ss                   scan bus-servo IDs 1..20 (Feetech/STS ping)");
  Log.println("  spos <id>            read servo position (STS addr 0x38)");
  Log.println("  sload <id>           read servo load (STS addr 0x3C)");
  Log.println("  led <r> <g> <b>      onboard RGB (0-255 each; 0 0 0 = off)");
  Log.println("  ledext <r> <g> <b>   external WS2812 on GPIO2 (needs 5V + shifter)");
  Log.println("  tft st7735 [tab]     TFT test pattern: tab=black|green|red|144");
  Log.println("  tft ili9341          TFT test pattern (ILI9341 240x320)");
  Log.println("  tft off              clear display");
  Log.println("  stop                 stop all motors immediately");
  Log.println("=======================================");
}

// ---------------------------- I2C / MPU6050 --------------------------------

static void i2cScan() {
  Log.println("I2C scan (SDA=8, SCL=9)...");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Log.print("  found 0x"); 
      if (addr < 16) Log.print("0");
      Log.println(addr, HEX);
      found++;
    }
  }
  if (!found) Log.println("  no devices found (check wiring / 3V3 / pull-ups)");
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
    Log.println("MPU6050 not responding at 0x68 (run 'scan')");
    return;
  }
  Wire.requestFrom((int)MPU_ADDR, 1);
  uint8_t who = Wire.available() ? Wire.read() : 0;
  Log.print("MPU6050 WHO_AM_I = 0x"); Log.println(who, HEX);
  if (!mpuInit()) { Log.println("MPU6050 init failed"); return; }
  Log.println("MPU6050 init ok");
}

static void imuSample(int n) {
  if (!mpuInit()) { Log.println("MPU6050 init failed"); return; }
  for (int i = 0; i < n; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpuReadRaw(ax, ay, az, gx, gy, gz);
    float axg = ax / 16384.0f, ayg = ay / 16384.0f, azg = az / 16384.0f;
    float pitch = atan2f(-axg, sqrtf(ayg * ayg + azg * azg)) * 57.2958f;
    float roll  = atan2f( ayg, azg) * 57.2958f;
    Log.print("accel(g) ");
    Log.print(axg, 2); Log.print(" "); Log.print(ayg, 2); Log.print(" "); Log.print(azg, 2);
    Log.print("  gyro(dps) ");
    Log.print(gx / 131.0f, 1); Log.print(" "); Log.print(gy / 131.0f, 1); Log.print(" "); Log.print(gz / 131.0f, 1);
    Log.print("  pitch "); Log.print(pitch, 1);
    Log.print(" roll "); Log.println(roll, 1);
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
  Log.println("Scanning bus servo IDs 1..20 (Feetech/STS protocol, 1 Mbit)...");
  int found = 0;
  for (uint8_t id = 1; id <= 20; id++) {
    if (servoPing(id, 30)) {
      Log.print("  servo found: ID "); Log.println(id);
      found++;
    }
  }
  if (!found) Log.println("  no servo replies (check adapter, baud, servo power, common GND)");
}

// ------------------------------- Serial CLI ---------------------------------

static void printMotors() {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    Log.print(MOTORS[i].name);
    Log.print(": IN1="); Log.print(MOTORS[i].in1);
    Log.print(" IN2="); Log.println(MOTORS[i].in2);
  }
}

// Mecanum mixing: vx forward, vy right, w clockwise (spin_right).
// wheel order in MOTORS[] is FL, FR, RL, RR.
static void driveWheels(const char *dir, int duty) {
  int vx = 0, vy = 0, w = 0;
  String d(dir); d.toLowerCase();
  if (d == "fwd" || d == "forward") vx = 1;
  else if (d == "back" || d == "backward") vx = -1;
  else if (d == "left") vy = -1;
  else if (d == "right") vy = 1;
  else if (d == "fwd_left" || d == "forward_left") { vx = 1; vy = -1; }
  else if (d == "fwd_right" || d == "forward_right") { vx = 1; vy = 1; }
  else if (d == "back_left" || d == "backward_left") { vx = -1; vy = -1; }
  else if (d == "back_right" || d == "backward_right") { vx = -1; vy = 1; }
  else if (d == "spin_left" || d == "rot_left" || d == "ccw") w = -1;
  else if (d == "spin_right" || d == "rot_right" || d == "cw") w = 1;
  else if (d == "stop") { stopAllMotors(); Log.println("drive stop"); return; }
  else { Log.println("unknown drive dir (fwd/back/left/right/diagonals/spin_left/spin_right/stop)"); return; }
  int raw[4] = {
    vx + vy + w,   // FL
    vx - vy - w,   // FR
    vx - vy + w,   // RL
    vx + vy - w    // RR
  };
  int mx = 1;
  for (int i = 0; i < 4; i++) { int a = abs(raw[i]); if (a > mx) mx = a; }
  for (int i = 0; i < 4; i++) setMotor(MOTORS[i].name, raw[i] * duty / mx);
  Log.print("drive "); Log.print(d); Log.print(" @"); Log.println(duty);
}

static void motorTestAll() {
  Log.println("Motor auto-test: each wheel forward 1.2s, stop, reverse 1.2s, stop, ramp.");
  const char *order[] = {"FL", "FR", "RL", "RR"};
  for (int i = 0; i < 4; i++) {
    Log.print("  "); Log.println(order[i]);
    setMotor(order[i], 150); delay(1200);
    setMotor(order[i], 0); delay(300);
    setMotor(order[i], -150); delay(1200);
    setMotor(order[i], 0); delay(300);
  }
  Log.println("Ramp all motors 0 -> 200 -> 0:");
  for (int s = 0; s <= 200; s += 20) { setAllMotors(s); delay(100); }
  delay(300);
  for (int s = 200; s >= 0; s -= 20) { setAllMotors(s); delay(100); }
  stopAllMotors();
  Log.println("Motor auto-test done.");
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
  Log.print("tft: ST7735 init + test pattern drawn (tab=");
  Log.print(tabName); Log.println("; 128x160)");
  return true;
}

static bool tftStartILI9341() {
  if (!tft9341) tft9341 = new Adafruit_ILI9341(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
  tft9341->begin();
  tft9341->setRotation(1);
  tft = tft9341;
  tftDrawTest(tft, tft9341->width(), tft9341->height(), "ILI9341");
  Log.println("tft: ILI9341 init + test pattern drawn (240x320)");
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
  if (cmd == "stop") { stopAllMotors(); Log.println("all stop"); return; }
  if (cmd == "scan") { i2cScan(); return; }
  if (cmd == "imu") {
    if (ntok >= 2) imuSample(atoi(tok[1].c_str()));
    else { imuInfo(); imuSample(5); }
    return;
  }
  if (cmd == "sample" || cmd == "s") {
    if (!mpuInit()) { Log.println("MPU6050 init failed"); return; }
    int16_t ax, ay, az, gx, gy, gz;
    mpuReadRaw(ax, ay, az, gx, gy, gz);
    float axg = ax / 16384.0f, ayg = ay / 16384.0f, azg = az / 16384.0f;
    float pitch = atan2f(-axg, sqrtf(ayg * ayg + azg * azg)) * 57.2958f;
    float roll  = atan2f( ayg, azg) * 57.2958f;
    Log.print("accel(g) ");
    Log.print(axg, 2); Log.print(" "); Log.print(ayg, 2); Log.print(" "); Log.print(azg, 2);
    Log.print("  gyro(dps) ");
    Log.print(gx / 131.0f, 1); Log.print(" "); Log.print(gy / 131.0f, 1); Log.print(" "); Log.print(gz / 131.0f, 1);
    Log.print("  pitch "); Log.print(pitch, 1);
    Log.print(" roll "); Log.println(roll, 1);
    return;
  }
  if (cmd == "m" || cmd == "motor") {
    if (ntok < 3) { Log.println("usage: m <FL|FR|RL|RR|ALL> <fwd|rev|stop> [0-255]"); return; }
    String who = tok[1]; who.toUpperCase();
    String dir = tok[2]; dir.toLowerCase();
    int duty = (ntok >= 4) ? atoi(tok[3].c_str()) : 150;
    duty = constrain(duty, 0, 255);
    if (dir == "stop") {
      if (who == "ALL") stopAllMotors(); else setMotor(who.c_str(), 0);
      Log.println("stopped");
    } else if (dir == "fwd") {
      if (who == "ALL") setAllMotors(duty); else setMotor(who.c_str(), duty);
    } else if (dir == "rev") {
      if (who == "ALL") setAllMotors(-duty); else setMotor(who.c_str(), -duty);
    } else {
      Log.println("direction must be fwd|rev|stop");
    }
    return;
  }
  if (cmd == "wheels") {
    if (ntok < 2) {
      Log.println(wheelServoMode ? "wheel mode: 360 servos (use 'wheels dc' for H-bridge)"
                                 : "wheel mode: DC H-bridge (use 'wheels servo' for 360 servos)");
      return;
    }
    String m = tok[1]; m.toLowerCase();
    if (m == "servo" || m == "servos") setWheelMode(true);
    else if (m == "dc") setWheelMode(false);
    else Log.println("usage: wheels [dc|servo]");
    return;
  }
  if (cmd == "trim") {
    if (ntok < 3) { Log.println("usage: trim <FL|FR|RL|RR|ALL> <us offset -100..100>"); return; }
    String who = tok[1]; who.toUpperCase();
    int off = constrain(atoi(tok[2].c_str()), -100, 100);
    bool any = false;
    for (int i = 0; i < MOTOR_COUNT; i++) {
      if (who == "ALL" || who == MOTORS[i].name) {
        wheelTrimUs[i] += off;
        wheelTrimUs[i] = constrain(wheelTrimUs[i], -150, 150);
        any = true;
        Log.print(MOTORS[i].name); Log.print(" trim = "); Log.println(wheelTrimUs[i]);
      }
    }
    if (!any) Log.println("unknown wheel (FL|FR|RL|RR|ALL)");
    if (wheelServoMode) stopAllMotors();
    return;
  }
  if (cmd == "pca") {
    if (pcaInit()) {
      if (wheelServoMode) stopAllMotors();
    } else {
      Log.println("PCA9685 not found at 0x40 (check VCC=3V3, GND, SDA=8, SCL=9, A0-A5 open)");
    }
    return;
  }
  if (cmd == "drive" || cmd == "d") {
    if (ntok < 2) { Log.println("usage: drive <fwd|back|left|right|fwd_left|fwd_right|back_left|back_right|spin_left|spin_right|stop> [duty]"); return; }
    int duty = (ntok >= 3) ? atoi(tok[2].c_str()) : 150;
    driveWheels(tok[1].c_str(), constrain(duty, 0, 255));
    return;
  }
  if (cmd == "mt") { motorTestAll(); return; }
  if (cmd == "ss") { servoScan(); return; }
  if (cmd == "spos" || cmd == "sload") {
    if (ntok < 2) { Log.println("usage: spos <id> | sload <id>"); return; }
    uint8_t id = (uint8_t)atoi(tok[1].c_str());
    uint8_t addr = (cmd == "spos") ? 0x38 : 0x3C;  // Feetech STS: position/load
    uint16_t val = 0;
    if (servoReadWord(id, addr, val)) {
      Log.print(cmd == "spos" ? "position raw = " : "load raw = ");
      Log.println(val);
    } else {
      Log.println("no reply / bad checksum (check ID, model memory map, adapter)");
    }
    return;
  }
  if (cmd == "led" || cmd == "ledext") {
    if (ntok < 4) { Log.println("usage: led <r> <g> <b>"); return; }
    int r = constrain(atoi(tok[1].c_str()), 0, 255);
    int g = constrain(atoi(tok[2].c_str()), 0, 255);
    int b = constrain(atoi(tok[3].c_str()), 0, 255);
    int pin = (cmd == "led") ? PIN_LED_ONBOARD : PIN_LED_EXT;
    neopixelWrite(pin, r, g, b);
    Log.print("wrote RGB to GPIO"); Log.println(pin);
    return;
  }
  if (cmd == "tft") {
    if (ntok < 2) {
      Log.println("usage: tft st7735 [black|green|red|144] | tft ili9341 | tft off");
      return;
    }
    String kind = tok[1]; kind.toLowerCase();
    String tab = (ntok >= 3) ? tok[2] : String("");
    tab.toLowerCase();
    if (kind == "off") {
      if (tft) tft->fillScreen(0);
      Log.println("tft cleared");
    } else if (kind == "st7735") {
      tftStartST7735(tab);
    } else if (kind == "ili9341") {
      tftStartILI9341();
    } else {
      Log.println("unknown tft driver (st7735 | ili9341 | off)");
    }
    return;
  }
  if (cmd == "pins") { printMotors(); return; }
  Log.print("unknown command: "); Log.println(line);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  // Make sure nothing moves at boot.
  for (int i = 0; i < MOTOR_COUNT; i++) {
    pinMode(MOTORS[i].in1, OUTPUT);
    pinMode(MOTORS[i].in2, OUTPUT);
    if (wheelServoMode) {
      if (!pcaReady) { ledcAttach(MOTORS[i].in1, 50, 16); servoPwmDirect = true; }
    } else {
      analogWrite(MOTORS[i].in1, 0);
      analogWrite(MOTORS[i].in2, 0);
    }
  }
  stopAllMotors();   // neutral pulse (1.5 ms) for servos; 0 for H-bridge
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);   // 100 kHz is safer with MPU6050 clones
  pcaInit();               // PCA9685 at 0x40 if present (servo wheel driver)
  Serial1.begin(SERVO_BAUD, SERIAL_8N1, PIN_SERVO_RX, PIN_SERVO_TX);

  // TFT pins idle: CS high, backlight on, SPI bus mapped to our pins
  pinMode(PIN_TFT_CS, OUTPUT); digitalWrite(PIN_TFT_CS, HIGH);
  pinMode(PIN_TFT_DC, OUTPUT);
  pinMode(PIN_TFT_RST, OUTPUT); digitalWrite(PIN_TFT_RST, HIGH);
  pinMode(PIN_TFT_BL, OUTPUT); digitalWrite(PIN_TFT_BL, HIGH);
  SPI.begin(PIN_TFT_SCK, PIN_TFT_MISO, PIN_TFT_MOSI, PIN_TFT_CS);

  neopixelWrite(PIN_LED_ONBOARD, 0, 0, 20);  // dim blue = booted
  Log.println();
  Log.println("TileGuard ESP32-S3 N16R8 bring-up booted.");
  Log.println("Lift the wheels off the bench before motor tests.");
  bleSetup();
  printHelp();
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    handleLine(line);
  }
  blePollCommands();
  if (bleNeedAdv && !bleConnected) {
    bleNeedAdv = false;
    delay(150);
    BLEDevice::startAdvertising();
    Serial.println("BLE advertising restarted");
  }
  delay(5);
}
