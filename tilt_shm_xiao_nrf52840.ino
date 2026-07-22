/*
  Static Inclinometer Node (SHM) for Seeed XIAO nRF52840
  - ADXL355 over SPI
  - Blues Notecard over I2C
  - Hourly sample + deep sleep
  - Wake on ADXL355 interrupt (motion/activity)

  Arduino IDE board:
    Seeed XIAO nRF52840 Sense (or XIAO nRF52840)

  Libraries:
    - Blues Wireless Notecard
    - nRF52 core (Seeed/mbed)

  IMPORTANT:
    - Replace PRODUCT_UID
    - Confirm ADXL355 INT pin wiring to a wake-capable GPIO
*/

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Notecard.h>
#include <math.h>

// ---------------------- USER CONFIG ----------------------
#define PRODUCT_UID "com.your-company:tilt-shm-v1"   // <-- set yours
static const uint32_t SAMPLE_INTERVAL_S = 3600;      // 1 hour
// --------------------------------------------------------

// XIAO nRF52840 pins (adjust if your wiring differs)
static const int PIN_ADXL_CS   = D1;   // SPI CS
static const int PIN_ADXL_INT1 = D2;   // ADXL355 INT1 -> wake pin

// ADXL355 registers
#define ADXL355_REG_POWER_CTL     0x2D
#define ADXL355_REG_RANGE         0x2C
#define ADXL355_REG_FILTER        0x28
#define ADXL355_REG_INT_MAP       0x2A
#define ADXL355_REG_INT_EN        0x2E
#define ADXL355_REG_STATUS        0x04

#define ADXL355_REG_XDATA3        0x08
#define ADXL355_REG_YDATA3        0x0B
#define ADXL355_REG_ZDATA3        0x0E

#define ADXL355_REG_THRESH_ACT_H  0x25
#define ADXL355_REG_THRESH_ACT_L  0x26
#define ADXL355_REG_ACT_COUNT     0x27

#define ADXL355_STANDBY_BIT       0x01
#define ADXL355_RANGE_2G          0x01

Notecard notecard;
volatile bool g_motionWake = false;
uint32_t g_lastSampleEpoch = 0;

// ---------------------- ADXL355 SPI ----------------------
uint8_t adxlReadReg(uint8_t reg) {
  digitalWrite(PIN_ADXL_CS, LOW);
  SPI.transfer((reg << 1) | 0x01);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_ADXL_CS, HIGH);
  return v;
}

void adxlWriteReg(uint8_t reg, uint8_t val) {
  digitalWrite(PIN_ADXL_CS, LOW);
  SPI.transfer((reg << 1) & 0xFE);
  SPI.transfer(val);
  digitalWrite(PIN_ADXL_CS, HIGH);
}

int32_t adxlRead20(uint8_t baseReg) {
  digitalWrite(PIN_ADXL_CS, LOW);
  SPI.transfer((baseReg << 1) | 0x01);
  uint8_t b2 = SPI.transfer(0x00);
  uint8_t b1 = SPI.transfer(0x00);
  uint8_t b0 = SPI.transfer(0x00);
  digitalWrite(PIN_ADXL_CS, HIGH);

  int32_t raw = ((int32_t)b2 << 12) | ((int32_t)b1 << 4) | ((b0 >> 4) & 0x0F);
  if (raw & (1 << 19)) raw |= 0xFFF00000; // sign extend 20-bit
  return raw;
}

bool initADXL355() {
  pinMode(PIN_ADXL_CS, OUTPUT);
  digitalWrite(PIN_ADXL_CS, HIGH);
  SPI.begin();

  // standby during config
  adxlWriteReg(ADXL355_REG_POWER_CTL, ADXL355_STANDBY_BIT);

  // ±2g for best static tilt resolution
  adxlWriteReg(ADXL355_REG_RANGE, ADXL355_RANGE_2G);

  // low ODR, HPF off for static gravity tilt
  adxlWriteReg(ADXL355_REG_FILTER, 0x06);

  // activity threshold/count (tune on real installation)
  adxlWriteReg(ADXL355_REG_THRESH_ACT_H, 0x00);
  adxlWriteReg(ADXL355_REG_THRESH_ACT_L, 0x30);
  adxlWriteReg(ADXL355_REG_ACT_COUNT, 0x02);

  // map + enable activity interrupt on INT1
  adxlWriteReg(ADXL355_REG_INT_MAP, 0x00);
  adxlWriteReg(ADXL355_REG_INT_EN, 0x10); // activity enable bit

  // measurement mode
  adxlWriteReg(ADXL355_REG_POWER_CTL, 0x00);

  delay(20);
  return true;
}

void readAccelG(float &ax, float &ay, float &az) {
  int32_t x = adxlRead20(ADXL355_REG_XDATA3);
  int32_t y = adxlRead20(ADXL355_REG_YDATA3);
  int32_t z = adxlRead20(ADXL355_REG_ZDATA3);

  const float LSB_PER_G = 256000.0f; // ±2g sensitivity
  ax = x / LSB_PER_G;
  ay = y / LSB_PER_G;
  az = z / LSB_PER_G;
}

void computeTilt(float ax, float ay, float az, float &rollDeg, float &pitchDeg) {
  rollDeg  = atan2f(ay, az) * 180.0f / PI;
  pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
}

// ---------------------- Notecard ----------------------
void initNotecard() {
  Wire.begin();
  notecard.begin();

  J *req = notecard.newRequest("hub.set");
  JAddStringToObject(req, "product", PRODUCT_UID);
  JAddStringToObject(req, "mode", "periodic");
  JAddStringToObject(req, "outbound", "60m");
  JAddStringToObject(req, "inbound", "0");
  notecard.sendRequest(req);

  req = notecard.newRequest("hub.sync");
  JAddBoolToObject(req, "allow", true);
  notecard.sendRequest(req);
}

float getBattV() {
  J *req = notecard.newRequest("card.voltage");
  J *rsp = notecard.requestAndResponse(req);
  float v = -1.0f;
  if (rsp) {
    if (JIsPresent(rsp, "value")) v = (float)JGetNumber(rsp, "value");
    notecard.deleteResponse(rsp);
  }
  return v;
}

uint32_t getNotecardTime() {
  J *req = notecard.newRequest("card.time");
  J *rsp = notecard.requestAndResponse(req);
  uint32_t t = 0;
  if (rsp) {
    if (JIsPresent(rsp, "time")) t = (uint32_t)JGetNumber(rsp, "time");
    notecard.deleteResponse(rsp);
  }
  return t;
}

void addTiltNote(float ax, float ay, float az, float roll, float pitch, bool motionWake) {
  J *req = notecard.newRequest("note.add");
  JAddStringToObject(req, "file", "tilt.qo");
  JAddBoolToObject(req, "sync", false);

  J *body = JCreateObject();
  JAddNumberToObject(body, "ax_g", ax);
  JAddNumberToObject(body, "ay_g", ay);
  JAddNumberToObject(body, "az_g", az);
  JAddNumberToObject(body, "roll_deg", roll);
  JAddNumberToObject(body, "pitch_deg", pitch);
  JAddNumberToObject(body, "batt_v", getBattV());
  JAddBoolToObject(body, "event_wake", motionWake);

  JAddItemToObject(req, "body", body);
  notecard.sendRequest(req);
}

// ---------------------- Power / Wake ----------------------
void onMotionISR() {
  g_motionWake = true;
}

void lowPowerWaitSeconds(uint32_t seconds) {
  uint32_t start = millis();
  uint32_t waitMs = seconds * 1000UL;

  while (!g_motionWake && (millis() - start < waitMs)) {
    __WFI();      // sleep until interrupt
  }
}

void takeReadingAndQueue(bool motionWake) {
  float ax, ay, az, roll, pitch;
  readAccelG(ax, ay, az);
  computeTilt(ax, ay, az, roll, pitch);
  addTiltNote(ax, ay, az, roll, pitch, motionWake);

  if (motionWake) {
    J *req = notecard.newRequest("hub.sync");
    JAddBoolToObject(req, "allow", true); // immediate alert upload
    notecard.sendRequest(req);
  }
}

// ---------------------- Arduino ----------------------
void setup() {
  pinMode(PIN_ADXL_INT1, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ADXL_INT1), onMotionISR, RISING);

  initADXL355();
  initNotecard();

  // First sample on boot
  takeReadingAndQueue(false);
  g_lastSampleEpoch = getNotecardTime();
  if (g_lastSampleEpoch == 0) g_lastSampleEpoch = 1;
}

void loop() {
  if (g_motionWake) {
    g_motionWake = false;
    (void)adxlReadReg(ADXL355_REG_STATUS); // clear latched source
    takeReadingAndQueue(true);
    g_lastSampleEpoch = getNotecardTime();
    if (g_lastSampleEpoch == 0) g_lastSampleEpoch = 1;
  }

  uint32_t nowEpoch = getNotecardTime();
  if (nowEpoch > 0 && (nowEpoch - g_lastSampleEpoch >= SAMPLE_INTERVAL_S)) {
    takeReadingAndQueue(false);
    g_lastSampleEpoch = nowEpoch;
  }

  lowPowerWaitSeconds(10);
}
