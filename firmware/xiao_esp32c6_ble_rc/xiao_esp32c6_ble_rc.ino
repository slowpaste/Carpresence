/*
 * Axial SCX30 + GOUPRC GP-M32 30A ESC + Seeed Studio XIAO ESP32-C6
 * + 3x TOF400C (VL53L1X 4m Laser Ranging) + VL53L7CX 8x8 front BLE RC Receiver Firmware
 *
 * Pinout on Seeed Studio XIAO ESP32-C6 (README "Hardware Wiring" has the full table):
 *   D0  (GPIO0)  -> D500 PWM (optional speed control; not driven yet: input = its own 10 Hz)
 *   D1  (GPIO1)  -> GP-M32 30A Brushless ESC Throttle Signal (50 Hz PWM, reversed: REVERSE_ESC)
 *   D2  (GPIO2)  -> Axial SX112 Steering Servo Signal (50 Hz PWM, reversed: REVERSE_STEER)
 *   D3  (GPIO21) -> Left  TOF400C XSHUT (Reassigned to I2C 0x30)
 *   D4  (GPIO22) -> Shared I2C SCL (TOF400Cs + front board)  [this harness: SCL on D4]
 *   D5  (GPIO23) -> Shared I2C SDA (TOF400Cs + front board)  [this harness: SDA on D5]
 *   D6  (GPIO16) -> Right TOF400C XSHUT (Reassigned to I2C 0x31)
 *   D7  (GPIO17) -> Rear  TOF400C XSHUT (Reassigned to I2C 0x32)
 *   D8  (GPIO19) -> free
 *   D9  (GPIO20) -> D500 Tx (Serial1 RX, 230400 baud)
 *   D10 (GPIO18) -> front board enable: 8x8 VL53L7CX LPn (or the older VL53L3CX's XSHUT)
 *   3V3 (Pin 12) -> TOF400C VIN pins + 8x8 VIN (Safe 3.3V logic domain)
 *   5V  (Pin 14) -> GP-M32 ESC 5V BEC (red) + servo middle wire + D500 P5V (common 5V bus)
 *   GND (Pin 13) -> Common Ground (ESC + servo + D500 + TOF400Cs + 8x8)
 */

#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <vl53lx_class.h> // STM32duino VL53L3CX (the front board on D10)
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "tof8_config.h"

#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CONTROL_CHAR_UUID   "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define TELEMETRY_CHAR_UUID "d8de624e-140f-4a22-8594-e2216b84a5f2"
// Full D500 scan stream: notifications of [0x4C, seq, n] + n x 44-byte lidar packets
// (each = bytes 2..45 of a checksummed LD packet: speed u16, start angle u16, 12 x (mm u16, intensity u8),
// end angle u16, the D500's timestamp u16 (ms, wraps at 30000): the phone maps it onto its own clock)
#define LIDAR_CHAR_UUID     "6e1d5f0a-3c7b-4a8e-9f21-d500a1b2c3d4"
#define TOF8_CHAR_UUID      "c7d42a10-53a5-4b78-9a6b-0808a1b2c3d4"
// Rear ToF bench test: write a "t" command as text (as on USB serial); notifications carry the readings:
// [0x52, seq, n, mode (0 off, 1 whole, 2 split x, 3 split y)] + n x 10 bytes:
// millis u32, roi u8 (0 whole, 1 A, 2 B), status u8, mm u16, signal u16 (MCPS x 100), all LE
#define REAR_TEST_CHAR_UUID "a7e1c0de-52a5-4e7a-9b1c-7ea2a1b2c3d4"

// XIAO ESP32-C6 PWM & I2C / XSHUT Pins
constexpr int PIN_ESC_THROTTLE = D1;
constexpr int PIN_SERVO_STEER  = D2;
constexpr int PIN_XSHUT_LEFT   = D3;
constexpr int PIN_I2C_SDA      = D5; // this harness: sensor SDA is on D5, SCL on D4
constexpr int PIN_I2C_SCL      = D4;
constexpr int PIN_XSHUT_RIGHT  = D6;
constexpr int PIN_XSHUT_REAR   = D7;
constexpr int PIN_L5CX_LPN     = D10; // 8x8 VL53L5CX enable (board pin "XSHUT"): held LOW (off) so it can't answer at 0x29 while the ToFs are readdressed
constexpr int PIN_D500_UART_RX = D9; // D500 360° LiDAR TX (230400 baud, 3.3V UART) -> XIAO D9 (GPIO20)
constexpr int PIN_STATUS_LED   = LED_BUILTIN;

// Reassigned 7-bit I2C Addresses for the 4x TOF400C (VL53L1X) modules (mounted at z = 40mm)
constexpr uint8_t I2C_ADDR_LEFT  = 0x30;
constexpr uint8_t I2C_ADDR_RIGHT = 0x31;
constexpr uint8_t I2C_ADDR_REAR  = 0x32;

// Safety & Timing Constants
constexpr uint32_t ESC_ARM_DELAY_MS       = 3000;
constexpr uint32_t FAILSAFE_TIMEOUT_MS    = 250;
constexpr uint32_t PWM_TICK_MS            = 20;   // 50 Hz RC PWM update
constexpr uint32_t TOF_POLL_INTERVAL_MS   = 33;   // 30 Hz ToF laser polling
constexpr uint32_t TELEMETRY_INTERVAL_MS  = 100;  // 10 Hz BLE telemetry notify
constexpr uint16_t REAR_REFLEX_STOP_MM    = 65;   // Auto-halt reverse if obstacle < 65mm behind bumper
constexpr uint16_t SIDE_REFLEX_STOP_MM    = 50;   // Auto-halt forward when steering into a side ToF reading < 50mm
constexpr int16_t  SIDE_REFLEX_STEER      = 300;  // ...and the steering command points that way (|steer| > 30%)

// PWM Pulse Limits (microseconds)
constexpr int PWM_NEUTRAL_US     = 1500;
constexpr int ESC_MIN_US         = 1000;
constexpr int ESC_MAX_US         = 2000;
constexpr int STEER_MIN_US       = 1150; // Safe endpoint for Axial SX112
constexpr int STEER_MAX_US       = 1850;
constexpr int CRAWL_MAX_DELTA_US = 225;  // 45% of +/-500us range
constexpr int SLEW_RATE_US_TICK  = 167;  // Max ESC us step away from neutral per 20 ms tick: 0 to full (500 us) in 60 ms,
                                          // a little faster than a trigger squeeze. Toward neutral is never limited.

// This truck's ESC and servo run the other way round from the commands (checked on the truck:
// forward drove it backwards, right steered left). Everything inside the firmware and in the
// telemetry stays "+ = forward / right"; only the pulse on the wire is mirrored around 1500 µs.
constexpr bool REVERSE_ESC   = true;
constexpr bool REVERSE_STEER = true;

enum class FrontChip { NONE, L3CX, L5CX, OTHER };
FrontChip probeFrontBoard();
void initFrontL3cx();
void initFrontTof8();
void pollFrontTof8();

// ESC and steering pulses straight from the LEDC at 16 bits (0.3 µs steps). ESP32Servo can't do
// this: its attach() resets the timer width to 10 bits (19.5 µs steps), whatever setTimerWidth()
// said before, which left the crawl throttle with ~7 usable steps past the ESC's dead band.
constexpr uint32_t SERVO_PWM_HZ   = 50;
constexpr uint8_t  SERVO_PWM_BITS = 16;
constexpr uint32_t SERVO_PERIOD_US = 1000000 / SERVO_PWM_HZ;
void writePulse(uint8_t pin, int us, int lo, int hi) {
  us = constrain(us, lo, hi);
  ledcWrite(pin, static_cast<uint32_t>((static_cast<uint64_t>(us) << SERVO_PWM_BITS) / SERVO_PERIOD_US));
}
void writeEsc(int us)   { writePulse(PIN_ESC_THROTTLE, REVERSE_ESC ? 2 * PWM_NEUTRAL_US - us : us, ESC_MIN_US, ESC_MAX_US); }
void writeSteer(int us) { writePulse(PIN_SERVO_STEER, REVERSE_STEER ? 2 * PWM_NEUTRAL_US - us : us, STEER_MIN_US, STEER_MAX_US); }

VL53L1X tofLeft;
VL53L1X tofRight;
VL53L1X tofRear;

bool tofLeftOnline  = false;
bool tofRightOnline = false;
bool tofRearOnline  = false;

uint16_t distLeftMm  = 4000;
uint16_t distRightMm = 4000;
uint16_t distRearMm  = 4000;
// Rear ToF bench test over USB serial ("t" commands, see rearTestCommand): 0 = off (normal driving)
struct { uint8_t mode = 0, next = 0, roi = 0; uint32_t startMs = 0; uint16_t halfMm[2] = {4000, 4000}; } rearTest;
BLECharacteristic* pRearTestChar = nullptr;
// Trailer hitched ("mt1" / "mt0", from the brain every 2 s): the rear ToF sees the trailer, so its
// reflex stop is off. Off again after a reset until the brain says so.
bool trailerMode = false;
char rearTestBleCmd[16] = "";            // written from the BLE callback, run from loop() (I2C lives there)
volatile bool rearTestBleCmdReady = false;
uint8_t rearTestBatch[4 + 8 * 10];
uint8_t rearTestBatchN = 0, rearTestSeq = 0;
uint32_t rearTestBatchMs = 0;
// Older front board on D10 (VL53L3CX, before the 8x8), moved to 0x34; still detected if refitted
VL53LX frontL3cx(&Wire, PIN_L5CX_LPN);
bool frontL3cxOnline = false;
uint16_t distFrontL3cxMm = 0;           // nearest real target, 0 = nothing
uint32_t frontL3cxMs = 0;               // last good reading
constexpr uint8_t I2C_ADDR_FRONT_L3CX = 0x34;
// Where the beam meets the floor: measured 44 mm up and about level, so the bottom of its ~25°
// cone reaches the floor at 44 / tan 12.5° ≈ 200 mm (the bench read a steady ~203 mm). A target
// within ±20 % of that is the floor, not an obstacle. 0 = no floor filter.
constexpr uint16_t FRONT_FLOOR_MM = 200;

// D500 360° LiDAR (LD19 / STL-19P 47-byte 0x54 0x2C packet parser on Serial1 @ 230400 baud)
bool     d500Online = false;
uint8_t  d500Buf[47];
uint8_t  d500Idx = 0;
uint16_t d500SectorMinMm[8] = {12000, 12000, 12000, 12000, 12000, 12000, 12000, 12000};
uint32_t d500GoodPackets = 0, d500BadCrc = 0, lidarNotifies = 0;
uint16_t d500SpeedDps = 0;                 // the lidar's own reported speed (degrees per second)
constexpr int PIN_D500_PWM = D0;
int d500PwmDuty = -1;                      // -1 = D0 released (lidar's own speed control)

constexpr size_t LIDAR_PKT_BYTES = 44;      // speed .. timestamp of one LD packet
constexpr size_t LIDAR_PKTS_PER_NOTIFY = 5; // 3 + 5*44 = 223 bytes: needs the 247-byte MTU the phone requests
uint8_t lidarBatch[3 + LIDAR_PKTS_PER_NOTIFY * LIDAR_PKT_BYTES];
size_t  lidarBatchCount = 0;
uint8_t lidarSeq = 0;
void publishLidarBatch();

// LD19 / D500 checksum: CRC-8, polynomial 0x4D, over bytes 0..45
uint8_t d500CrcTable[256];
void buildD500CrcTable() {
  for (int i = 0; i < 256; ++i) {
    uint8_t c = static_cast<uint8_t>(i);
    for (int b = 0; b < 8; ++b) c = (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ 0x4D) : static_cast<uint8_t>(c << 1);
    d500CrcTable[i] = c;
  }
}

void pollD500LidarUart() {
  while (Serial1.available()) {
    uint8_t b = static_cast<uint8_t>(Serial1.read());
    if (d500Idx == 0 && b != 0x54) continue;
    if (d500Idx == 1 && b != 0x2C) { d500Idx = 0; continue; }
    d500Buf[d500Idx++] = b;
    if (d500Idx == 47) {
      d500Idx = 0;
      uint8_t crc = 0;
      for (int i = 0; i < 46; ++i) crc = d500CrcTable[crc ^ d500Buf[i]];
      if (crc != d500Buf[46]) { d500BadCrc++; continue; }
      d500Online = true;
      d500GoodPackets++;
      d500SpeedDps = static_cast<uint16_t>(d500Buf[2]) | (static_cast<uint16_t>(d500Buf[3]) << 8);
      memcpy(&lidarBatch[3 + lidarBatchCount * LIDAR_PKT_BYTES], &d500Buf[2], LIDAR_PKT_BYTES);
      if (++lidarBatchCount == LIDAR_PKTS_PER_NOTIFY) publishLidarBatch();
      uint16_t startAngHundredths = static_cast<uint16_t>(d500Buf[4]) | (static_cast<uint16_t>(d500Buf[5]) << 8);
      uint8_t sector = static_cast<uint8_t>((startAngHundredths / 4500) & 0x07); // 8 x 45-deg sectors
      uint16_t minMm = 12000;
      for (int i = 0; i < 12; ++i) {
        int off = 6 + i * 3;
        uint16_t distMm = static_cast<uint16_t>(d500Buf[off]) | (static_cast<uint16_t>(d500Buf[off + 1]) << 8);
        if (distMm > 30 && distMm < minMm) minMm = distMm;
      }
      d500SectorMinMm[sector] = minMm;
    }
  }
}

BLEServer*         pServer        = nullptr;
BLECharacteristic* pControlChar   = nullptr;
BLECharacteristic* pTelemetryChar = nullptr;
BLECharacteristic* pLidarChar     = nullptr;
BLE2902*           pLidarCccd     = nullptr;
BLECharacteristic* pTof8Char = nullptr;
BLE2902* pTof8Cccd = nullptr;
#if CARPRESENCE_TOF8_MODEL
Tof8Sensor frontTof8(&Wire, PIN_L5CX_LPN);
Tof8Results tof8Results; // large ULD result buffer: keep it out of the loop stack
bool tof8Online = false;
uint8_t tof8Seq = 0;
uint32_t tof8Frames = 0;   // frames read since boot (status line shows the rate)
uint16_t tof8NearestMm = 0; // nearest valid zone in the last frame, 0 = none
uint8_t tof8ValidZones = 0;
#endif

extern volatile bool bleConnected; // defined with the other state below
void publishLidarBatch() {
  const size_t n = lidarBatchCount;
  lidarBatchCount = 0;
  // Only while the phone has subscribed (it does so after negotiating the large MTU)
  if (!bleConnected || pLidarChar == nullptr || pLidarCccd == nullptr || !pLidarCccd->getNotifications()) return;
  lidarBatch[0] = 0x4C;
  lidarBatch[1] = lidarSeq++;
  lidarBatch[2] = static_cast<uint8_t>(n);
  pLidarChar->setValue(lidarBatch, 3 + n * LIDAR_PKT_BYTES);
  pLidarChar->notify();
  lidarNotifies++;
}

enum class SystemState : uint8_t {
  BOOT_ARMING = 0,
  DISARMED    = 1,
  READY       = 2,
  FAILSAFE    = 3
};

volatile bool     bleConnected      = false;
volatile uint32_t lastPacketMs      = 0;
volatile uint8_t  lastRxSeq         = 0;
volatile uint32_t rxPacketCount     = 0;
// Link diagnostics (telemetry bytes 12-13): failsafe entries since boot, longest gap between
// control frames since the last telemetry packet
volatile uint32_t maxGapMs          = 0;
uint8_t failsafeTrips               = 0;
volatile int16_t  targetSteering    = 0;     // -1000..1000
volatile int16_t  targetThrottle    = 0;     // -1000..1000
volatile bool     flagArmed         = false;
volatile bool     flagCrawlMode     = true;
volatile bool     flagEstop         = false;
volatile int      trimOffsetUs      = 0;

uint32_t bootMs            = 0;
uint32_t lastPwmTickMs     = 0;
uint32_t lastTofPollMs     = 0;
uint32_t lastTelemetryMs   = 0;
uint32_t lastHzCalcMs      = 0;
uint32_t lastHzPacketCount = 0;
uint16_t measuredRxHz      = 0;
uint32_t lastStatusMs      = 0;

int currentEscUs   = PWM_NEUTRAL_US;
int currentSteerUs = PWM_NEUTRAL_US;
SystemState sysState = SystemState::BOOT_ARMING;

uint8_t computeXorCrc(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
  }
  return crc;
}

bool initSingleToF(VL53L1X& sensor, int xshutPin, uint8_t newAddr, const char* label) {
  // Release XSHUT (or drive HIGH to 3.3V) to wake only this sensor at default 0x29
  digitalWrite(xshutPin, HIGH);
  delay(12);

  sensor.setTimeout(50);
  if (!sensor.init()) {
    Serial.printf("[SCX30] TOF400C %s not detected on I2C (continuing without it)\n", label);
    return false;
  }

  sensor.setAddress(newAddr);
  sensor.setDistanceMode(VL53L1X::Medium);       // Best balance of indoor range (up to 3m) & ambient immunity
  sensor.setMeasurementTimingBudget(33000);      // 33ms budget (~30 Hz)
  sensor.startContinuous(33);
  Serial.printf("[SCX30] TOF400C %s online at I2C 0x%02X\n", label, newAddr);
  return true;
}

void initPerimeterToFSensors() {
  // 1. Hold the 3 TOF400C sensors in hardware shutdown (XSHUT = LOW)
  pinMode(PIN_XSHUT_LEFT, OUTPUT);
  pinMode(PIN_XSHUT_RIGHT, OUTPUT);
  pinMode(PIN_XSHUT_REAR, OUTPUT);
  digitalWrite(PIN_XSHUT_LEFT, LOW);
  digitalWrite(PIN_XSHUT_RIGHT, LOW);
  digitalWrite(PIN_XSHUT_REAR, LOW);
  // The 8x8 shares the bus and also boots at 0x29: keep it off (most boards pull LPn high)
  pinMode(PIN_L5CX_LPN, OUTPUT);
  digitalWrite(PIN_L5CX_LPN, LOW);
  delay(15);

  // Wiring check: the boards pull SDA/SCL/XSHUT up to their VCC, so against a weak pull-down a
  // pin reads 1 only if its wire is connected and that board is powered.
  {
    const int pins[] = {PIN_I2C_SDA, PIN_I2C_SCL, PIN_XSHUT_LEFT, PIN_XSHUT_RIGHT, PIN_XSHUT_REAR, PIN_L5CX_LPN};
    const char* names[] = {"SDA(D5)", "SCL(D4)", "XSHUT-L(D3)", "XSHUT-R(D6)", "XSHUT-Rear(D7)", "XSHUT-8x8(D10)"};
    Serial.print("[SCX30] pull-up check:");
    for (int i = 0; i < 6; i++) { pinMode(pins[i], INPUT_PULLDOWN); delay(3); Serial.printf(" %s=%d", names[i], digitalRead(pins[i])); }
    Serial.println("  (1 = board pulls it up = wired and powered)");
    for (int i = 2; i < 6; i++) { pinMode(pins[i], OUTPUT); digitalWrite(pins[i], LOW); }
  }
  // Bus clear: a sensor cut off mid-read (the XIAO reset, the sensor didn't) keeps SDA low and
  // the whole bus is dead. Clocking SCL until it lets go, then a STOP, frees it. If SDA stays low
  // after 9 clocks, nothing is holding it: the SDA wire is off (or shorted to GND).
  // (SDA sensed against the weak pull-down: a wire that's off reads a firm 0, not a floating pin)
  pinMode(PIN_I2C_SDA, INPUT_PULLDOWN);
  pinMode(PIN_I2C_SCL, INPUT);
  delay(1);
  if (digitalRead(PIN_I2C_SDA) == LOW) {
    int clocks = 0;
    pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    while (clocks < 9 && digitalRead(PIN_I2C_SDA) == LOW) {
      digitalWrite(PIN_I2C_SCL, LOW); delayMicroseconds(5);
      digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(5);
      clocks++;
    }
    const bool freed = digitalRead(PIN_I2C_SDA) == HIGH;
    if (freed) { // STOP: SDA low -> high while SCL is high
      pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN); digitalWrite(PIN_I2C_SDA, LOW); delayMicroseconds(5);
      digitalWrite(PIN_I2C_SDA, HIGH); delayMicroseconds(5);
    }
    pinMode(PIN_I2C_SDA, INPUT); pinMode(PIN_I2C_SCL, INPUT);
    Serial.printf(freed ? "[SCX30] I2C: SDA was held low by a sensor, freed after %d clocks\n"
                        : "[SCX30] I2C: SDA stays low after %d clocks: SDA wire off at D5 or shorted to GND\n", clocks);
  }
  Wire.setBufferSize(256);  // the VL53L3CX driver reads up to 256 bytes at a time
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000); // 400 kHz Fast-Mode I2C

  // 2. Wake & reassign each sensor one at a time
  tofLeftOnline  = initSingleToF(tofLeft,  PIN_XSHUT_LEFT,  I2C_ADDR_LEFT,  "LEFT (+60 deg)");
  tofRightOnline = initSingleToF(tofRight, PIN_XSHUT_RIGHT, I2C_ADDR_RIGHT, "RIGHT (-60 deg)");
  tofRearOnline  = initSingleToF(tofRear,  PIN_XSHUT_REAR,  I2C_ADDR_REAR,  "REAR (180 deg)");
  const FrontChip front = probeFrontBoard();
  if (front == FrontChip::L3CX) initFrontL3cx();
  else if (front == FrontChip::L5CX) initFrontTof8();
  // What's on the bus now (expect 0x30 0x31 0x32, plus 0x35 when the 8x8 is running)
  Serial.print("[SCX30] I2C scan:");
  int found = 0;
  for (uint8_t ad = 1; ad < 127; ad++) {
    Wire.beginTransmission(ad);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", ad); found++; }
  }
  Serial.println(found ? "" : " nothing (check SDA=D5, SCL=D4, 3V3, GND)");
}

// Read a register at a 16-bit index from the device at 0x29; false if it doesn't answer.
static bool readReg16(uint16_t reg, uint8_t* out, uint8_t n) {
  Wire.beginTransmission(0x29);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x29, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) out[i] = Wire.read();
  return true;
}

// The front board on D10: switch it on briefly (the ToFs have left 0x29 by now), report what
// chip answers, then switch it off again (initFrontL3cx() brings a VL53L3CX up properly).
FrontChip probeFrontBoard() {
  FrontChip kind = FrontChip::OTHER;
  digitalWrite(PIN_L5CX_LPN, HIGH);
  delay(20);
  Wire.beginTransmission(0x29);
  bool at29 = Wire.endTransmission() == 0;
#if CARPRESENCE_TOF8_MODEL
  // A XIAO reset doesn't power-cycle the 8x8, so it keeps the 0x35 an earlier boot gave it (and
  // LPn low doesn't silence it while it's still ranging): move it back to 0x29 the way the ST
  // driver's set_i2c_address() does (page 0, register 0x0004 = 7-bit address, back to page 2).
  if (!at29) {
    Wire.beginTransmission(0x35);
    if (Wire.endTransmission() == 0) {
      const uint8_t steps[3][3] = {{0x7F, 0xFF, 0x00}, {0x00, 0x04, 0x29}, {0x7F, 0xFF, 0x02}};
      uint8_t dev = 0x35;
      for (auto& s : steps) { Wire.beginTransmission(dev); Wire.write(s, 3); Wire.endTransmission(); if (s[1] == 0x04) dev = 0x29; }
      delay(5);
      Wire.beginTransmission(0x29);
      at29 = Wire.endTransmission() == 0;
      Serial.printf("[SCX30] 8x8 (D10): still at 0x35 from an earlier boot, moved back to 0x29: %s\n", at29 ? "ok" : "failed");
    }
  }
#endif
  if (!at29) {
    Serial.println("[SCX30] 8x8 (D10): nothing answers at 0x29 (check VCC/GND/SDA/SCL/XSHUT)");
    digitalWrite(PIN_L5CX_LPN, LOW);
    return FrontChip::NONE;
  }
  delay(5);
  uint8_t id[2] = {0, 0};
  // ST's VL53Lx family keeps model / module type at 0x010F: L1X = EA CC, L3CX = EA AA, L4CD = EB AA
  if (readReg16(0x010F, id, 2) && (id[0] == 0xEA || id[0] == 0xEB)) {
    const char* name = (id[0] == 0xEA && id[1] == 0xCC) ? "VL53L1X (single zone / up to 4x4)"
                     : (id[0] == 0xEA && id[1] == 0xAA) ? "VL53L3CX (single zone, multi-target, ~3 m)"
                     : (id[0] == 0xEB && id[1] == 0xAA) ? "VL53L4CD (single zone, ~1.3 m)" : "an unknown VL53Lx";
    Serial.printf("[SCX30] front board (D10): %s, id %02X %02X\n", name, id[0], id[1]);
    if (id[0] == 0xEA && id[1] == 0xAA) kind = FrontChip::L3CX;
  } else {
    // VL53L5CX: select page 0, device id F0 02 at 0x0000, then back to page 2
    Wire.beginTransmission(0x29); Wire.write(0x7F); Wire.write(0xFF); Wire.write(0x00); Wire.endTransmission();
    bool ok = readReg16(0x0000, id, 2);
    Wire.beginTransmission(0x29); Wire.write(0x7F); Wire.write(0xFF); Wire.write(0x02); Wire.endTransmission();
    if (ok && id[0] == 0xF0 && id[1] == 0x02) { Serial.println("[SCX30] front board (D10): VL53L5CX/L7CX family found (8x8)"); kind = FrontChip::L5CX; }
    else Serial.printf("[SCX30] front board (D10): unknown chip at 0x29 (id %02X %02X)\n", id[0], id[1]);
  }
  digitalWrite(PIN_L5CX_LPN, LOW);
  return kind;
}

void initFrontL3cx() {
  frontL3cx.begin();                                   // D10 as output
  if (frontL3cx.InitSensor(I2C_ADDR_FRONT_L3CX << 1) != 0 ||   // library takes 8-bit addresses
      frontL3cx.VL53LX_SetDistanceMode(VL53LX_DISTANCEMODE_SHORT) != 0 ||  // ~1.3 m, best in daylight
      frontL3cx.VL53LX_SetMeasurementTimingBudgetMicroSeconds(33000) != 0 ||
      frontL3cx.VL53LX_StartMeasurement() != 0) {
    Serial.println("[SCX30] front VL53L3CX: init failed (continuing without it)");
    frontL3cx.VL53LX_Off();
    return;
  }
  frontL3cxOnline = true;
  Serial.printf("[SCX30] front VL53L3CX online at I2C 0x%02X (short mode, 33 ms)\n", I2C_ADDR_FRONT_L3CX);
}

void initFrontTof8() {
#if CARPRESENCE_TOF8_MODEL
  // Setup uploads the sensor's firmware over I2C and now and then fails once (seen on the first
  // boot after the harness plug was reseated), so try a few times. A retry is safe: the driver
  // remembers the 0x35 it already gave the sensor, and init_sensor() reboots it either way.
  frontTof8.begin();
  const char* failedAt = nullptr;
  for (int attempt = 1; attempt <= 3; attempt++) {
    failedAt = frontTof8.init_sensor(0x35 << 1) != 0 ? "init"
             : frontTof8.TOF8_FN(set_resolution)(64) != 0 ? "resolution"
             : frontTof8.TOF8_FN(set_ranging_frequency_hz)(5) != 0 ? "frequency"
             : frontTof8.TOF8_FN(start_ranging)() != 0 ? "start" : nullptr;
    if (!failedAt) break;
    Serial.printf("[SCX30] 8x8 setup attempt %d failed at %s\n", attempt, failedAt);
    delay(50);
  }
  if (failedAt) {
    digitalWrite(PIN_L5CX_LPN, LOW);
    Serial.println("[SCX30] 8x8 init failed: check selected model and wiring");
    return;
  }
  tof8Online = true;
  Serial.println("[SCX30] 8x8 online, 64 zones at 5 Hz, I2C 0x35");
#else
  Serial.println("[SCX30] 8x8 fitted: select CARPRESENCE_TOF8_MODEL=5 or 7 and install its STM32duino library");
#endif
}

void pollFrontTof8() {
#if CARPRESENCE_TOF8_MODEL
  if (!tof8Online) return;
  Wire.beginTransmission(0x35);
  if (Wire.endTransmission() != 0) { tof8Online = false; return; }
  uint8_t ready = 0;
  if (frontTof8.TOF8_FN(check_data_ready)(&ready) != 0 || !ready) return;
  if (frontTof8.TOF8_FN(get_ranging_data)(&tof8Results) != 0) return;
  tof8Frames++;
  uint8_t packet[202] = {0x54, 0x38, 1, tof8Seq++};
  const uint32_t stamp = millis();
  for (int i = 0; i < 4; ++i) packet[4 + i] = (stamp >> (i * 8)) & 0xFF;
  packet[8] = TOF8_FOV_CENTIDEG & 0xFF; packet[9] = TOF8_FOV_CENTIDEG >> 8;
  for (int row = 0; row < 8; ++row) for (int col = 0; col < 8; ++col) {
    int r = TOF8_FLIP_ROWS ? 7 - row : row;
    int c = TOF8_FLIP_COLUMNS ? 7 - col : col;
    for (int turn = 0; turn < TOF8_QUARTER_TURNS; ++turn) { const int old = r; r = 7 - c; c = old; }
    const int src = r * 8 + c, dst = row * 8 + col;
    uint16_t best = 0; uint8_t status = 255;
    for (int t = 0; t < TOF8_TARGETS && t < tof8Results.nb_target_detected[src]; ++t) {
      const int i = src * TOF8_TARGETS + t;
      const int mm = tof8Results.distance_mm[i];
      if (tof8Results.target_status[i] == 5 && mm >= 60 && mm <= 2500 && (!best || mm < best)) { best = mm; status = 5; }
    }
    packet[10 + dst * 2] = best & 0xFF; packet[11 + dst * 2] = best >> 8;
    packet[138 + dst] = status;
  }
  uint16_t nearest = 0; uint8_t valid = 0;
  for (int z = 0; z < 64; ++z) if (packet[138 + z] == 5) {
    const uint16_t mm = packet[10 + z * 2] | (packet[11 + z * 2] << 8);
    valid++; if (!nearest || mm < nearest) nearest = mm;
  }
  tof8NearestMm = nearest; tof8ValidZones = valid;
  if (!bleConnected || !pTof8Char || !pTof8Cccd->getNotifications()) return;
  pTof8Char->setValue(packet, sizeof(packet)); pTof8Char->notify();
#endif
}

// The ST driver retries a failed I2C read forever, which would freeze the control loop: only
// talk to it while it answers (a loose wire takes it offline instead; the loop watchdog backs this up).
void pollFrontL3cx() {
  if (!frontL3cxOnline) return;
  Wire.beginTransmission(I2C_ADDR_FRONT_L3CX);
  if (Wire.endTransmission() != 0) {
    frontL3cxOnline = false; distFrontL3cxMm = 0;
    Serial.println("[SCX30] front VL53L3CX stopped answering: taken offline");
    return;
  }
  uint8_t ready = 0;
  if (frontL3cx.VL53LX_GetMeasurementDataReady(&ready) != 0 || !ready) return;
  VL53LX_MultiRangingData_t data;
  if (frontL3cx.VL53LX_GetMultiRangingData(&data) == 0) {
    uint16_t best = 0;
    for (int j = 0; j < data.NumberOfObjectsFound; j++) {
      const auto& r = data.RangeData[j];
      if (r.RangeStatus != 0 || r.RangeMilliMeter <= 0) continue;     // 0 = valid
      uint16_t mm = r.RangeMilliMeter;
      if (FRONT_FLOOR_MM && mm > FRONT_FLOOR_MM * 8 / 10 && mm < FRONT_FLOOR_MM * 12 / 10) continue; // the floor
      if (!best || mm < best) best = mm;
    }
    distFrontL3cxMm = best;
    frontL3cxMs = millis();
  }
  frontL3cx.VL53LX_ClearInterruptAndStartMeasurement();
}

void pollPerimeterToFSensors() {
  if (tofLeftOnline && tofLeft.dataReady()) {
    uint16_t mm = tofLeft.read(false);
    if (!tofLeft.timeoutOccurred() && mm > 0) distLeftMm = mm;
  }
  if (tofRightOnline && tofRight.dataReady()) {
    uint16_t mm = tofRight.read(false);
    if (!tofRight.timeoutOccurred() && mm > 0) distRightMm = mm;
  }
  if (tofRearOnline && rearTest.mode == 0 && tofRear.dataReady()) {
    uint16_t mm = tofRear.read(false);
    if (!tofRear.timeoutOccurred() && mm > 0) distRearMm = mm;
  }
}

// Rear ToF bench test (USB serial only, for the trailer): every reading streamed in mm with its
// range status and signal, from the whole sensor or alternately from two halves of it.
//   "t0"                 back to normal (whole sensor, continuous, medium mode, 33 ms)
//   "t1 [ms] [S|M|L]"    whole sensor, single shots back to back
//   "tx [ms] [S|M|L]"    halves split along the SPAD array's x (centres 167 / 231, 8x16 each)
//   "ty [ms] [S|M|L]"    halves split along its y (centres 195 / 60, 16x8 each)
// Single shots so each ROI change applies to the very next measurement. Lines out:
//   "TT <millis> <roi 0=whole,1=A,2=B> <mm> <status> <signal MCPS> <ambient MCPS>"
// distRearMm (reflex stop, telemetry) keeps following the readings, nearer half in split mode.
void rearTestStart() {
  if (!tofRearOnline) return;
  uint8_t r = rearTest.mode == 1 ? 0 : 1 + rearTest.next;
  if (r == 0) { tofRear.setROISize(16, 16); tofRear.setROICenter(199); }
  else if (rearTest.mode == 2) { tofRear.setROISize(8, 16); tofRear.setROICenter(r == 1 ? 167 : 231); }
  else { tofRear.setROISize(16, 8); tofRear.setROICenter(r == 1 ? 195 : 60); }
  rearTest.roi = r;
  rearTest.startMs = millis();
  tofRear.readSingle(false);
}

void pollRearTest() {
  if (rearTest.mode == 0 || !tofRearOnline) return;
  uint32_t now = millis();
  if (!tofRear.dataReady()) {
    if (now - rearTest.startMs > 300) { Serial.println("TT timeout"); rearTestStart(); }
    return;
  }
  uint16_t mm = tofRear.read(false);
  const auto& d = tofRear.ranging_data;
  Serial.printf("TT %lu %u %u %u %.3f %.3f\n", static_cast<unsigned long>(now), rearTest.roi, mm,
                static_cast<unsigned>(d.range_status), d.peak_signal_count_rate_MCPS, d.ambient_count_rate_MCPS);
  if (rearTestBatchN < 8) {
    uint8_t* q = rearTestBatch + 4 + rearTestBatchN * 10;
    uint16_t sig = static_cast<uint16_t>(min(65535.0f, d.peak_signal_count_rate_MCPS * 100.0f));
    for (int k = 0; k < 4; k++) q[k] = static_cast<uint8_t>((now >> (8 * k)) & 0xFF);
    q[4] = rearTest.roi; q[5] = static_cast<uint8_t>(d.range_status);
    q[6] = mm & 0xFF; q[7] = mm >> 8; q[8] = sig & 0xFF; q[9] = sig >> 8;
    if (rearTestBatchN++ == 0) rearTestBatchMs = now;
  }
  if (mm > 0 && d.range_status == VL53L1X::RangeValid) {
    if (rearTest.roi == 0) distRearMm = mm;
    else { rearTest.halfMm[rearTest.roi - 1] = mm; distRearMm = min(rearTest.halfMm[0], rearTest.halfMm[1]); }
  }
  rearTest.next ^= 1;
  rearTestStart();
}

// Every 100 ms (or when full) while testing, and once on a mode change so the page sees it
void publishRearTest(bool force) {
  if (!pRearTestChar || !bleConnected) { rearTestBatchN = 0; return; }
  if (!force && (rearTestBatchN == 0 || (rearTestBatchN < 8 && millis() - rearTestBatchMs < 100))) return;
  rearTestBatch[0] = 0x52; rearTestBatch[1] = rearTestSeq++; rearTestBatch[2] = rearTestBatchN; rearTestBatch[3] = rearTest.mode;
  pRearTestChar->setValue(rearTestBatch, 4 + rearTestBatchN * 10);
  pRearTestChar->notify();
  rearTestBatchN = 0;
}

class RearTestCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    String v = c->getValue();
    if (v.length() == 0 || (v[0] != 't' && v[0] != 'm')) return;
    strncpy(rearTestBleCmd, v.c_str(), sizeof(rearTestBleCmd) - 1);
    rearTestBleCmd[sizeof(rearTestBleCmd) - 1] = 0;
    rearTestBleCmdReady = true;
  }
};

// "mt1" / "mt0": trailer hitched or not
void modeCommand(const char* line) {
  if (line[1] != 't') return;
  bool on = line[2] == '1';
  if (on != trailerMode) Serial.printf("[SCX30] trailer %s: rear reflex stop %s\n", on ? "hitched" : "off", on ? "off" : "on");
  trailerMode = on;
}

void rearTestCommand(const char* line) {
  if (!tofRearOnline) { Serial.println("TT rear ToF offline"); return; }
  char m = line[1];
  int budgetMs = 33; char dm = 'M';
  sscanf(line + 2, "%d %c", &budgetMs, &dm);
  budgetMs = constrain(budgetMs, 20, 200);
  if (m != '1' && m != 'x' && m != 'y') {  // "t0" or anything else: normal
    rearTest.mode = 0;
    tofRear.stopContinuous();
    tofRear.setROISize(16, 16); tofRear.setROICenter(199);
    tofRear.setDistanceMode(VL53L1X::Medium);
    tofRear.setMeasurementTimingBudget(33000);
    tofRear.startContinuous(33);
    Serial.println("TT mode normal");
    publishRearTest(true);
    return;
  }
  tofRear.stopContinuous();
  tofRear.setDistanceMode(dm == 'S' ? VL53L1X::Short : dm == 'L' ? VL53L1X::Long : VL53L1X::Medium);
  tofRear.setMeasurementTimingBudget(budgetMs * 1000UL);
  rearTest.mode = m == '1' ? 1 : m == 'x' ? 2 : 3;
  rearTest.next = 0;
  rearTest.halfMm[0] = rearTest.halfMm[1] = 4000;
  Serial.printf("TT mode %c budget %d dist %c\n", m, budgetMs, dm);
  publishRearTest(true);
  rearTestStart();
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override {
    bleConnected = true;
    lastPacketMs = millis();
    Serial.println("[SCX30] BLE central connected");
  }

  void onDisconnect(BLEServer* s) override {
    bleConnected = false;
    Serial.println("[SCX30] BLE central disconnected, advertising again");
    flagEstop = true;
    targetThrottle = 0;
    BLEDevice::startAdvertising();
  }
};

class ControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    String val = pChar->getValue();
    if (val.length() != 8) {
      return;
    }
    const uint8_t* buf = reinterpret_cast<const uint8_t*>(val.c_str());
    if (buf[0] != 0xA5) {
      return;
    }
    if (computeXorCrc(buf, 7) != buf[7]) {
      return;
    }

    int16_t steer = static_cast<int16_t>(static_cast<uint16_t>(buf[2]) | (static_cast<uint16_t>(buf[3]) << 8));
    int16_t throt = static_cast<int16_t>(static_cast<uint16_t>(buf[4]) | (static_cast<uint16_t>(buf[5]) << 8));

    if (steer < -1000) steer = -1000;
    if (steer > 1000)  steer = 1000;
    if (throt < -1000) throt = -1000;
    if (throt > 1000)  throt = 1000;

    uint8_t flags = buf[6];
    int trimSteps = static_cast<int>((flags >> 3) & 0x1F) - 16;

    uint32_t nowRx = millis();
    if (lastPacketMs && nowRx - lastPacketMs > maxGapMs) maxGapMs = nowRx - lastPacketMs; // same task: no race
    lastRxSeq      = buf[1];
    targetSteering = steer;
    targetThrottle = throt;
    flagArmed      = (flags & 0x01) != 0;
    flagCrawlMode  = (flags & 0x02) != 0;
    flagEstop      = (flags & 0x04) != 0;
    trimOffsetUs   = trimSteps * 5;
    lastPacketMs   = millis();
    rxPacketCount++;
  }
};

int mapThrottleToUs(int16_t throttle, bool crawlMode) {
  float norm = static_cast<float>(throttle) / 1000.0f;
  if (crawlMode) {
    float shaped = (0.45f * norm) + (0.55f * norm * norm * norm);
    return PWM_NEUTRAL_US + static_cast<int>(roundf(shaped * CRAWL_MAX_DELTA_US));
  }
  return PWM_NEUTRAL_US + static_cast<int>(roundf(norm * 500.0f));
}

int mapSteeringToUs(int16_t steering, int trimUs) {
  float norm = static_cast<float>(steering) / 1000.0f;
  int span = (STEER_MAX_US - STEER_MIN_US) / 2;
  int rawUs = PWM_NEUTRAL_US + static_cast<int>(roundf(norm * span)) + trimUs;
  if (rawUs < STEER_MIN_US) rawUs = STEER_MIN_US;
  if (rawUs > STEER_MAX_US) rawUs = STEER_MAX_US;
  return rawUs;
}

void updatePwmOutputs(uint32_t now) {
  if (now - bootMs < ESC_ARM_DELAY_MS) {
    sysState = SystemState::BOOT_ARMING;
    currentEscUs = PWM_NEUTRAL_US;
    currentSteerUs = PWM_NEUTRAL_US + trimOffsetUs;
    writeEsc(currentEscUs);
    writeSteer(constrain(currentSteerUs, STEER_MIN_US, STEER_MAX_US));
    return;
  }

  // lastPacketMs is set by the BLE task and can be a few ms *after* `now` (read at the top of
  // loop()). Unsigned, now - lastPacketMs then wraps to ~4e9 and read as a timeout, tripping the
  // failsafe for one 20 ms tick whenever a frame landed in that window: the jitter. Signed age.
  uint32_t lastPkt = lastPacketMs;
  int32_t pktAgeMs = static_cast<int32_t>(now - lastPkt);
  bool linkTimeout = !bleConnected || pktAgeMs > static_cast<int32_t>(FAILSAFE_TIMEOUT_MS);
  if (linkTimeout || flagEstop) {
    // Lost link / E-stop: throttle to neutral at once; steering stays where it was (re-centring
    // on every link hiccup made the wheels twitch, and a stopped truck doesn't need it centred)
    if (sysState == SystemState::READY || sysState == SystemState::DISARMED) failsafeTrips++;
    sysState = SystemState::FAILSAFE;
    currentEscUs = PWM_NEUTRAL_US;
  } else if (!flagArmed) {
    sysState = SystemState::DISARMED;
    currentEscUs = PWM_NEUTRAL_US;
    currentSteerUs = mapSteeringToUs(targetSteering, trimOffsetUs);
  } else {
    sysState = SystemState::READY;
    int desiredEscUs = constrain(mapThrottleToUs(targetThrottle, flagCrawlMode), ESC_MIN_US, ESC_MAX_US);

    // Reflex stops, on the truck so they work whatever the link lag:
    //  - rear: block reverse if the rear TOF400C sees an obstacle < 65 mm away
    //  - sides: block forward while steering toward a side whose ToF (aimed 30° forward of
    //    sideways) reads < 50 mm: the inner side clipping a corner the camera can't see.
    //    +steering turns right. Steering away, straightening or reversing is always allowed.
    bool rearBlock = !trailerMode && tofRearOnline && distRearMm < REAR_REFLEX_STOP_MM && desiredEscUs < PWM_NEUTRAL_US;
    bool sideBlock = desiredEscUs > PWM_NEUTRAL_US &&
        ((tofLeftOnline && distLeftMm < SIDE_REFLEX_STOP_MM && targetSteering < -SIDE_REFLEX_STEER) ||
         (tofRightOnline && distRightMm < SIDE_REFLEX_STOP_MM && targetSteering > SIDE_REFLEX_STEER));
    if (rearBlock || sideBlock) {
      desiredEscUs = PWM_NEUTRAL_US;
      // Cut at once rather than through the slew limit (the ESC's drag brake then stops the truck)
      if ((rearBlock && currentEscUs < PWM_NEUTRAL_US) || (sideBlock && currentEscUs > PWM_NEUTRAL_US)) currentEscUs = PWM_NEUTRAL_US;
    }

    // Hand speed: easing off (toward neutral) follows at once, crossing neutral goes to neutral
    // first, and only pushing further from neutral is ramped
    int curOff = currentEscUs - PWM_NEUTRAL_US;
    int desOff = desiredEscUs - PWM_NEUTRAL_US;
    if (curOff != 0 && desOff != 0 && ((curOff > 0) != (desOff > 0))) currentEscUs = PWM_NEUTRAL_US;
    else if (abs(desOff) <= abs(curOff)) currentEscUs = desiredEscUs;
    else currentEscUs += constrain(desiredEscUs - currentEscUs, -SLEW_RATE_US_TICK, SLEW_RATE_US_TICK);
    currentSteerUs = mapSteeringToUs(targetSteering, trimOffsetUs);
  }

  writeEsc(currentEscUs);
  writeSteer(currentSteerUs);
}

void publishTelemetry(uint32_t now) {
  if (!bleConnected) return;

  if (now - lastHzCalcMs >= 1000) {
    uint32_t count = rxPacketCount;
    measuredRxHz = static_cast<uint16_t>(count - lastHzPacketCount);
    lastHzPacketCount = count;
    lastHzCalcMs = now;
  }

  // 18-byte extended telemetry packet (backward-compatible 8-byte prefix + 4 ToF cm bytes + link + clock):
  // [0] 0x5A, [1] state, [2..3] escUs LE, [4..5] steerUs LE, [6] rxHz, [7] crc8(0..6),
  // [8] leftCm, [9] rightCm, [10] rearCm, [11] frontCm (0..254; 255 = nothing / not fitted),
  // [12] failsafe entries since boot (wraps), [13] longest control-frame gap since last packet (10 ms units),
  // [14..17] millis() when the packet was built, LE (the phone maps it onto its own clock)
  uint8_t pkt[18];
  pkt[0] = 0x5A;
  pkt[1] = static_cast<uint8_t>(sysState);
  pkt[2] = static_cast<uint8_t>(currentEscUs & 0xFF);
  pkt[3] = static_cast<uint8_t>((currentEscUs >> 8) & 0xFF);
  pkt[4] = static_cast<uint8_t>(currentSteerUs & 0xFF);
  pkt[5] = static_cast<uint8_t>((currentSteerUs >> 8) & 0xFF);
  pkt[6] = static_cast<uint8_t>(measuredRxHz > 255 ? 255 : measuredRxHz);
  pkt[7] = computeXorCrc(pkt, 7);
  pkt[8] = static_cast<uint8_t>(min<uint16_t>(255, distLeftMm / 10));
  pkt[9] = static_cast<uint8_t>(min<uint16_t>(255, distRightMm / 10));
  pkt[10] = static_cast<uint8_t>(min<uint16_t>(255, distRearMm / 10));
  bool frontFresh = frontL3cxOnline && distFrontL3cxMm > 0 && now - frontL3cxMs < 300;
  pkt[11] = frontFresh ? static_cast<uint8_t>(min<uint16_t>(254, distFrontL3cxMm / 10)) : 255;
  pkt[12] = failsafeTrips;
  pkt[13] = static_cast<uint8_t>(min<uint32_t>(255, (maxGapMs + 9) / 10));
  maxGapMs = 0;
  uint32_t stamp = millis();
  for (int k = 0; k < 4; k++) pkt[14 + k] = static_cast<uint8_t>((stamp >> (8 * k)) & 0xFF);

  pTelemetryChar->setValue(pkt, sizeof(pkt));
  pTelemetryChar->notify();
}

void setup() {
  Serial.begin(115200);
  // Give a serial monitor up to 3 s to attach so the sensor bring-up log isn't lost
  for (uint32_t t0 = millis(); !Serial && millis() - t0 < 3000;) delay(10);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  if (!ledcAttach(PIN_ESC_THROTTLE, SERVO_PWM_HZ, SERVO_PWM_BITS)) Serial.println("ESC PWM attach failed");
  if (!ledcAttach(PIN_SERVO_STEER, SERVO_PWM_HZ, SERVO_PWM_BITS)) Serial.println("steering PWM attach failed");

  writeEsc(PWM_NEUTRAL_US);
  writeSteer(PWM_NEUTRAL_US);
  bootMs = millis();

  // Initialize 3x TOF400C (VL53L1X) perimeter sensors via XSHUT address reassignment
  initPerimeterToFSensors();

  // Initialize D500 360° LiDAR UART RX on D9 (GPIO20) at 230,400 baud (8N1)
  // ~19.5 KB/s arrives (measured: 416 packets/s, ~500 points per turn); 4 KB covers ~200 ms of loop stalls
  buildD500CrcTable();
  Serial1.setRxBufferSize(4096);
  Serial1.begin(230400, SERIAL_8N1, PIN_D500_UART_RX, -1);

  BLEDevice::init("SCX30-XIAO-C6");
  BLEDevice::setMTU(247); // lets one notification carry 5 lidar packets
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  // 5 characteristics need 15 handles + the service itself: more than the library's default of 15
  BLEService* pService = pServer->createService(BLEUUID(SERVICE_UUID), 32);

  pControlChar = pService->createCharacteristic(
      CONTROL_CHAR_UUID,
      BLECharacteristic::PROPERTY_WRITE_NR | BLECharacteristic::PROPERTY_WRITE
  );
  pControlChar->setCallbacks(new ControlCallbacks());

  pTelemetryChar = pService->createCharacteristic(
      TELEMETRY_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pTelemetryChar->addDescriptor(new BLE2902());

  pLidarChar = pService->createCharacteristic(LIDAR_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pLidarCccd = new BLE2902();
  pLidarChar->addDescriptor(pLidarCccd);
  pTof8Char = pService->createCharacteristic(TOF8_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTof8Cccd = new BLE2902(); pTof8Char->addDescriptor(pTof8Cccd);
  pRearTestChar = pService->createCharacteristic(REAR_TEST_CHAR_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR | BLECharacteristic::PROPERTY_NOTIFY);
  pRearTestChar->addDescriptor(new BLE2902());
  pRearTestChar->setCallbacks(new RearTestCallbacks());

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  BLEDevice::startAdvertising();

  Serial.println("[SCX30] XIAO ESP32-C6 BLE RC + ToFs Receiver Ready, advertising as SCX30-XIAO-C6");
  // If loop() ever stalls (e.g. a sensor driver stuck on I2C), reset: the ESC then loses its
  // signal and stops, rather than holding the last throttle.
  enableLoopWDT();
}

// Bench commands on USB serial: "p<0-100>" = D500 PWM duty on D0 (30 kHz), "p-" = release D0;
// "t..." = rear ToF test mode (rearTestCommand); "mt1"/"mt0" = trailer hitched (modeCommand)
void handleSerialCommand() {
  static char line[16]; static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (n < sizeof(line) - 1) line[n++] = c; continue; }
    line[n] = 0; n = 0;
    if (line[0] == 't') { rearTestCommand(line); continue; }
    if (line[0] == 'm') { modeCommand(line); continue; }
    if (line[0] != 'p') continue;
    if (line[1] == '-') {
      if (d500PwmDuty >= 0) ledcDetach(PIN_D500_PWM);
      pinMode(PIN_D500_PWM, INPUT);
      d500PwmDuty = -1;
      Serial.println("[SCX30] D0 released (lidar's own speed)");
    } else {
      int duty = constrain(atoi(line + 1), 0, 100);
      if (d500PwmDuty < 0) ledcAttach(PIN_D500_PWM, 30000, 10);
      ledcWrite(PIN_D500_PWM, duty * 1023 / 100);
      d500PwmDuty = duty;
      Serial.printf("[SCX30] D0 PWM %d%%\n", duty);
    }
  }
}

void loop() {
  uint32_t now = millis();
  handleSerialCommand();
  pollD500LidarUart();
  if (rearTestBleCmdReady) { rearTestBleCmdReady = false; char cmd[16]; strcpy(cmd, rearTestBleCmd); if (cmd[0] == 'm') modeCommand(cmd); else rearTestCommand(cmd); }
  // Phone gone: the rear sensor goes back to normal
  static bool wasConnected = false;
  if (wasConnected && !bleConnected && rearTest.mode != 0) rearTestCommand("t0");
  wasConnected = bleConnected;
  pollRearTest();
  publishRearTest(false);

  if (now - lastTofPollMs >= TOF_POLL_INTERVAL_MS) {
    lastTofPollMs = now;
    pollPerimeterToFSensors();
    pollFrontL3cx();
    pollFrontTof8();
  }

  if (now - lastPwmTickMs >= PWM_TICK_MS) {
    lastPwmTickMs = now;
    updatePwmOutputs(now);

    if (sysState == SystemState::READY) {
      digitalWrite(PIN_STATUS_LED, LOW);
    } else {
      digitalWrite(PIN_STATUS_LED, ((now / 150) % 2) ? HIGH : LOW);
    }
  }

  if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    publishTelemetry(now);
  }

  // Once a second on USB serial (115200): bench testing without a phone or truck parts
  if (now - lastStatusMs >= 1000) {
    lastStatusMs = now;
    static const char* const kStateNames[] = {"ARMING", "DISARMED", "READY", "FAILSAFE"};
    static uint32_t lastGood = 0, lastNotifies = 0;
    Serial.printf("[SCX30] lidar %lu pkt/s, %.1f rev/s, pwm %s%d (%lu bad crc total), %lu notifies/s\n",
                  static_cast<unsigned long>(d500GoodPackets - lastGood),
                  (d500GoodPackets - lastGood) ? d500SpeedDps / 360.0f : 0.0f,
                  d500PwmDuty < 0 ? "released" : "", d500PwmDuty < 0 ? 0 : d500PwmDuty,
                  static_cast<unsigned long>(d500BadCrc),
                  static_cast<unsigned long>(lidarNotifies - lastNotifies));
    lastGood = d500GoodPackets; lastNotifies = lidarNotifies;
    Serial.printf("[SCX30] %s ble=%s rx=%uHz esc=%dus steer=%dus tof=%d%d%d d500=%s\n",
                  kStateNames[static_cast<uint8_t>(sysState)], bleConnected ? "connected" : "advertising",
                  measuredRxHz, currentEscUs, currentSteerUs,
                  tofLeftOnline, tofRightOnline, tofRearOnline, d500Online ? "online" : "none");
    Serial.printf("[SCX30] link: failsafe entries %u, longest frame gap %lu ms (since last telemetry)\n",
                  failsafeTrips, static_cast<unsigned long>(maxGapMs));
    char front[64] = "front=none";
#if CARPRESENCE_TOF8_MODEL
    static uint32_t lastTof8Frames = 0;
    if (tof8Online)
      snprintf(front, sizeof(front), "front8x8=%luHz nearest=%u (%u/64 zones)",
               static_cast<unsigned long>(tof8Frames - lastTof8Frames), tof8NearestMm, tof8ValidZones);
    else if (tof8Frames) snprintf(front, sizeof(front), "front8x8=offline");
    lastTof8Frames = tof8Frames;
#endif
    if (frontL3cxOnline) snprintf(front, sizeof(front), "front3cx=%u", distFrontL3cxMm);
    Serial.printf("[SCX30] mm left=%u right=%u rear=%u %s\n", distLeftMm, distRightMm, distRearMm, front);
  }
}
