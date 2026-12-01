#include <Arduino.h>
// wheel_encoder_serial.cpp - AS5048B wheel encoder -> plain USB serial (no ROS)
// One source for both wheels: set WHEEL_LEFT below (1 = left, 0 = right).
//
// Output, one line per sample at 10 Hz (comma separated, newline terminated):
//   ENC,<side>,<ms>,<pos>,<total_rot>,<delta_ticks>,<speed_mps>,<delta_m>
//   WARN,<side>,<ms>,<text>        G-force filter tripped
//   ERR,<side>,<ms>,<text>         I2C failure (rate limited)
//   # ...                          comment / banner lines - skip these when parsing
#include <Wire.h>
#include <math.h>

#define WHEEL_LEFT 1   // 1 = left (sensor gear reversed), 0 = right

// 2026-12-01: retry initial discovery indefinitely; lock after first selection.
// AS5048_ADDRESS may still be defined by the explicit forensic build.
constexpr uint8_t selectAddress(bool ack40, bool valid40, bool ack43, bool valid43) {
  return ack40 && !ack43 && valid40 ? 0x40 :
         ack43 && !ack40 && valid43 ? 0x43 : 0;
}
// Compile-time contract tests run in every firmware build, without hardware.
static_assert(selectAddress(true,true,false,false)==0x40, "select 0x40");
static_assert(selectAddress(false,false,true,true)==0x43, "select 0x43");
static_assert(selectAddress(false,false,false,false)==0, "missing sensor fails");
static_assert(selectAddress(true,true,true,true)==0, "two responders fail");
static_assert(selectAddress(true,true,true,false)==0, "ambiguous responder fails");
static_assert(selectAddress(true,false,false,false)==0, "invalid 0x40 fails");
static_assert(selectAddress(false,false,true,false)==0, "invalid 0x43 fails");
uint8_t sensorAddress = 0; // Zero means still discovering; never switch once selected.
bool ack40=false, valid40=false, ack43=false, valid43=false;
bool startupBusFault=false;
const unsigned long DISCOVERY_RETRY_MS = 2000;
constexpr bool discoveryDue(uint32_t now, uint32_t last, uint8_t selected) {
  return selected==0 && uint32_t(now-last)>=2000;
}
static_assert(!discoveryDue(1999,0,0), "no busy discovery loop");
static_assert(discoveryDue(2000,0,0), "retry every two seconds");
static_assert(discoveryDue(65000,0,0), "retry continues beyond sixty seconds");
static_assert(!discoveryDue(65000,0,0x40), "selected address stays locked");
static_assert(discoveryDue(1000,0xFFFFFC18u,0), "retry timer tolerates millis wrap");
unsigned long lastDiscoveryAttempt=0;
uint32_t discoveryAttempts=0;
#define AS5048B_ANGLMSB_REG 0xFE

#if WHEEL_LEFT
  const char WHEEL_ID = 'L';
  const int DIR_SIGN = -1;                  // left sensor gear is in reverse
#else
  const char WHEEL_ID = 'R';
  const int DIR_SIGN = 1;
#endif

const unsigned long SAMPLE_INTERVAL = 100;  // 100 = 10Hz sampling
const int MAX_RETRIES = 3;                  // Maximum number of retries for I2C read
const unsigned long I2C_CLOCK_HZ = 100000;  // 100 kHz is plenty at 10 Hz and forgiving on long wiring
const unsigned long ERR_INTERVAL_MS = 1000; // minimum time between ERR lines
const float TICKS_PER_REVOLUTION = 16384.0; // 2^14 ticks per full rotation
const float WHEEL_CIRCUMFERENCE = 1.59593;  // Wheel circumference in meters (20" diameter)
const int VALID_SPEED_BUFFER_SIZE = 3;

unsigned long lastSampleTime = 0;
uint16_t currentPosition = 0;
uint16_t lastPosition = 0;
bool positionValid = false;                 // false until a good read, and after any failed read
uint8_t lastI2cErr = 0;                     // last I2C error code (100 = short read)
unsigned long lastErrTime = 0UL - ERR_INTERVAL_MS;
int32_t totalTicks = 0;
float speed = 0; // in meters per second

float validSpeedBuffer[VALID_SPEED_BUFFER_SIZE] = {0};
int validSpeedIndex = 0;
float lastSpeed = 0;

float calculateGForce(float currentSpeed, float lastSpeed, float deltaTime) {
  float acceleration = (currentSpeed - lastSpeed) / (deltaTime / 1000.0); // m/s^2
  return acceleration / 9.81; // Convert to G-force
}

float averageValidSpeeds() {
  float sum = 0;
  for (int i = 0; i < VALID_SPEED_BUFFER_SIZE; i++) {
    sum += validSpeedBuffer[i];
  }
  return sum / VALID_SPEED_BUFFER_SIZE;
}

// Returns true and writes the 14-bit angle through 'position' on success.
// A failed read returns false (it is never reported as a position of 0).
bool readAngle(uint16_t &position) {
  for (int retry = 0; retry < MAX_RETRIES; retry++) {
    Wire.beginTransmission(sensorAddress);
    Wire.write(AS5048B_ANGLMSB_REG);
    lastI2cErr = Wire.endTransmission(false);
    if (lastI2cErr != 0) {
      delay(5);
      continue;
    }

    if (Wire.requestFrom(sensorAddress, (uint8_t)2) != 2) {
      lastI2cErr = 100;   // our own code for "short read"
      delay(5);
      continue;
    }

    uint16_t highByte = Wire.read();
    uint16_t lowByte = Wire.read();
    position = (highByte << 6) | (lowByte & 0x3F);
    return true;
  }
  return false;
}

// Address-only probe followed by read-only AS5048B readout validation.
// No configuration or OTP programming; selecting register 0xFA is a read pointer.
bool probeCandidate(uint8_t address, bool &acknowledged) {
  Wire.beginTransmission(address);
  const uint8_t probeError=Wire.endTransmission(true);
  acknowledged = probeError == 0;
  if (probeError != 0 && probeError != 2) startupBusFault=true;
  if (!acknowledged) return false;
  for (int sample=0; sample<3; ++sample) {
    Wire.beginTransmission(address);
    Wire.write((uint8_t)0xFA);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address, (uint8_t)6) != 6) {
      while (Wire.available()) Wire.read();
      return false;
    }
    const uint8_t agc=Wire.read(), diagnostic=Wire.read();
    const uint8_t mh=Wire.read(), ml=Wire.read(), ah=Wire.read(), al=Wire.read();
    const uint16_t magnitude=((uint16_t)mh<<6)|(ml&0x3F);
    (void)agc; (void)ah; // Values have no unique device-ID signature.
    // OCF set, COF/COMP flags clear; reserved low-byte bits zero; nonzero field.
    if ((diagnostic & 0x0F) != 1 || (ml & 0xC0) || (al & 0xC0) || magnitude==0)
      return false;
    delay(5);
  }
  return true;
}

void reportAddress() {
  Serial.print("# left_encoder_dual_address_20261201,side="); Serial.print(WHEEL_ID);
  Serial.print(",addr=0x"); Serial.print(sensorAddress, HEX);
  Serial.print(",ack40="); Serial.print(ack40);
  Serial.print(",valid40="); Serial.print(valid40);
  Serial.print(",ack43="); Serial.print(ack43);
  Serial.print(",valid43="); Serial.print(valid43);
  Serial.print(",startup_bus_fault="); Serial.print(startupBusFault);
  Serial.print(",discovery_attempts="); Serial.print(discoveryAttempts);
  Serial.print(",retry_ms="); Serial.print(DISCOVERY_RETRY_MS);
  Serial.print(",selection_locked_until_restart="); Serial.println(sensorAddress ? 1 : 0);
}

void discoverAddress() {
  if (sensorAddress) return; // Never discover/switch another address after selection.
  ++discoveryAttempts;
  ack40=valid40=ack43=valid43=false;
  startupBusFault=false; // Fault applies to this attempt, not every future attempt.
#ifdef AS5048_ADDRESS
  // Retained explicit-address forensic build; never searches another address.
  bool acknowledged=false;
  const bool validated=probeCandidate(AS5048_ADDRESS, acknowledged);
  if (AS5048_ADDRESS==0x40) {ack40=acknowledged;valid40=validated;}
  if (AS5048_ADDRESS==0x43) {ack43=acknowledged;valid43=validated;}
  if (validated && !startupBusFault) sensorAddress=AS5048_ADDRESS;
#else
  valid40=probeCandidate(0x40, ack40);
  valid43=probeCandidate(0x43, ack43);
  if (!startupBusFault) sensorAddress=selectAddress(ack40,valid40,ack43,valid43);
#endif
  lastDiscoveryAttempt=millis();
  reportAddress();
  if (!sensorAddress) {
    Serial.print("ERR,"); Serial.print(WHEEL_ID); Serial.print(',');
    Serial.print(lastDiscoveryAttempt);
    Serial.print(",address_discovery_wait attempt="); Serial.print(discoveryAttempts);
    Serial.print(" retry_ms="); Serial.print(DISCOVERY_RETRY_MS);
    Serial.print(" ack40="); Serial.print(ack40);
    Serial.print(" valid40="); Serial.print(valid40);
    Serial.print(" ack43="); Serial.print(ack43);
    Serial.print(" valid43="); Serial.print(valid43);
    Serial.print(" bus_fault="); Serial.println(startupBusFault);
    return; // No ENC samples or fabricated distance while discovery is pending.
  }
  positionValid=false; // First angle read establishes a new baseline; no old gap travel.
  Serial.print("# address_selected,side="); Serial.print(WHEEL_ID);
  Serial.print(",addr=0x"); Serial.print(sensorAddress,HEX);
  Serial.print(",attempt="); Serial.println(discoveryAttempts);
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
  delay(50);
  discoverAddress();
}

void loop() {
  unsigned long currentTime = millis();
  if (currentTime - lastSampleTime < SAMPLE_INTERVAL) return;

  unsigned long deltaTime = currentTime - lastSampleTime;
  lastSampleTime = currentTime;

  static unsigned long lastAddressReport=0;
  if (currentTime-lastAddressReport >= 5000) {
    reportAddress(); lastAddressReport=currentTime;
  }
  if (!sensorAddress) {
    if (discoveryDue(currentTime,lastDiscoveryAttempt,sensorAddress)) discoverAddress();
    return; // Retry indefinitely before selection; never invent movement samples.
  }

  // Failed read: report (rate limited), skip this sample, re-baseline on recovery
  if (!readAngle(currentPosition)) {
    positionValid = false;
    if (currentTime - lastErrTime >= ERR_INTERVAL_MS) {
      lastErrTime = currentTime;
      Serial.print("ERR,"); Serial.print(WHEEL_ID); Serial.print(',');
      Serial.print(currentTime); Serial.print(",i2c_fail err=");
      Serial.print(lastI2cErr); Serial.print(" addr=0x");
      Serial.println(sensorAddress, HEX);
    }
    return;
  }
  // First good read after startup or a failure: set the baseline, output nothing this cycle
  if (!positionValid) {
    lastPosition = currentPosition;
    lastSpeed = 0;
    positionValid = true;
    return;
  }

  int16_t delta_ticks = (int16_t)currentPosition - (int16_t)lastPosition;
  delta_ticks = delta_ticks * DIR_SIGN;  // -1 on left (reversed sensor gear), +1 on right
  if (delta_ticks > 8192) delta_ticks -= 16384;
  if (delta_ticks < -8192) delta_ticks += 16384;
  totalTicks += delta_ticks;
  float totalRotations = totalTicks / TICKS_PER_REVOLUTION;

  // Speed in meters per second, from the measured time between samples
  float rotations_per_second = (float)delta_ticks / TICKS_PER_REVOLUTION * (1000.0 / deltaTime);
  speed = rotations_per_second * WHEEL_CIRCUMFERENCE;

  float delta_meters = (float)delta_ticks / TICKS_PER_REVOLUTION * WHEEL_CIRCUMFERENCE;
  float gForce = calculateGForce(speed, lastSpeed, deltaTime);

  // A valid speed is when G-force is less than 2, likely even lower
  if (fabsf(gForce) < 2.0) {
    validSpeedBuffer[validSpeedIndex] = speed;
    validSpeedIndex = (validSpeedIndex + 1) % VALID_SPEED_BUFFER_SIZE;  // circular buffer of valid speeds
  } else {
    speed = averageValidSpeeds();
    Serial.print("WARN,"); Serial.print(WHEEL_ID); Serial.print(',');
    Serial.print(currentTime); Serial.print(",gforce>2 pos=");
    Serial.print(currentPosition); Serial.print(" delta=");
    Serial.print(delta_ticks); Serial.print(" g=");
    Serial.println(gForce, 2);
  }

  Serial.print("ENC,"); Serial.print(WHEEL_ID); Serial.print(',');
  Serial.print(currentTime); Serial.print(',');
  Serial.print(currentPosition); Serial.print(',');
  Serial.print(totalRotations, 4); Serial.print(',');
  Serial.print(delta_ticks); Serial.print(',');
  Serial.print(speed, 3); Serial.print(',');
  Serial.println(delta_meters, 4);

  lastPosition = currentPosition;
  lastSpeed = speed;
}
