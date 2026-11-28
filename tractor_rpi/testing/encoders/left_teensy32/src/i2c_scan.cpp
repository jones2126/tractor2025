// Left Teensy 3.2 AS5048B bus diagnostic, 2026-11-28. Not encoder firmware.
// Wire default pins: SDA=18, SCL=19 (PJRC). No sensor configuration writes,
// EEPROM writes, bus-clear GPIO pulses, motor commands or motion telemetry.
#include <Arduino.h>
#include <Wire.h>

static const uint8_t SDA_PIN = 18;
static const uint8_t SCL_PIN = 19;

// 2026-11-28: inspect AS5048B readout registers at candidate addresses only.
// Selecting readout address 0xFA is not a configuration or OTP write.
static void readCandidate(uint8_t address) {
    Wire.beginTransmission(address);
    Wire.write((uint8_t)0xFA);
    const uint8_t error = Wire.endTransmission(false);
    if (error) {
        Serial.print("READOUT_SELECT_ERROR,addr=0x"); Serial.print(address, HEX);
        Serial.print(",err="); Serial.println(error);
        return;
    }
    const uint8_t count = Wire.requestFrom(address, (uint8_t)6);
    if (count != 6) {
        Serial.print("READOUT_SHORT,addr=0x"); Serial.print(address, HEX);
        Serial.print(",bytes="); Serial.println(count);
        while (Wire.available()) Wire.read();
        return;
    }
    const uint8_t agc=Wire.read(), diagnostic=Wire.read();
    const uint8_t mh=Wire.read(), ml=Wire.read(), ah=Wire.read(), al=Wire.read();
    const uint16_t magnitude=((uint16_t)mh<<6)|(ml&0x3F);
    const uint16_t angle=((uint16_t)ah<<6)|(al&0x3F);
    Serial.print("AS5048B_CANDIDATE,addr=0x"); Serial.print(address, HEX);
    Serial.print(",agc="); Serial.print(agc);
    Serial.print(",diag=0x"); Serial.print(diagnostic, HEX);
    Serial.print(",magnitude="); Serial.print(magnitude);
    Serial.print(",angle_ticks="); Serial.print(angle);
    Serial.print(",angle_deg="); Serial.println(angle*360.0/16384.0, 3);
}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}
    // Sample without enabling internal pullups before Wire configures the pins.
    pinMode(SDA_PIN, INPUT);
    pinMode(SCL_PIN, INPUT);
    delay(10);
    Serial.println("# LEFT I2C DIAGNOSTIC 20261128; no ENC,L output; restore encoder afterward");
    Serial.print("BEFORE_WIRE,SDA18="); Serial.print(digitalRead(SDA_PIN));
    Serial.print(",SCL19="); Serial.println(digitalRead(SCL_PIN));
    Wire.begin();
    Wire.setClock(100000);
}

void loop() {
    static uint32_t scan = 0;
    unsigned int found = 0, addressNacks = 0, otherErrors = 0;
    Serial.print("SCAN_START,ms="); Serial.print(millis());
    Serial.print(",scan="); Serial.print(++scan);
    Serial.print(",SDA18="); Serial.print(digitalRead(SDA_PIN));
    Serial.print(",SCL19="); Serial.println(digitalRead(SCL_PIN));
    for (uint8_t address = 0x08; address <= 0x77; ++address) {
        Wire.beginTransmission(address);
        // Address probe only: deliberately no Wire.write().
        const uint8_t error = Wire.endTransmission(true);
        if (error == 0) {
            ++found;
            Serial.print("ACK,0x"); Serial.println(address, HEX);
            if (address >= 0x40 && address <= 0x43) readCandidate(address);
        } else if (error == 2) {
            ++addressNacks;
        } else {
            ++otherErrors;
            Serial.print("BUS_ERROR,0x"); Serial.print(address, HEX);
            Serial.print(",err="); Serial.println(error);
        }
        if (address == 0x40) {
            Serial.print("EXPECTED_SENSOR,0x40,err="); Serial.println(error);
        }
        delay(2);
    }
    Serial.print("SCAN_END,found="); Serial.print(found);
    Serial.print(",address_nacks="); Serial.print(addressNacks);
    Serial.print(",other_errors="); Serial.println(otherErrors);
    delay(3000);
}
