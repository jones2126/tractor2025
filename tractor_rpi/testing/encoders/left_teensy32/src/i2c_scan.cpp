// Left Teensy 3.2 AS5048B bus diagnostic, 2026-11-28. Not encoder firmware.
// Wire default pins: SDA=18, SCL=19 (PJRC). No sensor configuration writes,
// EEPROM writes, bus-clear GPIO pulses, motor commands or motion telemetry.
#include <Arduino.h>
#include <Wire.h>

static const uint8_t SDA_PIN = 18;
static const uint8_t SCL_PIN = 19;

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
