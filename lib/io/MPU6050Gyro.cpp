#include "MPU6050Gyro.h"

#include <Arduino.h>
#include <EEPROM.h>

namespace {

constexpr int kGyroMarkerAddress = 0;
constexpr int kGyroOffsetAddress = 1;
constexpr uint8_t kGyroMarker = 0xA5;

void writeOffset(int address, int16_t value) {
  EEPROM.put(address, value);
}

int16_t readOffset(int address) {
  int16_t value = 0;
  EEPROM.get(address, value);
  return value;
}

}  // namespace

void MPU6050Gyro::initializeGyro() {
    Wire.begin();
    Wire.setClock(400000);

    mpu.initialize();
    devStatus = mpu.dmpInitialize();
    if (devStatus == 0) {
        if (EEPROM.read(kGyroMarkerAddress) == kGyroMarker) {
            mpu.setXAccelOffset(readOffset(kGyroOffsetAddress));
            mpu.setYAccelOffset(readOffset(kGyroOffsetAddress + 2));
            mpu.setZAccelOffset(readOffset(kGyroOffsetAddress + 4));
            mpu.setXGyroOffset(readOffset(kGyroOffsetAddress + 6));
            mpu.setYGyroOffset(readOffset(kGyroOffsetAddress + 8));
            mpu.setZGyroOffset(readOffset(kGyroOffsetAddress + 10));
        } else {
            // Keep the mouse still for this first calibration.
            mpu.CalibrateAccel();
            mpu.CalibrateGyro();
            writeOffset(kGyroOffsetAddress, mpu.getXAccelOffset());
            writeOffset(kGyroOffsetAddress + 2, mpu.getYAccelOffset());
            writeOffset(kGyroOffsetAddress + 4, mpu.getZAccelOffset());
            writeOffset(kGyroOffsetAddress + 6, mpu.getXGyroOffset());
            writeOffset(kGyroOffsetAddress + 8, mpu.getYGyroOffset());
            writeOffset(kGyroOffsetAddress + 10, mpu.getZGyroOffset());
            EEPROM.write(kGyroMarkerAddress, kGyroMarker);
        }

        mpu.setDMPEnabled(true);
        packetSize = mpu.dmpGetFIFOPacketSize();
        dmpReady = 1;
    } else {
        dmpReady = 0;
        Serial.print(F("DMP Initialization failed (code "));
        Serial.print(devStatus);
        Serial.println(F(")"));
    }
}

bool MPU6050Gyro::update() {
    if (!dmpReady) {
        return 0;
    }

    bool newPacket = mpu.dmpGetCurrentFIFOPacket(fifoBuffer);
    if (!newPacket) {
        return 0;
    }

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    return 1;
}
