#include "Gyroscope.h"
#include <math.h>

#ifdef ARDUINO
#include <Wire.h>
#endif

float Gyroscope::gyroBiasZ = 0.0f;
float Gyroscope::gyroCalibSumZ = 0.0f;
uint16_t Gyroscope::gyroCalibCount = 0;
int8_t Gyroscope::mountSign = GYRO_SIGN_DEFAULT;
uint16_t Gyroscope::saturatedSamples = 0;
float Gyroscope::peakRateDps = 0.0f;

#ifndef ARDUINO
float Gyroscope::mockGyroZ = 0.0f;
uint8_t Gyroscope::mockWhoAmI = 0x68;
#endif

#ifdef ARDUINO
bool Gyroscope::readRawZ(int16_t& rawZ) {
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(0x47); // GYRO_ZOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU6050_I2C_ADDR, (uint8_t)2, (uint8_t)true);

    if (Wire.available() >= 2) {
        uint8_t msb = Wire.read();
        uint8_t lsb = Wire.read();
        rawZ = (int16_t)(((uint16_t)msb << 8) | (uint16_t)lsb);
        return true;
    }
    return false;
}
#endif

void Gyroscope::init() {
#ifdef ARDUINO
    Wire.begin();
    #if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(3000, true); // 3ms timeout, reset on timeout
    #endif

    // Wake up MPU6050 from default sleep mode (PWR_MGMT_1 register 0x6B = 0)
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission(true);

    // Set gyro full-scale range to +/- 500 deg/s (GYRO_CONFIG register 0x1B, see GYRO_CONFIG_FS)
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(0x1B);
    Wire.write(GYRO_CONFIG_FS);
    Wire.endTransmission(true);
#else
    mockGyroZ = 0.0f;
    mockWhoAmI = 0x68;
#endif
    gyroBiasZ = 0.0f;
    gyroCalibSumZ = 0.0f;
    gyroCalibCount = 0;
    mountSign = GYRO_SIGN_DEFAULT;
    resetStats();
}

void Gyroscope::setSign(int8_t sign) {
    mountSign = (sign == -1) ? -1 : 1;
}

int8_t Gyroscope::getSign() {
    return mountSign;
}

uint8_t Gyroscope::getWhoAmI() {
#ifdef ARDUINO
    Wire.beginTransmission(MPU6050_I2C_ADDR);
    Wire.write(0x75); // WHO_AM_I register
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU6050_I2C_ADDR, (uint8_t)1, (uint8_t)true);
    if (Wire.available()) {
        return Wire.read();
    }
    return 0x00;
#else
    return mockWhoAmI;
#endif
}

bool Gyroscope::isConnected() {
    // GY-521 boards often carry a register-compatible chip instead of a real
    // MPU6050: MPU6500 (0x70), MPU9250 (0x71), MPU9255 (0x73) or clones that
    // answer 0x72/0x98. All share PWR_MGMT_1, GYRO_CONFIG and GYRO_ZOUT, which
    // is all this firmware uses. 0x00/0xFF mean the I2C bus got no answer.
    switch (getWhoAmI()) {
        case 0x68: case 0x70: case 0x71: case 0x72: case 0x73: case 0x98:
            return true;
        default:
            return false;
    }
}

void Gyroscope::resetCalibration() {
    gyroCalibSumZ = 0.0f;
    gyroCalibCount = 0;
}

void Gyroscope::sampleCalibration() {
#ifdef ARDUINO
    int16_t rawZ = 0;
    if (readRawZ(rawZ)) {
        gyroCalibSumZ += (float)rawZ / GYRO_SCALE_LSB_PER_DPS;
        gyroCalibCount++;
    }
#else
    gyroCalibSumZ += mockGyroZ;
    gyroCalibCount++;
#endif
}

void Gyroscope::finalizeCalibration() {
    if (gyroCalibCount > 0) {
        gyroBiasZ = gyroCalibSumZ / (float)gyroCalibCount;
    } else {
        gyroBiasZ = 0.0f;
    }
}

float Gyroscope::readZRate() {
#ifdef ARDUINO
    int16_t rawZ = 0;
    if (readRawZ(rawZ)) {
        return (rateFromRaw((float)rawZ) - gyroBiasZ) * (float)mountSign;
    }
    return 0.0f;
#else
    // The mock models the raw chip reading, including the clip at the range rail
    return rateFromRaw(mockGyroZ * GYRO_SCALE_LSB_PER_DPS) * (float)mountSign;
#endif
}

float Gyroscope::rateFromRaw(float rawLsb) {
    // GYRO_ZOUT is a signed 16-bit register: a faster turn reads as the rail
    if (rawLsb > 32767.0f) {
        rawLsb = 32767.0f;
    } else if (rawLsb < -32768.0f) {
        rawLsb = -32768.0f;
    }
    if (fabsf(rawLsb) >= (float)GYRO_RAW_SATURASI && saturatedSamples < 0xFFFFu) {
        saturatedSamples++;
    }
    float dps = rawLsb / GYRO_SCALE_LSB_PER_DPS;
    if (fabsf(dps) > peakRateDps) {
        peakRateDps = fabsf(dps);
    }
    return dps;
}

void Gyroscope::resetStats() {
    saturatedSamples = 0;
    peakRateDps = 0.0f;
}

uint16_t Gyroscope::getSaturatedSamples() {
    return saturatedSamples;
}

float Gyroscope::getPeakRateDps() {
    return peakRateDps;
}

float Gyroscope::getBias() {
    return gyroBiasZ;
}

#ifndef ARDUINO
void Gyroscope::setMockZRate(float rate_dps) {
    mockGyroZ = rate_dps;
}

void Gyroscope::setMockWhoAmI(uint8_t who) {
    mockWhoAmI = who;
}
#endif
