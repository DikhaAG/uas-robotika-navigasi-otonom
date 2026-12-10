#include "Odometry.h"
#include "Gyroscope.h"
#include <math.h>

Pose Odometry::currentPose = {0.0f, 0.0f, 0.0f};
float Odometry::totalDistanceMoved = 0.0f;
float Odometry::lastYawRateDps = 0.0f;
float Odometry::wheelDiameterMm = DIAMETER_RODA_MM;
float Odometry::cmPerPulse = CM_PER_PULSA;

volatile long Odometry::pulsaKiri = 0;
volatile long Odometry::pulsaKanan = 0;
EncoderGlitchFilter Odometry::filterKiri = {0, 0, 0};
EncoderGlitchFilter Odometry::filterKanan = {0, 0, 0};

long Odometry::lastPulsaKiri = 0;
long Odometry::lastPulsaKanan = 0;
int8_t Odometry::lastDirKiri = 1;
int8_t Odometry::lastDirKanan = 1;

void Odometry::init() {
    lastDirKiri = 1;
    lastDirKanan = 1;
    lastYawRateDps = 0.0f;
    Hal::pinMode(PIN_ENC_KIRI, INPUT);
    Hal::pinMode(PIN_ENC_KANAN, INPUT);

    filterKiri.reset(Hal::digitalRead(PIN_ENC_KIRI), Hal::micros());
    filterKanan.reset(Hal::digitalRead(PIN_ENC_KANAN), Hal::micros());

#ifdef ARDUINO
    // CHANGE (both edges): the glitch filter needs each level's duration
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_KIRI), Odometry::isrKiri, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_KANAN), Odometry::isrKanan, CHANGE);
#endif

    setWheelDiameterMm(DIAMETER_RODA_MM);
    resetPose(0.0f, 0.0f, 0.0f);
}

void Odometry::setWheelDiameterMm(float diameterMm) {
    if (diameterMm >= 30.0f && diameterMm <= 150.0f) {
        wheelDiameterMm = diameterMm;
        cmPerPulse = (PI * wheelDiameterMm / (float)JUMLAH_SLOT_ENCODER) / 10.0f;
    }
}

float Odometry::getWheelDiameterMm() {
    return wheelDiameterMm;
}

float Odometry::getCmPerPulse() {
    return cmPerPulse;
}

void Odometry::resetPose(float x, float y, float theta) {
    Hal::disableInterrupts();
    pulsaKiri = 0;
    pulsaKanan = 0;
    Hal::enableInterrupts();

    lastPulsaKiri = 0;
    lastPulsaKanan = 0;
    currentPose.x = x;
    currentPose.y = y;
    currentPose.theta = normalizeAngleDeg(theta);
    totalDistanceMoved = 0.0f;
}

float Odometry::normalizeAngleDeg(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

void Odometry::isrKiri() {
    if (filterKiri.onEdge(Hal::digitalRead(PIN_ENC_KIRI), Hal::micros())) {
        pulsaKiri++;
    }
}

void Odometry::isrKanan() {
    if (filterKanan.onEdge(Hal::digitalRead(PIN_ENC_KANAN), Hal::micros())) {
        pulsaKanan++;
    }
}

void Odometry::injectPulses(long left, long right) {
    Hal::disableInterrupts();
    pulsaKiri += left;
    pulsaKanan += right;
    Hal::enableInterrupts();
}

void Odometry::update(float dt_sec) {
    Hal::disableInterrupts();
    long curKiri = pulsaKiri;
    long curKanan = pulsaKanan;
    Hal::enableInterrupts();

    long dPulsaKiri = curKiri - lastPulsaKiri;
    long dPulsaKanan = curKanan - lastPulsaKanan;
    lastPulsaKiri = curKiri;
    lastPulsaKanan = curKanan;

    // Encoders count slots in either direction; take the sign from the motor command, or
    // from the last command while the motors are off (a coasting wheel keeps its direction)
    int dirL = Motors::getDirectionLeft();
    int dirR = Motors::getDirectionRight();
    if (dirL != 0) lastDirKiri = (int8_t)dirL;
    if (dirR != 0) lastDirKanan = (int8_t)dirR;

    float dL = (float)dPulsaKiri * cmPerPulse * (float)lastDirKiri;
    float dR = (float)dPulsaKanan * cmPerPulse * (float)lastDirKanan;

    float d = (dL + dR) / 2.0f;
    totalDistanceMoved += (d >= 0.0f ? d : -d);

    float gyroRateZ = Gyroscope::readZRate();
    lastYawRateDps = gyroRateZ;
    float dTheta = gyroRateZ * dt_sec;

    // Midpoint heading formulation (Spec 8)
    float midTheta = currentPose.theta + (dTheta / 2.0f);
    float midRad = midTheta * (PI / 180.0f);

    currentPose.x += d * cosf(midRad);
    currentPose.y += d * sinf(midRad);
    currentPose.theta = normalizeAngleDeg(currentPose.theta + dTheta);
}

float Odometry::getX() {
    return currentPose.x;
}

float Odometry::getY() {
    return currentPose.y;
}

float Odometry::getTheta() {
    return currentPose.theta;
}

Pose Odometry::getPose() {
    return currentPose;
}

float Odometry::getYawRateDps() {
    return lastYawRateDps;
}

float Odometry::getDistanceMoved() {
    return totalDistanceMoved;
}

long Odometry::getTotalPulseCount() {
    Hal::disableInterrupts();
    long total = pulsaKiri + pulsaKanan;
    Hal::enableInterrupts();
    return total;
}

long Odometry::getPulsaKiri() {
    Hal::disableInterrupts();
    long p = pulsaKiri;
    Hal::enableInterrupts();
    return p;
}

long Odometry::getPulsaKanan() {
    Hal::disableInterrupts();
    long p = pulsaKanan;
    Hal::enableInterrupts();
    return p;
}

void Odometry::resetPulses() {
    Hal::disableInterrupts();
    pulsaKiri = 0;
    pulsaKanan = 0;
    Hal::enableInterrupts();
    lastPulsaKiri = 0;
    lastPulsaKanan = 0;
}
