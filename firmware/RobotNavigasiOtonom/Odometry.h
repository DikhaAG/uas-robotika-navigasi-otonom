#ifndef ODOMETRY_H
#define ODOMETRY_H

#include "Config.h"
#include "Hal.h"
#include "Motors.h"
#include "EncoderGlitchFilter.h"
#include <stdint.h>

struct Pose {
    float x;     // cm
    float y;     // cm
    float theta; // degrees, [-180, +180]
};

class Odometry {
public:
    static void init();
    static void resetPose(float x = 0.0f, float y = 0.0f, float theta = 0.0f);
    static void update(float dt_sec);

    static float getX();
    static float getY();
    static float getTheta();
    static Pose getPose();
    static float getDistanceMoved();
    // Gyro yaw rate (deg/s, + = CCW/left) read by the last update()
    static float getYawRateDps();
    static long getTotalPulseCount();
    static long getPulsaKiri();
    static long getPulsaKanan();
    static void resetPulses();

    static void setWheelDiameterMm(float diameterMm);
    static float getWheelDiameterMm();
    static float getCmPerPulse();

    static float normalizeAngleDeg(float deg);

    // Interrupt handlers
    static void isrKiri();
    static void isrKanan();

    // Testing helpers
    static void injectPulses(long left, long right);

private:
    static Pose currentPose;
    static float totalDistanceMoved;
    static float lastYawRateDps;
    static float wheelDiameterMm;
    static float cmPerPulse;

    static volatile long pulsaKiri;
    static volatile long pulsaKanan;
    static EncoderGlitchFilter filterKiri;
    static EncoderGlitchFilter filterKanan;

    static long lastPulsaKiri;
    static long lastPulsaKanan;
    // Last commanded direction per wheel (+1/-1): with the motors off a coasting wheel
    // keeps turning this way, and the single-channel encoders cannot tell otherwise
    static int8_t lastDirKiri;
    static int8_t lastDirKanan;
};

#endif // ODOMETRY_H
