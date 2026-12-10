#include <cassert>
#include <iostream>
#include <cmath>
#include "../firmware/RobotNavigasiOtonom/Config.h"
#include "../firmware/RobotNavigasiOtonom/Hal.h"
#include "../firmware/RobotNavigasiOtonom/Motors.h"
#include "../firmware/RobotNavigasiOtonom/Odometry.h"
#include "../firmware/RobotNavigasiOtonom/Gyroscope.h"
#include "../firmware/RobotNavigasiOtonom/EncoderGlitchFilter.h"

static bool approxEqual(float a, float b, float tol = 0.05f) {
    return std::fabs(a - b) <= tol;
}

// Feeds one CHANGE-interrupt edge to the filter; returns 1 if it confirmed a slot.
static long edge(EncoderGlitchFilter& f, uint8_t level, uint32_t tUs) {
    return f.onEdge(level, tUs) ? 1 : 0;
}

// Drives Odometry::isrKiri() through the mock HAL as the real CHANGE interrupt would.
static void isrKiriAt(uint8_t level, uint32_t tUs) {
    Hal::setMockPin(PIN_ENC_KIRI, level);
    Hal::setMockTimeUs(tUs);
    Odometry::isrKiri();
}

int main() {
    std::cout << "[TDD] Running test_odometry..." << std::endl;

    // Test 1: Angle normalization
    assert(approxEqual(Odometry::normalizeAngleDeg(0.0f), 0.0f));
    assert(approxEqual(Odometry::normalizeAngleDeg(180.0f), 180.0f));
    assert(approxEqual(Odometry::normalizeAngleDeg(-180.0f), -180.0f));
    assert(approxEqual(Odometry::normalizeAngleDeg(190.0f), -170.0f));
    assert(approxEqual(Odometry::normalizeAngleDeg(-195.0f), 165.0f));
    assert(approxEqual(Odometry::normalizeAngleDeg(360.0f), 0.0f));
    assert(approxEqual(Odometry::normalizeAngleDeg(-360.0f), 0.0f));
    assert(approxEqual(Odometry::normalizeAngleDeg(720.0f), 0.0f));
    std::cout << "  ✓ Test 1: normalizeAngleDeg() passed." << std::endl;

    // Test 2: Initial pose reset
    Odometry::init();
    Odometry::resetPose(0.0f, 0.0f, 0.0f);
    assert(approxEqual(Odometry::getX(), 0.0f));
    assert(approxEqual(Odometry::getY(), 0.0f));
    assert(approxEqual(Odometry::getTheta(), 0.0f));
    std::cout << "  ✓ Test 2: resetPose() passed." << std::endl;

    // Test 3: Straight line forward motion (Midpoint odometry integration)
    // 20 pulses on 20-slot encoder with 65mm diameter wheel is 1 full rotation = 20.420 cm
    Motors::setMotor(170, 170); // Sets forward direction
    Odometry::injectPulses(20, 20); // Simulates 20 pulses left and 20 pulses right
    Odometry::update(0.02f); // 20 ms integration step, 0 deg/s gyro
    assert(approxEqual(Odometry::getX(), 20.42f, 0.1f));
    assert(approxEqual(Odometry::getY(), 0.0f, 0.05f));
    assert(approxEqual(Odometry::getTheta(), 0.0f, 0.05f));
    std::cout << "  ✓ Test 3: Straight line forward odometry passed (x = " << Odometry::getX() << " cm)." << std::endl;

    // Test 4: Reverse motion (direction tracking)
    Motors::setMotor(-170, -170); // Sets reverse direction
    Odometry::injectPulses(10, 10); // 10 pulses in reverse
    Odometry::update(0.02f);
    // x was ~20.42, reversing 10.21cm should yield ~10.21cm
    assert(approxEqual(Odometry::getX(), 10.21f, 0.15f));
    assert(approxEqual(Odometry::getY(), 0.0f, 0.05f));
    std::cout << "  ✓ Test 4: Reverse motion odometry passed (x = " << Odometry::getX() << " cm)." << std::endl;

    // Test 5: Gyroscope angular rate integration & heading update
    Odometry::resetPose(0.0f, 0.0f, 0.0f);
    // Turn in place at 45 deg/s for 1 second (50 steps of 20 ms)
    for (int i = 0; i < 50; ++i) {
        Gyroscope::setMockZRate(45.0f);
        Odometry::update(0.02f);
    }
    assert(approxEqual(Odometry::getTheta(), 45.0f, 0.1f));
    std::cout << "  ✓ Test 5: Gyro angular rate integration passed (theta = " << Odometry::getTheta() << " deg)." << std::endl;

    // Test 6: Diagonal displacement at 45 degrees
    Motors::setMotor(170, 170);
    // 20 pulses = 20.42 cm along 45 deg line:
    // dx = 20.42 * cos(45) = 14.44 cm, dy = 20.42 * sin(45) = 14.44 cm
    Odometry::injectPulses(20, 20);
    Gyroscope::setMockZRate(0.0f);
    Odometry::update(0.02f);
    assert(approxEqual(Odometry::getX(), 14.44f, 0.2f));
    assert(approxEqual(Odometry::getY(), 14.44f, 0.2f));
    std::cout << "  ✓ Test 6: Diagonal 2D odometry passed (x = " << Odometry::getX() << ", y = " << Odometry::getY() << ")." << std::endl;

    // Test 7: Dynamic wheel diameter scaling updates cmPerPulse
    Odometry::resetPose(0.0f, 0.0f, 0.0f);
    Odometry::setWheelDiameterMm(70.0f);
    assert(approxEqual(Odometry::getWheelDiameterMm(), 70.0f, 0.01f));
    Motors::setMotor(170, 170);
    Odometry::injectPulses(20, 20);
    Odometry::update(0.02f);
    // 1 full rotation at 70mm diameter = pi * 7.0 cm = 21.991 cm
    assert(approxEqual(Odometry::getX(), 21.99f, 0.1f));
    Odometry::setWheelDiameterMm(DIAMETER_RODA_MM);
    std::cout << "  ✓ Test 7: Dynamic wheel diameter scaling passed (x = " << Odometry::getX() << " cm)." << std::endl;

    // Test 8: Encoder glitch filter rejects motor-PWM spikes, keeps real slots
    {
        // 10 real slots (5 ms HIGH / 5 ms LOW), each level hit by a 20 us spike
        EncoderGlitchFilter f;
        f.reset(0, 0);
        long counted = 0;
        uint32_t t = 10000;
        for (int slot = 0; slot < 10; ++slot) {
            counted += edge(f, 1, t + 1000);         // spike while LOW
            counted += edge(f, 0, t + 1020);
            counted += edge(f, 1, t + 2500);         // real rising edge
            counted += edge(f, 0, t + 4000);         // dip spike while HIGH
            counted += edge(f, 1, t + 4020);
            counted += edge(f, 0, t + 7500);         // real falling edge
            t += 10000;
        }
        assert(counted == 10);

        // Wheel standing still while motor PWM (490 Hz) induces spikes: nothing counted
        EncoderGlitchFilter idle;
        idle.reset(0, 0);
        long noise = 0;
        for (uint32_t k = 1; k <= 500; ++k) {
            noise += edge(idle, 1, k * 2040);
            noise += edge(idle, 0, k * 2040 + 20);
        }
        assert(noise == 0);

        // Same filter wired into Odometry's interrupt handler
        Hal::setMockPin(PIN_ENC_KIRI, 0);
        Odometry::init();
        Odometry::resetPulses();
        uint32_t u = 1000000;
        for (int slot = 0; slot < 3; ++slot) {
            isrKiriAt(1, u + 1000);                   // spike
            isrKiriAt(0, u + 1015);
            isrKiriAt(1, u + 3000);                   // real slot
            isrKiriAt(0, u + 8000);
            u += 10000;
        }
        assert(Odometry::getPulsaKiri() == 3);
        std::cout << "  ✓ Test 8: Encoder glitch filter (PWM spikes rejected, real slots counted) passed." << std::endl;
    }

    // Test 9: the last gyro yaw rate is kept for the turn brake (no extra I2C read)
    Hal::resetMock();
    Gyroscope::init();
    Odometry::init();
    Gyroscope::setMockZRate(-120.0f);
    Odometry::update(0.02f);
    assert(std::fabs(Odometry::getYawRateDps() - (-120.0f)) < 0.05f);
    std::cout << "  ✓ Test 9: getYawRateDps() returns the last integrated gyro rate." << std::endl;

    // Test 10: pulses while the motors are off belong to the wheel's last driven direction.
    // The single-channel encoders cannot tell direction: a pivot that coasts on after the
    // motors are cut must not read as the robot driving forward.
    Hal::resetMock();
    Motors::init();
    Gyroscope::init();
    Odometry::init();
    Odometry::resetPose(0.0f, 0.0f, 0.0f);
    Motors::setMotor(-120, 120);           // pivot left
    Odometry::injectPulses(4, 4);
    Odometry::update(0.02f);
    Motors::stopMotors();                  // cut: the wheels coast on, left still backwards
    Odometry::injectPulses(3, 3);
    Odometry::update(0.02f);
    assert(std::fabs(Odometry::getX()) < 0.01f && std::fabs(Odometry::getY()) < 0.01f);
    // A fresh start with nothing driven yet still counts pulses as forward
    Odometry::init();
    Odometry::resetPose(0.0f, 0.0f, 0.0f);
    Odometry::injectPulses(2, 2);
    Odometry::update(0.02f);
    assert(Odometry::getX() > 0.0f);
    std::cout << "  ✓ Test 10: Coasting pulses keep the last driven direction (no phantom forward drift)." << std::endl;

    std::cout << "[TDD] ALL test_odometry passed successfully!" << std::endl;
    return 0;
}
