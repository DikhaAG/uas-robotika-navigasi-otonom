#include <cassert>
#include <cstdio>
#include <cmath>
#include "../firmware/RobotNavigasiOtonom/Gyroscope.h"
#include "../firmware/RobotNavigasiOtonom/UltrasonicSonar.h"
#include "../firmware/RobotNavigasiOtonom/WallDetector.h"

static bool approxEqual(float a, float b, float tol = 0.01f) {
    return std::fabs(a - b) <= tol;
}

void test_gyroscope() {
    printf("Running test_gyroscope...\n");
    Gyroscope::init();

    // Default mock is 0x68 -> connected
    assert(Gyroscope::isConnected() == true);
    assert(Gyroscope::getWhoAmI() == 0x68);

    // Test disconnected mock
    Gyroscope::setMockWhoAmI(0x00);
    assert(Gyroscope::isConnected() == false);
    assert(Gyroscope::getWhoAmI() == 0x00);

    // A floating/unpowered I2C bus reads 0xFF
    Gyroscope::setMockWhoAmI(0xFF);
    assert(Gyroscope::isConnected() == false);

    // Register-compatible chips sold on GY-521 boards (MPU6500/9250/9255 and
    // common clones) answer a different WHO_AM_I but share the gyro registers
    const uint8_t compatibleIds[] = {0x70, 0x71, 0x72, 0x73, 0x98};
    for (uint8_t id : compatibleIds) {
        Gyroscope::setMockWhoAmI(id);
        assert(Gyroscope::isConnected() == true);
    }
    Gyroscope::setMockWhoAmI(0x68); // restore

    // Rate reading
    assert(approxEqual(Gyroscope::readZRate(), 0.0f));
    Gyroscope::setMockZRate(35.5f);
    assert(approxEqual(Gyroscope::readZRate(), 35.5f));

    // Saturation: the chip clips at +/-32767 LSB, i.e. ~500 deg/s at the +/-500 deg/s
    // range (the old +/-250 range clipped real 3S turns). Clipped samples and the peak
    // rate are tracked so !STEP:U2 can tell a clipped gyro from momentum overshoot.
    const float railDps = 32767.0f / GYRO_SCALE_LSB_PER_DPS;
    const float negRailDps = 32768.0f / GYRO_SCALE_LSB_PER_DPS;  // int16 clips one LSB further below zero
    assert(railDps > 490.0f);
    Gyroscope::setMockZRate(300.0f);  // a fast 3S turn no longer clips
    assert(approxEqual(Gyroscope::readZRate(), 300.0f));
    Gyroscope::resetStats();
    assert(Gyroscope::getSaturatedSamples() == 0);
    assert(approxEqual(Gyroscope::getPeakRateDps(), 0.0f));
    Gyroscope::setMockZRate(600.0f);
    assert(approxEqual(Gyroscope::readZRate(), railDps));
    Gyroscope::setMockZRate(-600.0f);
    assert(approxEqual(Gyroscope::readZRate(), -negRailDps));
    Gyroscope::setMockZRate(100.0f);
    assert(approxEqual(Gyroscope::readZRate(), 100.0f));
    assert(Gyroscope::getSaturatedSamples() == 2);
    assert(approxEqual(Gyroscope::getPeakRateDps(), negRailDps));
    Gyroscope::resetStats();
    assert(Gyroscope::getSaturatedSamples() == 0);
    assert(approxEqual(Gyroscope::getPeakRateDps(), 0.0f));
    Gyroscope::setMockZRate(0.0f);

    // Bias check
    assert(approxEqual(Gyroscope::getBias(), 0.0f));
    Gyroscope::resetCalibration();
    Gyroscope::finalizeCalibration();
    assert(approxEqual(Gyroscope::getBias(), 0.0f));

    // Test non-blocking bias calibration in mock environment
    Gyroscope::resetCalibration();
    Gyroscope::setMockZRate(2.4f);
    Gyroscope::sampleCalibration();
    Gyroscope::setMockZRate(2.6f);
    Gyroscope::sampleCalibration();
    Gyroscope::finalizeCalibration();
    assert(approxEqual(Gyroscope::getBias(), 2.5f, 0.05f));

    // Mounting sign: a GY-521 fitted upside down reports yaw with the opposite sign
    Gyroscope::finalizeCalibration();
    Gyroscope::resetCalibration();
    Gyroscope::finalizeCalibration();
    assert(Gyroscope::getSign() == 1);
    Gyroscope::setMockZRate(20.0f);
    Gyroscope::setSign(-1);
    assert(Gyroscope::getSign() == -1);
    assert(approxEqual(Gyroscope::readZRate(), -20.0f));
    Gyroscope::setSign(7); // anything but -1 means chip facing up
    assert(Gyroscope::getSign() == 1);
    assert(approxEqual(Gyroscope::readZRate(), 20.0f));
    Gyroscope::setSign(-1);
    Gyroscope::init(); // init restores the Config.h default
    assert(Gyroscope::getSign() == 1);

    // Reset bias for subsequent tests
    Gyroscope::resetCalibration();
    Gyroscope::finalizeCalibration();
    assert(approxEqual(Gyroscope::getBias(), 0.0f));
    Gyroscope::setMockZRate(0.0f);

    printf("  [PASS] test_gyroscope\n");
}

void test_ultrasonic_sonar() {
    printf("Running test_ultrasonic_sonar...\n");
    UltrasonicSonar::init();

    // Default distance is 400 cm
    assert(approxEqual(UltrasonicSonar::getDistance(), 400.0f));

    // Mock distance injection
    UltrasonicSonar::setMockDistance(27.4f);
    assert(approxEqual(UltrasonicSonar::getDistance(), 27.4f));

    UltrasonicSonar::setMockDistance(12.0f);
    assert(approxEqual(UltrasonicSonar::getDistance(), 12.0f));

    printf("  [PASS] test_ultrasonic_sonar\n");
}

void test_wall_detector() {
    printf("Running test_wall_detector...\n");
    WallDetector::init();

    // Default mock walls: false, false
    assert(WallDetector::isWallLeft() == false);
    assert(WallDetector::isWallRight() == false);

    // Left wall detected
    WallDetector::setMockWalls(true, false);
    assert(WallDetector::isWallLeft() == true);
    assert(WallDetector::isWallRight() == false);

    // Right wall detected
    WallDetector::setMockWalls(false, true);
    assert(WallDetector::isWallLeft() == false);
    assert(WallDetector::isWallRight() == true);

    // Both walls detected (corridor)
    WallDetector::setMockWalls(true, true);
    assert(WallDetector::isWallLeft() == true);
    assert(WallDetector::isWallRight() == true);

    // Both clear
    WallDetector::setMockWalls(false, false);
    assert(WallDetector::isWallLeft() == false);
    assert(WallDetector::isWallRight() == false);

    printf("  [PASS] test_wall_detector\n");
}

int main() {
    printf("=== SENSORS PERIPHERALS UNIT TEST (ADR-0007) ===\n");
    test_gyroscope();
    test_ultrasonic_sonar();
    test_wall_detector();
    printf("ALL SENSORS PERIPHERAL TESTS PASSED!\n");
    return 0;
}
