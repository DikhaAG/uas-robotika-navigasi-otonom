#include "CalibrationService.h"
#include "Gyroscope.h"
#include "UltrasonicSonar.h"
#include "WallDetector.h"
#include "FloatText.h"
#include "TripRecorder.h"
#include "FlightRecorder.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

CalibrationProfile CalibrationService::activeProfile;

void CalibrationService::init() {
    if (!activeProfile.load()) {
        activeProfile.resetToDefaults();
    }
    Motors::setInversion(activeProfile.getInvertMotorKiri(), activeProfile.getInvertMotorKanan());
    Motors::setTrim(activeProfile.getTrimMotorKiri(), activeProfile.getTrimMotorKanan());
    Odometry::setWheelDiameterMm(activeProfile.getDiameterRodaMm());
    Gyroscope::setSign(activeProfile.getGyroSign());
}

CalibrationProfile& CalibrationService::getActiveProfile() {
    return activeProfile;
}

// Every Config.h constant that changes how the robot moves or senses, for the
// configuration code. Add new tuning constants here so a stale sketch build shows a
// different code. Kept in flash (PROGMEM) so the tables cost no SRAM on the Uno.
#ifndef ARDUINO
  #define PROGMEM
  #define memcpy_P memcpy
  #define PSTR(s) (s)
  #define strcmp_P strcmp
#endif
static const float CONFIG_FLOATS[] PROGMEM = {
    (float)DIAMETER_RODA_MM,
    (float)JARAK_RODA_MM,
    (float)GYRO_SCALE_LSB_PER_DPS,
    (float)GYRO_SIGN,
    (float)SUDUT_PERLAMBATAN_DEG,
    (float)DECEL_BEBAS_DPS2,
    (float)KP_HEADING,
    (float)TRIM_MOTOR_KIRI,
    (float)TRIM_MOTOR_KANAN,
    (float)TEGANGAN_DESAIN_V,
    (float)TEGANGAN_BATERAI_V,
    (float)DROP_DRIVER_V,
    (float)JARAK_DECEL_CM,
    (float)TOL_WP_CM,
    (float)TOL_AKHIR_CM,
    (float)TOL_ORIENTASI_DEG,
    (float)AMBANG_BELOK_DEG,
    (float)JARAK_RINTANGAN_CM,
    (float)SUDUT_PINDAI_DEG,
    (float)JARAK_LOLOS_MIN_CM,
    (float)JARAK_MUNDUR_CM,
    (float)LANE_OFFSET_Y_CM,
    (float)CORRIDOR_HALF_WIDTH,
    (float)BATAS_KORIDOR_Y_CM,
    (float)BATAS_KORIDOR_X_MIN,
};
static const int32_t CONFIG_INTS[] PROGMEM = {
    (int32_t)JUMLAH_SLOT_ENCODER,
    (int32_t)ENCODER_MIN_LEVEL_US,
    (int32_t)GYRO_CONFIG_FS,
    (int32_t)GYRO_RAW_SATURASI,
    (int32_t)U2_SETTLE_MS,
    (int32_t)PWM_BASE,
    (int32_t)PWM_SLOW,
    (int32_t)PWM_TURN,
    (int32_t)PWM_TURN_MIN,
    (int32_t)PWM_REM_LAWAN,
    (int32_t)PERIODE_ODOMETRI_MS,
    (int32_t)PERIODE_SONAR_MS,
    (int32_t)TIMEOUT_STALL_MS,
};

// CRC-16/CCITT-FALSE over raw bytes. AVR and the desktop both store float as 4-byte
// little-endian IEEE-754 and int32_t as 4 bytes, so the code matches on robot and host.
static uint16_t crc16Bytes(uint16_t crc, const uint8_t* data, uint8_t len) {
    for (uint8_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; ++b) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t CalibrationService::getConfigFingerprint() {
    uint16_t crc = 0xFFFFu;
    uint8_t buf[4];
    for (uint8_t i = 0; i < sizeof(CONFIG_FLOATS) / sizeof(CONFIG_FLOATS[0]); ++i) {
        memcpy_P(buf, &CONFIG_FLOATS[i], sizeof(buf));
        crc = crc16Bytes(crc, buf, sizeof(buf));
    }
    for (uint8_t i = 0; i < sizeof(CONFIG_INTS) / sizeof(CONFIG_INTS[0]); ++i) {
        memcpy_P(buf, &CONFIG_INTS[i], sizeof(buf));
        crc = crc16Bytes(crc, buf, sizeof(buf));
    }
    return crc;
}

void CalibrationService::update() {
    while (Hal::serialAvailable() > 0) {
        char c = (char)Hal::serialRead();
        char frame[96];
        if (AsciiProtocolDecoder::feedChar(c, frame, sizeof(frame))) {
            char response[96];
            response[0] = '\0';
            if (executeCommand(frame, response, sizeof(response))) {
                if (response[0] != '\0') {
                    Hal::serialPrintln(response);
                }
            }
        }
    }
}

bool CalibrationService::stepCadence(uint32_t now, uint32_t& lastStepMs, uint32_t& lastMotionMs, long& lastPulses) {
    (void)now;
    (void)lastStepMs;

#ifndef ARDUINO
    // Desktop digital twin stepping: advance time and compute real motor kinematics
    int dirL = Motors::getDirectionLeft();
    int dirR = Motors::getDirectionRight();
    int pwmL = (int)Hal::getPwm(PIN_ENA) * dirL;
    int pwmR = (int)Hal::getPwm(PIN_ENB) * dirR;
    // Same motor model as tools/sim_navigation.cpp: 0.165 cm/s per PWM on the 2S design
    // pack (the battery compensation scales the PWM back up on 3S), and wheel speeds that
    // lag the command by 0.08 s (robot + gearbox inertia) so the robot coasts and brakes
    static float twinVL = 0.0f;
    static float twinVR = 0.0f;
    static float twinPulseAccL = 0.0f;
    static float twinPulseAccR = 0.0f;
    const float kv = 0.165f / Motors::pwmScaleForBattery(TEGANGAN_BATERAI_V);
    const float lag = 0.02f / (0.08f + 0.02f);
    twinVL += ((float)pwmL * kv - twinVL) * lag;
    twinVR += ((float)pwmR * kv - twinVR) * lag;
    float vL = twinVL;
    float vR = twinVR;
    float omegaRad = (vR - vL) / TRACK_WIDTH_CM;
    float omegaDeg = omegaRad * (180.0f / PI);
    Gyroscope::setMockZRate(omegaDeg);

    // Accumulate fractional slots: a tick moves well under one slot at cruise speed
    twinPulseAccL += fabsf(vL * 0.02f) / Odometry::getCmPerPulse();
    twinPulseAccR += fabsf(vR * 0.02f) / Odometry::getCmPerPulse();
    long pulsesL = (long)twinPulseAccL;
    long pulsesR = (long)twinPulseAccR;
    twinPulseAccL -= (float)pulsesL;
    twinPulseAccR -= (float)pulsesR;
    Odometry::injectPulses(pulsesL, pulsesR);
    Hal::advanceTimeMs(20);
#endif

    Odometry::update(0.02f);
    uint32_t tCurrent = Hal::millis();
    long curPulses = Odometry::getTotalPulseCount();
    if (curPulses != lastPulses) {
        lastPulses = curPulses;
        lastMotionMs = tCurrent;
    } else if (tCurrent - lastMotionMs >= 1000UL) {
        return true; // Stall watchdog tripped
    }
    return false;
}

bool CalibrationService::handlePing(char* response, size_t responseSize) {
    if (response != NULL && responseSize > 0) {
        snprintf(response, responseSize, "!PONG");
    }
    return true;
}

bool CalibrationService::handleDiagAll(char* response, size_t responseSize) {
    UltrasonicSonar::update();
    uint8_t whoAmI = Gyroscope::getWhoAmI();
    uint8_t mpuOk = Gyroscope::isConnected() ? 1 : 0;
    float dist = UltrasonicSonar::getDistance();
    uint8_t irL = WallDetector::isWallLeft() ? 1 : 0;
    uint8_t irR = WallDetector::isWallRight() ? 1 : 0;

    if (response != NULL && responseSize > 0) {
        char distText[FloatText::BUFFER_SIZE];
        // Trailing raw WHO_AM_I (hex) lets the host tell wiring faults (00/FF) from chip variants
        snprintf(response, responseSize, "!DIAG:RES:%u:%s:%u:%u:%02X",
                 mpuOk, FloatText::format(distText, sizeof(distText), dist, 2), irL, irR, whoAmI);
    }
    return true;
}

// Parses one integer at *cursor (optional sign, at least one digit) and advances past it.
// strtol instead of sscanf: sscanf would link avr-libc's whole vfscanf (~1.2 KB of flash).
static bool parseLongField(const char*& cursor, long& value) {
    char* end = NULL;
    value = strtol(cursor, &end, 10);
    if (end == cursor) {
        return false;
    }
    cursor = end;
    return true;
}

// "<pwmL>:<pwmR>:<duration_ms>"
static bool parseDiagMotorArgs(const char* args, int& pwmL, int& pwmR, unsigned long& duration) {
    long l = 0, r = 0, d = 0;
    const char* c = args;
    if (!parseLongField(c, l) || *c++ != ':') return false;
    if (!parseLongField(c, r) || *c++ != ':') return false;
    if (!parseLongField(c, d) || d < 0) return false;
    pwmL = (int)l;
    pwmR = (int)r;
    duration = (unsigned long)d;
    return true;
}

bool CalibrationService::handleDiagMotor(const char* args, char* response, size_t responseSize) {
    int pwmL = 0, pwmR = 0;
    unsigned long duration = 0;
    if (parseDiagMotorArgs(args, pwmL, pwmR, duration)) {
        Odometry::resetPulses();
        Motors::setMotor(pwmL, pwmR);

        uint32_t tStart = Hal::millis();
        uint32_t lastStepMs = tStart;
        uint32_t lastMotionMs = tStart;
        long lastPulses = Odometry::getTotalPulseCount();

        while (Hal::millis() - tStart < duration) {
#ifdef ARDUINO
            uint32_t now = Hal::millis();
            if (now - lastStepMs >= 20) {
                lastStepMs = now;
                stepCadence(now, lastStepMs, lastMotionMs, lastPulses);
            }
#else
            stepCadence(0, lastStepMs, lastMotionMs, lastPulses);
#endif
        }
        Motors::stopMotors();
        long pL = Odometry::getPulsaKiri();
        long pR = Odometry::getPulsaKanan();
        if (response != NULL && responseSize > 0) {
            snprintf(response, responseSize, "!PULSES:%ld:%ld", pL, pR);
        }
        return true;
    } else {
        if (response != NULL && responseSize > 0) {
            snprintf(response, responseSize, "!ERR:PARAM");
        }
        return true;
    }
}

bool CalibrationService::handleDiagBeep(const char* args, char* response, size_t responseSize) {
    unsigned long dur = 200;
    if (args != NULL && args[0] == ':') {
        const char* c = args + 1;
        long parsed = 0;
        if (parseLongField(c, parsed) && parsed >= 0) {
            dur = (unsigned long)parsed;
        }
    }
    Hal::setBuzzer(true);
    Hal::digitalWrite(PIN_LED, HIGH);
#ifdef ARDUINO
    uint32_t tStart = Hal::millis();
    while (Hal::millis() - tStart < dur) {
        // Busy-wait while the buzzer sounds (tone() keeps running in hardware)
    }
#else
    Hal::advanceTimeMs(dur);
#endif
    Hal::setBuzzer(false);
    Hal::digitalWrite(PIN_LED, LOW);
    if (response != NULL && responseSize > 0) {
        snprintf(response, responseSize, "!OK");
    }
    return true;
}

bool CalibrationService::handleStepU1(char* response, size_t responseSize) {
    Odometry::resetPose(0.0f, 0.0f, 0.0f);
    Odometry::resetPulses();
    Motors::setMotor(140, 140);

    uint32_t tStart = Hal::millis();
    uint32_t lastStepMs = tStart;
    uint32_t lastMotionMs = tStart;
    long lastPulses = Odometry::getTotalPulseCount();

    while (Odometry::getDistanceMoved() < 100.0f && (Hal::millis() - tStart < 8000UL)) {
#ifdef ARDUINO
        uint32_t now = Hal::millis();
        if (now - lastStepMs >= 20) {
            lastStepMs = now;
            if (stepCadence(now, lastStepMs, lastMotionMs, lastPulses)) {
                break;
            }
        }
#else
        if (stepCadence(0, lastStepMs, lastMotionMs, lastPulses)) {
            break;
        }
#endif
    }
    Motors::stopMotors();
    long pL = Odometry::getPulsaKiri();
    long pR = Odometry::getPulsaKanan();
    float dist = Odometry::getDistanceMoved();

    if (response != NULL && responseSize > 0) {
        char distText[FloatText::BUFFER_SIZE];
        snprintf(response, responseSize, "!U1:DONE:%ld:%ld:%s", pL, pR,
                 FloatText::format(distText, sizeof(distText), dist, 2));
    }
    return true;
}

bool CalibrationService::handleStepU2(const char* args, char* response, size_t responseSize) {
    float targetAngle = 90.0f;
    if (args != NULL && args[0] == ':') {
        const char* cursor = args + 1;
        FloatText::parseFloatField(cursor, '\0', targetAngle);  // keeps 90 deg if unparseable
    }
    Odometry::resetPose(0.0f, 0.0f, 0.0f);
    Gyroscope::resetStats();

    uint32_t tStart = Hal::millis();
    uint32_t lastStepMs = tStart;
    uint32_t lastMotionMs = tStart;
    long lastPulses = Odometry::getTotalPulseCount();

    while (Hal::millis() - tStart < 5000UL) {
        float currentTheta = Odometry::getTheta();
        int pwmL = 0, pwmR = 0;
        if (MotionController::rotateTowards(currentTheta, targetAngle, pwmL, pwmR)) {
            break;
        }
        Motors::setMotor(pwmL, pwmR);

#ifdef ARDUINO
        uint32_t now = Hal::millis();
        if (now - lastStepMs >= 20) {
            lastStepMs = now;
            if (stepCadence(now, lastStepMs, lastMotionMs, lastPulses)) {
                break;
            }
        }
#else
        if (stepCadence(0, lastStepMs, lastMotionMs, lastPulses)) {
            break;
        }
#endif
    }
    float thetaStop = Odometry::getTheta();

    Motors::stopMotors();

    // Keep integrating the gyro while the robot coasts to a halt, so the reply
    // separates rotation after the stop (momentum) from a gyro that under-reads
    uint32_t tStop = Hal::millis();
    lastStepMs = tStop;
    while (Hal::millis() - tStop < U2_SETTLE_MS) {
#ifdef ARDUINO
        uint32_t now = Hal::millis();
        if (now - lastStepMs >= 20) {
            lastStepMs = now;
            (void)stepCadence(now, lastStepMs, lastMotionMs, lastPulses);
        }
#else
        (void)stepCadence(0, lastStepMs, lastMotionMs, lastPulses);
#endif
    }
    float thetaSettled = Odometry::getTheta();

    if (response != NULL && responseSize > 0) {
        char stopText[FloatText::BUFFER_SIZE];
        char settledText[FloatText::BUFFER_SIZE];
        char peakText[FloatText::BUFFER_SIZE];
        snprintf(response, responseSize, "!U2:DONE:%s:%s:%s:%u",
                 FloatText::format(stopText, sizeof(stopText), thetaStop, 2),
                 FloatText::format(settledText, sizeof(settledText), thetaSettled, 2),
                 FloatText::format(peakText, sizeof(peakText), Gyroscope::getPeakRateDps(), 1),
                 (unsigned)Gyroscope::getSaturatedSamples());
    }
    return true;
}

bool CalibrationService::handleStepU3(char* response, size_t responseSize) {
    Odometry::resetPose(0.0f, 0.0f, 0.0f);
    Odometry::resetPulses();

    float maxErr = 0.0f;
    uint32_t tStart = Hal::millis();
    uint32_t lastStepMs = tStart;
    uint32_t lastMotionMs = tStart;
    long lastPulses = Odometry::getTotalPulseCount();

    while (Odometry::getDistanceMoved() < 150.0f && (Hal::millis() - tStart < 12000UL)) {
        Pose pose = Odometry::getPose();
        float th = pose.theta;
        if (fabsf(th) > maxErr) maxErr = fabsf(th);

        MotionCommand cmd = MotionController::driveTowards(
            pose.x, pose.y, pose.theta,
            150.0f, 0.0f,
            false, false,
            TOL_WP_CM
        );
        Motors::setMotor(cmd.pwmL, cmd.pwmR);

#ifdef ARDUINO
        uint32_t now = Hal::millis();
        if (now - lastStepMs >= 20) {
            lastStepMs = now;
            if (stepCadence(now, lastStepMs, lastMotionMs, lastPulses)) {
                break;
            }
        }
#else
        if (stepCadence(0, lastStepMs, lastMotionMs, lastPulses)) {
            break;
        }
#endif
    }
    long pL = Odometry::getPulsaKiri();
    long pR = Odometry::getPulsaKanan();
    float thetaStop = Odometry::getTheta();

    // Hold the heading while the robot coasts to a stop: the wheels do not coast evenly
    // (the robot yawed ~20 deg right after the motors were cut), so keep steering back to
    // 0 deg with the coast-predicting pivot for the whole settle window
    uint32_t tStop = Hal::millis();
    lastStepMs = tStop;
    while (Hal::millis() - tStop < U2_SETTLE_MS) {
        int pwmL = 0, pwmR = 0;
        if (MotionController::rotateTowards(Odometry::getTheta(), 0.0f, pwmL, pwmR)) {
            Motors::stopMotors();
        } else {
            Motors::setMotor(pwmL, pwmR);
        }
#ifdef ARDUINO
        uint32_t now = Hal::millis();
        if (now - lastStepMs >= 20) {
            lastStepMs = now;
            (void)stepCadence(now, lastStepMs, lastMotionMs, lastPulses);
        }
#else
        (void)stepCadence(0, lastStepMs, lastMotionMs, lastPulses);
#endif
    }
    Motors::stopMotors();
    float thetaSettled = Odometry::getTheta();

    if (response != NULL && responseSize > 0) {
        char errText[FloatText::BUFFER_SIZE];
        char stopText[FloatText::BUFFER_SIZE];
        char settledText[FloatText::BUFFER_SIZE];
        snprintf(response, responseSize, "!U3:DONE:%ld:%ld:%s:%s:%s", pL, pR,
                 FloatText::format(errText, sizeof(errText), maxErr, 2),
                 FloatText::format(stopText, sizeof(stopText), thetaStop, 2),
                 FloatText::format(settledText, sizeof(settledText), thetaSettled, 2));
    }
    return true;
}

bool CalibrationService::handleStepU4(char* response, size_t responseSize) {
    UltrasonicSonar::update();
    float dist = UltrasonicSonar::getDistance();
    if (response != NULL && responseSize > 0) {
        char distText[FloatText::BUFFER_SIZE];
        snprintf(response, responseSize, "!U4:DONE:%s",
                 FloatText::format(distText, sizeof(distText), dist, 2));
    }
    return true;
}

bool CalibrationService::handleCalibRead(char* response, size_t responseSize) {
    if (response != NULL && responseSize > 0) {
        char diamText[FloatText::BUFFER_SIZE];
        char trimLText[FloatText::BUFFER_SIZE];
        char trimRText[FloatText::BUFFER_SIZE];
        char biasText[FloatText::BUFFER_SIZE];
        snprintf(response, responseSize, "!CALIB:DATA:%s:%s:%s:%s:%d:%d:%d",
                 FloatText::format(diamText, sizeof(diamText), activeProfile.getDiameterRodaMm(), 2),
                 FloatText::format(trimLText, sizeof(trimLText), activeProfile.getTrimMotorKiri(), 3),
                 FloatText::format(trimRText, sizeof(trimRText), activeProfile.getTrimMotorKanan(), 3),
                 FloatText::format(biasText, sizeof(biasText), activeProfile.getGyroBiasZ(), 3),
                 activeProfile.getInvertMotorKiri(),
                 activeProfile.getInvertMotorKanan(),
                 activeProfile.getGyroSign());
    }
    return true;
}

bool CalibrationService::handleCalibWrite(const char* args, char* response, size_t responseSize) {
    float diam = 0.0f, trimL = 0.0f, trimR = 0.0f, biasZ = 0.0f;
    long invL = 1, invR = 1;
    long gyroSign = activeProfile.getGyroSign(); // kept when an older host sends 6 fields
    const char* cursor = args;

    bool parsed = FloatText::parseFloatField(cursor, ':', diam) &&
                  FloatText::parseFloatField(cursor, ':', trimL) &&
                  FloatText::parseFloatField(cursor, ':', trimR) &&
                  FloatText::parseFloatField(cursor, ':', biasZ) &&
                  FloatText::parseLongField(cursor, ':', invL);
    if (parsed) {
        const char* invRStart = cursor;
        if (!FloatText::parseLongField(cursor, '\0', invR)) {
            cursor = invRStart;
            parsed = FloatText::parseLongField(cursor, ':', invR) &&
                     FloatText::parseLongField(cursor, '\0', gyroSign);
        }
    }

    if (parsed) {
        CalibrationProfile candidate;
        candidate.setDiameterRodaMm(diam);
        candidate.setTrimMotorKiri(trimL);
        candidate.setTrimMotorKanan(trimR);
        candidate.setGyroBiasZ(biasZ);
        candidate.setInvertMotorKiri((int8_t)invL);
        candidate.setInvertMotorKanan((int8_t)invR);
        candidate.setGyroSign((gyroSign == 1 || gyroSign == -1) ? (int8_t)gyroSign : (int8_t)0);

        if (candidate.isValid()) {
            activeProfile = candidate;
            activeProfile.save();
            Motors::setInversion(activeProfile.getInvertMotorKiri(), activeProfile.getInvertMotorKanan());
            Motors::setTrim(activeProfile.getTrimMotorKiri(), activeProfile.getTrimMotorKanan());
            Odometry::setWheelDiameterMm(activeProfile.getDiameterRodaMm());
            Gyroscope::setSign(activeProfile.getGyroSign());

            if (response != NULL && responseSize > 0) {
                snprintf(response, responseSize, "!OK");
            }
            return true;
        } else {
            if (response != NULL && responseSize > 0) {
                snprintf(response, responseSize, "!ERR:INVALID");
            }
            return true;
        }
    } else {
        if (response != NULL && responseSize > 0) {
            snprintf(response, responseSize, "!ERR:PARAM");
        }
        return true;
    }
}

bool CalibrationService::handleCalibReset(char* response, size_t responseSize) {
    activeProfile.clearEeprom();
    activeProfile.resetToDefaults();
    Motors::setInversion(1, 1);
    Motors::setTrim(TRIM_MOTOR_KIRI, TRIM_MOTOR_KANAN);
    Odometry::setWheelDiameterMm(DIAMETER_RODA_MM);
    Gyroscope::setSign(activeProfile.getGyroSign());

    if (response != NULL && responseSize > 0) {
        snprintf(response, responseSize, "!RESET:OK");
    }
    return true;
}

bool CalibrationService::handleTripRead(char* response, size_t responseSize) {
    long pulsesLeft = 0, pulsesRight = 0;
    if (response != NULL && responseSize > 0) {
        if (TripRecorder::readSaved(pulsesLeft, pulsesRight)) {
            snprintf(response, responseSize, "!TRIP:%ld:%ld", pulsesLeft, pulsesRight);
        } else {
            snprintf(response, responseSize, "!TRIP:NONE");
        }
    }
    return true;
}

bool CalibrationService::executeCommand(const char* cmd, char* response, size_t responseSize) {
    if (cmd == NULL || cmd[0] != '!') {
        if (response != NULL && responseSize > 0) {
            snprintf(response, responseSize, "!ERR:MALFORMED");
        }
        return true;
    }

    if (strcmp(cmd, "!PING") == 0) {
        return handlePing(response, responseSize);
    }
    if (strcmp(cmd, "!DIAG:ALL") == 0) {
        return handleDiagAll(response, responseSize);
    }
    if (strncmp(cmd, "!DIAG:MOTOR:", 12) == 0) {
        return handleDiagMotor(cmd + 12, response, responseSize);
    }
    if (strncmp(cmd, "!DIAG:BEEP", 10) == 0) {
        return handleDiagBeep(cmd + 10, response, responseSize);
    }
    if (strcmp(cmd, "!STEP:U1") == 0) {
        return handleStepU1(response, responseSize);
    }
    if (strncmp(cmd, "!STEP:U2", 8) == 0) {
        return handleStepU2(cmd + 8, response, responseSize);
    }
    if (strcmp(cmd, "!STEP:U3") == 0) {
        return handleStepU3(response, responseSize);
    }
    if (strcmp(cmd, "!STEP:U4") == 0) {
        return handleStepU4(response, responseSize);
    }
    if (strcmp(cmd, "!CALIB:READ") == 0) {
        return handleCalibRead(response, responseSize);
    }
    if (strncmp(cmd, "!CALIB:WRITE:", 13) == 0) {
        return handleCalibWrite(cmd + 13, response, responseSize);
    }
    if (strcmp(cmd, "!CALIB:RESET") == 0) {
        return handleCalibReset(response, responseSize);
    }
    if (strcmp(cmd, "!VER") == 0) {
        snprintf(response, responseSize, "!VER:%04X", (unsigned)getConfigFingerprint());
        return true;
    }
    if (strcmp_P(cmd, PSTR("!LOG:READ")) == 0) {
        FlightRecorder::printLog(response, responseSize);
        return true;
    }
    if (strcmp_P(cmd, PSTR("!LOG:CLEAR")) == 0) {
        FlightRecorder::startRun(Hal::millis());
        snprintf(response, responseSize, "!OK");
        return true;
    }
    if (strcmp(cmd, "!TRIP:READ") == 0) {
        return handleTripRead(response, responseSize);
    }

    if (response != NULL && responseSize > 0) {
        snprintf(response, responseSize, "!ERR:UNKNOWN");
    }
    return true;
}
