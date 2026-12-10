#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include "test_common.h"
#include "../firmware/RobotNavigasiOtonom/UntetheredTest.h"

// Advance the mock clock in 20 ms control ticks, running the FSM each tick like loop().
static void runTicks(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += PERIODE_ODOMETRI_MS) {
        Hal::advanceTimeMs(PERIODE_ODOMETRI_MS);
        NavigationFSM::update();
    }
}

// Touch the D12 jumper to GND for 200 ms, then take it away.
static void tapStart() {
    Hal::setMockPin(PIN_BUTTON_START, LOW);
    runTicks(200);
    Hal::setMockPin(PIN_BUTTON_START, HIGH);
}

// Power-on with the D12 jumper already on GND: the robot enters the untethered test mode.
static void bootArmed() {
    resetAllMocks();
    Hal::setMockPin(PIN_BUTTON_START, LOW);
    UntetheredTest::init();
}

static void bootNormal() {
    resetAllMocks();
    Hal::setMockPin(PIN_BUTTON_START, HIGH);
    UntetheredTest::init();
}

int main() {
    std::cout << "[TDD] Running test_untethered_test..." << std::endl;

    // Test 1: a normal power-on keeps D12 as the navigation START button
    {
        bootNormal();
        assert(!UntetheredTest::isArmed());
        Hal::setMockPin(PIN_BUTTON_START, LOW);
        runTicks(40);
        assert(NavigationFSM::getState() == STATE_KALIBRASI);
        std::cout << "  ✓ Test 1: Normal power-on keeps D12 = START navigation." << std::endl;
    }

    // Test 2: D12 held at power-on arms the mode, beeps 3 times, and waits for the jumper to come off
    {
        bootArmed();
        UntetheredTest::clearLog();
        assert(UntetheredTest::isArmed());
        runTicks(3000);  // jumper still on GND: no test may start
        assert(Hal::getMockBuzzerStartCount() == 3);  // counted since resetMock(), first beep starts in init()
        assert(NavigationFSM::getState() == STATE_IDLE);
        assert(UntetheredTest::getRunCount() == 0);
        assert(!Hal::isMockBuzzerOn());
        std::cout << "  ✓ Test 2: D12 held at power-on arms the mode (3 beeps), never navigates." << std::endl;
    }

    // Test 3: first tap runs U2 after measuring the gyro bias, and logs the reply to EEPROM
    {
        bootArmed();
        UntetheredTest::clearLog();
        Hal::setMockPin(PIN_BUTTON_START, HIGH);
        runTicks(2500);  // mode announcement finishes, jumper released

        Gyroscope::setMockZRate(1.5f);  // a resting MPU drifts: the bias must be measured, not assumed 0
        uint32_t beepsBefore = Hal::getMockBuzzerStartCount();
        tapStart();
        runTicks(SOLO_HANDS_OFF_MS + 400);  // hands off, then 1 announce beep = U2
        assert(Hal::getMockBuzzerStartCount() - beepsBefore == 1);
        assert(UntetheredTest::getRunCount() == 0);  // still measuring bias
        runTicks(SOLO_BIAS_MS + 200);
        assert(UntetheredTest::getRunCount() == 1);
        assert(std::fabs(Gyroscope::getBias() - 1.5f) < 0.01f);
        assert(NavigationFSM::getState() == STATE_IDLE);

        char text[SOLO_SLOT_SIZE];
        assert(UntetheredTest::readEntry(1, text, sizeof(text)));
        assert(strncmp(text, "U2:DONE:", 8) == 0);
        std::cout << "  ✓ Test 3: First tap measures gyro bias, runs U2, logs '" << text << "'." << std::endl;

        // Test 4: the next tap runs U3, announced with 2 beeps
        runTicks(1500);  // done beep finishes
        Gyroscope::setMockZRate(0.0f);
        beepsBefore = Hal::getMockBuzzerStartCount();
        tapStart();
        runTicks(SOLO_HANDS_OFF_MS + 800);
        assert(Hal::getMockBuzzerStartCount() - beepsBefore == 2);
        runTicks(SOLO_BIAS_MS + 200);
        assert(UntetheredTest::getRunCount() == 2);
        assert(UntetheredTest::readEntry(2, text, sizeof(text)));
        assert(strncmp(text, "U3:DONE:", 8) == 0);
        std::cout << "  ✓ Test 4: Second tap runs U3 (2 beeps), logs '" << text << "'." << std::endl;

        // Test 5: a third tap goes back to U2
        runTicks(1500);
        tapStart();
        runTicks(SOLO_HANDS_OFF_MS + 400 + SOLO_BIAS_MS + 200);
        assert(UntetheredTest::getRunCount() == 3);
        assert(UntetheredTest::readEntry(3, text, sizeof(text)));
        assert(strncmp(text, "U2:DONE:", 8) == 0);
        std::cout << "  ✓ Test 5: Taps alternate U2 -> U3 -> U2." << std::endl;
    }

    // Test 6: the log survives a power cycle and is read back with !SOLO:READ
    {
        bootArmed();
        UntetheredTest::clearLog();
        UntetheredTest::record("!U2:DONE:85.95:98.44:210.2:0");
        UntetheredTest::record("!U3:DONE:150:148:3.21");
        // Power cycle: RAM state restarts (resetMock() would also wipe the mock EEPROM, so skip it)
        Hal::setMockPin(PIN_BUTTON_START, HIGH);
        CalibrationService::init();
        UntetheredTest::init();
        assert(!UntetheredTest::isArmed());
        Hal::clearMockSerialOutput();
        char response[96];
        assert(CalibrationService::executeCommand("!SOLO:READ", response, sizeof(response)));
        assert(strcmp(response, "!SOLO:END:2") == 0);
        const char* out = Hal::getMockSerialOutput();
        assert(strstr(out, "!SOLO:1:U2:DONE:85.95:98.44:210.2:0") != NULL);
        assert(strstr(out, "!SOLO:2:U3:DONE:150:148:3.21") != NULL);
        assert(strstr(out, "!SOLO:1:") < strstr(out, "!SOLO:2:"));

        assert(CalibrationService::executeCommand("!SOLO:CLEAR", response, sizeof(response)));
        assert(strcmp(response, "!OK") == 0);
        assert(CalibrationService::executeCommand("!SOLO:READ", response, sizeof(response)));
        assert(strcmp(response, "!SOLO:END:0") == 0);
        std::cout << "  ✓ Test 6: !SOLO:READ lists the log oldest first; !SOLO:CLEAR empties it." << std::endl;
    }

    // Test 7: the ring keeps only the newest SOLO_LOG_SLOTS runs, numbered from the first run
    {
        bootNormal();
        UntetheredTest::clearLog();
        char line[24];
        for (int i = 1; i <= SOLO_LOG_SLOTS + 3; ++i) {
            snprintf(line, sizeof(line), "!U2:DONE:%d", i);
            UntetheredTest::record(line);
        }
        assert(UntetheredTest::getRunCount() == SOLO_LOG_SLOTS + 3);
        char text[SOLO_SLOT_SIZE];
        assert(!UntetheredTest::readEntry(3, text, sizeof(text)));  // overwritten
        assert(UntetheredTest::readEntry(4, text, sizeof(text)));
        assert(strcmp(text, "U2:DONE:4") == 0);
        Hal::clearMockSerialOutput();
        char response[96];
        CalibrationService::executeCommand("!SOLO:READ", response, sizeof(response));
        const char* out = Hal::getMockSerialOutput();
        assert(strstr(out, "!SOLO:3:") == NULL);
        assert(strstr(out, "!SOLO:4:U2:DONE:4") != NULL);
        assert(strstr(out, "!SOLO:11:U2:DONE:11") != NULL);

        // A reply longer than a slot is truncated, never written past it
        UntetheredTest::clearLog();
        UntetheredTest::record("!U2:DONE:1234567890123456789012345678901234567890123456789");
        assert(UntetheredTest::readEntry(1, text, sizeof(text)));
        assert(strlen(text) == SOLO_SLOT_SIZE - 1);
        std::cout << "  ✓ Test 7: Ring buffer keeps the newest " << SOLO_LOG_SLOTS
                  << " runs and truncates long replies." << std::endl;
    }

    std::cout << "[TDD] ALL test_untethered_test passed successfully!" << std::endl;
    return 0;
}
