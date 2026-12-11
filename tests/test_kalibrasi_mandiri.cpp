#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include "test_common.h"
#include "../firmware/KalibrasiMandiri/KalibrasiMandiri.h"

// Advance the mock clock in 20 ms ticks, running the sketch loop() each tick.
static void runTicks(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += PERIODE_ODOMETRI_MS) {
        Hal::advanceTimeMs(PERIODE_ODOMETRI_MS);
        KalibrasiMandiri::loop();
    }
}

// Touch the D12 jumper to GND for 200 ms, then take it away.
static void tapStart() {
    Hal::setMockPin(PIN_BUTTON_START, LOW);
    runTicks(200);
    Hal::setMockPin(PIN_BUTTON_START, HIGH);
}

// Sketch power-on with the jumper off D12 (resetAllMocks() wipes the mock EEPROM).
static void powerOn(const char* name, const char* command) {
    resetAllMocks();
    Hal::setMockPin(PIN_BUTTON_START, HIGH);
    KalibrasiMandiri::start(name, command);
}

int main() {
    std::cout << "[TDD] Running test_kalibrasi_mandiri..." << std::endl;

    // Test 1: power-on announces the sketch, beeps twice, and waits for D12 without moving
    {
        powerOn("U2", "!STEP:U2:90");
        runTicks(3000);
        assert(Hal::getMockBuzzerStartCount() == 2);
        assert(!Hal::isMockBuzzerOn());
        assert(KalibrasiMandiri::getRunCount() == 0);
        assert(strstr(Hal::getMockSerialOutput(), "KALIBRASI U2") != NULL);
        // The banner shows the same configuration code as the race firmware's !VER
        char code[32];
        snprintf(code, sizeof(code), "KODE KONFIGURASI: %04X", (unsigned)CalibrationService::getConfigFingerprint());
        assert(strstr(Hal::getMockSerialOutput(), code) != NULL);
        std::cout << "  ✓ Test 1: Power-on beeps twice and idles until D12 is touched." << std::endl;
    }

    // Test 2: a D12 tap waits for the hand, measures the gyro bias, runs the sketch's step and logs it
    {
        powerOn("U2", "!STEP:U2:90");
        runTicks(1000);
        Gyroscope::setMockZRate(1.5f);  // a resting MPU drifts: the bias must be measured, not assumed 0
        tapStart();
        runTicks(KM_HANDS_OFF_MS + 200);
        assert(KalibrasiMandiri::getRunCount() == 0);  // hand-off pause, then bias: not moved yet
        assert(Hal::getPwm(PIN_ENA) == 0 && Hal::getPwm(PIN_ENB) == 0);
        runTicks(KM_BIAS_MS + 200);
        assert(KalibrasiMandiri::getRunCount() == 1);
        assert(std::fabs(Gyroscope::getBias() - 1.5f) < 0.01f);

        char text[KM_SLOT_SIZE];
        assert(KalibrasiMandiri::readEntry(1, text, sizeof(text)));
        assert(strncmp(text, "U2:DONE:", 8) == 0);
        assert(strstr(Hal::getMockSerialOutput(), "!U2:DONE:") != NULL);  // live over HC-05/USB too

        // The same sketch repeats its step on every tap
        runTicks(1500);
        Gyroscope::setMockZRate(0.0f);
        tapStart();
        runTicks(KM_HANDS_OFF_MS + KM_BIAS_MS + 400);
        assert(KalibrasiMandiri::getRunCount() == 2);
        assert(KalibrasiMandiri::readEntry(2, text, sizeof(text)));
        assert(strncmp(text, "U2:DONE:", 8) == 0);
        std::cout << "  ✓ Test 2: Each D12 tap measures bias, runs !STEP:U2:90, logs '" << text << "'." << std::endl;
    }

    // Test 3: a jumper still on D12 at power-on must be lifted first, never starting a run by itself
    {
        resetAllMocks();
        Hal::setMockPin(PIN_BUTTON_START, LOW);
        KalibrasiMandiri::start("U1", "!STEP:U1");
        runTicks(KM_HANDS_OFF_MS + KM_BIAS_MS + 2000);
        assert(KalibrasiMandiri::getRunCount() == 0);
        Hal::setMockPin(PIN_BUTTON_START, HIGH);
        runTicks(500);
        tapStart();
        runTicks(KM_HANDS_OFF_MS + KM_BIAS_MS + 400);
        assert(KalibrasiMandiri::getRunCount() == 1);
        char text[KM_SLOT_SIZE];
        assert(KalibrasiMandiri::readEntry(1, text, sizeof(text)));
        assert(strncmp(text, "U1:DONE:", 8) == 0);
        std::cout << "  ✓ Test 3: Jumper left on D12 at power-on is ignored until lifted; U1 sketch runs U1." << std::endl;
    }

    // Test 3b: the U4 sketch reads the sonar on each tap and logs the distance
    {
        powerOn("U4", "!STEP:U4");
        runTicks(1000);
        UltrasonicSonar::setMockDistance(20.15f);
        tapStart();
        runTicks(KM_HANDS_OFF_MS + KM_BIAS_MS + 400);
        assert(KalibrasiMandiri::getRunCount() == 1);
        char text[KM_SLOT_SIZE];
        assert(KalibrasiMandiri::readEntry(1, text, sizeof(text)));
        assert(strcmp(text, "U4:DONE:20.15") == 0);
        std::cout << "  ✓ Test 3b: U4 sketch logs the sonar distance '" << text << "'." << std::endl;
    }

    // Test 4: the log survives a power cycle and is printed at start-up, oldest first
    {
        powerOn("U3", "!STEP:U3");
        KalibrasiMandiri::clearLog();
        KalibrasiMandiri::record("!U2:DONE:85.95:98.44:210.2:0");
        KalibrasiMandiri::record("!U3:DONE:150:148:3.21");
        Hal::clearMockSerialOutput();
        KalibrasiMandiri::start("U3", "!STEP:U3");  // power cycle: start() again without wiping EEPROM
        const char* out = Hal::getMockSerialOutput();
        assert(strstr(out, "!SOLO:1:U2:DONE:85.95:98.44:210.2:0") != NULL);
        assert(strstr(out, "!SOLO:2:U3:DONE:150:148:3.21") != NULL);
        assert(strstr(out, "!SOLO:1:") < strstr(out, "!SOLO:2:"));
        assert(strstr(out, "!SOLO:END:2") != NULL);
        std::cout << "  ✓ Test 4: Log survives power-off and is printed at start-up." << std::endl;
    }

    // Test 5: serial commands: !SOLO:READ, !SOLO:CLEAR, and the normal protocol (!CALIB:READ) still work
    {
        powerOn("U2", "!STEP:U2:90");
        KalibrasiMandiri::record("!U2:DONE:90.00:91.00:150.0:0");
        Hal::clearMockSerialOutput();
        Hal::injectMockSerial("!SOLO:READ\n");
        runTicks(40);
        assert(strstr(Hal::getMockSerialOutput(), "!SOLO:1:U2:DONE:90.00:91.00:150.0:0") != NULL);
        assert(strstr(Hal::getMockSerialOutput(), "!SOLO:END:1") != NULL);

        Hal::clearMockSerialOutput();
        Hal::injectMockSerial("!CALIB:READ\n");
        runTicks(40);
        assert(strstr(Hal::getMockSerialOutput(), "!CALIB:DATA:") != NULL);

        Hal::clearMockSerialOutput();
        Hal::injectMockSerial("!SOLO:CLEAR\n");
        runTicks(40);
        assert(strstr(Hal::getMockSerialOutput(), "!OK") != NULL);
        assert(KalibrasiMandiri::getRunCount() == 0);
        std::cout << "  ✓ Test 5: !SOLO:READ / !SOLO:CLEAR and !CALIB:* answer over Serial." << std::endl;
    }

    // Test 6: the ring keeps only the newest KM_LOG_SLOTS runs and truncates long replies
    {
        powerOn("U2", "!STEP:U2:90");
        KalibrasiMandiri::clearLog();
        char line[24];
        for (int i = 1; i <= KM_LOG_SLOTS + 3; ++i) {
            snprintf(line, sizeof(line), "!U2:DONE:%d", i);
            KalibrasiMandiri::record(line);
        }
        assert(KalibrasiMandiri::getRunCount() == KM_LOG_SLOTS + 3);
        char text[KM_SLOT_SIZE];
        assert(!KalibrasiMandiri::readEntry(3, text, sizeof(text)));
        assert(KalibrasiMandiri::readEntry(4, text, sizeof(text)));
        assert(strcmp(text, "U2:DONE:4") == 0);

        KalibrasiMandiri::clearLog();
        KalibrasiMandiri::record("!U2:DONE:1234567890123456789012345678901234567890123456789");
        assert(KalibrasiMandiri::readEntry(1, text, sizeof(text)));
        assert(strlen(text) == KM_SLOT_SIZE - 1);
        std::cout << "  ✓ Test 6: Ring keeps the newest " << KM_LOG_SLOTS << " runs and truncates long replies." << std::endl;
    }

    std::cout << "[TDD] ALL test_kalibrasi_mandiri passed successfully!" << std::endl;
    return 0;
}
