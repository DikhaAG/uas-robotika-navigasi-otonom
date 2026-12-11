#include <cassert>
#include <cstring>
#include <iostream>
#include "test_common.h"
#include "../firmware/RobotNavigasiOtonom/FlightRecorder.h"

static Pose poseAt(float x, float y, float theta) {
    Pose p;
    p.x = x;
    p.y = y;
    p.theta = theta;
    return p;
}

// Drain the RAM queue into EEPROM the way the control loop does, one tick at a time.
static void drainTicks(int ticks) {
    for (int i = 0; i < ticks; ++i) {
        FlightRecorder::update();
    }
}

static int countOccurrences(const char* haystack, const char* needle) {
    int n = 0;
    for (const char* p = strstr(haystack, needle); p != NULL; p = strstr(p + 1, needle)) {
        ++n;
    }
    return n;
}

int main() {
    std::cout << "[TDD] Running test_flight_recorder..." << std::endl;

    // Test 1: records reach EEPROM gradually (a few bytes per tick) and read back as CSV rows
    {
        resetAllMocks();
        FlightRecorder::startRun(0);
        FlightRecorder::record(1230, STATE_MAJU, poseAt(150.25f, -0.4f, 1.5f), 45.6f, false, true, 1, FAILSAFE_NONE);
        FlightRecorder::record(1750, STATE_ORIENTASI, poseAt(180.0f, 0.0f, 12.0f), 300.0f, true, false, 1, FAILSAFE_NONE);
        assert(FlightRecorder::getCount() == 0);         // still queued in RAM
        FlightRecorder::update();
        assert(FlightRecorder::getCount() == 0);         // one record needs several ticks
        drainTicks(20);
        assert(FlightRecorder::getCount() == 2);

        Hal::clearMockSerialOutput();
        char response[64];
        assert(CalibrationService::executeCommand("!LOG:READ", response, sizeof(response)));
        assert(strcmp(response, "!LOG:END:2:0") == 0);
        const char* out = Hal::getMockSerialOutput();
        assert(strstr(out, "t_ms,state,x,y,theta,jarak,iWp,irL,irR,failsafe") != NULL);
        assert(strstr(out, "1230,MAJU,150.3,-0.4,1.5,45,1,0,1,0") != NULL);
        assert(strstr(out, "1750,ORIENTASI,180.0,0.0,12.0,255,1,1,0,0") != NULL);  // sonar clamps at 255
        assert(strstr(out, "1230,MAJU") < strstr(out, "1750,ORIENTASI"));
        std::cout << "  ✓ Test 1: Records drain to EEPROM a few bytes per tick and read back as CSV." << std::endl;

        // Test 2: the log survives a power cycle (init keeps it); a new START empties it
        FlightRecorder::init();
        assert(FlightRecorder::getCount() == 2);
        FlightRecorder::startRun(5000);
        assert(FlightRecorder::getCount() == 0);
        std::cout << "  ✓ Test 2: Log survives power-off; START begins a fresh run." << std::endl;
    }

    // Test 3: the ring keeps the newest FR_SLOTS records, oldest first
    {
        resetAllMocks();
        FlightRecorder::startRun(0);
        for (int i = 0; i < FR_SLOTS + 7; ++i) {
            FlightRecorder::record((uint32_t)(i * 100), STATE_MAJU, poseAt((float)i, 0.0f, 0.0f), 100.0f, false, false, 0, FAILSAFE_NONE);
            drainTicks(10);
        }
        assert(FlightRecorder::getCount() == FR_SLOTS);
        Hal::clearMockSerialOutput();
        char response[64];
        CalibrationService::executeCommand("!LOG:READ", response, sizeof(response));
        const char* out = Hal::getMockSerialOutput();
        assert(strstr(out, "\n600,MAJU,6.0,") == NULL);       // record 6 was overwritten
        assert(strstr(out, "\n700,MAJU,7.0,") != NULL);       // oldest kept
        assert(strstr(out, "5600,MAJU,56.0,") != NULL);       // newest
        assert(strstr(out, "700,MAJU") < strstr(out, "5600,MAJU"));
        assert(countOccurrences(out, ",MAJU,") == FR_SLOTS);
        std::cout << "  ✓ Test 3: Ring keeps the newest " << FR_SLOTS << " records, oldest first." << std::endl;
    }

    // Test 4: a burst larger than the RAM queue drops records and says how many
    {
        resetAllMocks();
        FlightRecorder::startRun(0);
        for (int i = 0; i < FR_QUEUE + 3; ++i) {
            FlightRecorder::record((uint32_t)(i * 10), STATE_ORIENTASI, poseAt(0.0f, 0.0f, 0.0f), 50.0f, false, false, 0, FAILSAFE_NONE);
        }
        drainTicks(100);
        assert(FlightRecorder::getCount() == FR_QUEUE);
        assert(FlightRecorder::getDropped() == 3);
        char response[64];
        CalibrationService::executeCommand("!LOG:READ", response, sizeof(response));
        char expected[32];
        snprintf(expected, sizeof(expected), "!LOG:END:%d:3", FR_QUEUE);
        assert(strcmp(response, expected) == 0);
        std::cout << "  ✓ Test 4: Queue overflow drops records and reports the count." << std::endl;
    }

    // Test 5: the navigation FSM records every state change plus a sample every FR_SAMPLE_MS
    {
        resetAllMocks();
        NavigationFSM::triggerStart();                         // -> KALIBRASI, starts a fresh run
        for (int i = 0; i < 110; ++i) {                        // 2.2 s: KALIBRASI -> ORIENTASI -> MAJU
            Hal::advanceTimeMs(20);
            NavigationFSM::update();
        }
        for (int i = 0; i < 50; ++i) {                         // 1 s of MAJU
            Hal::advanceTimeMs(20);
            NavigationFSM::update();
        }
        // (no physics here: the stall failsafe may end MAJU after 1 s, which is fine)
        Hal::clearMockSerialOutput();
        char response[64];
        CalibrationService::executeCommand("!LOG:READ", response, sizeof(response));
        const char* out = Hal::getMockSerialOutput();
        assert(strstr(out, ",KALIBRASI,") != NULL);
        assert(strstr(out, ",ORIENTASI,") != NULL);
        assert(countOccurrences(out, ",MAJU,") >= 2);          // the transition + periodic samples
        assert(strstr(out, ",KALIBRASI,") < strstr(out, ",MAJU,"));
        std::cout << "  ✓ Test 5: FSM logs state changes and periodic samples." << std::endl;
    }

    // Test 6: GAGAL is recorded with its failsafe reason
    {
        resetAllMocks();
        NavigationFSM::triggerStart();
        Hal::advanceTimeMs(2100);
        NavigationFSM::update();                               // ORIENTASI
        Hal::advanceTimeMs(TIMEOUT_GLOBAL_MS + 100);           // past the 90 s budget
        NavigationFSM::update();
        assert(NavigationFSM::getState() == STATE_GAGAL);
        Hal::clearMockSerialOutput();
        char response[64];
        CalibrationService::executeCommand("!LOG:READ", response, sizeof(response));
        char gagalRow[24];
        snprintf(gagalRow, sizeof(gagalRow), ",%d\r\n", (int)FAILSAFE_TIMEOUT);
        const char* gagal = strstr(Hal::getMockSerialOutput(), ",GAGAL,");
        assert(gagal != NULL);
        assert(strstr(gagal, gagalRow) != NULL);
        std::cout << "  ✓ Test 6: GAGAL row carries the failsafe reason." << std::endl;
    }

    std::cout << "[TDD] ALL test_flight_recorder passed successfully!" << std::endl;
    return 0;
}
