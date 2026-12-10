#ifndef UNTETHERED_TEST_H
#define UNTETHERED_TEST_H

#include <stddef.h>
#include <stdint.h>

// Untethered test mode (Mode Uji Mandiri): run the U2 and U3 calibration steps on
// battery power with no USB cable dragging on the robot.
//
// Power the robot on with the D12 jumper already touching GND: the robot beeps 3
// times and D12 stops meaning "start navigation" until the next power-off. Take the
// jumper off, then every touch of D12 runs one test, alternating U2 (turn 90 deg
// left, 1 beep) and U3 (drive 150 cm, 2 beeps). After a touch the robot waits
// SOLO_HANDS_OFF_MS for the hand to leave, beeps which test is next, measures the
// gyro bias for SOLO_BIAS_MS (LED solid: do not touch), runs the test, and gives
// one long beep. Each reply is printed on Serial (seen live over HC-05) and kept in
// an EEPROM ring of the last SOLO_LOG_SLOTS runs, read later with !SOLO:READ.
//
// The test runs are exactly the !STEP:U2:90 and !STEP:U3 protocol commands, so the
// replies read the same as over Serial.

#define SOLO_EEPROM_START_ADDR 128     // after TripRecorder's record at 64
#define SOLO_LOG_SLOTS         8
#define SOLO_SLOT_SIZE         40      // bytes per stored reply, NUL included
#define SOLO_DEBOUNCE_MS       60UL
#define SOLO_HANDS_OFF_MS      1000UL
#define SOLO_BIAS_MS           2000UL

class UntetheredTest {
public:
    // Call once in setup(), after NavigationFSM::init() set D12 to INPUT_PULLUP.
    static void init();
    static bool isArmed();
    // Call every control tick while the FSM is IDLE and the mode is armed.
    static void update(uint32_t nowMs);

    // EEPROM log. Runs are numbered from 1 since the last clearLog().
    static void record(const char* reply);
    static uint16_t getRunCount();
    // Stored reply of run n (without the leading '!'); false if n was never run or was overwritten.
    static bool readEntry(uint16_t n, char* text, size_t textSize);
    static void clearLog();
    // Prints one "!SOLO:<n>:<reply>" line per stored run, oldest first; response = "!SOLO:END:<count>".
    static void printLog(char* response, size_t responseSize);

private:
    enum Phase : uint8_t {
        PHASE_ANNOUNCE_MODE,
        PHASE_WAIT_RELEASE,
        PHASE_READY,
        PHASE_WAIT_TAP_RELEASE,
        PHASE_HANDS_OFF,
        PHASE_ANNOUNCE_TEST,
        PHASE_BIAS,
        PHASE_DONE_BEEP
    };

    static void enterPhase(Phase phase, uint32_t nowMs);
    static bool debounced(bool low, uint32_t nowMs);
    static void startBeeps(uint8_t count, uint16_t onMs, uint32_t nowMs);
    static bool updateBeeps(uint32_t nowMs);
    static void runTest();
    static void writeCount(uint16_t count);

    static bool armed;
    static Phase phase;
    static uint32_t phaseStartMs;
    static bool lastLow;
    static uint32_t lastChangeMs;
    static bool nextIsU3;
    static uint8_t beepsLeft;
    static uint16_t beepOnMs;
    static bool beepOn;
    static uint32_t beepToggleMs;
};

#endif // UNTETHERED_TEST_H
