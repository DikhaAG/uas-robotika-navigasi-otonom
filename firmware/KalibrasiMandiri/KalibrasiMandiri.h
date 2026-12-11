#ifndef KALIBRASI_MANDIRI_H
#define KALIBRASI_MANDIRI_H

#include <stddef.h>
#include <stdint.h>

// Untethered calibration runner shared by the Kalibrasi_U1/U2/U3/U4 sketches.
//
// Each sketch runs one calibration step with no USB cable dragging on the robot:
// switch the robot on (2 beeps = ready, LED blinks fast), touch the D12 jumper to
// GND and take it away. The robot waits KM_HANDS_OFF_MS for the hand to leave,
// measures the gyro bias for KM_BIAS_MS (LED solid: do not touch), runs the step
// (exactly the !STEP:... protocol command, so the reply reads the same as over
// Serial), then gives one long beep. Every touch runs the step again.
//
// Replies are printed on Serial (live over HC-05) and kept in an EEPROM ring of the
// last KM_LOG_SLOTS runs, shared by all three sketches. The log is printed at every
// start-up, so plugging in USB and opening the Serial Monitor (which resets the Uno)
// shows it; !SOLO:READ prints it again and !SOLO:CLEAR empties it. Other protocol
// commands (!CALIB:READ, !CALIB:WRITE, ...) work too, using the main firmware's
// EEPROM calibration profile, so trims can be corrected without re-uploading.
//
// The sketches compile the main firmware modules copied next to them by
// `make kalibrasi` (Arduino cannot include files from outside a sketch folder).

#define KM_EEPROM_START_ADDR 128     // after the main firmware's CalibrationProfile (0) and trip (64)
#define KM_LOG_SLOTS         8
#define KM_SLOT_SIZE         40      // bytes per stored reply, NUL included
#define KM_DEBOUNCE_MS       60UL
#define KM_HANDS_OFF_MS      1000UL
#define KM_BIAS_MS           2000UL

class KalibrasiMandiri {
public:
    // Sketch setup(): brings up the hardware, then start(). name is shown in the banner
    // (e.g. "U2"); command is the protocol step to run on each D12 touch (e.g. "!STEP:U2:90").
    static void begin(const char* name, const char* command);
    // Everything begin() does after the hardware is up (the desktop tests call it directly).
    static void start(const char* name, const char* command);
    // Sketch loop(): odometry, Serial commands and the D12 state machine every 20 ms.
    static void loop();

    // EEPROM log. Runs are numbered from 1 since the last clearLog().
    static void record(const char* reply);
    static uint16_t getRunCount();
    // Stored reply of run n (without the leading '!'); false if n was never run or was overwritten.
    static bool readEntry(uint16_t n, char* text, size_t textSize);
    static void clearLog();
    // Prints one "!SOLO:<n>:<reply>" line per stored run, oldest first, then "!SOLO:END:<count>".
    static void printLog();

private:
    enum Phase : uint8_t {
        PHASE_WAIT_RELEASE,
        PHASE_READY,
        PHASE_WAIT_TAP_RELEASE,
        PHASE_HANDS_OFF,
        PHASE_BIAS,
        PHASE_DONE_BEEP
    };

    static void update(uint32_t nowMs);
    static void handleSerial();
    static void enterPhase(Phase phase, uint32_t nowMs);
    static bool debounced(bool low, uint32_t nowMs);
    static void startBeeps(uint8_t count, uint16_t onMs, uint32_t nowMs);
    static bool updateBeeps(uint32_t nowMs);
    static void runStep();
    static void writeCount(uint16_t count);

    static const char* stepCommand;
    static Phase phase;
    static uint32_t phaseStartMs;
    static uint32_t lastTickMs;
    static bool lastLow;
    static uint32_t lastChangeMs;
    static uint8_t beepsLeft;
    static uint16_t beepOnMs;
    static bool beepOn;
    static uint32_t beepToggleMs;
};

#endif // KALIBRASI_MANDIRI_H
