#include "KalibrasiMandiri.h"
#include "Config.h"
#include "Hal.h"
#include "Motors.h"
#include "Gyroscope.h"
#include "UltrasonicSonar.h"
#include "WallDetector.h"
#include "Odometry.h"
#include "AsciiProtocolDecoder.h"
#include "CalibrationService.h"
#include <stdio.h>
#include <string.h>

// Keep fixed banner text in flash on the Uno (2 KB SRAM); plain strings on the desktop mock
#ifdef ARDUINO
  #define KM_TEXT(s) F(s)
#else
  #define KM_TEXT(s) (s)
#endif

// EEPROM layout from KM_EEPROM_START_ADDR: magic, run count (uint16 little-endian),
// then KM_LOG_SLOTS slots of KM_SLOT_SIZE bytes. Run n lives in slot (n - 1) % SLOTS.
static const uint8_t KM_MAGIC = 0xA5;
static const uint16_t KM_SLOTS_ADDR = KM_EEPROM_START_ADDR + 3;
static const uint16_t KM_BEEP_SHORT_MS = 120;
static const uint16_t KM_BEEP_LONG_MS = 600;
static const uint16_t KM_BEEP_GAP_MS = 180;
static const uint32_t KM_READY_BLINK_MS = 100;

const char* KalibrasiMandiri::stepCommand = "";
KalibrasiMandiri::Phase KalibrasiMandiri::phase = KalibrasiMandiri::PHASE_WAIT_RELEASE;
uint32_t KalibrasiMandiri::phaseStartMs = 0;
uint32_t KalibrasiMandiri::lastTickMs = 0;
bool KalibrasiMandiri::lastLow = false;
uint32_t KalibrasiMandiri::lastChangeMs = 0;
uint8_t KalibrasiMandiri::beepsLeft = 0;
uint16_t KalibrasiMandiri::beepOnMs = 0;
bool KalibrasiMandiri::beepOn = false;
uint32_t KalibrasiMandiri::beepToggleMs = 0;

void KalibrasiMandiri::begin(const char* name, const char* command) {
    Hal::init();
    Hal::serialBegin(SERIAL_BAUD);
    Motors::init();
    Gyroscope::init();
    UltrasonicSonar::init();
    WallDetector::init();
    Odometry::init();
    start(name, command);
}

void KalibrasiMandiri::start(const char* name, const char* command) {
    // Same EEPROM calibration profile as the race firmware: trims, motor inversion, wheel diameter, gyro sign
    AsciiProtocolDecoder::init();
    CalibrationService::init();

    Hal::pinMode(PIN_BUTTON_START, INPUT_PULLUP);
    Hal::pinMode(PIN_LED, OUTPUT);
    Hal::pinMode(PIN_BUZZER, OUTPUT);
    Motors::stopMotors();

    stepCommand = command;
    uint32_t now = Hal::millis();
    lastTickMs = now;
    lastLow = (Hal::digitalRead(PIN_BUTTON_START) == LOW);
    lastChangeMs = now;
    beepsLeft = 0;
    beepOn = false;
    Hal::setBuzzer(false);
    // A jumper left on D12 at power-on must come off before a touch counts
    enterPhase(PHASE_WAIT_RELEASE, now);

    Hal::serialPrint(KM_TEXT("=== KALIBRASI "));
    Hal::serialPrint(name);
    Hal::serialPrintln(KM_TEXT(" TANPA KABEL ==="));
    // Must match the code the race firmware prints (and answers to !VER) after upload
    char code[5];
    snprintf(code, sizeof(code), "%04X", (unsigned)CalibrationService::getConfigFingerprint());
    Hal::serialPrint(KM_TEXT("KODE KONFIGURASI: "));
    Hal::serialPrintln(code);
    Hal::serialPrintln(KM_TEXT("Sentuhkan D12 ke GND lalu lepas & jauhkan tangan; LED nyala = jangan sentuh robot."));
    printLog();

    startBeeps(2, KM_BEEP_SHORT_MS, now);
}

void KalibrasiMandiri::loop() {
    uint32_t now = Hal::millis();
    if (now - lastTickMs < PERIODE_ODOMETRI_MS) {
        return;
    }
    float dt = (float)(now - lastTickMs) / 1000.0f;
    lastTickMs = now;

    Odometry::update(dt);
    handleSerial();
    update(now);
}

void KalibrasiMandiri::handleSerial() {
    while (Hal::serialAvailable()) {
        char c = Hal::serialRead();
        char frame[64];
        if (!AsciiProtocolDecoder::feedChar(c, frame, sizeof(frame))) {
            continue;
        }
        if (strcmp(frame, "!SOLO:READ") == 0) {
            printLog();
            continue;
        }
        if (strcmp(frame, "!SOLO:CLEAR") == 0) {
            clearLog();
            Hal::serialPrintln(KM_TEXT("!OK"));
            continue;
        }
        char response[96];
        response[0] = '\0';
        if (CalibrationService::executeCommand(frame, response, sizeof(response)) && response[0] != '\0') {
            Hal::serialPrintln(response);
        }
    }
}

void KalibrasiMandiri::enterPhase(Phase next, uint32_t nowMs) {
    phase = next;
    phaseStartMs = nowMs;
}

// True once D12 has held the requested level for KM_DEBOUNCE_MS.
bool KalibrasiMandiri::debounced(bool low, uint32_t nowMs) {
    bool isLow = (Hal::digitalRead(PIN_BUTTON_START) == LOW);
    if (isLow != lastLow) {
        lastLow = isLow;
        lastChangeMs = nowMs;
    }
    return isLow == low && nowMs - lastChangeMs >= KM_DEBOUNCE_MS;
}

void KalibrasiMandiri::startBeeps(uint8_t count, uint16_t onMs, uint32_t nowMs) {
    beepsLeft = count;
    beepOnMs = onMs;
    beepOn = true;
    beepToggleMs = nowMs;
    Hal::setBuzzer(true);
}

// Plays the queued beeps; returns true while any are still sounding or pending.
bool KalibrasiMandiri::updateBeeps(uint32_t nowMs) {
    if (beepsLeft == 0) {
        return false;
    }
    if (beepOn && nowMs - beepToggleMs >= beepOnMs) {
        beepOn = false;
        beepToggleMs = nowMs;
        Hal::setBuzzer(false);
        beepsLeft--;
    } else if (!beepOn && nowMs - beepToggleMs >= KM_BEEP_GAP_MS) {
        beepOn = true;
        beepToggleMs = nowMs;
        Hal::setBuzzer(true);
    }
    return beepsLeft > 0;
}

void KalibrasiMandiri::update(uint32_t nowMs) {
    bool beeping = updateBeeps(nowMs);

    switch (phase) {
        case PHASE_WAIT_RELEASE:
            Hal::digitalWrite(PIN_LED, HIGH);
            if (!beeping && debounced(false, nowMs)) {
                enterPhase(PHASE_READY, nowMs);
            }
            break;

        case PHASE_READY:
            // Fast blink = waiting for D12 (the race firmware blinks at 1 Hz)
            Hal::digitalWrite(PIN_LED, ((nowMs / KM_READY_BLINK_MS) % 2UL) ? HIGH : LOW);
            if (debounced(true, nowMs)) {
                enterPhase(PHASE_WAIT_TAP_RELEASE, nowMs);
            }
            break;

        case PHASE_WAIT_TAP_RELEASE:
            Hal::digitalWrite(PIN_LED, HIGH);
            if (debounced(false, nowMs)) {
                enterPhase(PHASE_HANDS_OFF, nowMs);
            }
            break;

        case PHASE_HANDS_OFF:
            Hal::digitalWrite(PIN_LED, LOW);
            if (nowMs - phaseStartMs >= KM_HANDS_OFF_MS) {
                Gyroscope::resetCalibration();
                enterPhase(PHASE_BIAS, nowMs);
            }
            break;

        case PHASE_BIAS:
            // Robot must stay still: average the resting gyro rate, as the race firmware's STATE_KALIBRASI does
            Hal::digitalWrite(PIN_LED, HIGH);
            Gyroscope::sampleCalibration();
            if (nowMs - phaseStartMs >= KM_BIAS_MS) {
                Gyroscope::finalizeCalibration();
                runStep();
                uint32_t after = Hal::millis();  // the step blocks for several seconds
                lastTickMs = after;
                startBeeps(1, KM_BEEP_LONG_MS, after);
                enterPhase(PHASE_DONE_BEEP, after);
            }
            break;

        case PHASE_DONE_BEEP:
            Hal::digitalWrite(PIN_LED, LOW);
            if (!beeping) {
                enterPhase(PHASE_WAIT_RELEASE, nowMs);
            }
            break;
    }
}

void KalibrasiMandiri::runStep() {
    char response[96];
    response[0] = '\0';
    CalibrationService::executeCommand(stepCommand, response, sizeof(response));
    Motors::stopMotors();
    Hal::serialPrintln(response);
    record(response);
}

void KalibrasiMandiri::writeCount(uint16_t count) {
    Hal::eepromUpdate(KM_EEPROM_START_ADDR, KM_MAGIC);
    Hal::eepromUpdate(KM_EEPROM_START_ADDR + 1, (uint8_t)(count & 0xFF));
    Hal::eepromUpdate(KM_EEPROM_START_ADDR + 2, (uint8_t)(count >> 8));
}

uint16_t KalibrasiMandiri::getRunCount() {
    if (Hal::eepromRead(KM_EEPROM_START_ADDR) != KM_MAGIC) {
        return 0;
    }
    return (uint16_t)(Hal::eepromRead(KM_EEPROM_START_ADDR + 1) |
                      ((uint16_t)Hal::eepromRead(KM_EEPROM_START_ADDR + 2) << 8));
}

void KalibrasiMandiri::clearLog() {
    writeCount(0);
}

void KalibrasiMandiri::record(const char* reply) {
    if (reply[0] == '!') {
        reply++;
    }
    uint16_t count = getRunCount();
    if (count == 0xFFFF) {
        return;  // practically unreachable; never wrap the run numbers
    }
    count++;
    uint16_t base = KM_SLOTS_ADDR + (uint16_t)(((count - 1) % KM_LOG_SLOTS) * KM_SLOT_SIZE);
    bool ended = false;
    for (uint8_t i = 0; i < KM_SLOT_SIZE; ++i) {
        uint8_t c = 0;
        if (!ended && i < KM_SLOT_SIZE - 1 && reply[i] != '\0') {
            c = (uint8_t)reply[i];
        } else {
            ended = true;
        }
        Hal::eepromUpdate(base + i, c);
    }
    writeCount(count);
}

bool KalibrasiMandiri::readEntry(uint16_t n, char* text, size_t textSize) {
    uint16_t count = getRunCount();
    if (n == 0 || n > count || count - n >= KM_LOG_SLOTS || textSize == 0) {
        return false;
    }
    uint16_t base = KM_SLOTS_ADDR + (uint16_t)(((n - 1) % KM_LOG_SLOTS) * KM_SLOT_SIZE);
    size_t i = 0;
    for (; i + 1 < textSize && i < KM_SLOT_SIZE; ++i) {
        text[i] = (char)Hal::eepromRead(base + (uint16_t)i);
        if (text[i] == '\0') {
            return true;
        }
    }
    text[i] = '\0';
    return true;
}

void KalibrasiMandiri::printLog() {
    uint16_t count = getRunCount();
    uint16_t first = (count > KM_LOG_SLOTS) ? (uint16_t)(count - KM_LOG_SLOTS + 1) : 1;
    char text[KM_SLOT_SIZE];
    char line[KM_SLOT_SIZE + 16];
    for (uint16_t n = first; n <= count && n != 0; ++n) {
        if (readEntry(n, text, sizeof(text))) {
            snprintf(line, sizeof(line), "!SOLO:%u:%s", (unsigned)n, text);
            Hal::serialPrintln(line);
        }
    }
    snprintf(line, sizeof(line), "!SOLO:END:%u", (unsigned)count);
    Hal::serialPrintln(line);
}
