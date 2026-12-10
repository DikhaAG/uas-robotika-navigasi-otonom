#include "UntetheredTest.h"
#include "Config.h"
#include "Hal.h"
#include "Gyroscope.h"
#include "CalibrationService.h"
#include <stdio.h>
#include <string.h>

// Keep the long banner in flash on the Uno (2 KB SRAM); plain string on the desktop mock
#ifdef ARDUINO
  #define SOLO_TEXT(s) F(s)
#else
  #define SOLO_TEXT(s) (s)
#endif

// EEPROM layout from SOLO_EEPROM_START_ADDR: magic, run count (uint16 little-endian),
// then SOLO_LOG_SLOTS slots of SOLO_SLOT_SIZE bytes. Run n lives in slot (n - 1) % SLOTS.
static const uint8_t SOLO_MAGIC = 0xA5;
static const uint16_t SOLO_SLOTS_ADDR = SOLO_EEPROM_START_ADDR + 3;
static const uint16_t SOLO_BEEP_SHORT_MS = 120;
static const uint16_t SOLO_BEEP_LONG_MS = 600;
static const uint16_t SOLO_BEEP_GAP_MS = 180;
static const uint32_t SOLO_READY_BLINK_MS = 100;

bool UntetheredTest::armed = false;
UntetheredTest::Phase UntetheredTest::phase = UntetheredTest::PHASE_ANNOUNCE_MODE;
uint32_t UntetheredTest::phaseStartMs = 0;
bool UntetheredTest::lastLow = false;
uint32_t UntetheredTest::lastChangeMs = 0;
bool UntetheredTest::nextIsU3 = false;
uint8_t UntetheredTest::beepsLeft = 0;
uint16_t UntetheredTest::beepOnMs = 0;
bool UntetheredTest::beepOn = false;
uint32_t UntetheredTest::beepToggleMs = 0;

void UntetheredTest::init() {
    uint32_t now = Hal::millis();
    lastLow = (Hal::digitalRead(PIN_BUTTON_START) == LOW);
    lastChangeMs = now;
    armed = lastLow;
    nextIsU3 = false;
    beepsLeft = 0;
    beepOn = false;
    enterPhase(PHASE_ANNOUNCE_MODE, now);
    if (armed) {
        startBeeps(3, SOLO_BEEP_SHORT_MS, now);
        Hal::serialPrintln(SOLO_TEXT("MODE UJI MANDIRI: lepas jumper D12, lalu sentuh D12 (U2/U3 bergantian)."));
    }
}

bool UntetheredTest::isArmed() {
    return armed;
}

void UntetheredTest::enterPhase(Phase next, uint32_t nowMs) {
    phase = next;
    phaseStartMs = nowMs;
}

// True once D12 has held the requested level for SOLO_DEBOUNCE_MS.
bool UntetheredTest::debounced(bool low, uint32_t nowMs) {
    bool isLow = (Hal::digitalRead(PIN_BUTTON_START) == LOW);
    if (isLow != lastLow) {
        lastLow = isLow;
        lastChangeMs = nowMs;
    }
    return isLow == low && nowMs - lastChangeMs >= SOLO_DEBOUNCE_MS;
}

void UntetheredTest::startBeeps(uint8_t count, uint16_t onMs, uint32_t nowMs) {
    beepsLeft = count;
    beepOnMs = onMs;
    beepOn = true;
    beepToggleMs = nowMs;
    Hal::setBuzzer(true);
}

// Plays the queued beeps; returns true while any are still sounding or pending.
bool UntetheredTest::updateBeeps(uint32_t nowMs) {
    if (beepsLeft == 0) {
        return false;
    }
    if (beepOn && nowMs - beepToggleMs >= beepOnMs) {
        beepOn = false;
        beepToggleMs = nowMs;
        Hal::setBuzzer(false);
        beepsLeft--;
    } else if (!beepOn && nowMs - beepToggleMs >= SOLO_BEEP_GAP_MS) {
        beepOn = true;
        beepToggleMs = nowMs;
        Hal::setBuzzer(true);
    }
    return beepsLeft > 0;
}

void UntetheredTest::update(uint32_t nowMs) {
    if (!armed) {
        return;
    }
    bool beeping = updateBeeps(nowMs);

    switch (phase) {
        case PHASE_ANNOUNCE_MODE:
            Hal::digitalWrite(PIN_LED, HIGH);
            if (!beeping) {
                enterPhase(PHASE_WAIT_RELEASE, nowMs);
            }
            break;

        case PHASE_WAIT_RELEASE:
            // The jumper used to arm the mode is still on D12: wait for it to come off
            Hal::digitalWrite(PIN_LED, HIGH);
            if (debounced(false, nowMs)) {
                enterPhase(PHASE_READY, nowMs);
            }
            break;

        case PHASE_READY:
            // Fast blink tells this mode apart from the 1 Hz navigation IDLE blink
            Hal::digitalWrite(PIN_LED, ((nowMs / SOLO_READY_BLINK_MS) % 2UL) ? HIGH : LOW);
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
            if (nowMs - phaseStartMs >= SOLO_HANDS_OFF_MS) {
                startBeeps(nextIsU3 ? 2 : 1, SOLO_BEEP_SHORT_MS, nowMs);
                enterPhase(PHASE_ANNOUNCE_TEST, nowMs);
            }
            break;

        case PHASE_ANNOUNCE_TEST:
            Hal::digitalWrite(PIN_LED, LOW);
            if (!beeping) {
                Gyroscope::resetCalibration();
                enterPhase(PHASE_BIAS, nowMs);
            }
            break;

        case PHASE_BIAS:
            // Robot must stay still: average the resting gyro rate, as STATE_KALIBRASI does
            Hal::digitalWrite(PIN_LED, HIGH);
            Gyroscope::sampleCalibration();
            if (nowMs - phaseStartMs >= SOLO_BIAS_MS) {
                Gyroscope::finalizeCalibration();
                runTest();
                uint32_t after = Hal::millis();  // the test blocks for several seconds
                startBeeps(1, SOLO_BEEP_LONG_MS, after);
                enterPhase(PHASE_DONE_BEEP, after);
            }
            break;

        case PHASE_DONE_BEEP:
            Hal::digitalWrite(PIN_LED, LOW);
            if (!beeping) {
                lastLow = false;
                lastChangeMs = nowMs;
                enterPhase(PHASE_READY, nowMs);
            }
            break;
    }
}

void UntetheredTest::runTest() {
    char response[96];
    response[0] = '\0';
    CalibrationService::executeCommand(nextIsU3 ? "!STEP:U3" : "!STEP:U2:90", response, sizeof(response));
    Hal::serialPrintln(response);
    record(response);
    nextIsU3 = !nextIsU3;
}

void UntetheredTest::writeCount(uint16_t count) {
    Hal::eepromUpdate(SOLO_EEPROM_START_ADDR, SOLO_MAGIC);
    Hal::eepromUpdate(SOLO_EEPROM_START_ADDR + 1, (uint8_t)(count & 0xFF));
    Hal::eepromUpdate(SOLO_EEPROM_START_ADDR + 2, (uint8_t)(count >> 8));
}

uint16_t UntetheredTest::getRunCount() {
    if (Hal::eepromRead(SOLO_EEPROM_START_ADDR) != SOLO_MAGIC) {
        return 0;
    }
    return (uint16_t)(Hal::eepromRead(SOLO_EEPROM_START_ADDR + 1) |
                      ((uint16_t)Hal::eepromRead(SOLO_EEPROM_START_ADDR + 2) << 8));
}

void UntetheredTest::clearLog() {
    writeCount(0);
}

void UntetheredTest::record(const char* reply) {
    if (reply[0] == '!') {
        reply++;
    }
    uint16_t count = getRunCount();
    if (count == 0xFFFF) {
        return;  // practically unreachable; never wrap the run numbers
    }
    count++;
    uint16_t base = SOLO_SLOTS_ADDR + (uint16_t)(((count - 1) % SOLO_LOG_SLOTS) * SOLO_SLOT_SIZE);
    bool ended = false;
    for (uint8_t i = 0; i < SOLO_SLOT_SIZE; ++i) {
        uint8_t c = 0;
        if (!ended && i < SOLO_SLOT_SIZE - 1 && reply[i] != '\0') {
            c = (uint8_t)reply[i];
        } else {
            ended = true;
        }
        Hal::eepromUpdate(base + i, c);
    }
    writeCount(count);
}

bool UntetheredTest::readEntry(uint16_t n, char* text, size_t textSize) {
    uint16_t count = getRunCount();
    if (n == 0 || n > count || count - n >= SOLO_LOG_SLOTS || textSize == 0) {
        return false;
    }
    uint16_t base = SOLO_SLOTS_ADDR + (uint16_t)(((n - 1) % SOLO_LOG_SLOTS) * SOLO_SLOT_SIZE);
    size_t i = 0;
    for (; i + 1 < textSize && i < SOLO_SLOT_SIZE; ++i) {
        text[i] = (char)Hal::eepromRead(base + (uint16_t)i);
        if (text[i] == '\0') {
            return true;
        }
    }
    text[i] = '\0';
    return true;
}

void UntetheredTest::printLog(char* response, size_t responseSize) {
    uint16_t count = getRunCount();
    uint16_t first = (count > SOLO_LOG_SLOTS) ? (uint16_t)(count - SOLO_LOG_SLOTS + 1) : 1;
    char text[SOLO_SLOT_SIZE];
    char line[SOLO_SLOT_SIZE + 16];
    for (uint16_t n = first; n <= count && n != 0; ++n) {
        if (readEntry(n, text, sizeof(text))) {
            snprintf(line, sizeof(line), "!SOLO:%u:%s", (unsigned)n, text);
            Hal::serialPrintln(line);
        }
    }
    snprintf(response, responseSize, "!SOLO:END:%u", (unsigned)count);
}
