#include "FlightRecorder.h"
#include "Hal.h"
#include "NavigationFSM.h"
#include "FloatText.h"
#include <stdio.h>
#include <string.h>

// Record layout (11 bytes, little-endian):
//   0-1 time since START / 10 ms   2 state   3-4 x (mm)   5-6 y (mm)   7-8 theta (0.1 deg)
//   9 sonar (cm, clamped to 255)   10 flags: bit0 IR left, bit1 IR right,
//                                            bits2-4 waypoint index, bits5-7 failsafe
static const uint8_t FR_MAGIC = 0xB7;

// Keep the CSV header and format strings in flash on the Uno (2 KB SRAM); plain
// strings on the desktop mock
#ifdef ARDUINO
  #define FR_TEXT(s) F(s)
#else
  #define FR_TEXT(s) (s)
  #define PSTR(s) (s)
  #define snprintf_P snprintf
#endif
static const uint16_t FR_SLOTS_ADDR = FR_EEPROM_START_ADDR + FR_HEADER_SIZE;

uint32_t FlightRecorder::runStartMs = 0;
uint8_t FlightRecorder::queue[FR_QUEUE][FR_RECORD_SIZE];
uint8_t FlightRecorder::queueHead = 0;
uint8_t FlightRecorder::queueLen = 0;
uint8_t FlightRecorder::byteCursor = 0;
uint8_t FlightRecorder::nextSlot = 0;
uint8_t FlightRecorder::count = 0;
uint8_t FlightRecorder::dropped = 0;

static void putInt16(uint8_t* p, int16_t v) {
    p[0] = (uint8_t)((uint16_t)v & 0xFF);
    p[1] = (uint8_t)((uint16_t)v >> 8);
}

static int16_t getInt16(const uint8_t* p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t clampTenths(float v) {
    float t = v * 10.0f;
    if (t > 32767.0f) t = 32767.0f;
    if (t < -32768.0f) t = -32768.0f;
    return (int16_t)(t < 0.0f ? t - 0.5f : t + 0.5f);
}

uint8_t FlightRecorder::readHeader(uint8_t offset) {
    return Hal::eepromRead(FR_EEPROM_START_ADDR + offset);
}

void FlightRecorder::init() {
    queueHead = 0;
    queueLen = 0;
    byteCursor = 0;
    if (readHeader(0) == FR_MAGIC && readHeader(1) < FR_SLOTS && readHeader(2) <= FR_SLOTS) {
        nextSlot = readHeader(1);
        count = readHeader(2);
        dropped = readHeader(3);
    } else {
        nextSlot = 0;
        count = 0;
        dropped = 0;
    }
}

void FlightRecorder::startRun(uint32_t startMs) {
    runStartMs = startMs;
    queueHead = 0;
    queueLen = 0;
    byteCursor = 0;
    nextSlot = 0;
    count = 0;
    dropped = 0;
    // Robot is still at START, so these four blocking writes cost nothing
    Hal::eepromUpdate(FR_EEPROM_START_ADDR + 0, FR_MAGIC);
    Hal::eepromUpdate(FR_EEPROM_START_ADDR + 1, 0);
    Hal::eepromUpdate(FR_EEPROM_START_ADDR + 2, 0);
    Hal::eepromUpdate(FR_EEPROM_START_ADDR + 3, 0);
}

void FlightRecorder::record(uint32_t nowMs, uint8_t state, const Pose& pose, float sonarCm,
                            bool wallLeft, bool wallRight, uint8_t waypointIndex, uint8_t failsafe) {
    if (queueLen >= FR_QUEUE) {
        if (state == STATE_TIBA || state == STATE_GAGAL) {
            // The run's outcome must never be lost; the motors are stopped, so block here
            flush();
        } else {
            if (dropped < 0xFF) dropped++;
            return;
        }
    }
    uint8_t* r = queue[(queueHead + queueLen) % FR_QUEUE];
    uint32_t t = (nowMs - runStartMs) / 10UL;
    putInt16(&r[0], (int16_t)(t > 0xFFFFUL ? 0xFFFF : t));
    r[2] = state;
    putInt16(&r[3], clampTenths(pose.x));
    putInt16(&r[5], clampTenths(pose.y));
    putInt16(&r[7], clampTenths(pose.theta));
    r[9] = (sonarCm <= 0.0f) ? 0 : (sonarCm >= 255.0f ? 255 : (uint8_t)sonarCm);
    r[10] = (uint8_t)((wallLeft ? 0x01 : 0) | (wallRight ? 0x02 : 0) |
                      ((waypointIndex & 0x07) << 2) | ((failsafe & 0x07) << 5));
    queueLen++;
}

// Writes the next pending byte: the record's 11 bytes into its slot, then the header
// (next slot, count, dropped) so a power cut never leaves the header pointing at a
// half-written record.
void FlightRecorder::writeByte() {
    if (queueLen == 0) {
        return;
    }
    if (byteCursor < FR_RECORD_SIZE) {
        uint16_t addr = FR_SLOTS_ADDR + (uint16_t)nextSlot * FR_RECORD_SIZE + byteCursor;
        Hal::eepromUpdate(addr, queue[queueHead][byteCursor]);
    } else if (byteCursor == FR_RECORD_SIZE) {
        uint8_t newNext = (uint8_t)((nextSlot + 1) % FR_SLOTS);
        Hal::eepromUpdate(FR_EEPROM_START_ADDR + 1, newNext);
    } else if (byteCursor == FR_RECORD_SIZE + 1) {
        uint8_t newCount = (count < FR_SLOTS) ? (uint8_t)(count + 1) : count;
        Hal::eepromUpdate(FR_EEPROM_START_ADDR + 2, newCount);
    } else {
        Hal::eepromUpdate(FR_EEPROM_START_ADDR + 3, dropped);
        nextSlot = (uint8_t)((nextSlot + 1) % FR_SLOTS);
        if (count < FR_SLOTS) count++;
        queueHead = (uint8_t)((queueHead + 1) % FR_QUEUE);
        queueLen--;
        byteCursor = 0;
        return;
    }
    byteCursor++;
}

void FlightRecorder::update() {
    for (uint8_t i = 0; i < FR_BYTES_PER_TICK; ++i) {
        writeByte();
    }
}

void FlightRecorder::flush() {
    while (queueLen > 0) {
        writeByte();
    }
}

uint8_t FlightRecorder::getCount() {
    return count;
}

uint8_t FlightRecorder::getDropped() {
    return dropped;
}

void FlightRecorder::printLog(char* response, size_t responseSize) {
    flush();
    Hal::serialPrintln(FR_TEXT("t_ms,state,x,y,theta,jarak,iWp,irL,irR,failsafe"));
    uint8_t first = (count < FR_SLOTS) ? 0 : nextSlot;
    for (uint8_t i = 0; i < count; ++i) {
        uint8_t slot = (uint8_t)((first + i) % FR_SLOTS);
        uint8_t r[FR_RECORD_SIZE];
        for (uint8_t b = 0; b < FR_RECORD_SIZE; ++b) {
            r[b] = Hal::eepromRead(FR_SLOTS_ADDR + (uint16_t)slot * FR_RECORD_SIZE + b);
        }
        char xText[FloatText::BUFFER_SIZE];
        char yText[FloatText::BUFFER_SIZE];
        char thText[FloatText::BUFFER_SIZE];
        char line[72];
        snprintf_P(line, sizeof(line), PSTR("%lu,%s,%s,%s,%s,%u,%u,%u,%u,%u"),
                 (unsigned long)((uint16_t)getInt16(&r[0])) * 10UL,
                 NavigationFSM::getStateName((NavState)r[2]),
                 FloatText::format(xText, sizeof(xText), (float)getInt16(&r[3]) / 10.0f, 1),
                 FloatText::format(yText, sizeof(yText), (float)getInt16(&r[5]) / 10.0f, 1),
                 FloatText::format(thText, sizeof(thText), (float)getInt16(&r[7]) / 10.0f, 1),
                 (unsigned)r[9],
                 (unsigned)((r[10] >> 2) & 0x07),
                 (unsigned)(r[10] & 0x01),
                 (unsigned)((r[10] >> 1) & 0x01),
                 (unsigned)((r[10] >> 5) & 0x07));
        Hal::serialPrintln(line);
    }
    snprintf_P(response, responseSize, PSTR("!LOG:END:%u:%u"), (unsigned)count, (unsigned)dropped);
}
