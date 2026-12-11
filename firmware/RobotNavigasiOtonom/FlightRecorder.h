#ifndef FLIGHT_RECORDER_H
#define FLIGHT_RECORDER_H

#include <stddef.h>
#include <stdint.h>
#include "Odometry.h"

// Black box ("kotak hitam") for untethered navigation runs.
//
// Every navigation state change plus a sample every FR_SAMPLE_MS is kept in an EEPROM
// ring of the last FR_SLOTS records, so a run on battery power, with no cable or phone
// attached, can be read afterwards over USB with !LOG:READ. START begins a fresh run.
// Each record holds time, state, pose, sonar range, both IR wall flags, the waypoint
// index and the failsafe reason; !LOG:READ prints them as telemetry CSV that
// tools/plot_trajectory.py reads directly.
//
// An EEPROM byte write takes ~3.4 ms, so writing a whole record at once would stall
// the 20 ms control loop mid-turn. Records are queued in RAM (FR_QUEUE deep) and
// written FR_BYTES_PER_TICK bytes per control tick; a burst beyond the queue is dropped
// and counted.

#define FR_EEPROM_START_ADDR 460    // after KalibrasiMandiri's !SOLO log (128..450)
#define FR_HEADER_SIZE       4      // magic, next slot, count, dropped
#define FR_RECORD_SIZE       11
#define FR_SLOTS             50     // 460 + 4 + 50 * 11 = 1014 <= 1024 bytes of Uno EEPROM
#define FR_QUEUE             4
#define FR_BYTES_PER_TICK    2
#define FR_SAMPLE_MS         500UL

class FlightRecorder {
public:
    // Power-on: keep the stored run, empty the RAM queue.
    static void init();
    // START: forget the previous run; record times are relative to startMs.
    static void startRun(uint32_t startMs);
    // Queue one record (dropped and counted if the queue is full).
    static void record(uint32_t nowMs, uint8_t state, const Pose& pose, float sonarCm,
                       bool wallLeft, bool wallRight, uint8_t waypointIndex, uint8_t failsafe);
    // Every control tick: write up to FR_BYTES_PER_TICK queued bytes to EEPROM.
    static void update();
    // Write everything still queued (before reading the log).
    static void flush();

    static uint8_t getCount();
    static uint8_t getDropped();
    // Prints a CSV header and one row per stored record, oldest first;
    // response = "!LOG:END:<count>:<dropped>".
    static void printLog(char* response, size_t responseSize);

private:
    static uint8_t readHeader(uint8_t offset);
    static void writeByte();

    static uint32_t runStartMs;
    static uint8_t queue[FR_QUEUE][FR_RECORD_SIZE];
    static uint8_t queueHead;    // record being written
    static uint8_t queueLen;
    static uint8_t byteCursor;   // 0..FR_RECORD_SIZE-1 record bytes, then 3 header bytes
    static uint8_t nextSlot;     // RAM mirror of the EEPROM header
    static uint8_t count;
    static uint8_t dropped;
};

#endif // FLIGHT_RECORDER_H
