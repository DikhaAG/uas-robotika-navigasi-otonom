#include "Config.h"
#include "Hal.h"
#include "Motors.h"
#include "Gyroscope.h"
#include "UltrasonicSonar.h"
#include "WallDetector.h"
#include "Odometry.h"
#include "WaypointQueue.h"
#include "MotionController.h"
#include "ObstacleAvoidance.h"
#include "CalibrationProfile.h"
#include "AsciiProtocolDecoder.h"
#include "CalibrationService.h"
#include "NavigationFSM.h"
#include "TripRecorder.h"
#include "FlightRecorder.h"

static uint32_t lastLoopMs = 0;

void setup() {
    Hal::init();
    Hal::serialBegin(SERIAL_BAUD);

    Motors::init();
    Gyroscope::init();
    UltrasonicSonar::init();
    WallDetector::init();
    Odometry::init();
    TripRecorder::init();
    FlightRecorder::init();  // black box: keeps the last run until the next START (!LOG:READ)
    WaypointQueue::init();
    AsciiProtocolDecoder::init();
    CalibrationService::init();
    NavigationFSM::init();

    Hal::serialPrintln("=== ROBOT NAVIGASI OTONOM (POLSRI TC253421) ===");
    // Same code as the Kalibrasi_U* sketches print = same tuning as what was calibrated
    char code[5];
    snprintf(code, sizeof(code), "%04X", (unsigned)CalibrationService::getConfigFingerprint());
    Hal::serialPrint(F("KODE KONFIGURASI: "));
    Hal::serialPrintln(code);
    Hal::serialPrintln("Pilih Ruangan ('1'-'4'), lalu tekan START (D12).");
}

void loop() {
    uint32_t now = Hal::millis();

    // Deterministic 20 ms control and odometry loop
    if (now - lastLoopMs >= PERIODE_ODOMETRI_MS) {
        float dt = (float)(now - lastLoopMs) / 1000.0f;
        lastLoopMs = now;

        Odometry::update(dt);
        NavigationFSM::update();
    }
}
