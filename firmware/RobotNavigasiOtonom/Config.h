#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

// ==========================================
// 1. Target Board Profile Selection (ADR-0002)
// ==========================================
#define BOARD_ARDUINO_UNO 1
#define BOARD_ESP32       2

#ifndef BOARD_TYPE
#define BOARD_TYPE BOARD_ARDUINO_UNO
#endif

// ==========================================
// 2. Microcontroller Pinout Mapping
// ==========================================
#if (BOARD_TYPE == BOARD_ARDUINO_UNO)
  // L293D Dual H-Bridge Motor Driver
  #define PIN_ENA 9   // Timer1 PWM motor kiri (L293D pin 1)
  #define PIN_IN1 8   // Arah motor kiri (L293D pin 2)
  #define PIN_IN2 7   // Arah motor kiri (L293D pin 7)
  #define PIN_IN3 5   // Arah motor kanan (L293D pin 10)
  #define PIN_IN4 4   // Arah motor kanan (L293D pin 15)
  #define PIN_ENB 6   // Timer0 PWM motor kanan (L293D pin 9)

  // Wheel Speed Optical Encoders (LM393 FC-03)
  #define PIN_ENC_KIRI  2  // Hardware Interrupt INT0
  #define PIN_ENC_KANAN 3  // Hardware Interrupt INT1

  // Ultrasonic Distance Sensor (HC-SR04)
  #define PIN_TRIG 14  // Analog A0
  #define PIN_ECHO 15  // Analog A1

  // User Interface & Indicators
  #define PIN_BUZZER       16  // Analog A2
  #define PIN_BUTTON_START 12  // Digital D12 (INPUT_PULLUP)
  #define PIN_LED          13  // Digital D13 (Built-in status LED)

  // Lateral Corridor Centering IR Proximity Sensors (FC-51)
  #define PIN_IR_KIRI  17  // Analog A3
  #define PIN_IR_KANAN 11  // Digital D11

  // Reserved Bluetooth pins (unused: the HC-05 shares hardware Serial on D0/D1, see SERIAL_BAUD)
  #define PIN_BT_RX 10
  #define PIN_BT_TX 12     // Shared/Alt pin (D10 RX, D12 / SoftwareSerial)

  // I2C IMU MPU6050
  #define PIN_SDA 18  // Analog A4
  #define PIN_SCL 19  // Analog A5

#elif (BOARD_TYPE == BOARD_ESP32)
  // L293D Motor Pins on ESP32 DevKit v1
  #define PIN_ENA 25  // LEDC PWM Channel 0
  #define PIN_IN1 26
  #define PIN_IN2 27
  #define PIN_IN3 12
  #define PIN_IN4 13
  #define PIN_ENB 14  // LEDC PWM Channel 1

  #define PIN_ENC_KIRI  34
  #define PIN_ENC_KANAN 35

  #define PIN_TRIG 5
  #define PIN_ECHO 18

  #define PIN_BUZZER       4
  #define PIN_BUTTON_START 15
  #define PIN_LED          2

  #define PIN_IR_KIRI  32
  #define PIN_IR_KANAN 33

  #define PIN_BT_RX 16
  #define PIN_BT_TX 17

  #define PIN_SDA 21
  #define PIN_SCL 22
#endif

// Serial link (USB and HC-05 Bluetooth share hardware Serial: HC-05 TXD -> D0, RXD <- D1).
// 9600 is the HC-05 factory data-mode baud, so the module works without AT setup.
// If you reconfigure the HC-05 (AT+UART=...), change this to match and pass the
// same value to tools/auto_calibrate.py with --baud.
#define SERIAL_BAUD 9600UL

// Buzzer type. A PASSIVE piezo (open bottom, PCB visible) only clicks on a DC
// HIGH, so it is driven with a tone() square wave; an ACTIVE buzzer (sealed,
// beeps on plain 5V) also sounds on the tone, or set 0 to drive it HIGH/LOW.
// Quick check: !DIAG:BEEP:2000 gives only a click at start/end -> passive.
#define BUZZER_PASIF   1
#define BUZZER_FREQ_HZ 2000U

// ==========================================
// 3. Physical Chassis Geometry & Constants
// ==========================================
#ifndef PI
#define PI 3.14159265358979323846f
#endif

#define DIAMETER_RODA_MM     65.0f
#define JUMLAH_SLOT_ENCODER  20
#define JARAK_RODA_MM        135.0f

#define KELILING_RODA_MM     (PI * DIAMETER_RODA_MM)
#define MM_PER_PULSA         (KELILING_RODA_MM / (float)JUMLAH_SLOT_ENCODER)
#define CM_PER_PULSA         (MM_PER_PULSA / 10.0f)
#define TRACK_WIDTH_CM       (JARAK_RODA_MM / 10.0f)

// Encoder glitch filter: an encoder level must persist this long to be real.
// Motor PWM (490 Hz on D9, 980 Hz on D6) induces microsecond spikes on the
// encoder lines; a real slot holds its level >= ~6 ms (TT motor 250 RPM, 20 slots).
#define ENCODER_MIN_LEVEL_US 1000UL

// Gyroscope configuration
#define MPU6050_I2C_ADDR     0x68
// Full-scale range +/-500 deg/s (GYRO_CONFIG FS_SEL = 1). On 3S an untethered U2
// pivot peaked at the old +/-250 deg/s rail for ~0.2 s, so the heading under-read.
#define GYRO_CONFIG_FS       0x08
#define GYRO_SCALE_LSB_PER_DPS 65.5f  // LSB / (deg/s) at +/-500 deg/s
// The chip clips at +/-32767 LSB; a raw reading this close to the rail (~488 deg/s)
// is counted as saturated, i.e. the robot turned faster than the gyro can measure
// and the integrated heading under-reads.
#define GYRO_RAW_SATURASI    32000
// After !STEP:U2 stops the motors the robot still coasts; keep integrating the
// gyro this long so the reply also shows the heading once the robot is still.
#define U2_SETTLE_MS         700UL
// Yaw sign by mounting: +1 = GY-521 flat, chip facing UP; -1 = flat, chip facing DOWN.
// Only the default for an uncalibrated EEPROM: the wizard (U0.1 / menu) stores the
// actual mounting in the calibration profile, which overrides this at boot.
#define GYRO_SIGN            1.0f
#define GYRO_SIGN_DEFAULT    ((GYRO_SIGN < 0.0f) ? -1 : 1)

// ==========================================
// 4. Motion Control & Speed Settings
// ==========================================
#define PWM_BASE             170
#define PWM_SLOW             120
#define PWM_TURN             140
// In-place turns slow down near the target heading: below SUDUT_PERLAMBATAN_DEG of error
// the turn PWM falls linearly from PWM_TURN to PWM_TURN_MIN at the tolerance edge, so the
// robot reaches the target slowly and barely coasts after the motors stop (U2 measured
// 12 deg of coast at a constant PWM 140 on 3S). Raise PWM_TURN_MIN if the robot stalls
// short of the target; it is a 2S-equivalent value like the other PWM constants.
#define PWM_TURN_MIN         120
#define SUDUT_PERLAMBATAN_DEG 40.0f
// Every in-place turn (rotateTowards) predicts where the robot would coast to if the
// motors were cut now: coast = w*|w| / (2*DECEL_BEBAS_DPS2) from the gyro rate w. The
// turn is done once that end point lies inside TOL_ORIENTASI_DEG (motors off, it coasts
// in); if it lies past the target the motors brake by counter-thrust at PWM_REM_LAWAN.
// While still turning towards the target it cuts only once the coast ends within half the
// tolerance short of it, so the robot lands centred on the heading.
// Shorting the motors does not brake through the L298N's bipolar switches (~1.7 V drop
// eats the back-EMF). DECEL_BEBAS_DPS2 is calibrated with Kalibrasi_U2: with 1000 the
// robot (3S, December 2026) cut at ~57 deg and settled at ~82 deg, i.e. it coasted
// 23.5-25.8 deg where ~28-30 were predicted -> 1000 * predicted / actual ~ 1150-1210.
// If U2 settles short of 86 deg raise it; past 94 deg lower it.
#define PWM_REM_LAWAN        140
#define DECEL_BEBAS_DPS2     1170.0f
#define KP_HEADING           3.0f

// Trimming / balancing kecepatan motor kiri dan kanan jika terdapat deviasi mekanik
#define TRIM_MOTOR_KIRI      1.0f  // Kalibrasi pengali motor kiri (contoh: 0.95 atau 1.05)
#define TRIM_MOTOR_KANAN     1.0f  // Kalibrasi pengali motor kanan (contoh: 0.95 atau 1.05)

// Battery voltage compensation. The PWM values in this file (and the fixed PWM of
// the U1 calibration run) were tuned on a 2S pack. Motors::setMotor() scales every
// command by (TEGANGAN_DESAIN_V - DROP_DRIVER_V) / (TEGANGAN_BATERAI_V - DROP_DRIVER_V)
// so the wheels see the same motor voltage on any pack. 3S 18650 = 11.1f, 2S = 7.4f.
#define TEGANGAN_DESAIN_V    7.4f   // pack the PWM constants were tuned on (2S Li-ion)
#define TEGANGAN_BATERAI_V   11.1f  // nominal voltage of the pack actually fitted
#define DROP_DRIVER_V        1.8f   // voltage lost in the L298N/L293D bipolar H-bridge

#define JARAK_DECEL_CM       30.0f
#define TOL_WP_CM            5.0f
#define TOL_AKHIR_CM         2.0f
#define TOL_ORIENTASI_DEG     4.0f
#define AMBANG_BELOK_DEG     25.0f

// ==========================================
// 5. Obstacle Avoidance & Corridor Parameters
// ==========================================
#define JARAK_RINTANGAN_CM   25.0f
#define SUDUT_PINDAI_DEG     30.0f
#define JARAK_LOLOS_MIN_CM   30.0f
#define JARAK_MUNDUR_CM      15.0f
#define LANE_OFFSET_Y_CM     20.0f
#define CORRIDOR_HALF_WIDTH  40.0f

// ==========================================
// 6. Timing & Failsafe Parameters
// ==========================================
#define PERIODE_ODOMETRI_MS  20UL
#define PERIODE_SONAR_MS     60UL
#define PERIODE_TELEMETRI_MS 200UL
#define TIMEOUT_GLOBAL_MS    90000UL
#define TIMEOUT_STALL_MS     1000UL
#define MAX_RETRIES_ESCAPE   3
#define BATAS_KORIDOR_Y_CM   40.0f
#define BATAS_KORIDOR_X_MIN -30.0f

// ==========================================
// 7. Room Coordinate Waypoints (Arena Reference)
// ==========================================
// Frame (per course brief): x forward along the corridor, +y to the robot's LEFT.
// Room 1 (Left):  Doorway (180, 0), Center (180, 70)
// Room 2 (Left):  Doorway (295, 0), Center (295, 70)
// Room 3 (Right): Doorway (235, 0), Center (235, -70)
// Room 4 (Right): Doorway (355, 0), Center (355, -70)
static const float ROOM_WP1[4][2] = {
    {180.0f, 0.0f},
    {295.0f, 0.0f},
    {235.0f, 0.0f},
    {355.0f, 0.0f}
};

static const float ROOM_WP2[4][2] = {
    {180.0f, 70.0f},
    {295.0f, 70.0f},
    {235.0f, -70.0f},
    {355.0f, -70.0f}
};

#endif // CONFIG_H
