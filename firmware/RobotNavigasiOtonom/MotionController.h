#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include "Config.h"

struct MotionCommand {
    int pwmL;
    int pwmR;
    float distError;
    float angleError;
    bool isTurning;
    bool achieved;
};

class MotionController {
public:
    /**
     * @brief Compute target heading angle in degrees from current position to target coordinates.
     */
    /**
     * Counter-thrust brake after an in-place turn. turnSign is +1 if the turn was to the
     * left (CCW), -1 if to the right. Returns true (pwm 0) once the yaw rate in the turn
     * direction is at most REM_LAWAN_SELESAI_DPS (or has reversed); otherwise commands
     * PWM_REM_LAWAN against the turn.
     */
    static bool counterBrake(float yawRateDps, int8_t turnSign, int& pwmL, int& pwmR);

    static float computeTargetHeading(float currentX, float currentY, float targetX, float targetY);

    /**
     * @brief Drive closed-loop towards a target 2D waypoint.
     *
     * Calculates distance error rho and angular error e relative to current heading.
     * If |e| > AMBANG_BELOK_DEG (25 deg), sets isTurning = true and commands in-place pivot.
     * Otherwise sets isTurning = false and commands forward cruise with proportional heading
     * hold, deceleration within JARAK_DECEL_CM, lateral wall-centering bias, and [0, 255] clamping.
     * Sets achieved = true if distError <= toleranceCm.
     */
    static MotionCommand driveTowards(float currentX, float currentY, float currentTheta,
                                      float targetX, float targetY,
                                      bool wallLeft = false, bool wallRight = false,
                                      float toleranceCm = TOL_WP_CM);

    /**
     * @brief In-place pivot steering towards targetHeading.
     *
     * Returns true when |targetHeading - currentTheta| <= TOL_ORIENTASI_DEG.
     * Commands pwmL = -pwm, pwmR = +pwm when err > 0 (turn left),
     * and pwmL = +pwm, pwmR = -pwm when err < 0 (turn right), where pwm is PWM_TURN
     * and falls linearly to PWM_TURN_MIN as |err| drops below SUDUT_PERLAMBATAN_DEG.
     * Commands pwmL = 0, pwmR = 0 when aligned.
     */
    static bool rotateTowards(float currentTheta, float targetHeading, int& pwmL, int& pwmR);
};

#endif // MOTION_CONTROLLER_H
