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
     * Uses the gyro yaw rate w (Odometry::getYawRateDps) to predict the free coast
     * w*|w| / (2*DECEL_BEBAS_DPS2). Returns true (motors off) when the robot would coast
     * to within TOL_ORIENTASI_DEG of targetHeading.
     * Commands pwmL = -pwm, pwmR = +pwm when err > 0 (turn left),
     * and pwmL = +pwm, pwmR = -pwm when err < 0 (turn right), where pwm is PWM_TURN
     * and falls linearly to PWM_TURN_MIN as |err| drops below SUDUT_PERLAMBATAN_DEG.
     * The ramp uses the predicted coast end point. When the coast would carry the robot
     * past the target and out of the tolerance, it brakes instead: PWM_REM_LAWAN against
     * the spin.
     */
    static bool rotateTowards(float currentTheta, float targetHeading, int& pwmL, int& pwmR);
};

#endif // MOTION_CONTROLLER_H
