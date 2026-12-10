#include "MotionController.h"
#include "Odometry.h"
#include <math.h>

bool MotionController::rotateTowards(float currentTheta, float targetHeading, int& pwmL, int& pwmR) {
    float err = Odometry::normalizeAngleDeg(targetHeading - currentTheta);

    if (fabsf(err) <= TOL_ORIENTASI_DEG) {
        pwmL = 0;
        pwmR = 0;
        return true;
    }

    // Slow down linearly inside the slow-down band so the robot does not coast past the target
    float absErr = fabsf(err);
    int pwm = PWM_TURN;
    if (absErr < SUDUT_PERLAMBATAN_DEG) {
        float fraction = (absErr - TOL_ORIENTASI_DEG) / (SUDUT_PERLAMBATAN_DEG - TOL_ORIENTASI_DEG);
        pwm = PWM_TURN_MIN + (int)(fraction * (float)(PWM_TURN - PWM_TURN_MIN) + 0.5f);
    }

    if (err > 0.0f) {
        // Target is counter-clockwise -> turn left
        pwmL = -pwm;
        pwmR = +pwm;
    } else {
        // Target is clockwise -> turn right
        pwmL = +pwm;
        pwmR = -pwm;
    }

    return false;
}

bool MotionController::counterBrake(float yawRateDps, int8_t turnSign, int& pwmL, int& pwmR) {
    if (yawRateDps * (float)turnSign <= REM_LAWAN_SELESAI_DPS) {
        pwmL = 0;
        pwmR = 0;
        return true;
    }
    // Drive the opposite way of the turn: a left turn (+) is stopped by turning right
    pwmL = +PWM_REM_LAWAN * turnSign;
    pwmR = -PWM_REM_LAWAN * turnSign;
    return false;
}

float MotionController::computeTargetHeading(float currentX, float currentY, float targetX, float targetY) {
    float dx = targetX - currentX;
    float dy = targetY - currentY;
    return atan2f(dy, dx) * (180.0f / PI);
}

MotionCommand MotionController::driveTowards(float currentX, float currentY, float currentTheta,
                                            float targetX, float targetY,
                                            bool wallLeft, bool wallRight,
                                            float toleranceCm) {
    MotionCommand cmd;

    float dx = targetX - currentX;
    float dy = targetY - currentY;

    cmd.distError = sqrtf(dx * dx + dy * dy);
    float targetAngleDeg = computeTargetHeading(currentX, currentY, targetX, targetY);
    cmd.angleError = Odometry::normalizeAngleDeg(targetAngleDeg - currentTheta);
    cmd.achieved = (cmd.distError <= toleranceCm);

    // Large angle error -> in-place pivot rotation
    if (fabsf(cmd.angleError) > AMBANG_BELOK_DEG) {
        cmd.isTurning = true;
        rotateTowards(currentTheta, targetAngleDeg, cmd.pwmL, cmd.pwmR);
        return cmd;
    }

    // Small angle error -> proportional forward cruise
    cmd.isTurning = false;
    int base = (cmd.distError < JARAK_DECEL_CM) ? PWM_SLOW : PWM_BASE;
    int u = (int)(KP_HEADING * cmd.angleError);

    // Lateral corridor wall centering correction (steer away from detected walls)
    int wallCorrection = 0;
    if (wallLeft && !wallRight) {
        wallCorrection = +15; // Steer right away from left wall
    } else if (wallRight && !wallLeft) {
        wallCorrection = -15; // Steer left away from right wall
    }

    cmd.pwmL = base - u + wallCorrection;
    cmd.pwmR = base + u - wallCorrection;

    // Clamp forward drive between 0 and 255
    if (cmd.pwmL > 255) cmd.pwmL = 255;
    if (cmd.pwmL < 0) cmd.pwmL = 0;
    if (cmd.pwmR > 255) cmd.pwmR = 255;
    if (cmd.pwmR < 0) cmd.pwmR = 0;

    return cmd;
}
