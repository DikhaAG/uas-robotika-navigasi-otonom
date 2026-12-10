#include "MotionController.h"
#include "Odometry.h"
#include <math.h>

bool MotionController::rotateTowards(float currentTheta, float targetHeading, int& pwmL, int& pwmR) {
    float err = Odometry::normalizeAngleDeg(targetHeading - currentTheta);
    float rate = Odometry::getYawRateDps();  // + = spinning left (CCW), the +err direction

    // Where the robot would stop if the motors were cut now (signed, same sense as err)
    float coastDeg = rate * fabsf(rate) / (2.0f * DECEL_BEBAS_DPS2);
    float endErr = err - coastDeg;

    // Done when coasting from here ends inside the tolerance. While still turning towards
    // the target, wait until it would end within half the tolerance short of it, so it does
    // not settle on the short edge of the tolerance every time.
    bool turningTowards = (rate > 0.0f) == (err > 0.0f) && fabsf(rate) > 1.0f;
    bool endsShort = (endErr > 0.0f) == (err > 0.0f);
    float cutTol = (turningTowards && endsShort) ? (TOL_ORIENTASI_DEG / 2.0f) : TOL_ORIENTASI_DEG;
    if (fabsf(endErr) <= cutTol) {
        pwmL = 0;
        pwmR = 0;
        return true;
    }

    // Coasting would carry it past the target and out of the tolerance: counter-thrust
    bool overshoot = (err > 0.0f) ? (endErr < -TOL_ORIENTASI_DEG) : (endErr > TOL_ORIENTASI_DEG);
    if (overshoot) {
        int8_t spinSign = (rate > 0.0f) ? 1 : -1;
        pwmL = +PWM_REM_LAWAN * spinSign;  // a left (+) spin is stopped by driving right
        pwmR = -PWM_REM_LAWAN * spinSign;
        return false;
    }

    // Still short of the target: turn towards it, slowing down linearly inside the band
    float absEnd = fabsf(endErr);
    int pwm = PWM_TURN;
    if (absEnd < SUDUT_PERLAMBATAN_DEG) {
        float fraction = (absEnd - TOL_ORIENTASI_DEG) / (SUDUT_PERLAMBATAN_DEG - TOL_ORIENTASI_DEG);
        pwm = PWM_TURN_MIN + (int)(fraction * (float)(PWM_TURN - PWM_TURN_MIN) + 0.5f);
    }

    if (endErr > 0.0f) {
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
