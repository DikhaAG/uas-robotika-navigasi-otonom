#include <cassert>
#include <iostream>
#include <cmath>
#include "../firmware/RobotNavigasiOtonom/Config.h"
#include "../firmware/RobotNavigasiOtonom/MotionController.h"
#include "../firmware/RobotNavigasiOtonom/Hal.h"
#include "../firmware/RobotNavigasiOtonom/Gyroscope.h"
#include "../firmware/RobotNavigasiOtonom/Odometry.h"

static bool approxEqual(float a, float b, float tol = 0.05f) {
    return std::fabs(a - b) <= tol;
}

// Make the next rotateTowards() see this gyro yaw rate (deg/s, + = CCW/left)
static void setYawRate(float dps) {
    Gyroscope::setMockZRate(dps);
    Odometry::update(0.0f);
}

int main() {
    std::cout << "[TDD] Running test_motion_controller..." << std::endl;

    // Test 1: rotateTowards - in-place pivot steering
    {
        int pwmL = 0, pwmR = 0;
        // Robot facing 0 deg, target is +45 deg (turn left)
        bool aligned = MotionController::rotateTowards(0.0f, 45.0f, pwmL, pwmR);
        assert(!aligned);
        assert(pwmL == -PWM_TURN);
        assert(pwmR == +PWM_TURN);

        // Robot facing 0 deg, target is -45 deg (turn right)
        aligned = MotionController::rotateTowards(0.0f, -45.0f, pwmL, pwmR);
        assert(!aligned);
        assert(pwmL == +PWM_TURN);
        assert(pwmR == -PWM_TURN);

        // Robot facing 42 deg, target is 45 deg (|err| = 3 deg <= TOL_ORIENTASI_DEG 4 deg)
        aligned = MotionController::rotateTowards(42.0f, 45.0f, pwmL, pwmR);
        assert(aligned);
        assert(pwmL == 0);
        assert(pwmR == 0);

        // computeTargetHeading trigonometry helper
        float headingNorth = MotionController::computeTargetHeading(0.0f, 0.0f, 0.0f, 100.0f);
        assert(approxEqual(headingNorth, 90.0f));
        float headingEast = MotionController::computeTargetHeading(0.0f, 0.0f, 100.0f, 0.0f);
        assert(approxEqual(headingEast, 0.0f));
        float headingSouth = MotionController::computeTargetHeading(0.0f, 0.0f, 0.0f, -100.0f);
        assert(approxEqual(headingSouth, -90.0f));
        std::cout << "  ✓ Test 1: rotateTowards() and computeTargetHeading() verified." << std::endl;
    }

    // Test 1b: rotateTowards slows down near the target so the robot does not coast past it
    {
        int pwmL = 0, pwmR = 0;
        // At the start of the slow-down band the full turn PWM is still applied
        bool aligned = MotionController::rotateTowards(0.0f, SUDUT_PERLAMBATAN_DEG, pwmL, pwmR);
        assert(!aligned);
        assert(pwmR == PWM_TURN);

        // Just outside the tolerance the PWM has dropped to the stiction-safe minimum
        aligned = MotionController::rotateTowards(0.0f, TOL_ORIENTASI_DEG + 0.01f, pwmL, pwmR);
        assert(!aligned);
        assert(pwmR == PWM_TURN_MIN);
        assert(pwmL == -PWM_TURN_MIN);

        // Turning right uses the same magnitude with mirrored signs
        aligned = MotionController::rotateTowards(0.0f, -(TOL_ORIENTASI_DEG + 0.01f), pwmL, pwmR);
        assert(!aligned);
        assert(pwmL == PWM_TURN_MIN);
        assert(pwmR == -PWM_TURN_MIN);

        // Inside the band the PWM falls monotonically as the error shrinks, never below the minimum
        int previous = PWM_TURN;
        for (float err = SUDUT_PERLAMBATAN_DEG; err > TOL_ORIENTASI_DEG; err -= 1.0f) {
            MotionController::rotateTowards(0.0f, err, pwmL, pwmR);
            assert(pwmR <= previous);
            assert(pwmR >= PWM_TURN_MIN);
            assert(pwmL == -pwmR);
            previous = pwmR;
        }
        std::cout << "  ✓ Test 1b: rotateTowards() ramps PWM down near the target." << std::endl;
    }

    // Test 1c: rotateTowards predicts the coast from the gyro rate and brakes when it would overshoot
    {
        Hal::resetMock();
        Gyroscope::init();
        Odometry::init();
        int pwmL = 0, pwmR = 0;
        // 20 deg to go but spinning left at 300 deg/s: coast 300^2/(2*DECEL) ~ 38 deg overshoots -> brake (drive right)
        setYawRate(300.0f);
        bool aligned = MotionController::rotateTowards(0.0f, 20.0f, pwmL, pwmR);
        assert(!aligned);
        assert(pwmL == +PWM_REM_LAWAN && pwmR == -PWM_REM_LAWAN);
        // Same 20 deg, slow spin: keep turning left towards the target
        setYawRate(30.0f);
        aligned = MotionController::rotateTowards(0.0f, 20.0f, pwmL, pwmR);
        assert(!aligned);
        assert(pwmL < 0 && pwmR > 0);
        // Inside the tolerance but spinning fast enough to coast out of it: brake
        setYawRate(-150.0f);
        aligned = MotionController::rotateTowards(0.0f, -1.0f, pwmL, pwmR);
        assert(!aligned);
        assert(pwmL == -PWM_REM_LAWAN && pwmR == +PWM_REM_LAWAN);
        // Inside the tolerance and slow: the coast ends inside it -> aligned, motors off
        setYawRate(29.0f);
        aligned = MotionController::rotateTowards(0.0f, 1.0f, pwmL, pwmR);
        assert(aligned && pwmL == 0 && pwmR == 0);
        // Still 10 deg short but coasting fast enough to glide to the target: cut the motors now
        setYawRate(150.0f);  // coast = 150^2/(2*1170) ~ 9.6 deg -> ends ~0.4 deg short
        aligned = MotionController::rotateTowards(0.0f, 10.0f, pwmL, pwmR);
        assert(aligned && pwmL == 0 && pwmR == 0);
        // While turning towards the target, cut only when the coast ends within half the
        // tolerance short of it, so the robot lands centred instead of on the short edge
        setYawRate(120.0f);  // coast ~ 6.2 deg -> would end ~3.8 deg short: keep turning
        aligned = MotionController::rotateTowards(0.0f, 10.0f, pwmL, pwmR);
        assert(!aligned && pwmL < 0 && pwmR > 0);
        setYawRate(100.0f);  // 6 deg to go, coast ~ 4.3 deg -> ends ~1.7 deg short: cut
        aligned = MotionController::rotateTowards(0.0f, 6.0f, pwmL, pwmR);
        assert(aligned && pwmL == 0 && pwmR == 0);
        // Overshot: target now 10 deg to the right while still spinning left -> push right
        setYawRate(200.0f);
        aligned = MotionController::rotateTowards(0.0f, -10.0f, pwmL, pwmR);
        assert(!aligned);
        assert(pwmL > 0 && pwmR < 0);
        setYawRate(0.0f);
        std::cout << "  ✓ Test 1c: rotateTowards() predicts the coast, brakes on overshoot, cuts power to glide in." << std::endl;
    }

    // Test 2: driveTowards - large angle error triggers in-place turn command
    {
        // Robot at (0, 0, theta=0), target directly left at (0, 50) -> target angle = 90 deg (> AMBANG_BELOK_DEG 25 deg)
        MotionCommand cmd = MotionController::driveTowards(0.0f, 0.0f, 0.0f, 0.0f, 50.0f);
        assert(cmd.isTurning == true);
        assert(!cmd.achieved);
        assert(approxEqual(cmd.distError, 50.0f));
        assert(approxEqual(cmd.angleError, 90.0f));
        assert(cmd.pwmL == -PWM_TURN);
        assert(cmd.pwmR == +PWM_TURN);
        std::cout << "  ✓ Test 2: driveTowards() large angle error delegates to in-place turn." << std::endl;
    }

    // Test 3: driveTowards - proportional forward drive & deceleration
    {
        // Robot at (0, 0, theta=0), target straight ahead at (100, 0)
        // Distance 100 cm (> JARAK_DECEL_CM 30 cm), angle error 0 deg
        MotionCommand cmd = MotionController::driveTowards(0.0f, 0.0f, 0.0f, 100.0f, 0.0f);
        assert(cmd.isTurning == false);
        assert(!cmd.achieved);
        assert(approxEqual(cmd.distError, 100.0f));
        assert(approxEqual(cmd.angleError, 0.0f));
        assert(cmd.pwmL == PWM_BASE);
        assert(cmd.pwmR == PWM_BASE);

        // Deceleration: target at (20, 0) (< JARAK_DECEL_CM 30 cm)
        cmd = MotionController::driveTowards(0.0f, 0.0f, 0.0f, 20.0f, 0.0f);
        assert(cmd.isTurning == false);
        assert(!cmd.achieved);
        assert(cmd.pwmL == PWM_SLOW);
        assert(cmd.pwmR == PWM_SLOW);
        std::cout << "  ✓ Test 3: driveTowards() forward cruise and deceleration verified." << std::endl;
    }

    // Test 4: driveTowards - proportional heading hold steering
    {
        // Robot at (0, 0, theta=-5 deg), target at (100, 0) (target angle = 0 deg)
        // angleError = target - current = 0 - (-5) = +5 deg
        // With e > 0, robot needs to turn left: pwmL = base - KP*e, pwmR = base + KP*e
        MotionCommand cmd = MotionController::driveTowards(0.0f, 0.0f, -5.0f, 100.0f, 0.0f);
        assert(cmd.isTurning == false);
        int expectedCorrection = (int)(KP_HEADING * 5.0f);
        assert(cmd.pwmL == PWM_BASE - expectedCorrection);
        assert(cmd.pwmR == PWM_BASE + expectedCorrection);
        std::cout << "  ✓ Test 4: driveTowards() proportional heading steering verified." << std::endl;
    }

    // Test 5: driveTowards - lateral wall-centering offsets
    {
        // Robot at (0, 0, theta=0), target at (100, 0)
        // Near left wall (wallLeft=true, wallRight=false): should steer right (pwmL higher, pwmR lower)
        MotionCommand cmd = MotionController::driveTowards(0.0f, 0.0f, 0.0f, 100.0f, 0.0f, true, false);
        assert(cmd.isTurning == false);
        assert(cmd.pwmL == PWM_BASE + 15);
        assert(cmd.pwmR == PWM_BASE - 15);

        // Near right wall (wallRight=true, wallLeft=false): should steer left (pwmL lower, pwmR higher)
        cmd = MotionController::driveTowards(0.0f, 0.0f, 0.0f, 100.0f, 0.0f, false, true);
        assert(cmd.isTurning == false);
        assert(cmd.pwmL == PWM_BASE - 15);
        assert(cmd.pwmR == PWM_BASE + 15);
        std::cout << "  ✓ Test 5: driveTowards() lateral wall-centering bias verified." << std::endl;
    }

    // Test 6: driveTowards - waypoint achievement thresholds
    {
        // Robot at (98, 0, theta=0), target at (100, 0) -> distError = 2.0 cm
        // Intermediate waypoint threshold TOL_WP_CM (5.0 cm)
        MotionCommand cmd = MotionController::driveTowards(98.0f, 0.0f, 0.0f, 100.0f, 0.0f, false, false, TOL_WP_CM);
        assert(cmd.achieved == true);

        // Robot at (96, 0, theta=0), target at (100, 0) -> distError = 4.0 cm
        // For intermediate (5.0 cm) -> achieved
        cmd = MotionController::driveTowards(96.0f, 0.0f, 0.0f, 100.0f, 0.0f, false, false, TOL_WP_CM);
        assert(cmd.achieved == true);

        // For final waypoint (TOL_AKHIR_CM = 2.0 cm) -> not achieved yet
        cmd = MotionController::driveTowards(96.0f, 0.0f, 0.0f, 100.0f, 0.0f, false, false, TOL_AKHIR_CM);
        assert(cmd.achieved == false);

        // Robot at (99, 0, theta=0), target at (100, 0) -> distError = 1.0 cm <= 2.0 cm -> achieved
        cmd = MotionController::driveTowards(99.0f, 0.0f, 0.0f, 100.0f, 0.0f, false, false, TOL_AKHIR_CM);
        assert(cmd.achieved == true);
        std::cout << "  ✓ Test 6: driveTowards() achievement thresholds (intermediate vs final) verified." << std::endl;
    }

    std::cout << "[TDD] ALL test_motion_controller passed successfully!" << std::endl;
    return 0;
}
