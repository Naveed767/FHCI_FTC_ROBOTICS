/*

Copyright 2026 FIRST Tech Challenge Team FTC



Permission is hereby granted, free of charge, to any person obtaining a copy of this software and

associated documentation files (the "Software"), to deal in the Software without restriction,

including without limitation the rights to use, copy, modify, merge, publish, distribute,

sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is

furnished to do so, subject to the following conditions:



The above copyright notice and this permission notice shall be included in all copies or substantial

portions of the Software.



THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT

NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND

NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,

DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,

OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

*/

package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
/**
 * BLUE SIDE AUTONOMOUS - BIOBUZZ 2026-27 (DRAFT)
 *
 * Plan (30 second AUTO):
 *   1. Drive forward off the wall (scores LEAVE - robot no longer touching the perimeter).
 *   2. Turn to face the blue upward-facing HIVE CELL.
 *   3. Spin up the shooter and launch the 4 preloaded POLLEN.
 *   4. Drive to the blue LOADING ZONE and stop there (PARK = at least partly in the LOADING ZONE).
 *
 * EVERYTHING marked "TODO" is a guess. Measure on your real robot / field and change it.
 * Field numbers to remember: field ~144 in square, tiles 24 in, everything +/- 1 in.
 *
 * Hardware names below must match the names in your Robot Configuration on the Driver Station.
 */
@Autonomous(name = "Blue Simple Auto", group = "Blue")

public class autonomousTest extends LinearOpMode {
    // ---------------- HARDWARE ----------------
    private DcMotor frontLeft, frontRight, backLeft, backRight;  // mecanum drive motors
    private DcMotorEx shooter;                                   // flywheel (DcMotorEx so we can set velocity)
    private Servo feeder;                                        // pushes POLLEN into the flywheel
    private IMU imu;                                             // built-in gyro on the Control Hub
    private final ElapsedTime timer = new ElapsedTime();

    // ---------------- ROBOT CONSTANTS (TODO: match your robot) ----------------

    // goBILDA 312 rpm Yellow Jacket = 537.7 ticks per motor rev. Change if you use a different motor.

    static final double TICKS_PER_REV = 537.7;

    // goBILDA mecanum wheels are 104 mm = ~4.094 in diameter.

    static final double WHEEL_DIAMETER_IN = 4.094;

    static final double TICKS_PER_INCH = TICKS_PER_REV / (WHEEL_DIAMETER_IN * Math.PI);

    // Mecanum wheels slip a bit when strafing, so we drive a little extra. Tune: strafe 24 in, measure.

    static final double STRAFE_CORRECTION = 1.1;
    static final double DRIVE_POWER = 0.5;   // keep it slow until the path is tested
    static final double TURN_POWER = 0.4;
    // ---------------- SHOOTER CONSTANTS (TODO: tune with the shot sim + testing) ----------------
    static final double SHOOTER_VELOCITY = 1800;   // ticks per second. Test what actually lands in the CELL.
    static final double SHOOTER_SPINUP_SEC = 1.5;  // time for the flywheel to reach speed
    static final double FEEDER_REST = 0.0;         // servo position when not pushing
    static final double FEEDER_PUSH = 0.6;         // servo position that pushes one POLLEN in
    static final int PRELOADED_POLLEN = 4;         // every robot starts touching 4 POLLEN
    // ---------------- PATH CONSTANTS (TODO: measure on the field) ----------------
    static final double LEAVE_DISTANCE_IN = 18;    // forward off the wall
    static final double AIM_HEADING_DEG = 45;      // heading that points the shooter at the blue up CELL
                                                   // (the BIOBUZZ Shot Sim can tell you this heading)
    static final double STRAFE_TO_LOADING_IN = 30; // sideways toward the blue LOADING ZONE

    static final double BACK_TO_LOADING_IN = 16;   // back toward the wall into the LOADING ZONE
    @Override
    public void runOpMode() {
        // ---------- INIT: runs when the driver presses INIT ----------
        initHardware();
        telemetry.addData("Status", "Initialized - BLUE auto");
        telemetry.addData("Reminder", "Robot must touch its 4 preloaded POLLEN");
        telemetry.update();
        // Wait for the driver to press PLAY
        waitForStart();
        imu.resetYaw();   // whatever way we face at the start = 0 degrees
        if (!opModeIsActive()) return;
        // ---------- STEP 1: LEAVE the wall ----------
        driveForward(LEAVE_DISTANCE_IN);
        // ---------- STEP 2: turn to aim at the blue HIVE CELL ----------
        // Start the flywheel now so it is already spinning up while we turn (saves time).
        shooter.setVelocity(SHOOTER_VELOCITY);
        turnToHeading(AIM_HEADING_DEG);
        // ---------- STEP 3: shoot all 4 preloaded POLLEN ----------
        shootAll(PRELOADED_POLLEN);
        // ---------- STEP 4: PARK in the blue LOADING ZONE ----------
        turnToHeading(0);                          // face the way we started
        strafeRight(STRAFE_TO_LOADING_IN);         // TODO: blue may need strafeLeft - check field layout
        driveForward(-BACK_TO_LOADING_IN);         // negative = backwards
        stopDrive();

        telemetry.addData("Status", "Auto done - parked");
        telemetry.update();
        // Keep showing telemetry until AUTO ends, but don't move.
        while (opModeIsActive()) {
            idle();
        }
    }
    //  SETUP
    private void initHardware() {

        // TODO: these names must match your Driver Station configuration exactly.
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");
        shooter    = hardwareMap.get(DcMotorEx.class, "shooter");
        feeder     = hardwareMap.get(Servo.class, "feeder");
        imu        = hardwareMap.get(IMU.class, "imu");
        // Left side motors usually need to be reversed so "forward" goes forward.
        // TODO: if the robot spins or drives backwards, swap which side is reversed.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        // BRAKE makes the robot stop sharply instead of coasting - better for accurate paths.
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);  // needed for setVelocity()
        feeder.setPosition(FEEDER_REST);
        // TODO: set these to how your Control Hub is mounted (logo direction + USB port direction).
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
    }

    //  DRIVING
    /** Drive straight forward (positive inches) or backward (negative inches) using encoders. */

    private void driveForward(double inches) {
        int ticks = (int) (inches * TICKS_PER_INCH);
        // All 4 wheels go the same way for forward/back.
        moveByTicks(ticks, ticks, ticks, ticks);
    }
    /** Strafe right (positive inches) or left (negative inches). Mecanum only! */
    private void strafeRight(double inches) {
        int ticks = (int) (inches * TICKS_PER_INCH * STRAFE_CORRECTION);
        // Strafing right: front-left and back-right forward, the other two backward.
        moveByTicks(ticks, -ticks, -ticks, ticks);
    }
    /** Moves each wheel a set number of ticks using RUN_TO_POSITION, then stops. */

    private void moveByTicks(int fl, int fr, int bl, int br) {

        if (!opModeIsActive()) return;
        frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + fl);
        frontRight.setTargetPosition(frontRight.getCurrentPosition() + fr);
        backLeft.setTargetPosition(backLeft.getCurrentPosition() + bl);
        backRight.setTargetPosition(backRight.getCurrentPosition() + br);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(DRIVE_POWER);
        }
        // Wait until the motors arrive, with a 4 second safety timeout so we never get stuck.
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 4.0 &&
                (frontLeft.isBusy() || frontRight.isBusy() || backLeft.isBusy() || backRight.isBusy())) {
            telemetry.addData("Driving", "FL %d / %d", frontLeft.getCurrentPosition(), frontLeft.getTargetPosition());
            telemetry.update();
        }
        stopDrive();
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        sleep(100);  // tiny pause so the robot settles before the next move
    }
    /**
     * Turn in place to a heading using the IMU.
     * Positive degrees = counter-clockwise (left), negative = clockwise (right).
     */
    private void turnToHeading(double targetDeg) {
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 3.0) {
            double current = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double error = angleWrap(targetDeg - current);
            if (Math.abs(error) < 2.0) break;   // close enough (within 2 degrees)
            // Simple proportional control: turn faster when far away, slower when close.
            double power = Range.clip(error * 0.02, -TURN_POWER, TURN_POWER);
            if (Math.abs(power) < 0.1) power = Math.signum(power) * 0.1;  // minimum power so it doesn't stall
            // Turning left: left wheels backward, right wheels forward.
            frontLeft.setPower(-power);
            backLeft.setPower(-power);
            frontRight.setPower(power);
            backRight.setPower(power);
            telemetry.addData("Turning", "target %.1f  current %.1f", targetDeg, current);
            telemetry.update();
        }
        stopDrive();
        sleep(100);
    }
    /** Keeps an angle between -180 and 180 so the robot always turns the short way. */
    private double angleWrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }
    private void stopDrive() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
    //  SHOOTING
    /** Waits for the flywheel to spin up, then feeds POLLEN one at a time. */
    private void shootAll(int count) {
        shooter.setVelocity(SHOOTER_VELOCITY);
        // Wait for the flywheel to get up to speed (or until the spin-up time passes).
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SHOOTER_SPINUP_SEC
                && shooter.getVelocity() < SHOOTER_VELOCITY * 0.95) {
            telemetry.addData("Shooter", "spinning up: %.0f / %.0f", shooter.getVelocity(), SHOOTER_VELOCITY);
            telemetry.update();
        }
        for (int i = 1; i <= count && opModeIsActive(); i++) {
            feeder.setPosition(FEEDER_PUSH);   // push one POLLEN into the flywheel
            sleep(250);                         // TODO: tune - time for the servo to push
            feeder.setPosition(FEEDER_REST);    // pull back
            sleep(400);                         // TODO: tune - time for next POLLEN to drop + flywheel to recover
            telemetry.addData("Shooter", "Fired %d of %d", i, count);
            telemetry.update();
        }
        shooter.setVelocity(0);   // stop the flywheel to save battery
    }

} 