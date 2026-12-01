package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Arrays;

/*
 * ==========================================================================================
 *  BIOBUZZ 2026-27  -  SHARED AUTONOMOUS (used by BOTH BlueAuto.java and RedAuto.java)
 * ==========================================================================================
 *
 *  WHY ONE SHARED FILE?
 *    The BIOBUZZ field is ROTATED 180 degrees between red and blue (not mirrored).
 *    So if you place the robot in the matching spot, the robot does the EXACT SAME moves
 *    on both sides. Fix a bug here once and both autos get the fix.
 *
 *  WHERE TO PLACE THE ROBOT:
 *      The shooter is on the BACK of the robot, so the robot starts with its FRONT against
 *      the wall and its BACK (shooter) facing the HIVE, with our CELL straight ahead.
 *      Put it in the same spot every match: every move below is timed from there.
 *
 *  THE PLAN (30 second AUTO). Every move is TIMED (no gyro, no encoder distances):
 *
 *      STEP 1  Drive toward the HIVE for 0.5 s, then stop ............ LEAVE (3 pts)
 *      STEP 2  SHOOT: the servo gate opens, the flywheel turns on and the intake runs in
 *              REVERSE, all at the same moment, for 3.5 s. Then flywheel + intake stop.
 *      STEP 3  Turn LEFT for 1.5 s
 *      STEP 4  Drive forward for 3 s
 *      STEP 5  Turn RIGHT for 1.5 s
 *      STEP 6  Drive forward to the LOADING ZONE ........................ PARK (5 pts)
 *
 *  "Forward" in this file always means toward the SHOOTER side (see SHOOTER_FACES_BACK).
 *  Timed moves go a little less far when the battery is low: use a charged battery.
 *
 *  SHOOTER SPEED: the camera measures how far our CELL's AprilTags are, and the flywheel
 *  speed is picked from the distance table in ShooterAim.java (shared with the TeleOp).
 *  The PID holds that speed. If the camera is broken or unplugged, the auto does NOT crash:
 *  it shoots at SHOOTER_VELOCITY and still parks.
 *
 *  TESTING TIP: press INIT (not PLAY). The Driver Station shows which tag numbers the camera
 *  sees right now. If it sees your CELL's tags there, the flywheel speed will follow them.
 *
 *  HOW TO FIX THINGS:
 *      Every number you might need to change is in the "TUNE ME" boxes right below.
 * ==========================================================================================
 */
public abstract class BioBuzzAutoBase extends LinearOpMode {

    // ##########################################################################################
    // #  TUNE ME  (1 of 5)  -  HARDWARE NAMES                                                  #
    // #  These must match the names in your Robot Configuration on the Driver Station EXACTLY. #
    // ##########################################################################################
    // Same names as the TeleOp, so both programs run on the same Robot Configuration.
    static final String LEFT_DRIVE_NAME  = "leftDrive";
    static final String RIGHT_DRIVE_NAME = "rightDrive";
    static final String SHOOTER_NAME     = "FlyWheel";
    static final String GATE_NAME        = "fwActuator";   // servo gate in front of the flywheel
    static final String INTAKE_NAME      = "Intake";
    static final String CAMERA_NAME      = "Webcam 1";     // the Logitech webcam

    // ##########################################################################################
    // #  TUNE ME  (2 of 5)  -  DIRECTIONS                                                      #
    // ##########################################################################################

    // Directions match the TeleOp. If the robot drives backwards or spins when it should
    // go straight, flip REVERSE_LEFT_SIDE / REVERSE_RIGHT_SIDE.
    static final boolean REVERSE_LEFT_SIDE  = true;   // TeleOp: leftDrive REVERSE
    static final boolean REVERSE_RIGHT_SIDE = false;
    static final boolean REVERSE_SHOOTER    = false;
    static final boolean REVERSE_GATE       = true;   // TeleOp: fwActuator REVERSE

    // The shooter launches out of the BACK of the robot. With this true, the auto treats the
    // shooter side as the front: "drive forward" moves toward the shooter, and "turn left"
    // is left as seen from behind the shooter. So the first move off the wall is BACKWARD.
    static final boolean SHOOTER_FACES_BACK = true;

    // ##########################################################################################
    // #  TUNE ME  (3 of 5)  -  SHOOTER                                                         #
    // ##########################################################################################

    // Servo gate positions. It stays CLOSED until the shot, then OPENS and stays open.
    // If the gate does the opposite, swap these two numbers.
    static final double GATE_CLOSED        = 1.0;
    static final double GATE_OPEN          = 0.0;

    // SHOOTING: gate open + flywheel on + intake in reverse, all at once, for SHOOT_SEC.
    // Raise SHOOT_SEC if POLLEN is still left in the robot afterwards.
    static final double SHOOT_SEC          = 3.5;
    static final double INTAKE_FEED_POWER  = -0.9; // - = reverse (TeleOp left bumper). Pushes POLLEN in.

    static final double SHOOTER_VELOCITY   = 1800; // ticks/second. BACKUP speed, used until the camera
                                                   // sees a tag (or always, if the camera is off).
                                                   // The real speeds come from the table in ShooterAim.java.

    // The FlyWheel encoder reads NEGATIVE when spinning forward (the TeleOp flips it too).
    // If "Shooter target / actual" ever shows actual negative while it spins, flip this.
    static final boolean FLIP_SHOOTER_READING = true;

    // Shooter PID gains and the distance -> speed table are in ShooterAim.java (shared with TeleOp).

    // ##########################################################################################
    // #  TUNE ME  (4 of 5)  -  CAMERA (picks the flywheel speed)                               #
    // ##########################################################################################

    // Set to false to switch the camera off: the flywheel then always uses SHOOTER_VELOCITY.
    static final boolean USE_CAMERA = true;

    // The CELL tags are small (3.25 in) and face DOWN from the bottom of the CELL, so the camera
    // sees them small and tilted. Decimation 1 = look at the full-size picture: finds small /
    // far tags, a bit slower. (The FTC default is 2, which halves the picture first.)
    static final float  TAG_DECIMATION   = 1;
    static final int    CAMERA_WIDTH_PX  = 640;   // camera picture size
    static final int    CAMERA_HEIGHT_PX = 480;

    // Our CELL's tags on the side of the HIVE we start on (BIOBUZZ manual, section 9.9).
    static final int[] BLUE_CELL_TAGS = {42, 43, 44, 45};  // blue CELL, rear side
    static final int[] RED_CELL_TAGS  = {34, 35, 36, 37};  // red CELL, audience side

    // ##########################################################################################
    // #  TUNE ME  (5 of 5)  -  THE PATH  (all timed; same numbers work for BLUE and RED)        #
    // #                                                                                        #
    // #     START --0.5 s forward--> SHOOT 3.5 s --turn LEFT 1.5 s--> forward 3 s              #
    // #           --turn RIGHT 1.5 s--> forward into the LOADING ZONE                          #
    // #                                                                                        #
    // #  Change in small steps (0.1 - 0.2 s) and test after each change.                       #
    // ##########################################################################################
    static final double DRIVE_POWER  = 0.5;   // 0.0 - 1.0, for every forward move
    static final double TURN_POWER   = 0.3;   // 0.0 - 1.0, for both turns

    static final double LEAVE_SEC         = 0.5;   // STEP 1: forward toward the HIVE before shooting
    static final double TURN_LEFT_SEC     = 1.5;   // STEP 3: turns too far -> lower it, not far enough -> raise it
    static final double FIRST_FORWARD_SEC = 3.0;   // STEP 4
    static final double TURN_RIGHT_SEC    = 1.5;   // STEP 5: aim for the same angle as the left turn
    static final double PARK_FORWARD_SEC  = 3.0;   // STEP 6: into the LOADING ZONE. Raise it if the
                                                   // robot stops short, lower it if it goes past.

    //  !! Never end touching a wall: LEAVE is checked at the END of AUTO, and touching the
    //  !! wall then loses the 3 LEAVE points. Only part of the robot needs to be in the zone.

    // ==========================================================================================
    // ==========================  NO NEED TO EDIT BELOW THIS LINE  =============================
    // ==========================================================================================

    private DcMotor leftDrive, rightDrive;
    private DcMotorEx shooter;
    private DcMotor intake;
    private Servo gate;
    private VisionPortal visionPortal;      // null = no camera
    private AprilTagProcessor aprilTag;     // null = no camera
    private final ElapsedTime stepTimer  = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private String currentStep = "INIT";

    // Shooter PID state (the PID class itself lives in ShooterAim.java)
    private ShooterAim.VelocityPID shooterPID;
    private double shooterTarget = 0;                         // ticks/second we want (0 = off)
    private double shooterPower = 0;                          // last power the PID sent
    private final ElapsedTime shooterTimer = new ElapsedTime(); // time between PID updates

    // Distance -> speed (shared with the TeleOp)
    private final ShooterAim aim = new ShooterAim();
    private int[] aimTags = new int[0];                       // our CELL's tag numbers

    /** BlueAuto returns false, RedAuto returns true. */
    protected abstract boolean isRed();

    // ------------------------------------------------------------------------------------------
    //  MAIN PROGRAM  -  read this top to bottom, it is the whole autonomous
    // ------------------------------------------------------------------------------------------
    @Override
    public void runOpMode() {
        initHardware();
        initCamera();
        aimTags = isRed() ? RED_CELL_TAGS : BLUE_CELL_TAGS;

        // While waiting for PLAY: show what the camera sees, so you can check the mount angle.
        while (opModeInInit()) {
            telemetry.addData("Alliance", isRed() ? "RED" : "BLUE");
            telemetry.addData("Start", "FRONT on wall, shooter (back) facing HIVE, CELL straight ahead");
            telemetry.addData("Check", "robot touches 4 POLLEN, NOT in LOADING ZONE");
            telemetry.addData("CAMERA", cameraStatus());
            telemetry.addData("Tags seen now", tagsSeenNow());
            telemetry.addData("Want to see", Arrays.toString(aimTags));
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            closeCamera();
            return;
        }
        matchTimer.reset();

        // ---- STEP 1: forward toward the HIVE (LEAVE) ----------------------------------------
        step("1. Forward toward HIVE");
        driveForTime(LEAVE_SEC, DRIVE_POWER);

        // ---- STEP 2: SHOOT (robot stopped) --------------------------------------------------
        step("2. SHOOT - gate open, flywheel on, intake reverse");
        shoot();
        closeCamera();

        // ---- STEPS 3-6: PARK (all timed) ----------------------------------------------------
        step("3. Turn LEFT");
        turnForTime(TURN_LEFT_SEC, TURN_POWER);           // + = left
        step("4. Forward");
        driveForTime(FIRST_FORWARD_SEC, DRIVE_POWER);
        step("5. Turn RIGHT");
        turnForTime(TURN_RIGHT_SEC, -TURN_POWER);         // - = right
        step("6. Forward into LOADING ZONE");
        driveForTime(PARK_FORWARD_SEC, DRIVE_POWER);

        stopDrive();
        step("DONE");
        while (opModeIsActive()) {
            idle();
        }
    }

    // ------------------------------------------------------------------------------------------
    //  SHOOTING
    // ------------------------------------------------------------------------------------------

    /**
     * Opens the gate, turns the flywheel on and runs the intake in reverse, all at the same
     * moment, for SHOOT_SEC. Then stops the flywheel and the intake. The gate stays open.
     */
    private void shoot() {
        gate.setPosition(GATE_OPEN);                  // gate open (stays open for the rest of auto)
        setShooterTarget(SHOOTER_VELOCITY);           // flywheel on (the camera fixes the speed)
        intake.setPower(INTAKE_FEED_POWER);           // intake in reverse: pushes POLLEN in

        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < SHOOT_SEC) {
            updateShooter();                          // PID holds the speed, recovers after each ball
            telemetry.addData("Step", currentStep);
            telemetry.addData("Shooting", "%.1f / %.1f s", stepTimer.seconds(), SHOOT_SEC);
            addShooterTelemetry();
            telemetry.update();
        }

        setShooterTarget(0);                          // flywheel off
        intake.setPower(0);                           // intake off
    }

    /** Sets the flywheel speed we want. 0 turns it off and clears the PID. */
    private void setShooterTarget(double ticksPerSec) {
        shooterTarget = ticksPerSec;
        if (ticksPerSec == 0) {
            shooterPID.reset();
            shooterPower = 0;
            shooter.setPower(0);
        }
        shooterTimer.reset();   // so the first dt isn't the whole time since the last update
    }

    /** Runs the shooter PID once. Must be called often (every loop) while the shooter is on. */
    private void updateShooter() {
        double dt = shooterTimer.seconds();
        shooterTimer.reset();
        if (shooterTarget == 0) return;

        // Re-pick the speed from the tag distance (if a tag is in view)
        updateSpeedFromCamera();

        // If updates were paused for a while, don't let one huge dt blow up the integral
        dt = Math.min(dt, 0.1);

        shooterPower = shooterPID.update(shooterTarget, shooterVelocity(), dt);
        shooter.setPower(shooterPower);
    }

    /** Reads the newest camera frame and changes the shooter target to match the distance. */
    private void updateSpeedFromCamera() {
        if (aprilTag == null) return;   // no camera: stay at the backup speed
        aim.update(aprilTag.getDetections(), aimTags);
        // No trim in auto. The PID isn't reset, so it just moves smoothly to the new speed.
        shooterTarget = aim.adjustSpeed(shooterTarget, 0);
    }

    /** Shooter speed in ticks/second, flipped if needed so "forward" reads positive. */
    private double shooterVelocity() {
        double v = shooter.getVelocity();
        return FLIP_SHOOTER_READING ? -v : v;
    }

    /** Shooter lines on the Driver Station, so you can see the speed live. */
    private void addShooterTelemetry() {
        telemetry.addData("Shooter target / actual", "%.0f / %.0f tps",
                shooterTarget, shooterVelocity());
        telemetry.addData("Shooter Speed Change", "%s (%.1f s ago)",
                aim.getLastChange(), aim.secondsSinceChange());
        if (aim.isTagVisible()) {
            telemetry.addData("Tag Distance", "ID %d  %.1f in via %s",
                    aim.getTagId(), aim.getSmoothedDistance(), aim.getSource());
        } else {
            telemetry.addData("Tag Distance", "no tag - holding %.0f tps", shooterTarget);
        }
    }

    // ------------------------------------------------------------------------------------------
    //  DRIVING (all timed)
    // ------------------------------------------------------------------------------------------

    /** Drives forward (toward the shooter) at the given power for `seconds`, then stops. */
    private void driveForTime(double seconds, double power) {
        runForTime(seconds, power, power);
    }

    /** Turns in place for `seconds`. + power = turn LEFT, - power = turn RIGHT. */
    private void turnForTime(double seconds, double power) {
        runForTime(seconds, -power, power);   // left side backward + right side forward = left turn
    }

    /** Sets both drive sides, waits `seconds`, then stops and lets the robot settle. */
    private void runForTime(double seconds, double leftPower, double rightPower) {
        if (!opModeIsActive()) return;
        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);

        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < seconds) {
            telemetry.addData("Step", currentStep);
            telemetry.addData("Moving", "%.1f / %.1f s", stepTimer.seconds(), seconds);
            telemetry.addData("Time", "%.1f s", matchTimer.seconds());
            telemetry.update();
        }
        stopDrive();
        sleep(150);   // let the robot settle before the next move
    }

    private void stopDrive() {
        leftDrive.setPower(0);
        rightDrive.setPower(0);
    }

    // ------------------------------------------------------------------------------------------
    //  CAMERA
    // ------------------------------------------------------------------------------------------
    private void initCamera() {
        if (!USE_CAMERA) return;
        try {
            // Distances come back in inches (the speed table in ShooterAim uses inches)
            aprilTag = new AprilTagProcessor.Builder()
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, CAMERA_NAME))
                    .setCameraResolution(new Size(CAMERA_WIDTH_PX, CAMERA_HEIGHT_PX))
                    .addProcessor(aprilTag)
                    .build();
            aprilTag.setDecimation(TAG_DECIMATION);   // full-size picture: finds small tags
        } catch (Exception e) {
            // Camera missing or misnamed: keep going without it instead of crashing the auto.
            aprilTag = null;
            visionPortal = null;
        }
    }

    private void closeCamera() {
        if (visionPortal != null) visionPortal.close();
        visionPortal = null;
        aprilTag = null;
    }

    private String cameraStatus() {
        if (!USE_CAMERA) return "OFF (USE_CAMERA = false) - flywheel uses SHOOTER_VELOCITY";
        if (visionPortal == null) return "OFF - '" + CAMERA_NAME + "' not found, flywheel uses SHOOTER_VELOCITY";
        return visionPortal.getCameraState().toString();
    }

    private String tagsSeenNow() {
        if (aprilTag == null) return "-";
        StringBuilder sb = new StringBuilder();
        for (AprilTagDetection d : aprilTag.getDetections()) sb.append(d.id).append(' ');
        return sb.length() == 0 ? "none" : sb.toString();
    }

    // ------------------------------------------------------------------------------------------
    //  SETUP
    // ------------------------------------------------------------------------------------------
    private void initHardware() {
        DcMotor physicalLeft  = hardwareMap.get(DcMotor.class, LEFT_DRIVE_NAME);
        DcMotor physicalRight = hardwareMap.get(DcMotor.class, RIGHT_DRIVE_NAME);
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        intake  = hardwareMap.get(DcMotor.class,   INTAKE_NAME);
        gate    = hardwareMap.get(Servo.class,     GATE_NAME);

        // Shooter on the back: drive the robot as if the back were the front.
        // Flip both motors (so + power moves toward the shooter) and swap the sides
        // (the robot's left, seen from behind the shooter, is its physical right wheel).
        boolean flipLeft  = REVERSE_LEFT_SIDE  ^ SHOOTER_FACES_BACK;
        boolean flipRight = REVERSE_RIGHT_SIDE ^ SHOOTER_FACES_BACK;
        physicalLeft.setDirection(flipLeft ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        physicalRight.setDirection(flipRight ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        leftDrive  = SHOOTER_FACES_BACK ? physicalRight : physicalLeft;
        rightDrive = SHOOTER_FACES_BACK ? physicalLeft  : physicalRight;

        // Timed driving: plain power, no encoder control. Brake so each move stops crisply.
        for (DcMotor m : new DcMotor[]{leftDrive, rightDrive}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        shooter.setDirection(REVERSE_SHOOTER ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // Our PID sets the power itself. The encoder still counts ticks, so getVelocity()
        // works. (RUN_USING_ENCODER would make the built-in controller fight ours.)
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // flywheel coasts to a stop
        shooterPID = ShooterAim.VelocityPID.flywheel();   // same gains as the TeleOp

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        gate.setDirection(REVERSE_GATE ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        gate.setPosition(GATE_CLOSED);                    // closed until the shot
    }

    /** Shows which step is running on the Driver Station, so you can see where it got stuck. */
    private void step(String name) {
        currentStep = name;
        telemetry.addData("Alliance", isRed() ? "RED" : "BLUE");
        telemetry.addData("Step", name);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.update();
    }
}