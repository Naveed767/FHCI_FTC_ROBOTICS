package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * BLUE - PARK ONLY
 * Drives forward for DRIVE_SEC, then stops. That's it.
 * Place the robot so that driving straight forward for 1 second ends PARTLY inside the
 * LOADING ZONE, and NOT touching a wall (or the 3 LEAVE points are lost).
 */
@Autonomous(name = "Blue - Park Only", group = "BIOBUZZ",
        preselectTeleOp = "BIOBUZZ Starter Bot - Tank & PID + AprilTag")
public class BlueParkAuto extends LinearOpMode {

    // ---------------- TUNE ME ----------------
    static final double DRIVE_SEC   = 2.5;   // how long to drive. Longer = farther.
    static final double DRIVE_POWER = 0.5;   // + = the robot's front (like pushing both sticks up).
                                             // Set to -0.5 to drive toward the shooter instead.

    @Override
    public void runOpMode() {
        // Same names and directions as the TeleOp
        DcMotor leftDrive  = hardwareMap.get(DcMotor.class, "leftDrive");
        DcMotor rightDrive = hardwareMap.get(DcMotor.class, "rightDrive");
        leftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Alliance", "BLUE - park only");
        telemetry.addData("Plan", "drive %.1f s at power %.1f, then stop", DRIVE_SEC, DRIVE_POWER);
        telemetry.update();

        waitForStart();

        // Drive straight for DRIVE_SEC
        ElapsedTime timer = new ElapsedTime();
        leftDrive.setPower(DRIVE_POWER);
        rightDrive.setPower(DRIVE_POWER);
        while (opModeIsActive() && timer.seconds() < DRIVE_SEC) {
            telemetry.addData("Driving", "%.1f / %.1f s", timer.seconds(), DRIVE_SEC);
            telemetry.update();
        }

        // Stop and stay parked
        leftDrive.setPower(0);
        rightDrive.setPower(0);
        telemetry.addData("Status", "DONE - parked");
        telemetry.update();
        while (opModeIsActive()) idle();
    }
}
