package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "BIOBUZZ Starter Bot - Levels", group = "Linear Opmode")
public class BioBuzzStarterBotDriveV2 extends LinearOpMode {
    //Test Commit
    // Actuator positions
    static final double ACTUATOR_UP = 1.0;
    static final double ACTUATOR_DOWN = 0.32;

    // Intake speed change per D-pad press
    static final double SPEED_STEP = 100.0;

    // Intake speed limits
    static final double MIN_SPEED = 0.0;
    static final double MAX_INTAKE_LIMIT = 2500.0;

    // How far a trigger must be pulled to count as pressed
    static final double TRIGGER_THRESHOLD = 0.5;

    // Flywheel levels (level 1 to 5)
    static final double[] FLYWHEEL_LEVELS = {1550.0, 1600.0, 1650.0, 1700.0, 1800.0};

    // Starting level and Back button level
    static final int DEFAULT_LEVEL = 3;

    // Preset buttons
    static final int PRESET_X_LEVEL = 2;   // close shot
    static final int PRESET_Y_LEVEL = 4;   // mid shot
    static final int PRESET_B_LEVEL = 5;   // far shot

    // Drive pause time after a level change
    static final double LEVEL_CHANGE_PAUSE_SECONDS = 1.0;

    // PID gains
    static final double FLY_KP = 0.012;
    static final double FLY_KI = 0.01;
    static final double FLY_KD = 0.0;
    static final double FLY_KF = 1./1800.;

    static final double INTAKE_KP = 0.001;
    static final double INTAKE_KI = 0.0;
    static final double INTAKE_KD = 0.0;
    static final double INTAKE_KF = 0.000625;

    // Velocity PID controller
    static class VelocityPID {
        final double kP, kI, kD, kF;
        double integral = 0;
        double lastError = 0;
        boolean first = true;

        VelocityPID(double kP, double kI, double kD, double kF) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
        }

        void reset() {
            integral = 0;
            lastError = 0;
            first = true;
        }

        // Returns motor power (-1 to 1)
        double update(double target, double measured, double dt) {
            double error = target - measured;

            // Integral (limited)
            integral += error * dt;
            if (kI != 0) {
                double limit = 0.3 / Math.abs(kI);
                integral = Range.clip(integral, -limit, limit);
            }

            // Derivative
            double derivative = (first || dt <= 0) ? 0 : (error - lastError) / dt;
            first = false;
            lastError = error;

            double output = kF * target + kP * error + kI * integral + kD * derivative;
            return Range.clip(output, -1.0, 1.0);
        }
    }

    @Override
    public void runOpMode() {
        DcMotor leftDrive = hardwareMap.get(DcMotor.class, "leftDrive");
        DcMotor rightDrive = hardwareMap.get(DcMotor.class, "rightDrive");

        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "Intake");
        DcMotorEx flyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");

        Servo fwActuator = hardwareMap.get(Servo.class, "fwActuator");

        leftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        fwActuator.setDirection(Servo.Direction.REVERSE);

        leftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // PID controls the power, so no built-in controller
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flyWheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Flywheel coasts when released
        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        VelocityPID flywheelPID = new VelocityPID(FLY_KP, FLY_KI, FLY_KD, FLY_KF);
        VelocityPID intakePID = new VelocityPID(INTAKE_KP, INTAKE_KI, INTAKE_KD, INTAKE_KF);

        // Current flywheel level
        int flywheelLevel = DEFAULT_LEVEL;

        // Current intake speed
        double intakeMaxVelocity = 1500.0;

        // Time the drive pause ends
        double drivePauseUntil = 0.0;

        // Last loop's button states
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        boolean lastDpadRight = false;
        boolean lastDpadLeft = false;
        boolean lastX = false;
        boolean lastY = false;
        boolean lastB = false;
        boolean lastBack = false;

        ElapsedTime timer = new ElapsedTime();

        waitForStart();
        timer.reset();

        while (opModeIsActive()) {

            // Time since last loop
            double dt = timer.seconds();
            timer.reset();

            // 1. Arcade drive
            double drive = -gamepad1.left_stick_y;
            double turn  =  gamepad1.right_stick_x;

            double leftPower  = Range.clip(drive + turn, -1.0, 1.0);
            double rightPower = Range.clip(drive - turn, -1.0, 1.0);

            // Stop drive during the pause
            boolean drivePaused = getRuntime() < drivePauseUntil;
            if (drivePaused) {
                leftPower = 0.0;
                rightPower = 0.0;
            }

            leftDrive.setPower(leftPower);
            rightDrive.setPower(rightPower);

            // 2. Actuator (hold A = up)
            if (gamepad1.a) {
                fwActuator.setPosition(ACTUATOR_UP);
            } else {
                fwActuator.setPosition(ACTUATOR_DOWN);
            }

            // 3. Flywheel levels
            int previousLevel = flywheelLevel;

            if (gamepad1.dpad_up && !lastDpadUp) {
                flywheelLevel++;
            }
            if (gamepad1.dpad_down && !lastDpadDown) {
                flywheelLevel--;
            }
            if (gamepad1.x && !lastX) {
                flywheelLevel = PRESET_X_LEVEL;
            }
            if (gamepad1.y && !lastY) {
                flywheelLevel = PRESET_Y_LEVEL;
            }
            if (gamepad1.b && !lastB) {
                flywheelLevel = PRESET_B_LEVEL;
            }
            if (gamepad1.back && !lastBack) {
                flywheelLevel = DEFAULT_LEVEL;
            }
            flywheelLevel = Range.clip(flywheelLevel, 1, FLYWHEEL_LEVELS.length);

            // Start drive pause if level changed
            if (flywheelLevel != previousLevel) {
                drivePauseUntil = getRuntime() + LEVEL_CHANGE_PAUSE_SECONDS;
            }

            // Speed for the current level
            double flywheelMaxVelocity = FLYWHEEL_LEVELS[flywheelLevel - 1];

            // Intake speed (D-pad right/left)
            if (gamepad1.dpad_right && !lastDpadRight) {
                intakeMaxVelocity += SPEED_STEP;
            }
            if (gamepad1.dpad_left && !lastDpadLeft) {
                intakeMaxVelocity -= SPEED_STEP;
            }
            intakeMaxVelocity = Range.clip(intakeMaxVelocity, MIN_SPEED, MAX_INTAKE_LIMIT);

            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;
            lastDpadRight = gamepad1.dpad_right;
            lastDpadLeft = gamepad1.dpad_left;
            lastX = gamepad1.x;
            lastY = gamepad1.y;
            lastB = gamepad1.b;
            lastBack = gamepad1.back;

            // 4. Intake (bumpers)
            double targetIntakeVelocity = 0.0;
            if (gamepad1.right_bumper) {
                targetIntakeVelocity = intakeMaxVelocity;
            } else if (gamepad1.left_bumper) {
                targetIntakeVelocity = -intakeMaxVelocity;
            }

            double intakeVelocity = intake.getVelocity();
            double intakeOutput;
            if (targetIntakeVelocity == 0.0) {
                intakePID.reset();
                intakeOutput = 0.0;
            } else {
                intakeOutput = intakePID.update(targetIntakeVelocity, intakeVelocity, dt);
            }
            intake.setPower(intakeOutput);

            // 5. Flywheel (triggers)
            double targetFlywheelVelocity = 0.0;
            if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
                targetFlywheelVelocity = flywheelMaxVelocity;
            } else if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
                targetFlywheelVelocity = -flywheelMaxVelocity;
            }

            double flywheelVelocity = -flyWheel.getVelocity();
            double flywheelOutput;
            if (targetFlywheelVelocity == 0.0) {
                flywheelPID.reset();
                flywheelOutput = 0.0;
            } else {
                flywheelOutput = flywheelPID.update(targetFlywheelVelocity, flywheelVelocity, dt);
            }
            flyWheel.setPower(flywheelOutput);

            // Telemetry
            telemetry.addData("FLYWHEEL LEVEL", flywheelLevel + " / " + FLYWHEEL_LEVELS.length);
            telemetry.addData("Drive Paused", drivePaused);
            telemetry.addData("leftPower", leftPower);
            telemetry.addData("rightPower", rightPower);
            telemetry.addData("Intake Max Speed", intakeMaxVelocity);
            telemetry.addData("Intake Target", targetIntakeVelocity);
            telemetry.addData("Intake Actual", intakeVelocity);
            telemetry.addData("Intake Power", intakeOutput);
            telemetry.addData("Flywheel Max Speed", flywheelMaxVelocity);
            telemetry.addData("Flywheel Target", targetFlywheelVelocity);
            telemetry.addData("Flywheel Actual", flywheelVelocity);
            telemetry.addData("Flywheel Power", flywheelOutput);
            telemetry.update();
        }
    }
}


