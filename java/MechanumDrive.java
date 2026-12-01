package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "MechanumDrive", group = "Linear Opmode")
public class MechanumDrive extends LinearOpMode {

    // fix this on the field tune this on the filed   
    static final double TARGET_CM = 40.0;     // distance you want from the wall
    static final double KP = 0.20;            // kp for distance stuff
    static final double MAX_ASSIST = 0.20;     // cap 
    static final double DEADBAND_CM = 2.0;    // too complicated for u to understand
    static final double MAX_VALID_CM = 150.0; // lowk useless

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "backRight");
        DistanceSensor wallSensor = hardwareMap.get(DistanceSensor.class, "sensor_distance");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1;
            double rx = gamepad1.right_stick_x;

            double dist = wallSensor.getDistance(DistanceUnit.CM);

            // hold left bumper
            if (gamepad1.left_bumper && dist < MAX_VALID_CM) {
                double error = dist - TARGET_CM;  
                if (Math.abs(error) > DEADBAND_CM) {
                    y = Range.clip(KP * error, -MAX_ASSIST, MAX_ASSIST);
                } else {
                    y = 0;
                }
            }

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

            frontLeft.setPower((y + x + rx) / denominator);
            backLeft.setPower((y - x + rx) / denominator);
            frontRight.setPower((y - x - rx) / denominator);
            backRight.setPower((y + x - rx) / denominator);

            telemetry.addData("wall (cm)", dist);
            telemetry.update();
        }
    }
}