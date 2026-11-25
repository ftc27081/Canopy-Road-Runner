package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name="Mechanum DriveCode")
public class MechanumDriveCode extends LinearOpMode {

    private DcMotorEx flMotor, frMotor, blMotor, brMotor, outakeMotor, frontMotor;
    private Servo outtakeServo, gateServo, flowerRight, flowerLeft;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        initialization();

        telemetry.addData("Status", "Waiting");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            drive();
            intake();
            gateControl();
            outtakeControl();

            telemetry.update();
        }
    }

    public void outtakeControl() {
        if(gamepad2.a){
            outakeMotor.setPower(0.6);
        }

        if (gamepad2.b){
            outakeMotor.setPower(-0.2);
            sleep(500);
            outakeMotor.setPower(0);
        }


    }

    public void drive() {
        double yPower = 0.7 * -gamepad1.left_stick_y;
        double xPower = 0.7 * -gamepad1.left_stick_x;
        double yaw = 0.7 * gamepad1.right_stick_x;

        double frPower = yPower + xPower + yaw;
        double flPower = yPower - xPower - yaw;
        double brPower = yPower - xPower + yaw;
        double blPower = yPower + xPower - yaw;

        double maxPower = Math.max(
                Math.max(Math.abs(flPower), Math.abs(frPower)),
                Math.max(Math.abs(blPower), Math.abs(brPower))
        );

        if (maxPower > 1.0) {
            flPower /= maxPower;
            blPower /= maxPower;
            frPower /= maxPower;
            brPower /= maxPower;
        }

        flMotor.setPower(flPower);
        frMotor.setPower(frPower);
        blMotor.setPower(blPower);
        brMotor.setPower(brPower);
    }

    public void intake() {
        if (gamepad2.right_bumper) {
            frontMotor.setPower(0.6);
        } else if (gamepad2.left_bumper) {
            frontMotor.setPower(-0.6);
        } else if (gamepad2.y) {
            frontMotor.setPower(0);
        }
    }

    public void gateControl() {
        if (gamepad2.dpad_up) {
            gateServo.setPosition(0.7);
        } else if (gamepad2.dpad_down) {
            gateServo.setPosition(0.4);
        }
    }

    public void flowerIntake() {
        if (gamepad1.a) {
            flowerLeft.setPosition(1);
            flowerRight.setPosition(-1);
        }
        if (gamepad1.b) {
            flowerLeft.setPosition(-1);
            flowerRight.setPosition(1);
        }
    }

    public void initialization() {
        flMotor = hardwareMap.get(DcMotorEx.class, "flMotor");
        frMotor = hardwareMap.get(DcMotorEx.class, "frMotor");
        blMotor = hardwareMap.get(DcMotorEx.class, "blMotor");
        brMotor = hardwareMap.get(DcMotorEx.class, "brMotor");
        outakeMotor = hardwareMap.get(DcMotorEx.class, "outakeMotor");
        frontMotor = hardwareMap.get(DcMotorEx.class, "frontMotor");
        outtakeServo = hardwareMap.get(Servo.class, "outtakeServo");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        // flowerLeft = hardwareMap.get(Servo.class,"flowerLeft");
        // flowerRight = hardwareMap.get(Servo.class,"flowerRight");

        frMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        brMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        outakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        flMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        frMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        blMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        brMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        outakeMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }
}