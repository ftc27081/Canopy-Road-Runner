package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp(name="Mechanum DriveCode")
public class MechanumDriveCode extends LinearOpMode {

    private DcMotorEx flMotor, frMotor, blMotor, brMotor, outakeMotor, frontMotor;
    private Servo outtakeServo, gateServo,flowerRight,flowerLeft;

    private double lastError = 0;
    private double integralSum = 0;
    private final ElapsedTime pidTimer = new ElapsedTime();
    private final ElapsedTime stopTimer = new ElapsedTime();

    public int runMotor = 0; // 0 = off, 1 = running (close shot), 2 = stopping

    // PIDF & Target (Tunable in FTC Dashboard)
    public static double p = 0.000042;
    public static double i = 0.000001;
    public static double d = 0.0001;
    public static double f = 0.00047;
    public static double targetValue = 1350;

    static final double WHEEL_DIAMETER_INCHES = 1.504;
    static final double TICKS_PER_REV = 537.6;
    static final double COUNTS_PER_INCH = TICKS_PER_REV / (WHEEL_DIAMETER_INCHES * Math.PI);

    @Override
    public void runOpMode() {
        // Wrap telemetry so it sends data to BOTH Driver Station and FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        initialization();

        telemetry.addData("Status", "Waiting");
        telemetry.update();
        waitForStart();

        pidTimer.reset();

        while (opModeIsActive()) {
            drive();
            intake();
            gateControl();
            powerControl();
            nectarOutake();

            if (runMotor == 1) {
                updateWheelPID(outakeMotor, targetValue, p, i, d, f);
            } else if (runMotor == 2) {
                // Non-blocking 2-second spin-down
                if (stopTimer.seconds() < 2.0) {
                    outakeMotor.setPower(-0.01);
                } else {
                    outakeMotor.setPower(0);
                    runMotor = 0;
                }
            } else {
                outakeMotor.setPower(0);
            }

            telemetry.update();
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
            frontMotor.setPower(0); // Y now purely stops the intake
        }
    }

    public void updateWheelPID(DcMotorEx motor, double targetVel, double kP, double kI, double kD, double kF) {
        double dt = pidTimer.seconds();
        pidTimer.reset();

        if (dt <= 0 || dt > 0.5) {
            return;
        }

        double currentVelocity = motor.getVelocity();
        double error = targetVel - currentVelocity;

        double fComponent = kF * targetVel;
        double pComponent = kP * error;
        integralSum += error * dt;
        double iComponent = kI * integralSum;
        double derivative = (error - lastError) / dt;
        double dComponent = kD * derivative;

        double power = fComponent + pComponent + iComponent + dComponent;
        power = Math.max(-1.0, Math.min(1.0, power));
        motor.setPower(power);

        lastError = error;

        // Telemetry automatically feeds both DS and Dashboard graphs
        telemetry.addData("Loop Time (ms)", dt * 1000);
        telemetry.addData("Target", targetVel);
        telemetry.addData("Velocity", currentVelocity);
        telemetry.addData("Error", error);
        telemetry.addData("P", pComponent);
        telemetry.addData("I", iComponent);
        telemetry.addData("D", dComponent);
        telemetry.addData("F", fComponent);
    }

    public void powerControl() {
        if (gamepad2.a && runMotor != 1) {
            resetPIDState();
            runMotor = 1;
            outtakeServo.setPosition(0.0);
        } else if (gamepad2.x && runMotor != 2) {
            runMotor = 2;
            stopTimer.reset();
        }
    }

    public void nectarOutake(){
        if (gamepad2.b) {
            gateServo.setPosition(0.75);
            outakeMotor.setPower(1);
        }
    }
    private void resetPIDState() {
        integralSum = 0;
        lastError = 0;
        pidTimer.reset();
    }

    public void gateControl() {
        if (gamepad2.dpad_up) {
            gateServo.setPosition(0.7);
        } else if (gamepad2.dpad_down) {
            gateServo.setPosition(0.4);
        }
    }

    public void flowerIntake(){

        if (gamepad1.a){
            flowerLeft.setPosition(1);
            flowerRight.setPosition(-1);
        }
        if (gamepad1.b){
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
        //flowerRight = hardwareMap.get(Servo.class,"flowerRight");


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