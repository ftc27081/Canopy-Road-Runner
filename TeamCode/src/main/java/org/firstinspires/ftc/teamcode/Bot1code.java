package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp(name="Bot 1 code")
public class Bot1code extends LinearOpMode {

    private DcMotorEx flMotor, frMotor, blMotor, brMotor, outakeMotor, intakeMotor;
    private CRServo intakeFeeder;
    private Servo gateServo;

    // PIDF State Variables
    private double lastError = 0;
    private double integralSum = 0;
    private final ElapsedTime pidTimer = new ElapsedTime();
    private final ElapsedTime stopTimer = new ElapsedTime();

    public int runMotor = 0; // 0 = off, 1 = running (PID), 2 = stopping

    // PIDF & Target (Tunable in FTC Dashboard)
    public static double p = 0.012;
    public static double i = 0.0;
    public static double d = 0.0;
    public static double f = 0.00064;
    public static double targetValue = 1300; // Adjust for your shooter

    @Override
    public void runOpMode() {
        // Wrap telemetry for FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        initialization();

        telemetry.addData("Status", "Waiting");
        telemetry.update();
        waitForStart();

        pidTimer.reset();

        while (opModeIsActive()) {
            drive();
            intake();
            outtakeControl();
            gatecontrol();
            intakeFeeder();

            // State Machine for PID Shooter
            if (runMotor == 1) {
                updateWheelPID(outakeMotor, targetValue, p, i, d, f);
            } else if (runMotor == 2) {
                // Non-blocking spin-down (replaced your sleep(500) with a 0.5s timer)
                if (stopTimer.milliseconds() < 500) {
                    outakeMotor.setPower(-0.3);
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
        double yPower = 0.7 * gamepad1.left_stick_y;   // forward and back
        double yaw = 0.7 * gamepad1.right_stick_x;     // turning
        double xPower = 0.7 * gamepad1.left_stick_x;   // drive

        double frPower = yPower + xPower + yaw;
        double flPower = yPower - xPower - yaw;
        double brPower = yPower - xPower + yaw;
        double blPower = yPower + xPower - yaw;

        double maxPower = Math.max(Math.max(Math.abs(flPower), Math.abs(frPower)), Math.max(Math.abs(blPower), Math.abs(brPower)));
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
            intakeMotor.setPower(0.5);
        } else if (gamepad2.left_bumper) {
            intakeMotor.setPower(-0.5);
        } else if (gamepad2.y) {
            intakeMotor.setPower(0);
        }
    }

    // Replaced your blocking outtake() with state-setting logic
    public void outtakeControl() {
        if (gamepad2.a && runMotor != 1) {
            resetPIDState();
            runMotor = 1;
        } else if (gamepad2.x && runMotor != 2) {
            runMotor = 2;
            stopTimer.reset();
        }
    }

    public void intakeFeeder() {
        intakeFeeder.setPower(gamepad2.right_trigger);
    }

    public void gatecontrol() {
        if (gamepad1.a) {
            gateServo.setPosition(1);
        } else if (gamepad1.b) {
            gateServo.setPosition(0.1);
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

        // Clamp power and set negative if your motor needs to spin in reverse like your original code implied
        power = Math.max(-1.0, Math.min(1.0, power));
        motor.setPower(power);

        lastError = error;

        telemetry.addData("Loop Time (ms)", dt * 1000);
        telemetry.addData("Target", targetVel);
        telemetry.addData("Velocity", currentVelocity);
        telemetry.addData("Error", error);
        telemetry.addData("P", pComponent);
        telemetry.addData("I", iComponent);
        telemetry.addData("D", dComponent);
        telemetry.addData("F", fComponent);
    }

    private void resetPIDState() {
        integralSum = 0;
        lastError = 0;
        pidTimer.reset();
    }

    public void initialization() {
        flMotor = hardwareMap.get(DcMotorEx.class, "flMotor");
        frMotor = hardwareMap.get(DcMotorEx.class, "frMotor");
        blMotor = hardwareMap.get(DcMotorEx.class, "blMotor");
        brMotor = hardwareMap.get(DcMotorEx.class, "brMotor");
        outakeMotor = hardwareMap.get(DcMotorEx.class, "outakeMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class,"frontMotor");
        intakeFeeder = hardwareMap.get(CRServo.class,"frontServo");
        gateServo = hardwareMap.get(Servo.class,"gateServo");

        frMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        brMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        flMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        frMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        blMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        brMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        // Required for custom PIDF
        outakeMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }
}