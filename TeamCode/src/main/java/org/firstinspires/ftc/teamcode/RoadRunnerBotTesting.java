package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp (name = "Bio Buzz Auto", group = "Autonomous")
public class RoadRunnerBotTesting extends LinearOpMode {

    private DcMotorEx outakeMotor, intakeMotor;
    private Servo gateServo, outtakeServo;

    // Shared PIDF Target Variables (Tunable in FTC Dashboard)
    public static double p = 0.000042;
    public static double i = 0.000001;
    public static double d = 0.0001;
    public static double f = 0.00049;
    public static double targetValue = 1350;

    @Override
    public void runOpMode() {
        // Initialize Hardware
        outakeMotor = hardwareMap.get(DcMotorEx.class, "outakeMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "frontMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        outtakeServo = hardwareMap.get(Servo.class, "outtakeServo");
        outtakeServo.setPosition(0.0);

        gateServo.setPosition(0.7);
        outtakeServo.setPosition(0.0);

        // Reverse motor direction so positive PID values spin the wheel forward
        outakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        outakeMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Robot starting position (X, Y, Heading)
        Pose2d initialPose = new Pose2d(0, 0, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);

        // Trajectory Setup: Shoot -> Strafe Left 20" -> Forward 90" -> Strafe Left 10"
        Action autoTrajectory = drive.actionBuilder(initialPose)


                .lineToX(30)



                .lineToY(30)
                .strafeTo(new Vector2d(0,0))

                .build();

        telemetry.addLine("Initialized and ready to run!");
        telemetry.update();
        waitForStart();

        if (isStopRequested()) return;

        Actions.runBlocking(autoTrajectory);
    }

    // =========================================================
    // ROADRUNNER ACTION: SHOOTING SEQUENCE
    // =========================================================
    public class ShootAction implements Action {
        private ElapsedTime actionTimer;
        private ElapsedTime pidTimer;
        private double lastError = 0;
        private double integralSum = 0;
        private boolean initialized = false;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                actionTimer = new ElapsedTime();
                pidTimer = new ElapsedTime();
                initialized = true;
            }

            double dt = pidTimer.seconds();
            pidTimer.reset();

            // Run PIDF velocity control loop for outtake motor
            if (dt > 0 && dt <= 0.5) {
                double currentVelocity = outakeMotor.getVelocity();
                double error = targetValue - currentVelocity;

                double fComponent = f * targetValue;
                double pComponent = p * error;
                integralSum += error * dt;
                double iComponent = i * integralSum;
                double dComponent = d * ((error - lastError) / dt);

                double power = fComponent + pComponent + iComponent + dComponent;
                power = Math.max(-1.0, Math.min(1.0, power));

                outakeMotor.setPower(power);
                lastError = error;

                packet.put("Auto Target", targetValue);
                packet.put("Auto Velocity", currentVelocity);
            }

            double time = actionTimer.seconds();

            // Sequence Timing State Machine
            if (time < 5.0) {
                intakeMotor.setPower(1.0);
                gateServo.setPosition(0.7);
                return true;
            } else if (time < 11.0) {
                gateServo.setPosition(0.4);
                return true;
            } else {
                outakeMotor.setPower(0);
                intakeMotor.setPower(0);
                gateServo.setPosition(0.7);
                return false;
            }
        }
    }
}