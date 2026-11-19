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
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@Autonomous(name = "Bio Buzz Auto Diagonal", group = "Autonomous")
public class BioBuzzAutoDiagonal extends LinearOpMode {

    private DcMotorEx outakeMotor, intakeMotor;
    private Servo gateServo,outtakeServo;

    // Shared PIDF Target Variables (Tunable in FTC Dashboard)
    public static double p = 0.000042;
    public static double i = 0.000001;
    public static double d = 0.0001;
    public static double f = 0.00047;
    public static double targetValue = 1350;

    @Override
    public void runOpMode() {
        // Initialize Hardware
        outakeMotor = hardwareMap.get(DcMotorEx.class, "outakeMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "frontMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        gateServo.setPosition(0.7);
        outtakeServo = hardwareMap.get(Servo.class, "outtakeServo");
        outtakeServo.setPosition(0.0);

        // Reverse motor direction so positive PID values spin the wheel forward
        outakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        outakeMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Robot starting position (X, Y, Heading)
        Pose2d initialPose = new Pose2d(0, 0, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);

        // Trajectory Setup: Shoot -> Forward 5" -> Strafe Right 58"
        Action autoTrajectory = drive.actionBuilder(initialPose)
                // 1. Execute shooting sequence (Outtake + Intake spin up, wait 2s, open gate, wait 5s, stop)
                .stopAndAdd(new ShootAction())

                // 2. Move 5 inches forward (Inverted to -5.0 for RoadRunner)
                .lineToX(-5.0)

                // 3. Move 58 inches to the right (Maintain -5.0 X, strafe to -58.0 Y)
                .strafeTo(new Vector2d(-8.0, -25))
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
            if (time < 7.0) {
                // Phase 1 (0 to 2 seconds): Start outtake & intake, gate stays closed
                intakeMotor.setPower(1.0);
                gateServo.setPosition(0.7);
                return true;

            } else if (time < 12.0) {
                // Phase 2 (2 to 7 seconds): Open gate for 5 seconds to shoot
                gateServo.setPosition(0.4);
                return true;

            } else {
                // Phase 3 (After 7 seconds): Stop outtake and intake, close gate, and finish action
                outakeMotor.setPower(0);
                intakeMotor.setPower(0);
                gateServo.setPosition(0.7);
                return false;
            }
        }
    }
}