package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name = "RoadRunner TeleOp Tester", group = "Testing")
public class RoadRunnerTeleOpTester extends LinearOpMode {

    private DcMotorEx outakeMotor, intakeMotor;
    private Servo gateServo, outtakeServo;

    @Override
    public void runOpMode() {
        // Initialize Hardware
        outakeMotor = hardwareMap.get(DcMotorEx.class, "outakeMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "frontMotor");
        gateServo = hardwareMap.get(Servo.class, "gateServo");
        outtakeServo = hardwareMap.get(Servo.class, "outtakeServo");

        // Initial Servo Positions
        outtakeServo.setPosition(0.0);
        gateServo.setPosition(0.7);

        // Motor Setup
        outakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        outakeMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Robot starting position (X, Y, Heading)
        Pose2d initialPose = new Pose2d(0, 0, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);

        telemetry.addLine("Initialized and ready to run!");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Variables to track our intended target to compare against current position
        Pose2d targetPose = initialPose;
        String lastAction = "None (Starting Position)";

        while (opModeIsActive()) {
            // Update the drive's localizer to track current position before moving
            drive.updatePoseEstimate();
            Pose2d currentPose = drive.localizer.getPose();

            // A: Move Backwards (lineToX negative)
            if (gamepad1.a) {
                lastAction = "A (Move Backwards)";
                targetPose = new Pose2d(currentPose.position.x - 10, currentPose.position.y, currentPose.heading.toDouble());
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .lineToX(targetPose.position.x)
                                .build()
                );
            }

            // Y: Move Forwards (lineToX positive)
            else if (gamepad1.y) {
                lastAction = "Y (Move Forwards)";
                targetPose = new Pose2d(currentPose.position.x + 10, currentPose.position.y, currentPose.heading.toDouble());
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .lineToX(targetPose.position.x)
                                .build()
                );
            }

            // X: Move Left (lineToY positive)
            else if (gamepad1.x) {
                lastAction = "X (Move Left)";
                targetPose = new Pose2d(currentPose.position.x, currentPose.position.y + 10, currentPose.heading.toDouble());
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .lineToY(targetPose.position.y)
                                .build()
                );
            }

            // B: Move Right (lineToY negative)
            else if (gamepad1.b) {
                lastAction = "B (Move Right)";
                targetPose = new Pose2d(currentPose.position.x, currentPose.position.y - 10, currentPose.heading.toDouble());
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .lineToY(targetPose.position.y)
                                .build()
                );
            }

            // Right Bumper: Rotate 90 degrees right (negative angle in RR)
            else if (gamepad1.right_bumper) {
                lastAction = "Right Bumper (Turn -90 deg)";
                targetPose = new Pose2d(currentPose.position.x, currentPose.position.y, currentPose.heading.toDouble() - Math.toRadians(90));
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .turn(-Math.toRadians(90))
                                .build()
                );
            }

            // Left Bumper: Rotate 90 degrees left (positive angle in RR)
            else if (gamepad1.left_bumper) {
                lastAction = "Left Bumper (Turn +90 deg)";
                targetPose = new Pose2d(currentPose.position.x, currentPose.position.y, currentPose.heading.toDouble() + Math.toRadians(90));
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .turn(Math.toRadians(90))
                                .build()
                );
            }

            // D-Pad Up: Test strafeTo (Strafe Left globally)
            else if (gamepad1.dpad_up) {
                lastAction = "D-Pad Up (Strafe Y+10)";
                targetPose = new Pose2d(currentPose.position.x, currentPose.position.y + 10, currentPose.heading.toDouble());
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .strafeTo(new Vector2d(targetPose.position.x, targetPose.position.y))
                                .build()
                );
            }

            // D-Pad Down: Test strafeTo (Strafe Right globally)
            else if (gamepad1.dpad_down) {
                lastAction = "D-Pad Down (Strafe Y-10)";
                targetPose = new Pose2d(currentPose.position.x, currentPose.position.y - 10, currentPose.heading.toDouble());
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .strafeTo(new Vector2d(targetPose.position.x, targetPose.position.y))
                                .build()
                );
            }

            // D-Pad Left: Test splineToLinearHeading
            else if (gamepad1.dpad_left) {
                lastAction = "D-Pad Left (splineToLinearHeading)";
                targetPose = new Pose2d(currentPose.position.x + 10, currentPose.position.y + 10, Math.toRadians(90));
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .splineToLinearHeading(targetPose, Math.toRadians(90))
                                .build()
                );
            }

            // D-Pad Right: Test splineTo
            else if (gamepad1.dpad_right) {
                lastAction = "D-Pad Right (splineTo)";
                targetPose = new Pose2d(currentPose.position.x + 10, currentPose.position.y + 10, 0);
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .splineTo(new Vector2d(targetPose.position.x, targetPose.position.y), 0)
                                .build()
                );
            }

            // =========================================================
            // TELEMETRY & ERROR CALCULATION
            // =========================================================

            // Update pose estimate one more time immediately after any movement has finished
            drive.updatePoseEstimate();
            currentPose = drive.localizer.getPose();

            telemetry.addLine("=== Last Action: " + lastAction + " ===");
            telemetry.addLine();

            // X Error
            telemetry.addLine("-- X Position (Inches) --");
            telemetry.addData("Target X", "%.2f", targetPose.position.x);
            telemetry.addData("Current X", "%.2f", currentPose.position.x);
            telemetry.addData("Error X", "%.2f", targetPose.position.x - currentPose.position.x);
            telemetry.addLine();

            // Y Error
            telemetry.addLine("-- Y Position (Inches) --");
            telemetry.addData("Target Y", "%.2f", targetPose.position.y);
            telemetry.addData("Current Y", "%.2f", currentPose.position.y);
            telemetry.addData("Error Y", "%.2f", targetPose.position.y - currentPose.position.y);
            telemetry.addLine();

            // Heading Error
            telemetry.addLine("-- Heading (Degrees) --");
            double targetHeadingDeg = Math.toDegrees(targetPose.heading.toDouble());
            double currentHeadingDeg = Math.toDegrees(currentPose.heading.toDouble());
            telemetry.addData("Target Heading", "%.2f", targetHeadingDeg);
            telemetry.addData("Current Heading", "%.2f", currentHeadingDeg);
            telemetry.addData("Error Heading", "%.2f", targetHeadingDeg - currentHeadingDeg);

            telemetry.update();
        }
    }
}