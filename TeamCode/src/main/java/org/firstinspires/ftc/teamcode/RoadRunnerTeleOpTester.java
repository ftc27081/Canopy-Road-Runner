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
        telemetry.addLine("A: lineToX(-10) [Backwards]");
        telemetry.addLine("Y: lineToX(10) [Forwards]");
        telemetry.addLine("X: lineToY(10) [Left]");
        telemetry.addLine("B: lineToY(-10) [Right]");
        telemetry.addLine("Right Bumper: Turn -90 deg (Right)");
        telemetry.addLine("Left Bumper: Turn 90 deg (Left)");
        telemetry.addLine("D-Pad Up: strafeTo(0, 10)");
        telemetry.addLine("D-Pad Down: strafeTo(0, -10)");
        telemetry.addLine("D-Pad Left: splineToLinearHeading(10, 10, 90deg)");
        telemetry.addLine("D-Pad Right: splineTo(Vector2d(10, 10), 0)");
        telemetry.update();
        
        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {
            // Update the drive's localizer to track current position
            drive.updatePoseEstimate();
            Pose2d currentPose = drive.localizer.getPose();

            // A: Move Backwards (lineToX negative)
            if (gamepad1.a) {
                telemetry.addLine("Running: A (Move Backwards)");
                telemetry.update();
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .lineToX(currentPose.position.x - 10)
                                .build()
                );
            }
            
            // Y: Move Forwards (lineToX positive)
            else if (gamepad1.y) {
                telemetry.addLine("Running: Y (Move Forwards)");
                telemetry.update();
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .lineToX(currentPose.position.x + 10)
                                .build()
                );
            }

            // X: Move Left (lineToY positive)
            else if (gamepad1.x) {
                telemetry.addLine("Running: X (Move Left)");
                telemetry.update();
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .lineToY(currentPose.position.y + 10)
                                .build()
                );
            }

            // B: Move Right (lineToY negative)
            else if (gamepad1.b) {
                telemetry.addLine("Running: B (Move Right)");
                telemetry.update();
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .lineToY(currentPose.position.y - 10)
                                .build()
                );
            }

            // Right Bumper: Rotate 90 degrees right (negative angle in RR)
            else if (gamepad1.right_bumper) {
                telemetry.addLine("Running: Right Bumper (Turn -90 deg)");
                telemetry.update();
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .turn(-Math.toRadians(90))
                                .build()
                );
            }

            // Left Bumper: Rotate 90 degrees left (positive angle in RR)
            else if (gamepad1.left_bumper) {
                telemetry.addLine("Running: Left Bumper (Turn 90 deg)");
                telemetry.update();
                Actions.runBlocking(
                        drive.actionBuilder(currentPose)
                                .turn(Math.toRadians(90))
                                .build()
                );
            }

            // D-Pad Up: Test strafeTo (Strafe Left globally)
            else if (gamepad1.dpad_up) {
                 telemetry.addLine("Running: D-Pad Up (strafeTo Y+10)");
                 telemetry.update();
                 Actions.runBlocking(
                         drive.actionBuilder(currentPose)
                                 .strafeTo(new Vector2d(currentPose.position.x, currentPose.position.y + 10))
                                 .build()
                 );
            }

            // D-Pad Down: Test strafeTo (Strafe Right globally)
            else if (gamepad1.dpad_down) {
                 telemetry.addLine("Running: D-Pad Down (strafeTo Y-10)");
                 telemetry.update();
                 Actions.runBlocking(
                         drive.actionBuilder(currentPose)
                                 .strafeTo(new Vector2d(currentPose.position.x, currentPose.position.y - 10))
                                 .build()
                 );
            }
            
            // D-Pad Left: Test splineToLinearHeading
            else if (gamepad1.dpad_left) {
                 telemetry.addLine("Running: D-Pad Left (splineToLinearHeading)");
                 telemetry.update();
                 Actions.runBlocking(
                         drive.actionBuilder(currentPose)
                                 .splineToLinearHeading(new Pose2d(currentPose.position.x + 10, currentPose.position.y + 10, Math.toRadians(90)), Math.toRadians(90))
                                 .build()
                 );
            }

            // D-Pad Right: Test splineTo
            else if (gamepad1.dpad_right) {
                 telemetry.addLine("Running: D-Pad Right (splineTo)");
                 telemetry.update();
                 Actions.runBlocking(
                         drive.actionBuilder(currentPose)
                                 .splineTo(new Vector2d(currentPose.position.x + 10, currentPose.position.y + 10), 0)
                                 .build()
                 );
            }

            // Add standard driving controls if desired, or keep it strictly for testing RR actions.
            // Update telemetry
            telemetry.addData("X", currentPose.position.x);
            telemetry.addData("Y", currentPose.position.y);
            telemetry.addData("Heading", Math.toDegrees(currentPose.heading.toDouble()));
            telemetry.update();
        }
    }
}
