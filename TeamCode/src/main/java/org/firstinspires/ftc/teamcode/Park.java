package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Config
@Autonomous(name = "Park", group = "Autonomous")
public class Park extends LinearOpMode {

    @Override
    public void runOpMode() {
        // 1. Define starting pose at the origin (X: 0, Y: 0, Heading: 0)
        Pose2d initialPose = new Pose2d(0, 0, 0);

        // 2. Initialize MecanumDrive with hardware map and starting pose
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);

        // 3. Build trajectory: Strafe 4 inches right
        // In RoadRunner's coordinate frame, negative Y moves the robot to the right.
        Action strafeTrajectory = drive.actionBuilder(initialPose)
                .lineToX(-2)
                .strafeTo(new Vector2d(0, -7.0))
                .build();

        // 4. Initialization complete, wait for START
        telemetry.addLine("Initialized and ready to strafe right!");
        telemetry.update();
        waitForStart();

        if (isStopRequested()) return;

        // 5. Execute blockingly
        Actions.runBlocking(strafeTrajectory);
    }
}