package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.*;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDriveRR;
import org.firstinspires.ftc.teamcode.Robot;

import java.lang.Math;

@Config
@Autonomous(name = "Kaz", group = "Auto")
public class Kaz extends LinearOpMode {
    final Vector2d GOAL = new Vector2d(20, Robot.alliance == Robot.Alliance.RED ? 22 : -22);
    final Vector2d PARK_CORNER = new Vector2d(40, 60); // end

    final Pose2d startPose = new Pose2d(62, 9, Math.toRadians(180)); // start

    PoseMap poseMap = Robot.alliance == Robot.Alliance.RED
            ? (pose -> pose)
            : (pose -> new Pose2dDual<>(
            pose.position.x,
            pose.position.y.unaryMinus(),
            pose.heading.inverse()
    ));

    Pose2d mappedStartPose = Robot.alliance == Robot.Alliance.RED
            ? startPose
            : new Pose2d(
            startPose.position.x,
            -startPose.position.y,
            -startPose.heading.toDouble()
    );

    @Override
    public void runOpMode() {
        Robot robot = Robot.get().Init(Robot.Mode.AUTO, hardwareMap, telemetry);
        AutoActions autoActions = new AutoActions(robot);
        MecanumDriveRR drive = new MecanumDriveRR(hardwareMap, mappedStartPose);

        waitForStart();
        if (isStopRequested()) return;

        TrajectoryActionBuilder tab = drive.actionBuilder(startPose, poseMap)
                .splineToLinearHeading(new Pose2d(PARK_CORNER, Math.toRadians(270)), Math.toRadians(90), new TranslationalVelConstraint(50.0));

        Actions.runBlocking(
                new RaceAction(
                        new SequentialAction(tab.build()),
                        new ParallelAction(
                                autoActions.updateLL(),
                                autoActions.turretTrackFieldCentric(drive, GOAL),
                                autoActions.updateShooter(),
                                (packet) -> {
                                    packet.put("Robot Pose X", drive.localizer.getPose().position.x);
                                    packet.put("Robot Pose Y", drive.localizer.getPose().position.y);
                                    packet.put("Turret Pos", robot.turret.getPosition());
                                    return true;
                                }
                        )
                )
        );
    }
}
