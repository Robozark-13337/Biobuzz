package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PoseMap;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDriveRR;
import org.firstinspires.ftc.teamcode.Robot;

@Config
@Autonomous(name = "Jack", group = "Auto")
public class Jack extends LinearOpMode {
    double GOAL_HEADING = Math.toRadians(135);
    final Vector2d GOAL = new Vector2d(-20, 22);
    final Vector2d SLAM_1 = new Vector2d(-55, 9);
    final Vector2d SLAM_2 = new Vector2d(-62, 9);
    final Vector2d PARK_2 = new Vector2d(30, 63);
    final Vector2d PARK_1 = new Vector2d(-34, 30);
    final Pose2d startPose = new Pose2d(-60, 9, Math.toRadians(0)); // start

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

    private Action shootSequence(AutoActions autoActions) {
        return new SequentialAction(
//                autoActions.shooterIdle(),
                autoActions.fire(600),
                new SleepAction(5.0),
                autoActions.stopShooter()
        );
    }

    @Override
    public void runOpMode() {
        Robot robot = Robot.get().Init(Robot.Mode.AUTO, hardwareMap, telemetry);
        AutoActions autoActions = new AutoActions(robot);
        MecanumDriveRR drive = new MecanumDriveRR(hardwareMap, mappedStartPose);

        waitForStart();
        if (isStopRequested()) return;

        TrajectoryActionBuilder tab = drive.actionBuilder(startPose, poseMap)
                // Fast slam moves to SLAM_1 and SLAM_2
//                .splineTo(SLAM_1, Math.toRadians(0), new TranslationalVelConstraint(100.0))
//                .splineTo(SLAM_2, Math.toRadians(0), new TranslationalVelConstraint(100.0))
                .lineToX(-55)
                .lineToX(-65)
                // 1. Shoot Preload Piece
                .stopAndAdd(autoActions.intake())
                .stopAndAdd(shootSequence(autoActions))
                .stopAndAdd(autoActions.stopIntake())

                .splineTo(PARK_1, Math.toRadians(30))
                .splineToLinearHeading(new Pose2d(PARK_2, Math.toRadians(270)), Math.toRadians(30));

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