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

    final Vector2d PIVOT_1 = new Vector2d(-35, 47);
    final Vector2d PIVOT_2 = new Vector2d(25, 40);
    final Vector2d PIVOT_3 = new Vector2d(45, 15);

    final Pose2d GOAL_POSE = new Pose2d(GOAL, GOAL_HEADING);
    final Vector2d PARK_2 = new Vector2d(30, 61);
    final Vector2d PARK_1 = new Vector2d(-34, 30);
    final Vector2d COLLECT_1 = new Vector2d(-61, 60);
    final Vector2d COLLECT_2 = new Vector2d(-61, 45);
    final Vector2d COLLECT_3_PREP = new Vector2d(46.5, 23);
    final Vector2d COLLECT_3 = new Vector2d(60, 23);
    final Vector2d SHOOTY_2 = new Vector2d(58, 10);
    final Pose2d startPose = new Pose2d(-60, 9, Math.toRadians(180)); // start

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
                autoActions.shooterIdle(),
                autoActions.fire(1100),
                new SleepAction(3.0),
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
                // 1. Shoot Preload Piece
                .stopAndAdd(shootSequence(autoActions))

                .splineTo(PARK_1, Math.toRadians(30))
                .splineToLinearHeading(new Pose2d(PARK_2, Math.toRadians(270)), Math.toRadians(90));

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