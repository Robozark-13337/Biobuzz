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
@Autonomous(name = "Zak", group = "Auto")
public class Zak extends LinearOpMode {
    double GOAL_HEADING = Math.toRadians(135);
    final Vector2d GOAL = new Vector2d(-20, 22);

    final Vector2d PIVOT_1 = new Vector2d(-35, 47);
    final Vector2d PIVOT_2 = new Vector2d(25, 40);
    final Vector2d PIVOT_3 = new Vector2d(45, 15);

    final Pose2d GOAL_POSE = new Pose2d(GOAL, GOAL_HEADING);
    final Vector2d PARK_2 = new Vector2d(45, 61);
    final Vector2d PARK_1 = new Vector2d(-34, 30);

    final Vector2d COLLECT_1 = new Vector2d(-61, 60);
    final Vector2d COLLECT_2 = new Vector2d(-61, 45);
    final Vector2d COLLECT_3_PREP = new Vector2d(46.5, 23);
    final Vector2d COLLECT_3 = new Vector2d(60, 23);
    final Vector2d SHOOTY_2 = new Vector2d(58, 10);

    final Pose2d startPose = new Pose2d(-60, 14, Math.toRadians(0));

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
                autoActions.fire(630),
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
                // Preload score
                .stopAndAdd(shootSequence(autoActions))

                // 1. Intake Run: Drive up to COLLECT_1 facing 90° (up), then back down to COLLECT_2 holding 90° heading
                .stopAndAdd(autoActions.intake())
                .splineTo(COLLECT_1, Math.toRadians(90), new TranslationalVelConstraint(50.0))
                .splineToConstantHeading(COLLECT_2, Math.toRadians(270), new TranslationalVelConstraint(30.0))
                .stopAndAdd(new SleepAction(0.5))
                .stopAndAdd(autoActions.stopIntake())

                // 2. Fast & Smooth Pivoting: Match velocity constraints with MeepMeep
                .splineToSplineHeading(new Pose2d(PIVOT_1, Math.toRadians(45)), Math.toRadians(0), new TranslationalVelConstraint(80.0))
                .splineToSplineHeading(new Pose2d(PIVOT_2, Math.toRadians(0)), Math.toRadians(330), new TranslationalVelConstraint(100.0))
                .splineToSplineHeading(new Pose2d(PIVOT_3, Math.toRadians(270)), Math.toRadians(270), new TranslationalVelConstraint(60.0))

                // 3. Drive to SHOOTY_2 and shoot
                .splineToLinearHeading(new Pose2d(SHOOTY_2, Math.toRadians(180)), Math.toRadians(180))
                .stopAndAdd(shootSequence(autoActions))

                // 4. Collect 3: Swing East to COLLECT_3_PREP, drive East to COLLECT_3, and retrace back
                .splineToLinearHeading(new Pose2d(COLLECT_3_PREP, Math.toRadians(0)), Math.toRadians(135))
                .stopAndAdd(autoActions.intake())
                .setTangent(0)
                .splineTo(COLLECT_3, Math.toRadians(0))
                .splineToLinearHeading(new Pose2d(COLLECT_3_PREP, Math.toRadians(0)), Math.toRadians(0))
                .stopAndAdd(autoActions.stopIntake())

                // 5. Return to SHOOTY_2 and shoot
                .splineToLinearHeading(new Pose2d(SHOOTY_2, Math.toRadians(180)), Math.toRadians(45))
                .stopAndAdd(shootSequence(autoActions))

                // 6. Parking Run
                .splineToLinearHeading(new Pose2d(PARK_2, Math.toRadians(90)), Math.toRadians(90));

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