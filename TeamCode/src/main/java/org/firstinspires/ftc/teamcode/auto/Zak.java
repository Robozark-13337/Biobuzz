package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.*;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDriveRR;
import org.firstinspires.ftc.teamcode.Robot;

import java.lang.Math;

@Config
@Autonomous(name = "Zak", group = "Auto")
public class Zak extends LinearOpMode {
    double GOAL_HEADING = Math.toRadians(135);
    final Vector2d GOAL = new Vector2d(-20, Robot.alliance == Robot.Alliance.RED ? 22 : -22);
    final Vector2d PIVOT_1 = new Vector2d(-35, 47);
    final Vector2d PIVOT_2 = new Vector2d(25, 40);
    final Vector2d PIVOT_3 = new Vector2d(45, 15);
    final Pose2d GOAL_POSE = new Pose2d(GOAL, GOAL_HEADING);
    final Vector2d PARK_2 = new Vector2d(45, 61);
    final Vector2d PARK_1 = new Vector2d(-34, 30);
    final Vector2d COLLECT_1 = new Vector2d(-61, 60);
    final Vector2d COLLECT_2 = new Vector2d(-61, 45);
    final Vector2d COLLECT_3 = new Vector2d(60, 23);
    final Vector2d COLLECT_3_PREP = new Vector2d(46.5, 23);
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

    /* ---------------- ACTIONS ---------------- */

    @Override
    public void runOpMode() {

        /* ---------------- INIT ---------------- */
        Robot robot = Robot.get().Init(Robot.Mode.AUTO, hardwareMap, telemetry);

        AutoActions autoActions = new AutoActions(robot);

        MecanumDriveRR drive = new MecanumDriveRR(hardwareMap, mappedStartPose);

        /* ---------------- TRAJECTORIES ---------------- */
        waitForStart();

        if (isStopRequested()) return;

        TrajectoryActionBuilder tab = drive.actionBuilder(startPose, poseMap)
                // Preload score
                .afterTime(0, autoActions.shooterIdle())
                .afterTime(0, autoActions.fire(1100))
                .afterTime(1.5, autoActions.stopShooter())
                .waitSeconds(1.5)

                // 1. Intake Run: Turn on intake, drive up to COLLECT_1, then back down to COLLECT_2 holding 90° heading
                .afterTime(0, autoActions.intake())
                .splineTo(COLLECT_1, Math.toRadians(90), new TranslationalVelConstraint(30.0))
                .splineToConstantHeading(COLLECT_2, Math.toRadians(270), new TranslationalVelConstraint(50.0))
                .afterTime(0, autoActions.stopIntake())

                // 2. Fast & Smooth Pivoting: Match velocity constraints with MeepMeep
                .splineToSplineHeading(new Pose2d(PIVOT_1, Math.toRadians(45)), Math.toRadians(0), new TranslationalVelConstraint(80.0))
                .splineToSplineHeading(new Pose2d(PIVOT_2, Math.toRadians(0)), Math.toRadians(330), new TranslationalVelConstraint(100.0))
                .splineToSplineHeading(new Pose2d(PIVOT_3, Math.toRadians(270)), Math.toRadians(270), new TranslationalVelConstraint(60.0))

                // 3. Drive to Scoring Position
                .splineToLinearHeading(new Pose2d(SHOOTY_2, Math.toRadians(180)), Math.toRadians(180))
                // SHOOT 2
                .afterTime(0, autoActions.shooterIdle())
                .afterTime(0, autoActions.fire(1100))
                .afterTime(1.5, autoActions.stopShooter())
                .waitSeconds(1.5)

                // 4. Collect 3: Swing East to COLLECT_3_PREP, drive East to COLLECT_3, and retrace back
                .splineToLinearHeading(new Pose2d(COLLECT_3_PREP, Math.toRadians(0)), Math.toRadians(135))
                .afterTime(0, autoActions.intake())
                .setTangent(0)
                .splineTo(COLLECT_3, Math.toRadians(0))
                .splineToLinearHeading(new Pose2d(COLLECT_3_PREP, Math.toRadians(0)), Math.toRadians(0))
                .afterTime(0, autoActions.stopIntake())

                // 5. Return: retrace back West facing (180°) to SHOOTY_2
                .splineToLinearHeading(new Pose2d(SHOOTY_2, Math.toRadians(180)), Math.toRadians(45))
                // SHOOT 3
                .afterTime(0, autoActions.shooterIdle())
                .afterTime(0, autoActions.fire(1100))
                .afterTime(1.5, autoActions.stopShooter())
                .waitSeconds(1.5)

                // 6. Parking Run
                .splineToLinearHeading(new Pose2d(PARK_2, Math.toRadians(90)), Math.toRadians(90))


//                .afterTime(0, autoActions.intake())
//                .setTangent(Math.toRadians(0))
//                .splineTo(new Vector2d(-61,56), Math.toRadians(90))
//                .stopAndAdd(new ParallelAction(
//                        autoActions.intake(),
//                        new SleepAction(2)
//                ))
//                .afterTime(0, autoActions.stopIntake())

                //Park
//                .splineTo(new Vector2d(-30,50), Math.toRadians(0))
//                .splineToLinearHeading(new Pose2d(new Vector2d(65,10), Math.toRadians(180)), -1)
//                .afterTime(0, autoActions.fire(1100))
//                .afterTime(3, autoActions.stopShooter())
//                .waitSeconds(3)
//                .lineToX(30)
;

        /* ---------------- RUN AUTO ---------------- */
        Actions.runBlocking(
                new RaceAction( // Ends when the first action (the driving) finishes
                        new SequentialAction(tab.build()),
                        new ParallelAction(
                                autoActions.updateLL(),
                                autoActions.turretTrackFieldCentric(drive, GOAL),
                                autoActions.updateShooter(),

                                (packet) -> {
                                    // Add any custom telemetry here
                                    packet.put("Robot Pose X", drive.localizer.getPose().position.x);
                                    packet.put("Robot Pose Y", drive.localizer.getPose().position.y);
                                    packet.put("Turret Pos", robot.turret.getPosition());

                                    // Return true to keep this "telemetry loop" running
                                    return true;
                                }
                        )
                )
        );

    }
}