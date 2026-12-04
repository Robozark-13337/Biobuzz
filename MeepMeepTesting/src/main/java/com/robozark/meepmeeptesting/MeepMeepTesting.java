package com.robozark.meepmeeptesting;

import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.ProfileAccelConstraint; // Optional (if you also want to limit acceleration)
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueDark;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;
import javax.imageio.ImageIO;
import java.io.IOException;
import java.util.Objects;

public class MeepMeepTesting {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(700);

        double GOAL_HEADING = Math.toRadians(135);
        final Vector2d GOAL = new Vector2d(-20, 22);
        final Vector2d PIVOT_1 = new Vector2d(-35, 47);
        final Vector2d PIVOT_2 = new Vector2d(25, 36);
        final Vector2d PIVOT_3 = new Vector2d(45, 15);
        final Pose2d GOAL_POSE = new Pose2d(GOAL, GOAL_HEADING);
        final Vector2d PARK_2 = new Vector2d(28, 61);
        final Vector2d PARK_1 = new Vector2d(-34, 30);
        final Vector2d COLLECT_1 = new Vector2d(-61, 60);
        final Vector2d COLLECT_2 = new Vector2d(-61, 45);
        final Vector2d COLLECT_3 = new Vector2d(68.5, 23);
        final Vector2d COLLECT_3_PREP = new Vector2d(46.5, 23);
        final Vector2d SHOOTY_2 = new Vector2d(65, 10);
        final Vector2d SPIKE_3 = new Vector2d(-12, 20);
        final Vector2d SPIKE_2 = new Vector2d(12, 20);
        final Vector2d SPIKE_1 = new Vector2d(36, 25);
        final Vector2d SPIKE_3_FINAL = new Vector2d(-12, 50);
        final Vector2d SPIKE_2_FINAL = new Vector2d(12, 50);
        final Vector2d SPIKE_1_FINAL = new Vector2d(36, 50);
//        final Pose2d START_POSE = new Pose2d(60, -12, Math.toRadians(180));
        final Pose2d startPose = new Pose2d(-60, 14, Math.toRadians(0));
        final Pose2d START_POSE2 = new Pose2d(55, 10, Math.toRadians(180));
        double GOAL_HEADING2 = Math.toRadians(135);
        final Vector2d GOAL2 = new Vector2d(-35, 20);
        final Pose2d GOAL_POSE2 = new Pose2d(GOAL2, GOAL_HEADING);

//        final Pose2d Gate = new Pose2d(-2, 45, Math.toRadians(90));
        final Vector2d Gate = new Vector2d(10.5, 55.5);
        double GOAL_BACk_HEADING = Math.toRadians(156);
        final Vector2d GOAL_BACK = new Vector2d(54, 12);
        final Pose2d GOAL_BACK_POSE = new Pose2d(GOAL_BACK, GOAL_BACk_HEADING);

        // Declare our first bot
        RoadRunnerBotEntity myFirstBot = new DefaultBotBuilder(meepMeep)
                // We set this bot to be blue
                .setColorScheme(new ColorSchemeBlueDark())
                .setConstraints(100, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .setDimensions(18, 18) // width, height in inches
                .build();

//        // GOAL
//        myFirstBot.runAction(
//                myFirstBot.getDrive().actionBuilder(startPose)
//                        // Preload score
//                        .setTangent(Math.toRadians(315))
//                        .splineToLinearHeading(GOAL_POSE, GOAL_HEADING)
//                        .waitSeconds(2.5)
//
//                        //Go to Middle Balls
//                        .setTangent(Math.toRadians(270))
//                        .splineToLinearHeading(new Pose2d(SPIKE_2, Math.toRadians(90)), Math.toRadians(0))
//
//                        //Intake Middle Balls
//                        .setTangent(Math.toRadians(90))
//                        .splineToConstantHeading(SPIKE_2_FINAL, Math.toRadians(90))
////
//////              // Return to goal smoothly
//                        .setTangent(Math.toRadians(270))
//                        .splineToLinearHeading(GOAL_POSE, GOAL_HEADING)
//                        .waitSeconds(2.5)
//////
//////              // Open gate
//                        .setTangent(Math.toRadians(0))
//                        .splineToLinearHeading(new Pose2d(Gate, Math.toRadians(114)), Math.toRadians(90))
//                        .stopAndAdd(new ParallelAction(
//                                new SleepAction(1.5)
//                        ))
////
////                //Return to goal
//                        .setTangent(Math.toRadians(270))
//                        .splineToLinearHeading(GOAL_POSE, GOAL_HEADING)
//                        .waitSeconds(2.5)
////                // Open gate
//                        .setTangent(Math.toRadians(0))
//                        .splineToLinearHeading(new Pose2d(Gate, Math.toRadians(114)), Math.toRadians(90))
//                        .stopAndAdd(new ParallelAction(
//                                new SleepAction(1.5)
//                        ))
////
////                //Return to goal
//                        .setTangent(Math.toRadians(240))
//                        .splineToLinearHeading(GOAL_POSE2, GOAL_HEADING)
//                        .waitSeconds(2.5)
//
//                        .build()
//    );

        /*
        // GOAL
        myFirstBot.runAction(
                myFirstBot.getDrive().actionBuilder(startPose)
//                        .waitSeconds(3)
//                        .splineTo(new Vector2d(-61,56), Math.toRadians(90))
////                        .splineTo(PARK_1, Math.toRadians(45))
//                        .splineTo(new Vector2d(-30,50), Math.toRadians(0))
//                        .splineToLinearHeading(new Pose2d(new Vector2d(60,10), Math.toRadians(180)), -1)
//                        .lineToX(30)
                        .splineTo(PARK_1, Math.toRadians(45))
                        .splineToLinearHeading(new Pose2d(PARK_2, Math.toRadians(270)), 1)

                        .build()
        );
*/
        // 48 Point Auto (Optimized Spline Trajectory)
        myFirstBot.runAction(
                myFirstBot.getDrive().actionBuilder(startPose)
                        .waitSeconds(3)
                        // 1. Intake Run: Use .splineTo to drive forward to COLLECT_1 & COLLECT_2 facing 90° (up)
                        .splineTo(COLLECT_1, Math.toRadians(90), new TranslationalVelConstraint(50.0))
                        .splineTo(COLLECT_2, Math.toRadians(90), new TranslationalVelConstraint(30.0))

                        // 2. Smooth Pivoting: Match start/end tangents across waypoints to prevent deceleration loops
                        .splineToSplineHeading(new Pose2d(PIVOT_1, Math.toRadians(45)), Math.toRadians(0))
                        .splineToSplineHeading(new Pose2d(PIVOT_2, Math.toRadians(0)), Math.toRadians(330))
                        .splineToSplineHeading(new Pose2d(PIVOT_3, Math.toRadians(270)), Math.toRadians(270))

                        // 3. Drive to Scoring Position with smooth acceleration profile on rotation
                        .splineToLinearHeading(new Pose2d(SHOOTY_2, Math.toRadians(180)), Math.toRadians(180))
                        .waitSeconds(3)

                        // 4. Collect 3  Drive East along (45,30)->(68,30) facing East (0°)
                        .splineToLinearHeading(new Pose2d(COLLECT_3_PREP, Math.toRadians(0)), Math.toRadians(135))
                        .setTangent(0)
                        .splineTo(COLLECT_3, Math.toRadians(0))
                        .splineToLinearHeading(new Pose2d(COLLECT_3_PREP, Math.toRadians(0)), Math.toRadians(0))


                        // 5. Return: retrace back West facing (180°) to SHOOTY_2
                        .splineToLinearHeading(new Pose2d(SHOOTY_2, Math.toRadians(180)), Math.toRadians(45))
                        .waitSeconds(3)

                        // 6. Parking Run
                        .splineToLinearHeading(new Pose2d(PARK_2, Math.toRadians(90)), Math.toRadians(90))
                        .build()
        );
//        myFirstBot.runAction(
//                myFirstBot.getDrive().actionBuilder(new Pose2d(60, 10, Math.toRadians(180)))
//
//
//                        .splineToLinearHeading(GOAL_BACK_POSE, Math.toRadians(180))
//
//                        .splineToLinearHeading(new Pose2d(SPIKE_1_FINAL, Math.toRadians(90)), Math.toRadians(90))
//                        .splineToLinearHeading(GOAL_BACK_POSE, Math.toRadians(315))
//
//
//                        .strafeToLinearHeading(new Vector2d(58, 60), Math.toRadians(90))
//                        .strafeToLinearHeading(GOAL_BACK, GOAL_BACk_HEADING)
//
//                        .strafeToLinearHeading(new Vector2d(50, 60), Math.toRadians(90))
//                        .strafeToLinearHeading(GOAL_BACK, GOAL_BACk_HEADING)
//
//                        .strafeToLinearHeading(new Vector2d(42, 60), Math.toRadians(90))
//                        .strafeToLinearHeading(GOAL_BACK, GOAL_BACk_HEADING)
//
//                        .strafeToLinearHeading(new Vector2d(50, 25), Math.toRadians(90))
//
//
////                        .splineToLinearHeading(GOAL_BACK_POSE, Math.toRadians(315))
//
//
////                        .splineToLinearHeading(new Pose2d(new Vector2d(55, 58), Math.toRadians(90)), Math.toRadians(35))
////                        .splineToLinearHeading(GOAL_BACK_POSE, Math.toRadians(45))
////
////                        .splineToLinearHeading(new Pose2d(new Vector2d(50, 55), Math.toRadians(90)), Math.toRadians(90))
////                        .splineToLinearHeading(GOAL_BACK_POSE, Math.toRadians(270))
////
////                        .splineToLinearHeading(new Pose2d(new Vector2d(45, 55), Math.toRadians(90)), Math.toRadians(90))
////                        .splineToLinearHeading(GOAL_BACK_POSE, Math.toRadians(270))
//
//
//
//
//                        .build()
//        );

        try {
            meepMeep.setBackground(ImageIO.read(Objects.requireNonNull(
                    MeepMeepTesting.class.getResourceAsStream("/BIOBUZZMAP.png")
            )));
        } catch (IOException e) {
            e.printStackTrace();
        }

        meepMeep
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                // Add your bot entity and launch the window
                .addEntity(myFirstBot)
                .start();
    }

    //private static org.firstinspires.ftc.teamcode.mechanisms.Shooter.InterpLUT splineTo(Vector2d park2, double radians) {
    //}
}