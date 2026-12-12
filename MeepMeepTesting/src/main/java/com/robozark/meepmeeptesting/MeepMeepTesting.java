package com.robozark.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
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

        final Vector2d PIVOT_1 = new Vector2d(-35, 47);
        final Vector2d PIVOT_2 = new Vector2d(25, 40);
        final Vector2d PIVOT_3 = new Vector2d(45, 15);
        final Vector2d PARK_1 = new Vector2d(-34, 30);
        final Vector2d PARK_2 = new Vector2d(25, 61);
        final Vector2d COLLECT_1 = new Vector2d(-61, 60);
        final Vector2d COLLECT_2 = new Vector2d(-61, 45);
        final Vector2d COLLECT_3 = new Vector2d(60, 23);
        final Vector2d COLLECT_3_PREP = new Vector2d(46.5, 23);
        final Vector2d SHOOTY_2 = new Vector2d(58, 10);
        final Vector2d PARK_CORNER = new Vector2d(40, 60);
        final Vector2d SLAM_1 = new Vector2d(-55, 9);
        final Vector2d SLAM_2 = new Vector2d(-62, 9);
        // for Zak and Jack
        final Pose2d startPose = new Pose2d(-60, 14, Math.toRadians(0));
        // for Kaz
        //final Pose2d startPose = new Pose2d(62, 9, Math.toRadians(180));



        // Declare our bot with smooth velocity & acceleration constraints
        RoadRunnerBotEntity myFirstBot = new DefaultBotBuilder(meepMeep)
                .setColorScheme(new ColorSchemeBlueDark())
                .setConstraints(50, 35, Math.toRadians(140), Math.toRadians(140), 15)
                .setDimensions(18, 18) // width, height in inches
                .build();

        // 48 Point Auto (Zak)
//        myFirstBot.runAction(
//                myFirstBot.getDrive().actionBuilder(startPose)
//                        .waitSeconds(3)
//                        // 1. Intake Run: Drive up to COLLECT_1 facing 90° (up), then move down to COLLECT_2 holding 90° heading
//                        .splineTo(COLLECT_1, Math.toRadians(90), new TranslationalVelConstraint(30.0))
//                        .splineToConstantHeading(COLLECT_2, Math.toRadians(270), new TranslationalVelConstraint(50.0))
//
//                        // 2. Fast & Smooth Pivoting: Sprints across field to PIVOT_1 at 80 in/s to save time
//                        .splineToSplineHeading(new Pose2d(PIVOT_1, Math.toRadians(45)), Math.toRadians(0), new TranslationalVelConstraint(80.0))
//                        .splineToSplineHeading(new Pose2d(PIVOT_2, Math.toRadians(0)), Math.toRadians(330), new TranslationalVelConstraint(100.0))
//                        .splineToSplineHeading(new Pose2d(PIVOT_3, Math.toRadians(270)), Math.toRadians(270), new TranslationalVelConstraint(60.0))
//
//                        // 3. Drive to Scoring Position
//                        .splineToLinearHeading(new Pose2d(SHOOTY_2, Math.toRadians(180)), Math.toRadians(180))
//                        .waitSeconds(3)
//
//                        // 4. Collect 3: Drive East along (45,23)->(60,23) facing East (0°)
//                        .splineToLinearHeading(new Pose2d(COLLECT_3_PREP, Math.toRadians(0)), Math.toRadians(135))
//                        .setTangent(0)
//                        .splineTo(COLLECT_3, Math.toRadians(0))
//                        .splineToLinearHeading(new Pose2d(COLLECT_3_PREP, Math.toRadians(0)), Math.toRadians(0))
//
//                        // 5. Return: retrace back West facing (180°) to SHOOTY_2
//                        .splineToLinearHeading(new Pose2d(SHOOTY_2, Math.toRadians(180)), Math.toRadians(45))
//                        .waitSeconds(3)
//
//                        // 6. Parking Run
//                        .splineToLinearHeading(new Pose2d(PARK_2, Math.toRadians(90)), Math.toRadians(90))
//                        .build()
//        );

        // Jack Auto Trajectory
        myFirstBot.runAction(
                myFirstBot.getDrive().actionBuilder(startPose)
                        .lineToX(-55)
                        .lineToX(-65)
                        .waitSeconds(5) // Shoot sequence
                        .splineTo(PARK_1, Math.toRadians(30))
                        .splineToLinearHeading(new Pose2d(PARK_2, Math.toRadians(270)), Math.toRadians(30))
                        .build()
        );

        // Bum 5 point auto (Kaz)
//        myFirstBot.runAction(
//                myFirstBot.getDrive().actionBuilder(startPose)
//                        .splineToLinearHeading(new Pose2d(PARK_CORNER, Math.toRadians(270)), Math.toRadians(90), new TranslationalVelConstraint(50.0))
//                        .build()
//        );

        try {
            meepMeep.setBackground(ImageIO.read(Objects.requireNonNull(
                    MeepMeepTesting.class.getResourceAsStream("/BIOBUZZMAP.PNG")
            )));
        } catch (IOException e) {
            e.printStackTrace();
        }

        meepMeep
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myFirstBot)
                .start();
    }
}
