package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.Robot.LATCH_CLOSED;
import static org.firstinspires.ftc.teamcode.Robot.LATCH_OPEN;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PoseMap;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.MecanumDriveRR;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.LimeLight;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

@Config
@TeleOp(name = "The Gas", group = "Teleop")
public class TheGas2 extends LinearOpMode {

    @Override
    public void runOpMode() {

        Robot robot = Robot.get().Init(Robot.Mode.TELEOP, hardwareMap, telemetry);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        final Vector2d Blue_Audience = new Vector2d(-16, 10);
        final Vector2d Blue_Opposite = new Vector2d(16, 10);
        final Vector2d Red_Audience = new Vector2d(-16, -10);
        final Vector2d Red_Opposite = new Vector2d(16, -16);
        final Pose2d startPose = new Pose2d(61, -14, Math.toRadians(180));
        Pose2d robotpose;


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
        try {
            // ✅ Persistent state (does NOT reset every loop)
//        Robot.RobotState state = Robot.RobotState.IDLE;
            if (robot.limelight != null) robot.limelight.getAprilTags();
            boolean isIdle = false;
            waitForStart();
            MecanumDriveRR drive = new MecanumDriveRR(hardwareMap, startPose);
            double tagX = 0;
            double tagArea = 0;
            boolean hasTarget = false;
            LimeLight.HiveGroup hiveGroup = LimeLight.HiveGroup.UNKNOWN;

            while (opModeIsActive()) {

                /* ================= DRIVE ================= */

                double forward = -gamepad1.left_stick_y; // Right stick Y: Forward/back
                double strafe  =  gamepad1.left_stick_x; // Right stick X: Left/right strafe
                double rotate  =  gamepad1.right_stick_x;  // Left stick X: Turn
                double speed   = (0.6 + (0.4 * gamepad1.right_trigger)); // Faster base speed (60% to 100%)

                robot.mecanumTeleop.Drive(strafe, forward, rotate, speed);

                // Update pose estimate from localizer/odometry so robot position tracks properly
                drive.updatePoseEstimate();


                /* ================= INPUTS ================= */

                boolean shootFixed   = gamepad2.a || gamepad1.a;
                boolean shootDynamic = gamepad2.b || gamepad1.b;
                boolean intakeIn     = gamepad1.right_bumper || gamepad2.right_bumper;
                boolean intakeOut    = gamepad1.left_bumper  || gamepad2.left_bumper;
                boolean pushBackUp   = gamepad1.y || gamepad2.y;
                boolean pushBackDown = gamepad1.x || gamepad2.x;

                /* ================= SAFE VISION ================= */

                //Update tags
                if (robot.limelight != null) {
                    robot.limelight.getAprilTags();

                    if (robot.limelight.hasValidTarget()) {
                        hiveGroup = robot.limelight.getHiveGroup(); // Hive location
                        tagX = robot.limelight.getTagLocationX();   // Target horizontal offset
                        tagArea = robot.limelight.getTagArea();     // Target area
                        hasTarget = true;
                    } else {
                        hiveGroup = LimeLight.HiveGroup.UNKNOWN;
                        hasTarget = false;
                    }
                }

                // Always use field-centric turret tracking with the active goal detected by Limelight
                Vector2d activeGoal;
                if (Robot.alliance == Robot.Alliance.RED) {
                    activeGoal = (hiveGroup == LimeLight.HiveGroup.RED_OPPOSITE_AUDIENCE) ? Red_Opposite : Red_Audience;
                } else {
                    activeGoal = (hiveGroup == LimeLight.HiveGroup.BLUE_OPPOSITE_AUDIENCE) ? Blue_Opposite : Blue_Audience;
                }

                robot.turret.updateFieldCentric(drive, activeGoal);
                /* ================= TUNE SHOOTER ================= */

                if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) {
                    Robot.SHOOTER_READY_VELOCITY += 50;
                } else if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) {
                    Robot.SHOOTER_READY_VELOCITY -= 50;
                }

                if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) {
                    isIdle = !isIdle;
                }


                if (pushBackUp) {
                    robot.intake.pushBackUp();
                }

                if (pushBackDown) {
                    robot.intake.pushBackDown();
                }

                /* ================= STATE TRANSITIONS ================= */
                if (shootFixed) {
                    robot.shooter.setMode(Shooter.Mode.FIXED);
                    robot.shooter.setTargetVelocity(Robot.SHOOTER_READY_VELOCITY);
                    if (robot.shooter.isAtTargetVelocity()) {
                        robot.latch.setPosition(LATCH_OPEN);
                        robot.intake.runTransfer();
                    }
                } else if (shootDynamic) {
                    robot.shooter.setMode(Shooter.Mode.DYNAMIC);
                    if (robot.shooter.isAtTargetVelocity()) {
                        robot.latch.setPosition(LATCH_OPEN);
                        robot.intake.runTransfer();

                    }
//            } else if (gamepad2.right_trigger >= .05) {
//                robot.shooter.setMode(Shooter.Mode.RAW);
//                robot.shooter.setRaw(gamepad2.right_trigger);
//                if (gamepad2.left_bumper) {
//                    robot.latch.setPosition(LATCH_OPEN);
//                    robot.intake.runIntake();
//                    robot.intake.runTransfer();
//                }
                } else if (intakeOut) {
                    robot.intake.runOutTake();
                    robot.latch.setPosition(LATCH_OPEN);
                } else if (intakeIn) {
                    if (isIdle) {
                        robot.shooter.setIdle();
                    } else {
                        robot.shooter.setRaw(0);
                    }
                    robot.intake.runServoB();
                    robot.intake.runIntake();
                    robot.latch.setPosition(LATCH_CLOSED);
                } else if (isIdle) {
                    robot.shooter.setIdle();
                    robot.intake.stopIntake();
                    robot.latch.setPosition(LATCH_CLOSED);
                } else {
                    robot.shooter.setRaw(0);
                    robot.intake.stopIntake();
                    robot.latch.setPosition(LATCH_CLOSED);
                }
                robot.shooter.periodic(tagArea);


                /* ================= TELEMETRY ================= */

//            robot.flightRecorder.addData("State", state);
                robot.flightRecorder.addData("Drive Speed", speed);
                robot.flightRecorder.addData("Right Trigger", gamepad1.right_trigger);
                robot.flightRecorder.addData("Shooter Idle Mode", isIdle);
                robot.flightRecorder.addData("Ranger", robot.ranger.getDistance());
                robot.flightRecorder.addData("Turret Pos", robot.turret.getPosition());
                robot.flightRecorder.addData("TurretDiag", robot.turret.getDiagnostics());
                robot.flightRecorder.addData("Tag", hasTarget ? robot.limelight.getTagID() : "None");
                robot.flightRecorder.addData("Velocity", robot.shooter.getVelocity());
                robot.flightRecorder.addData("Distance", tagArea);
                robot.flightRecorder.addData("X", tagX);
                robot.flightRecorder.addData("Localizer Pose", drive.localizer.getPose());
                robot.flightRecorder.addData("Pose", robot.limelight.tagPose);
                robot.flightRecorder.addData("Y", robot.limelight.getTagLocationY());
                robot.flightRecorder.addData("Ready Velocity", Robot.SHOOTER_READY_VELOCITY);
                robot.flightRecorder.addData("Hive Group", hasTarget ? hiveGroup.toString() : "None");


                robot.flightRecorder.update();
                robotpose = drive.localizer.getPose();

                TelemetryPacket packet = new TelemetryPacket();
                packet.fieldOverlay().setStroke("#3F" +
                        "51B5");
                Drawing.drawRobot(packet.fieldOverlay(), robotpose);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);
            }
        } finally {
            robot.stop();
        }
    }
}














