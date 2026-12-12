package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.ftc.PinpointIMU;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanisms.LimeLight;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumTeleop;
import org.firstinspires.ftc.teamcode.mechanisms.SwyftRanger;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;

@Config
public class Robot{
    private static final Robot inst = new Robot();

    public static int TARGET_TAG = 36;
    public static double SHOOTER_READY_VELOCITY = 650;
    public static double LATCH_OPEN = 0;
    public static double LATCH_CLOSED = 0.3;
    public static double Push_Back_Up = 1;
    public static double Push_Back_Down = 0;
    public static double Transfer_Power = 0.75;


    public FtcDashboard dashboard;
    public Telemetry dashboardTelemetry;

    public Servo latch;
    public Intake intake;
    public Shooter shooter;
    public Turret turret;
//    public VisionManager vision;;
    public MecanumTeleop mecanumTeleop;
    public final ElapsedTime matchTimer = new ElapsedTime();
    public MultipleTelemetry flightRecorder;
    public SwyftRanger ranger;
    public LimeLight limelight;
    public IMU imu;

    public enum Mode {
        AUTO,
        TELEOP
    }

    public enum Alliance {
        RED, BLUE
    }

    public static Alliance alliance = Alliance.RED;
    public static Mode mode = Mode.AUTO;

    public Robot(){}

    public static Robot get(){
        return inst;
    }

    public void reset() {
        if (intake != null) intake.stopIntake();
        if (turret != null) turret.reset();
//        shooter.setIdle();
        if (shooter != null) shooter.setRaw(0);
    }

    public void stop() {
        reset();
        if (limelight != null) {
            limelight.stop();
        }
    }

    public Robot Init(Mode mode, HardwareMap hardwareMap, Telemetry telemetry) {
        Robot.mode = mode;

        latch = hardwareMap.get(Servo.class, "latchServo");

        /* ---------------- SUBSYSTEMS ---------------- */
        intake = new Intake();
        intake.init(hardwareMap);

        shooter = new Shooter(hardwareMap, telemetry);
        shooter.setMode(Shooter.Mode.RAW);

        turret = new Turret();
        turret.init(hardwareMap);

//        WebcamName cam = hardwareMap.get(WebcamName.class, "Webcam 1");
//        vision = new VisionManager(hardwareMap, cam, new Size(640, 480)); //TODO Tune webcam
        ranger = new SwyftRanger(hardwareMap, "ranger");

        if (mode == Mode.TELEOP) {
            mecanumTeleop = new MecanumTeleop();
            mecanumTeleop.Init(hardwareMap);
        }
        TARGET_TAG = (alliance == Alliance.RED) ? 36 : 38;

        latch.setPosition(0);
//        vision.startDashboardStream(15); // TODO disable for comp
        matchTimer.reset();

        flightRecorder = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Limelight3A ll = hardwareMap.get(Limelight3A.class, "limelight");
        limelight = new LimeLight(ll, 0);

        imu = hardwareMap.get(IMU.class, "imu");
        telemetry.setMsTransmissionInterval(11);


        reset();
        return inst;
    }

    public void endLoop() {
//
//        flightRecorder.addData("ALLIANCE", alliance.toString());
//        flightRecorder.addData("ENCODER VALUE", turret.getPosition());
//        flightRecorder.addData("Color", colorSensor.red() + ", " + colorSensor.green() + ", " + colorSensor.blue());
//        flightRecorder.update();

    }
}
