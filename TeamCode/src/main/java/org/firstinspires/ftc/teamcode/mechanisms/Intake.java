package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Robot;

@Config
public class Intake {
    public DcMotorEx IntakeMotor;
    public CRServo IntakeServo1;
    public Servo PushBackServoLeft;
    public Servo PushBackServoRight;
    public static double intakePower = 1;

    public void init(HardwareMap hardwareMap) {
        IntakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        // Use DcMotorSimple.Direction for consistency
        IntakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        IntakeMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        IntakeMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        IntakeServo1 = hardwareMap.get(CRServo.class, "intakeServo1");
        PushBackServoLeft = hardwareMap.get(Servo.class, "pushBackServoLeft");
        PushBackServoRight = hardwareMap.get(Servo.class, "pushBackServoRight");

        IntakeServo1.setDirection(DcMotorSimple.Direction.FORWARD);
        PushBackServoLeft.setDirection(Servo.Direction.FORWARD);
        PushBackServoRight.setDirection(Servo.Direction.REVERSE);
    }

    public void runIntake() {
        IntakeMotor.setPower(intakePower);
    }
    public void runServoB(){
        IntakeServo1.setPower(1.0);
    }
    public void runTransfer() {
        IntakeServo1.setPower(1.0);
        IntakeMotor.setPower(Robot.Transfer_Power);
    }

    public void stopIntake() {
        IntakeMotor.setPower(0.0);
        IntakeServo1.setPower(0.0);
    }

    public void runOutTake() {
        IntakeMotor.setPower(-intakePower);
        IntakeServo1.setPower(-1.0);
    }

    public void pushBackUp() {
        PushBackServoLeft.setPosition(Robot.Push_Back_Up);
        PushBackServoRight.setPosition(Robot.Push_Back_Up);
    }

    public void pushBackDown() {
        PushBackServoLeft.setPosition(Robot.Push_Back_Down);
        PushBackServoRight.setPosition(Robot.Push_Back_Down);
    }
}
