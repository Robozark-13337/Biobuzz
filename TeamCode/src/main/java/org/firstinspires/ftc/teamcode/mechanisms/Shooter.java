package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayList;
import java.util.List;
@Config
public class Shooter {

    public enum Mode { RAW, FIXED, DYNAMIC }

    /* ---------------- Tunable Config Values ---------------- */
    // Left Flywheel Tuning
    public static double LEFT_kP = 0.0085;
    public static double LEFT_kI = 0.0;
    public static double LEFT_kD = 0.0;
    public static double LEFT_kV = 0.00063;

    // Right Flywheel Tuning
    public static double RIGHT_kP = 0.003;
    public static double RIGHT_kI = 0.0;
    public static double RIGHT_kD = 0.0;
    public static double RIGHT_kV = 0.00039;

    public static double VELO_TOL = 20;
    public static double IDLE_VELO = 500; // Match your LUT sign (negative)
    public static double DROP_THRESHOLD = -1000; // Configurable negative derivative threshold (ticks/sec^2)

    public static Mode mode = Mode.RAW;
//    public static double shootVelocity = Robot.SHOOTER_READY_VELOCITY;
    public static double targetVelocity = Robot.SHOOTER_READY_VELOCITY;
    public static double targetPower = 0;
    public static double LUTKv = 1;

    private final DcMotorEx left, right;
    private final VoltageSensor battery;
    private final PIDController leftPid = new PIDController();
    private final PIDController rightPid = new PIDController();
    private final InterpLUT distToVelo;

    private double lastLeftVelo = 0;
    private double leftDerivative = 0;
    private final com.qualcomm.robotcore.util.ElapsedTime veloTimer = new com.qualcomm.robotcore.util.ElapsedTime();

    private final Robot robot;

    public Shooter(HardwareMap hw, Telemetry telemetry) {
//        this.robot = robotInstance; // Store the reference to the robot that owns this shooter
        robot = Robot.get();

        left = hw.get(DcMotorEx.class, "leftFlyWheel");
        right = hw.get(DcMotorEx.class, "rightFlyWheel");
        // ... rest of your hardware setup ...

        left.setDirection(DcMotorSimple.Direction.FORWARD);
        right.setDirection(DcMotorSimple.Direction.REVERSE);

        battery = hw.voltageSensor.iterator().next();
        distToVelo = buildLUT();

        // NO MORE Robot.get().Init() here!
    }

    private InterpLUT buildLUT() {
        InterpLUT lut = new InterpLUT();
        // Add from SMALLEST X to LARGEST X
        lut.add(0.00350514333695173, 1510* LUTKv);
        lut.add(0.00481295445933938, 1320* LUTKv);
        lut.add(0.00584955001249909, 1310* LUTKv);
        lut.add(0.00899484194815158, 1270* LUTKv);
        lut.add(0.012061595916748, 1120* LUTKv);
        lut.add(0.015129355713725, 1050* LUTKv);
        lut.add(0.0171866100281476, 1320* LUTKv);
        lut.add(0.0277808532118797, 1000* LUTKv);
        lut.add(0.0429647862911224, 950* LUTKv);
        lut.build();
        return lut;
    }

    /** DYNAMIC MODE: use Limelight Target Area (ta) to determine velocity */
    public void periodic(Double area) {
        switch (mode) {
            case RAW:
                left.setPower(targetPower);
                right.setPower(targetPower);
                leftPid.reset();
                rightPid.reset();
                break;

            case FIXED:
                applyVelocity(targetVelocity);
                break;

            case DYNAMIC:
                if (area != null) {
                    // targetArea is the percentage of the image (0-100)
                    // You must re-tune your buildLUT() to use 'ta' values as the 'x'
                    targetVelocity = distToVelo.get(area);
                    applyVelocity(targetVelocity);
                    robot.flightRecorder.addData("Target area", area);

                    robot.flightRecorder.addData("Target RPM", targetVelocity);
                } else {
                    // If tag lost, maintain last known velocity to keep flywheels spinning
                    applyVelocity(targetVelocity);
                }
                break;
        }
    }

    private void applyVelocity(double target) {
        double leftMeasured = left.getVelocity();
        double rightMeasured = right.getVelocity();

        // Calculate left velocity derivative (ticks/sec^2)
        double dt = veloTimer.seconds();
        veloTimer.reset();
        if (dt > 0.0001) {
            leftDerivative = (leftMeasured - lastLeftVelo) / dt;
        }
        lastLeftVelo = leftMeasured;

        robot.flightRecorder.addData("Left Measured", leftMeasured);
        robot.flightRecorder.addData("Right Measured", rightMeasured);
        robot.flightRecorder.addData("Left Derivative", leftDerivative);
        robot.flightRecorder.addData("Target", target);

        double vScale = 13.0 / battery.getVoltage();
        double leftFF = LEFT_kV * target * vScale;
        double rightFF = RIGHT_kV * target * vScale;

        // Independent PID calculations with separate tuning constants for left and right flywheels
        double leftFeedback = leftPid.calculate(leftMeasured, target, LEFT_kP, LEFT_kI, LEFT_kD);
        double rightFeedback = rightPid.calculate(rightMeasured, target, RIGHT_kP, RIGHT_kI, RIGHT_kD);

        double leftPower = leftFF + leftFeedback;
        double rightPower = rightFF + rightFeedback;

        // Clip between 0 and 1 to prevent aggressive reverse-braking.
        left.setPower(Range.clip(leftPower, 0, 1));
        right.setPower(Range.clip(rightPower, 0, 1));
    }
    public void setRaw(double p) { mode = Mode.RAW; targetPower = p; }
    public void setMode(Mode m) { mode = m; }
    public void setIdle() { mode = Mode.FIXED; targetVelocity = IDLE_VELO; }

    public boolean isAtTargetVelocity() {
        return Math.abs(targetVelocity - left.getVelocity()) < VELO_TOL &&
               Math.abs(targetVelocity - right.getVelocity()) < VELO_TOL;
    }

    public boolean isBelowTargetVelocity() {
        return left.getVelocity() < (targetVelocity - VELO_TOL) ||
               right.getVelocity() < (targetVelocity - VELO_TOL);
    }

    public boolean isReadyToTransfer() {
        return isAtTargetVelocity() && !isBelowTargetVelocity() && !isVelocityDropping();
    }

    public double getLeftDerivative() {
        return leftDerivative;
    }

    public boolean isVelocityDropping() {
        return leftDerivative < DROP_THRESHOLD;
    }

    public void setTargetVelocity(double v) {
        targetVelocity = v;
    }


//    private void log() {
//        telemetry.addData("Shooter Mode", mode);
//        telemetry.addData("Target Velo", targetVelocity);
//        telemetry.addData("Actual Velo", right.getVelocity());
//        robot.dashboardTelemetry.update();
//
//    }

    /* --- Internal Classes --- */

//    private static class PIDController {
//        double prevError = 0;
//        double integral = 0;
//        public double calculate(double measured, double target) {
//            double error = target - measured;
//            integral = Range.clip(integral + error, -2000, 2000);
//            double derivative = error - prevError;
//            prevError = error;
//            return (kP * error) + (kI * integral) + (kD * derivative);
//        }
//    }

    private static class PIDController {
        private double prevError = 0;
        private double integral = 0;
        private com.qualcomm.robotcore.util.ElapsedTime timer = new com.qualcomm.robotcore.util.ElapsedTime();
        private boolean hasRun = false;

        public double calculate(double measured, double target, double p, double i, double d) {
            double error = target - measured;

            // Get delta time in seconds
            double dt = timer.seconds();
            timer.reset();

            // Prevent massive derivative spike on the very first loop
            if (!hasRun) {
                dt = 0.001;
                hasRun = true;
            }

            // Time-based Integral
            integral += error * dt;

            // Still clip the integral to prevent runaway windup
            // Note: Since we multiplied by dt, you may need to re-tune your clipping bounds!
            integral = Range.clip(integral, -500, 500);

            // Time-based Derivative
            double derivative = (error - prevError) / dt;
            prevError = error;

            return (p * error) + (i * integral) + (d * derivative);
        }

        // Call this when you completely stop the shooter to wipe out old data
        public void reset() {
            integral = 0;
            prevError = 0;
            hasRun = false;
        }
    }

    public double getLeftVelocity() {
        return left.getVelocity();
    }

    public double getRightVelocity() {
        return right.getVelocity();
    }

    public double getVelocity() {
        return (left.getVelocity() + right.getVelocity()) / 2.0;
    }

//    private static class InterpLUT {
//        private final List<Double> xs = new ArrayList<>(), ys = new ArrayList<>();
//        public void add(double x, double y) { xs.add(x); ys.add(y); }
//        public void build() {} // Optional: add sorting logic here if needed
//        public double get(double x) {
//            if (x <= xs.get(0)) return ys.get(0);
//            if (x >= xs.get(xs.size()-1)) return ys.get(ys.size()-1);
//            for (int i = 0; i < xs.size() - 1; i++) {
//                if (x <= xs.get(i+1)) {
//                    double t = (x - xs.get(i)) / (xs.get(i+1) - xs.get(i));
//                    return ys.get(i) + t * (ys.get(i+1) - ys.get(i));
//                }
//            }
//            return ys.get(0);
//        }
//    }

    public class InterpLUT {
        ArrayList<Double> xs = new ArrayList<>();
        ArrayList<Double> ys = new ArrayList<>();

        public void add(double x, double y) {
            xs.add(x);
            ys.add(y);
        }    public void build() {
            // No changes needed here, just ensure they are added in ascending order (-80, -75...)
        }

        public double get(double x) {
            if (xs.isEmpty()) return 0;

            // 1. Handle Out of Bounds (Closest)
            if (x <= xs.get(0)) return ys.get(0);

            // 2. Handle Out of Bounds (Furthest)
            if (x >= xs.get(xs.size() - 1)) return ys.get(ys.size() - 1);

            // 3. Interpolate
            for (int i = 0; i < xs.size() - 1; i++) {
                double x0 = xs.get(i);
                double x1 = xs.get(i + 1);

                if (x >= x0 && x <= x1) {
                    double y0 = ys.get(i);
                    double y1 = ys.get(i + 1);

                    // Linear interpolation formula: y = y0 + (x - x0) * ((y1 - y0) / (x1 - x0))
                    return y0 + (x - x0) * (y1 - y0) / (x1 - x0);
                }
            }
            return ys.get(ys.size() - 1);
        }
    }
}