package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

public class LimeLight {
    // Dont forget to run Limelight Hardware Manager
    // IP Address http://172.28.0.1:5801/
    public Limelight3A vision;
    private LLResult result;

    public enum HiveGroup {
        RED_OPPOSITE_AUDIENCE, // AprilTag IDs 30, 31, 32, 33
        RED_AUDIENCE_SIDE,     // AprilTag IDs 34, 35, 36, 37
        BLUE_AUDIENCE_SIDE,    // AprilTag IDs 38, 39, 40, 41
        BLUE_OPPOSITE_AUDIENCE,// AprilTag IDs 42, 43, 44, 45
        UNKNOWN
    }

    //Store the information of the april tag we are tracking
    private int tagID;
    private double tagLocationX, tagLocationY, tagDistance;
    private double tagLocationArea, tagLocationWidth, tagLocationHeight;
    private double angleToGoal; //in radians
    public Pose3D tagPose = new Pose3D(
            new Position(DistanceUnit.INCH,0,0,0,0),
            new YawPitchRollAngles(AngleUnit.DEGREES,0,0,0,0));

    double targetOffsetAngle_Vertical;
    double limelightMountAngleDegrees;
    double limelightLensHeightInches;
    double goalHeightInches;
    double angleToGoalDegrees;
    double angleToGoalRadians;

    public int getTagID()
    {
        return tagID;
    }

    public double getTagLocationX()
    {
        return tagLocationX;
    }
    public double getTagLocationY()
    {
        return tagLocationY;
    }
    public double getTagDistance()
    {
        return tagDistance;
    }
    public double getTagArea() {return tagLocationArea;}

    public HiveGroup getHiveGroup() {
        return getHiveGroupForTag(tagID);
    }

    public static HiveGroup getHiveGroupForTag(int id) {
        if (id >= 30 && id <= 33) return HiveGroup.RED_OPPOSITE_AUDIENCE;
        if (id >= 34 && id <= 37) return HiveGroup.RED_AUDIENCE_SIDE;
        if (id >= 38 && id <= 41) return HiveGroup.BLUE_AUDIENCE_SIDE;
        if (id >= 42 && id <= 45) return HiveGroup.BLUE_OPPOSITE_AUDIENCE;
        return HiveGroup.UNKNOWN;
    }

    public LimeLight(Limelight3A vision)
    {
        this.vision = vision;

        setPipeline(0);
        vision.start();
        clearFoundAprilTag();
    }

    public LimeLight(Limelight3A vision, int pipeline)
    {
        this.vision = vision;

        setPipeline(pipeline);
        vision.start();
        clearFoundAprilTag();
    }

    public void setPipeline(int pipeline) {vision.pipelineSwitch(pipeline);}

    public void stop() {
        if (vision != null) {
            vision.stop();
        }
    }

    public int getPipeline()
    {
        return result != null ? result.getPipelineIndex() : -1;
    }

    public void clearFoundAprilTag()
    {
        tagID = 0;
        tagLocationX = 0;
        tagLocationY = 0;
        tagLocationArea = 0;
        tagLocationWidth = 0;
        tagLocationHeight = 0;
        tagDistance = 0;
    }

    public boolean hasValidTarget(){
        return result != null && result.isValid() && !result.getFiducialResults().isEmpty();
    }

    /**
     * Updates AprilTag detection data.
     * Selects the AprilTag with the GREATEST vertical angle (targetYDegrees),
     * which corresponds to the ACTIVE Hive cell.
     */
    public void getAprilTags()
    {
        result = vision.getLatestResult();
        if (result == null || !result.isValid()) {
            clearFoundAprilTag();
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials.isEmpty()) {
            clearFoundAprilTag();
            return;
        }

        // Find the AprilTag with the greatest vertical angle (targetYDegrees)
        LLResultTypes.FiducialResult activeFiducial = null;
        double maxTargetY = -Double.MAX_VALUE;

        // First pass: search among Hive AprilTags (IDs 30 to 45)
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            int id = fiducial.getFiducialId();
            if (id >= 30 && id <= 45) {
                double targetY = fiducial.getTargetYDegrees();
                if (targetY > maxTargetY) {
                    maxTargetY = targetY;
                    activeFiducial = fiducial;
                }
            }
        }

        // Fallback: if no tag in range 30-45 was detected, select the tag with highest angle among all detected tags
        if (activeFiducial == null) {
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                double targetY = fiducial.getTargetYDegrees();
                if (targetY > maxTargetY) {
                    maxTargetY = targetY;
                    activeFiducial = fiducial;
                }
            }
        }

        if (activeFiducial != null) {
            tagID = activeFiducial.getFiducialId();
            tagLocationX = activeFiducial.getTargetXDegrees();
            tagLocationY = activeFiducial.getTargetYDegrees();
            tagLocationWidth = activeFiducial.getTargetXPixels();
            tagLocationHeight = activeFiducial.getTargetYPixels();
            tagLocationArea = activeFiducial.getTargetArea();
            angleToGoal = Math.toRadians(0 + tagLocationY);
            tagPose = activeFiducial.getRobotPoseTargetSpace();
            tagDistance = tagPose.getPosition().toUnit(DistanceUnit.INCH).z;

            targetOffsetAngle_Vertical = tagLocationY;

            // how many degrees back is your limelight rotated from perfectly vertical?
            limelightMountAngleDegrees = 25.0;

            // distance from the center of the Limelight lens to the floor
            limelightLensHeightInches = 20.0;

            // distance from the target to the floor
            goalHeightInches = 60.0;

            angleToGoalDegrees = limelightMountAngleDegrees + targetOffsetAngle_Vertical;
            angleToGoalRadians = Math.toRadians(angleToGoalDegrees);
        } else {
            clearFoundAprilTag();
        }
    }
}