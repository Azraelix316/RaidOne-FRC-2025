package raidone.robot.subsystems.swerve;

import static raidone.robot.RobotContainer.SWERVE;

import com.ctre.phoenix6.Utils;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import raidone.lib.LimelightHelpers;

public class Limelight extends SubsystemBase {
    public enum LED_MODE {
        PIPELINE, OFF, BLINK, ON
    }

    public enum STREAM_MODE {
        STANDARD, PIP_MAIN, PIP_SECOND
    }

    private boolean ignoreAllLimes = false;

    private StructPublisher<Pose2d> flNT = NetworkTableInstance.getDefault().getStructTopic("flNT", Pose2d.struct)
            .publish();

    private LimelightHelpers.PoseEstimate limeFront;
    private LimelightHelpers.PoseEstimate limeFrontPrev;

    private Field2d limelightField = new Field2d();

    public static int tagName = 404;

    public static void initialize() {
        LimelightHelpers.setCameraPose_RobotSpace(
                "limelight-forward", 0.45,
                0,
                0,
                0,
                0,
                0);
    }

    /**
     * Constructs a {@link Limelight} subsytem instance
     */
    public Limelight() {
        limelightField.setRobotPose(SWERVE.getState().Pose);
        LimelightHelpers.setCameraPose_RobotSpace(
                "limelight-forward",
                0.47, 
                0.0,
                0.0,
                0.0,
                0.0,
                0.0);

    }

    /**
     * Sets the stream mode of the limelight
     *
     * @param limelightName The name of the limelight
     * @param mode          {@link STREAM_MODE} of the limelight
     */
    public void setStreamMode(String limelightName, STREAM_MODE mode) {
        if (mode == STREAM_MODE.STANDARD) {
            LimelightHelpers.setStreamMode_Standard(limelightName);
        } else if (mode == STREAM_MODE.PIP_MAIN) {
            LimelightHelpers.setStreamMode_PiPMain(limelightName);
        } else if (mode == STREAM_MODE.PIP_SECOND) {
            LimelightHelpers.setStreamMode_PiPSecondary(limelightName);
        }
    }

    /**
     * Sets the pipeline of the limelight
     *
     * @param limelightName The name of the limelight
     * @param pipeline      The pipeline index
     */
    public void setPipeline(String limelightName, int pipeline) {
        LimelightHelpers.setPipelineIndex(limelightName, pipeline);
    }

    /**
     * Sets the LED mode of the limelight
     *
     * @param limelightName The name of the limelight
     * @param mode          The LED mode
     */
    public void setLedMode(String limelightName, LED_MODE mode) {
        if (mode == LED_MODE.PIPELINE) {
            LimelightHelpers.setLEDMode_PipelineControl(limelightName);
        } else if (mode == LED_MODE.OFF) {
            LimelightHelpers.setLEDMode_ForceOff(limelightName);
        } else if (mode == LED_MODE.BLINK) {
            LimelightHelpers.setLEDMode_ForceBlink(limelightName);
        } else if (mode == LED_MODE.ON) {
            LimelightHelpers.setLEDMode_ForceOn(limelightName);
        }
    }

    /**
     * The main loop of the Limelight odometry thread
     */
    private void loop() {
        if (SWERVE.getPigeon2().getAngularVelocityZWorld().getValueAsDouble() > 720) {
            ignoreAllLimes = true;
        } else {
            ignoreAllLimes = false;
        }

        if (DriverStation.isAutonomousEnabled()) {
            updateFrontAuto();
        } else if (DriverStation.isTeleopEnabled()) {
            updateFrontTeleop();
        } else if (DriverStation.isDisabled()) {
            updateFrontDisabled();
        }
        updateTagID();
    }

    /**
     * Gets the tag ID of the front limelight
     *
     * @return The tag ID of the front limelight
     */
    public static int getTag() {
        return (int) (LimelightHelpers.getFiducialID("limelight-forward"));
    }

    /**
     * Gets the tag ID of the front limelight
     *
     * @return The tag ID of the front limelight
     */
    private void updateTagID() {
        limeFront = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-forward");

        if (limeFront != null && limeFront.pose != null) {
            tagName = getTag();
        }
    }

    /**
     * Updates the odometry for the front left limelight
     */
    private void updateFrontTeleop() {

        LimelightHelpers.SetRobotOrientation(
                "limelight-forward",
                SWERVE.getState().Pose.getRotation().getDegrees(),
                SWERVE.getPigeon2().getAngularVelocityZWorld().getValueAsDouble(),
                0,
                0,
                0,
                0);

        limeFront = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-forward");

        if (limeFront != null && limeFront.pose != null) {
            ignoreAllLimes = !poseInField(limeFront.pose) ||
                    (Math.abs(LimelightHelpers.getBotPose3d_wpiBlue("limelight-forward").getZ()) > 0.4) ||
                    (LimelightHelpers.getTA("limelight-forward") < 0.1) ||
                    (limeFrontPrev != null
                            && (limeFront.pose.getTranslation().getDistance(limeFrontPrev.pose.getTranslation()) /
                                    (limeFront.timestampSeconds
                                            - limeFrontPrev.timestampSeconds)) > TunerConstants.MaxSpeed
                                                    .baseUnitMagnitude())
                    ||
                    (limeFrontPrev != null && (limeFront.pose.getTranslation()
                            .getDistance(limeFrontPrev.pose
                                    .getTranslation()) > TunerConstants.MaxSpeed.baseUnitMagnitude() * 0.02))
                    ||
                    (limeFront.rawFiducials.length > 0 && limeFront.rawFiducials[0].ambiguity > 0.5 &&
                            limeFront.rawFiducials[0].distToCamera > 4.0)
                    ||
                    limeFront.pose.equals(new Pose2d(0, 0, Rotation2d.fromDegrees(0)));

            if (!ignoreAllLimes) {
                SmartDashboard.putBoolean("Fpose", true);
                flNT.set(limeFront.pose);

                SWERVE.addVisionMeasurement(
                        limeFront.pose,
                        Utils.fpgaToCurrentTime(limeFront.timestampSeconds),
                        VecBuilder.fill(0.2, 0.2, 3).div(LimelightHelpers.getTA("limelight-forward")));
            } else {
                SmartDashboard.putBoolean("Fpose", false);
            }

            limeFrontPrev = limeFront;
        }
    }

    /**
     * Updates the odometry for the front left limelight
     */
    private void updateFrontDisabled() {

        LimelightHelpers.SetRobotOrientation(
                "limelight-forward",
                SWERVE.getState().Pose.getRotation().getDegrees(),
                SWERVE.getPigeon2().getAngularVelocityZWorld().getValueAsDouble(),
                0,
                0,
                0,
                0);

        limeFront = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-forward");

        if (limeFront != null && limeFront.pose != null) {
            ignoreAllLimes = !poseInField(limeFront.pose) ||
                    (Math.abs(LimelightHelpers.getBotPose3d_wpiBlue("limelight-forward").getZ()) > 0.4) ||
                    (LimelightHelpers.getTA("limelight-forward") < 0.1) ||
                    (limeFrontPrev != null
                            && (limeFront.pose.getTranslation().getDistance(limeFrontPrev.pose.getTranslation()) /
                                    (limeFront.timestampSeconds
                                            - limeFrontPrev.timestampSeconds)) > TunerConstants.MaxSpeed
                                                    .baseUnitMagnitude())
                    ||
                    (limeFrontPrev != null && (limeFront.pose.getTranslation()
                            .getDistance(limeFrontPrev.pose
                                    .getTranslation()) > TunerConstants.MaxSpeed.baseUnitMagnitude() * 0.02))
                    ||
                    (limeFront.rawFiducials.length > 0 && limeFront.rawFiducials[0].ambiguity > 0.5 &&
                            limeFront.rawFiducials[0].distToCamera > 4.0)
                    ||
                    limeFront.pose.equals(new Pose2d(0, 0, Rotation2d.fromDegrees(0)));

            if (!ignoreAllLimes) {
                SmartDashboard.putBoolean("Fpose", true);
                flNT.set(limeFront.pose);

                SWERVE.addVisionMeasurement(
                        limeFront.pose,
                        Utils.fpgaToCurrentTime(limeFront.timestampSeconds),
                        VecBuilder.fill(0.1, 0.1, 2.5).div(LimelightHelpers.getTA("limelight-forward")));
            } else {
                SmartDashboard.putBoolean("Fpose", false);
            }

            limeFrontPrev = limeFront;
        }
    }

    /**
     * Updates the odometry for the front left limelight
     */
    private void updateFrontAuto() {

        LimelightHelpers.SetRobotOrientation(
                "limelight-forward",
                SWERVE.getState().Pose.getRotation().getDegrees(),
                SWERVE.getPigeon2().getAngularVelocityZWorld().getValueAsDouble(),
                0,
                0,
                0,
                0);

        limeFront = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-forward");

        if (limeFront != null && limeFront.pose != null) {
            ignoreAllLimes = !poseInField(limeFront.pose) ||
                    (Math.abs(LimelightHelpers.getBotPose3d_wpiBlue("limelight-forward").getZ()) > 0.4) ||
                    (LimelightHelpers.getTA("limelight-forward") < 0.1) ||
                    (limeFrontPrev != null
                            && (limeFront.pose.getTranslation().getDistance(limeFrontPrev.pose.getTranslation()) /
                                    (limeFront.timestampSeconds
                                            - limeFrontPrev.timestampSeconds)) > TunerConstants.MaxSpeed
                                                    .baseUnitMagnitude())
                    ||
                    (limeFrontPrev != null && (limeFront.pose.getTranslation()
                            .getDistance(limeFrontPrev.pose
                                    .getTranslation()) > TunerConstants.MaxSpeed.baseUnitMagnitude() * 0.02))
                    ||
                    (limeFront.rawFiducials.length > 0 && limeFront.rawFiducials[0].ambiguity > 0.5 &&
                            limeFront.rawFiducials[0].distToCamera > 4.0)
                    ||
                    limeFront.pose.equals(new Pose2d(0, 0, Rotation2d.fromDegrees(0)));

            if (!ignoreAllLimes) {
                SmartDashboard.putBoolean("Fpose", true);
                flNT.set(limeFront.pose);

                if (Math.abs(SWERVE.getRobotRelativeSpeeds().vxMetersPerSecond) < 0.1
                        && Math.abs(SWERVE.getRobotRelativeSpeeds().vyMetersPerSecond) < 0.1) {
                    SWERVE.addVisionMeasurement(
                            limeFront.pose,
                            Utils.fpgaToCurrentTime(limeFront.timestampSeconds),
                            VecBuilder.fill(0.3, 0.3, 3).div(LimelightHelpers.getTA("limelight-forward")));
                } else {
                    SWERVE.addVisionMeasurement(
                            limeFront.pose,
                            Utils.fpgaToCurrentTime(limeFront.timestampSeconds),
                            VecBuilder.fill(1.5, 1.5, 5).div(LimelightHelpers.getTA("limelight-forward")));
                }
            } else {
                SmartDashboard.putBoolean("Fpose", false);
            }

            limeFrontPrev = limeFront;
        }
    }

    /**
     * Checks if a pose is inside the field dimensions
     *
     * @param pose The {@link Pose2d} to check
     * @return True if the pose is inside the field dimensions, false otherwise
     */
    private boolean poseInField(Pose2d pose) {
        return pose.getTranslation().getX() > 0 &&
                pose.getTranslation().getX() < 17.55 &&
                pose.getTranslation().getY() > 0 &&
                pose.getTranslation().getY() < 8.05;
    }

    @Override
    public void periodic() {
        loop();

        if (!ignoreAllLimes && limeFront != null && limeFront.pose != null) {
            limelightField.setRobotPose(limeFront.pose);
        }
        if (limelightField != null) {
            SmartDashboard.putData("Limelight Pose", limelightField);
        }

    }
}