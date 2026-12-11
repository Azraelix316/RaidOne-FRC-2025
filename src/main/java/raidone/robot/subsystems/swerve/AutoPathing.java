package raidone.robot.subsystems.swerve;

import raidone.robot.RobotContainer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;

public class AutoPathing {

    public class bluePoses { // mirror these.

        public static double blueDefaultXerror = -0.05; // this is in meters

        public static final Pose2d ID12_LOADING = new Pose2d(16.759, 1.334, Rotation2d.fromDegrees(234)),
                ID13_LOADING = new Pose2d(16.651, 6.728, Rotation2d.fromDegrees(126)),
                ID16_PROCESSOR = new Pose2d(11.209, 0.674, Rotation2d.fromDegrees(270)),

                // This should be the right poses and orientation (directly flipped from red)
                ID17_REEF = new Pose2d(3.836, 2.881, Rotation2d.fromDegrees(60))
                        .transformBy(new Transform2d(0 + blueDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID18_REEF = new Pose2d(3.160, 4.00, Rotation2d.fromDegrees(0))
                        .transformBy(new Transform2d(0 + blueDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID19_REEF = new Pose2d(3.836, 5.134, Rotation2d.fromDegrees(300))
                        .transformBy(new Transform2d(0 + blueDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID20_REEF = new Pose2d(5.160, 5.134, Rotation2d.fromDegrees(240))
                        .transformBy(new Transform2d(0 + blueDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID21_REEF = new Pose2d(5.790, 4.00, Rotation2d.fromDegrees(180))
                        .transformBy(new Transform2d(0 + blueDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID22_REEF = new Pose2d(5.160, 2.881, Rotation2d.fromDegrees(120))
                        .transformBy(new Transform2d(0 + blueDefaultXerror, 0, Rotation2d.fromDegrees(0)));
    }

    public class redPoses { // Poses from PathplannerLib. May have distinct errors, which kayne or however
                            // is in charge will have to correct.

        public static double redDefaultXerror = -0.05; // this is in meters

        public static final Pose2d ID1_LOADING = new Pose2d(16.8, 6.5, Rotation2d.fromDegrees(55)),
                ID2_LOADING = new Pose2d(16.174, 0.63, Rotation2d.fromDegrees(305)),
                ID3_PROCESSOR = new Pose2d(11.532, 7.400, Rotation2d.fromDegrees(270)),

                ID6_REEF = new Pose2d(13.714, 2.881, Rotation2d.fromDegrees(120))
                        .transformBy(new Transform2d(0 + redDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID7_REEF = new Pose2d(14.390, 4.00, Rotation2d.fromDegrees(180))
                        .transformBy(new Transform2d(0 + redDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID8_REEF = new Pose2d(13.714, 5.134, Rotation2d.fromDegrees(240))
                        .transformBy(new Transform2d(0 + redDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID9_REEF = new Pose2d(12.390, 5.134, Rotation2d.fromDegrees(300))
                        .transformBy(new Transform2d(0 + redDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID10_REEF = new Pose2d(11.760, 4.00, Rotation2d.fromDegrees(0))
                        .transformBy(new Transform2d(0 + redDefaultXerror, 0, Rotation2d.fromDegrees(0))),
                ID11_REEF = new Pose2d(12.390, 2.881, Rotation2d.fromDegrees(60))
                        .transformBy(new Transform2d(0 + redDefaultXerror, 0, Rotation2d.fromDegrees(0)));
    }

    public static Pose2d tagIDtoPose(int tagName) {
        Pose2d targetPose;

        if (tagName == 1) {
            targetPose = redPoses.ID1_LOADING;
        } else if (tagName == 2) {
            targetPose = redPoses.ID2_LOADING;
        } else if (tagName == 3) {
            targetPose = redPoses.ID3_PROCESSOR;
        } else if (tagName == 6) {
            targetPose = redPoses.ID6_REEF;
        } else if (tagName == 7) {
            targetPose = redPoses.ID7_REEF;
        } else if (tagName == 8) {
            targetPose = redPoses.ID8_REEF;
        } else if (tagName == 9) {
            targetPose = redPoses.ID9_REEF;
        } else if (tagName == 10) {
            targetPose = redPoses.ID10_REEF;
        } else if (tagName == 11) {
            targetPose = redPoses.ID11_REEF;
        } else if (tagName == 12) {
            targetPose = bluePoses.ID12_LOADING;
        } else if (tagName == 13) {
            targetPose = bluePoses.ID13_LOADING;
        } else if (tagName == 16) {
            targetPose = bluePoses.ID16_PROCESSOR;
        } else if (tagName == 17) {
            targetPose = bluePoses.ID17_REEF;
        } else if (tagName == 18) {
            targetPose = bluePoses.ID18_REEF;
        } else if (tagName == 19) {
            targetPose = bluePoses.ID19_REEF;
        } else if (tagName == 20) {
            targetPose = bluePoses.ID20_REEF;
        } else if (tagName == 21) {
            targetPose = bluePoses.ID21_REEF;
        } else if (tagName == 22) {
            targetPose = bluePoses.ID22_REEF;
        } else {
            targetPose = RobotContainer.SWERVE.getPose();
        }

        return targetPose;
    }
}
