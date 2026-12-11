package raidone.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static raidone.robot.RobotContainer.SWERVE;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import raidone.robot.DriverControls;
// import raidone.robot.subsystems.swerve.AutoPathing;
// import raidone.robot.subsystems.swerve.Limelight;
import raidone.robot.subsystems.swerve.TunerConstants;
import static raidone.robot.RobotContainer.LASER_ARRAY;
public class SwerveDriveRequests {
        private static final SwerveRequest.RobotCentric robotDrive = new SwerveRequest.RobotCentric()
                        .withDriveRequestType(DriveRequestType.Velocity);
        public static final SwerveRequest.FieldCentricFacingAngle pointDrive = new SwerveRequest.FieldCentricFacingAngle()
                        .withDeadband(TunerConstants.MaxSpeed.in(MetersPerSecond) * 0.1)
                        .withRotationalDeadband(TunerConstants.MaxAngularSpeed.in(RadiansPerSecond) * 0.1)
                        .withSteerRequestType(SteerRequestType.Position)
                        .withDriveRequestType(DriveRequestType.Velocity);
                        
        private static final SwerveRequest.PointWheelsAt pointWheelsDrive = new SwerveRequest.PointWheelsAt()
                        .withSteerRequestType(SteerRequestType.Position)
                        .withDriveRequestType(DriveRequestType.Velocity);

        public static void initRequests() {
                pointDrive.HeadingController = new PhoenixPIDController(6.0, 0, 0.0);
                pointDrive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
                pointDrive.HeadingController.setTolerance(2);
        }
        // Angular Commands
        /**
         * Point the wheels to a specific angle, with a timeout of 0.03 seconds
         * 
         * @param degrees
         * @return Command using swerve.applyRequest
         */
        public static final Command point(double degrees) {
                return SWERVE.applyRequest(
                                () -> pointWheelsDrive.withModuleDirection(new Rotation2d(Degrees.of(degrees))))
                                .withTimeout(0.03);
        }

        // Strafe Commands

        /**
         * Swerve Request for approaching a target while holding a rotation angle
         * 
         * @param speed The speed to approach as a percenetage of the max speed
         * @return The Swerve Request to apply (need to setControl after)
         */
        public static final SwerveRequest approachForward(double speed) {
                return robotDrive.withVelocityX(TunerConstants.MaxSpeed.in(MetersPerSecond) * speed).withVelocityY(0);
        }

        /**
         * Swerve Request to strafe left (robot centric)
         * 
         * @param speed The speed to approach as a percenetage of the max speed
         * @return The Swerve Request to apply (need to setControl after)
         */
        public static final SwerveRequest strafeLeft(double speed) {
                return robotDrive.withVelocityY(TunerConstants.MaxSpeed.in(MetersPerSecond) * speed).withVelocityX(0);
        }

        /**
         * Swerve Request to strafe forward (robot centric)
         * 
         * @param speed The speed to approach as a percenetage of the max speed
         * @return The Swerve Request to apply (need to setControl after)
         */
        public static final SwerveRequest strafeUp(double speed) {
                return robotDrive.withVelocityX(TunerConstants.MaxSpeed.in(MetersPerSecond) * speed).withVelocityY(0);
        }

        /**
         * Swerve Request to strafe back (robot centric)
         * 
         * @param speed The speed to approach as a percenetage of the max speed
         * @return The Swerve Request to apply (need to setControl after)
         */
        public static final SwerveRequest strafeDown(double speed) {
                return robotDrive.withVelocityX(-TunerConstants.MaxSpeed.in(MetersPerSecond) * speed).withVelocityY(0);
        }

        /**
         * Swerve Request to strafe right (robot centric)
         * 
         * @param speed The speed to approach as a percenetage of the max speed
         * @return The Swerve Request to apply (need to setControl after)
         */
        public static final SwerveRequest strafeRight(double speed) {
                return robotDrive.withVelocityX(0).withVelocityY(-TunerConstants.MaxSpeed.in(MetersPerSecond) * speed);
        }

        // LaserCAN based Commands

        /**
         * Command to Strafe Right while aligning with the right laserCAN sensor
         * SEQUENCE Command:
         * 1. Appraoches until the robot is at the wall
         * 2. Strafes right until the robot has reached the right reef branch
         * 
         * @return The Command to align with the reef base and the right reef
         */
        public static final Command laserAlignRight() {
                return Commands.sequence(laserApproach(), laserStrafeRight());
        }

        /**
         * Command to Strafe Left while aligning with the right laserCAN sensor
         * SEQUENCE Command:
         * 1. Appraoches until the robot is at the wall
         * 2. Strafes left until the robot has reached the left reef branch
         * 
         * @return The Command to align with the reef base and the left reef
         */
        public static final Command laserAlignLeft() {
                return Commands.sequence(laserApproach(), laserStrafeLeft());
        }

        /**
         * Command to Strafe Right while aligning with the right laserCAN sensor
         * Sequence (Utilizing .andThen, not Commands.sequence)
         * 1. Point wheels sideways
         * 2. Wait for 0.1 seconds
         * 3. Strafe right until the robot has reached the right reef branch
         * 4. Ending Timout of 0.01 seconds
         * 
         * @return The Command to align with the right reef
         */
    public static final Command laserStrafeRight() {
            return point(90).andThen(Commands.waitSeconds(0.1).andThen(
                            SWERVE.applyRequest(() -> strafeRight(0.11)))
                            .until(() -> !LASER_ARRAY.getStatuses()[3]))
                            .andThen(SWERVE
                                            .applyRequest(() -> DriverControls.defaultDriveControls())
                                            .withTimeout(0.01));
    }
                    
        /**
         * Command to Strafe Left while aligning with the left laserCAN sensor
         * Sequence (Utilizing .andThen, not Commands.sequence)
         * 1. Point wheels sideways
         * 2. Wait for 0.1 seconds
         * 3. Strafe left until the robot has reached the left reef branch
         * 4. Ending Timout of 0.01 seconds
         * 
         * @return
         */
        public static final Command laserStrafeLeft() {
                return point(270).andThen(Commands.waitSeconds(0.1).andThen(
                                SWERVE.applyRequest(() -> strafeLeft(0.085)))
                                .until(() -> !LASER_ARRAY.getStatuses()[0]))
                                .andThen(SWERVE
                                                .applyRequest(() -> DriverControls.defaultDriveControls())
                                                .withTimeout(0.01));
        }

        /**
         * Command to approach the wall until the robot is at the wall
         * Utilizing .until
         * Ending Timout of 0.01 seconds
         * 
         * @return
         */
        public static final Command laserApproach() {
                return (SWERVE.applyRequest(() -> approachForward(0.3))
                                .until(() -> LASER_ARRAY.getStatuses()[2]
                                                && LASER_ARRAY.getStatuses()[3]))
                                .withTimeout(0.7);
        }

        /**
         * Command to approach the wall until the robot is at the wall
         * Utilizing .until
         * Ending Timout of 0.01 seconds
         * 
         * @return
         */
        public static final Command autoLaserApproach() {
                return (SWERVE.applyRequest(() -> approachForward(0.1))
                                .until(() -> LASER_ARRAY.getStatuses()[2]
                                                && LASER_ARRAY.getStatuses()[3]))
                                .withTimeout(0.7);
        }


        

        /**
         * updateAngleLock for field centric driving while holding a rotation angle
         * note that x is defined as driver forward by default but can be changed
         * 
         * @param angle field centric degrees to lock angle to
         */
        public static final Command updateAngleLock(double angle) {
                // double target = SWERVE.getPose().getRotation().getDegrees() + angle;

                return (SWERVE.applyRequest(() -> pointDrive.withTargetDirection(
                                Rotation2d.fromDegrees(SWERVE.getPose().getRotation().getDegrees() + angle + 180))));
        }
}
