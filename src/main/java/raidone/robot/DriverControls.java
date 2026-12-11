package raidone.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static raidone.robot.RobotContainer.CLIMB;
import static raidone.robot.RobotContainer.CORAL;
import static raidone.robot.RobotContainer.ELEVATOR;
import static raidone.robot.RobotContainer.SWERVE;
import static raidone.robot.commands.SwerveDriveRequests.*;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import raidone.robot.commands.Cloos;
import raidone.robot.commands.SwerveDriveRequests;
import raidone.robot.subsystems.elevator.ElevatorConstants;
import raidone.robot.subsystems.swerve.TunerConstants;

public class DriverControls {
        // the xbox controller for the driverS
        public static final CommandXboxController driver = new CommandXboxController(0);

        private static final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
                        .withDeadband(TunerConstants.MaxSpeed.in(MetersPerSecond) * 0.1)
                        .withRotationalDeadband(TunerConstants.MaxAngularSpeed.in(RadiansPerSecond) / 5)
                        .withDriveRequestType(DriveRequestType.Velocity);

        private static final SwerveRequest.FieldCentricFacingAngle lockDrive = new SwerveRequest.FieldCentricFacingAngle()
                        .withDeadband(TunerConstants.MaxSpeed.in(MetersPerSecond) * 0.1)
                        .withRotationalDeadband(TunerConstants.MaxAngularSpeed.in(RadiansPerSecond) / 5)
                        .withSteerRequestType(SteerRequestType.Position)
                        .withDriveRequestType(DriveRequestType.Velocity);

        public static final SwerveRequest defaultDriveControls() {
                return drive
                                .withVelocityX( -driver.getLeftY() 
                                                * TunerConstants.MaxSpeed.in(MetersPerSecond)
                                                * TunerConstants.DRIVER_SPEED)
                                .withVelocityY( -driver.getLeftX() 
                                                * TunerConstants.MaxSpeed.in(MetersPerSecond)
                                                * TunerConstants.DRIVER_SPEED)
                                .withRotationalRate(-driver.getRightX()
                                                * TunerConstants.MaxAngularSpeed.in(RadiansPerSecond)
                                                * TunerConstants.DRIVER_SPEED);
        }

        public static SwerveRequest headingLockDriveControls() {
                return lockDrive
                                .withVelocityX( -driver.getLeftY() 
                                                * TunerConstants.MaxSpeed.in(MetersPerSecond)
                                                * TunerConstants.DRIVER_SPEED)
                                .withVelocityY( -driver.getLeftX() 
                                                * TunerConstants.MaxSpeed.in(MetersPerSecond)
                                                * TunerConstants.DRIVER_SPEED)
                                .withTargetDirection(new Rotation2d(SWERVE.angleLockDegrees));
        }

        /**
         * method to configure the controls bindings for the driver
         */
        public static void bind() {
                SwerveDriveRequests.initRequests();
                SWERVE.setDefaultCommand(SWERVE.applyRequest(() -> defaultDriveControls()));

                driver.start().onTrue(SWERVE.runOnce(() -> SWERVE.seedFieldCentric()));

                driver.povLeft().whileTrue(SWERVE.applyRequest(() -> strafeLeft(0.3)));
                driver.povRight().whileTrue(SWERVE.applyRequest(() -> strafeRight(0.3)));
                driver.povUp().whileTrue(SWERVE.applyRequest(() -> strafeUp(0.3)));
                driver.povDown().whileTrue(SWERVE.applyRequest(() -> strafeDown(0.3)));

                driver.rightBumper().and(driver.rightTrigger()).whileTrue(Cloos.Processor(ELEVATOR));
                driver.rightBumper().and(driver.leftTrigger()).whileTrue(CORAL.coralIntakeOut());

                driver.rightBumper().and(driver.rightTrigger().negate().and(driver.leftTrigger().negate()))
                                .onTrue(CORAL.coralIntakeOut().withTimeout(2.5));
                driver.leftBumper().onTrue(CORAL.coralIntakeIn().withTimeout(2.5));

                driver.leftTrigger().whileTrue(SWERVE.stop().andThen(SWERVE.alignWithTagWithOffset()));

                driver.x().whileTrue(CLIMB.runDeploy(0.8));
                driver.back().whileTrue(CLIMB.runDeploy(-0.8));
                driver.start().onTrue(SWERVE.runOnce(() -> SWERVE.seedFieldCentric()));
                driver.a().whileTrue(CLIMB.runWinch(-0.75)
                                .alongWith(ELEVATOR.moveTo(ElevatorConstants.Setpoints.Extension.DC_HOME_POSITION,
                                                ElevatorConstants.Setpoints.Rotation.CLIMB_POSITION)));
                driver.y().whileTrue(CLIMB.runWinch(0.75)
                                .alongWith(ELEVATOR.moveTo(ElevatorConstants.Setpoints.Extension.DC_HOME_POSITION,
                                                ElevatorConstants.Setpoints.Rotation.CLIMB_POSITION)));
                driver.b().and(OperatorControls.POST_SWITCH.negate()).onTrue(laserAlignLeft());
                driver.b().and(OperatorControls.POST_SWITCH).onTrue(laserAlignRight());

        }

}