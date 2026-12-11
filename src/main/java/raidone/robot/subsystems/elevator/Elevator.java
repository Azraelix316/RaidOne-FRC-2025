package raidone.robot.subsystems.elevator;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import static raidone.robot.RobotContainer.LED;
import raidone.robot.subsystems.elevator.ElevatorConstants.ConfigExtension;
import raidone.robot.subsystems.elevator.ElevatorConstants.ElevatorState;
import raidone.robot.subsystems.elevator.ElevatorConstants.Setpoints;

import static raidone.robot.subsystems.elevator.ElevatorConstants.*;
import static raidone.robot.subsystems.elevator.ElevatorConstants.EXTENSION_MOTOR;
import static raidone.robot.subsystems.elevator.ElevatorConstants.EXT_DATA;
import static raidone.robot.subsystems.elevator.ElevatorConstants.ROTATION_MOTOR;
import static raidone.robot.subsystems.elevator.ElevatorConstants.ROT_DATA;
import static raidone.robot.subsystems.elevator.ElevatorConstants.elevatorState;

import au.grapplerobotics.LaserCan;

import static edu.wpi.first.units.Units.*;

/*
 * Elevator Skeleton Code
 */
public class Elevator extends SubsystemBase {
    private double extensionPosition, rotationPosition;
    public double extOffset, rotOffset;
    public double lastExt, lastRot;

    /**
     * Private constructor for the Elevator subsystem.
     * Initializes motor configuration and sets up Motion Magic parameters.
     */
    public Elevator() {
        applyLaserConfig();
        applyFollowerConfig();
    }

    /**
     * Get LaserCAN Distance.
     * 
     * @return the distance in millimeters, NOT CM or INCHES
     */
    public double getLaserDistance() {

        double distance = -1;

        LaserCan.Measurement measurement = LASER_CAN.getMeasurement();

        if (measurement != null && measurement.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT) {
            distance = measurement.distance_mm;
        } else {
            System.out.println("Oh no! The target is out of range, or we can't get a reliable measurement!");
        }
        return distance;
    }

    /**
     * Map the raw distance to a rotation value
     * 
     * @param rawDistance The raw distance from the laser sensor
     * @return The rotation value
     */
    public static double mapRange(double rawDistance) {
        return ConfigExtension.MIN_ROTATION + (rawDistance - ConfigExtension.MIN_DISTANCE)
                * (ConfigExtension.MAX_ROTATION - ConfigExtension.MIN_ROTATION)
                / (ConfigExtension.MAX_DISTANCE - ConfigExtension.MIN_DISTANCE);
    }

    /**
     * Manually reset the motor encoder
     * 
     * @return Command to reset encoder
     */
    public Command resetMotorEncoder() {
        return runOnce(() -> EXTENSION_MOTOR.getMotor().setPosition(mapRange(this.getLaserDistance())))
                .andThen(new InstantCommand(
                        () -> {
                            this.extOffset = 0;
                            this.rotOffset = 0;
                        }));
    }

    /**
     * Move the elevator to a target extension and rotation
     * 
     * @param extPoint The point to extend to
     * @param rotPoint The point to rotate to
     * @return The Command to move the entire elevator
     */
    public Command moveTo(double extPoint, double rotPoint) {

        return runOnce(() -> {
            this.lastExt = extPoint;
            this.lastRot = rotPoint;
        }).andThen(runOnce(() -> {
            EXTENSION_MOTOR.setProfiledPosition(Rotations.of(extPoint + extOffset));
            ROTATION_MOTOR.setProfiledPosition(Rotations.of(rotPoint + rotOffset));
        }));
    }

    /**
     * Move the elevator to a target extension and rotation sequentially, with
     * rotation first
     * 
     * @param extPoint The point to extend to
     * @param rotPoint The point to rotate to
     * @return The Command to move the entire elevator
     */
    public Command moveSequenceRot(double extPoint, double rotPoint) {
        return runOnce(() -> ROTATION_MOTOR.setProfiledPosition(Rotations.of(rotPoint + rotOffset)))
                .andThen(Commands.waitSeconds(0.75))
                .andThen(() -> EXTENSION_MOTOR.setProfiledPosition(Rotations.of(extPoint + extOffset)))
                .andThen(Commands.waitSeconds(0.75));
    }

    /**
     * Move the elevator to a target extension and rotation sequentially, with
     * extension first
     * 
     * @param extPoint The point to extend to
     * @param rotPoint The point to rotate to
     * @return The Command to move the entire elevator
     */
    public Command moveSequenceExt(double extPoint, double rotPoint) {
        return runOnce(() -> EXTENSION_MOTOR.setProfiledPosition(Rotations.of(extPoint + extOffset)))
                .andThen(Commands.waitSeconds(0.3))
                .andThen(() -> ROTATION_MOTOR.setProfiledPosition(Rotations.of(rotPoint + rotOffset)))
                .andThen(Commands.waitSeconds(0.75));
    }

    public Command reMove() {
        return (runOnce(() -> {
            EXTENSION_MOTOR.setProfiledPosition(Rotations.of(lastExt + extOffset));
            ROTATION_MOTOR.setProfiledPosition(Rotations.of(lastRot + rotOffset));
        }));
    }

    /**
     * Voltage cycles the elevator rotation motor, and stops when the command ends
     * 
     * @param volts
     * @return Command
     */
    public Command openLoopRotation(double volts) {
        return runEnd(() -> ROTATION_MOTOR.setOpenLoop(volts), () -> ROTATION_MOTOR.stop());
    }

    /**
     * Voltage cycles the elevator extension motor, and stops when the command ends
     * 
     * @param volts
     * @return Command
     */
    public Command openLoopExtension(double volts) {
        return runEnd(() -> EXTENSION_MOTOR.setOpenLoop(volts), () -> EXTENSION_MOTOR.stop());
    }

    public void trimUp() {
        if (extOffset <= 0.35) {
            extOffset += 0.05;
        }
    }

    public void trimDown() {
        if (extOffset >= -0.35) {
            extOffset -= 0.05;
        }
    }

    public void trimForward() {
        rotOffset -= 0.005;
    }

    public void trimBack() {
        rotOffset += 0.005;
    }

    @Override
    public void periodic() {
        ROTATION_MOTOR.updateIO(ROT_DATA);
        EXTENSION_MOTOR.updateIO(EXT_DATA);
        rotationPosition = ROT_DATA.position.magnitude();
        extensionPosition = EXT_DATA.position.magnitude();
        if (Math.abs(Setpoints.Extension.DC_HOME_POSITION - extensionPosition) <= 0.05
                && Math.abs(Setpoints.Rotation.DC_HOME_POSITION - rotationPosition) <= 0.02) {
            // sets if difference is below or equal to
            elevatorState = ElevatorState.HOME;
            LED.home();

        } else if (Math.abs(Setpoints.Extension.INTAKE_POSITION - extensionPosition) <= 0.05
                && Math.abs(Setpoints.Rotation.INTAKE_POSITION - rotationPosition) <= 0.02) {
            elevatorState = ElevatorState.INTAKE;
            LED.intake();

        } else if (Math.abs(Setpoints.Extension.TIER1_POSITION - extensionPosition) <= 0.05
                && Math.abs(Setpoints.Rotation.TIER1_POSITION - rotationPosition) <= 0.02) {
            elevatorState = ElevatorState.TIER1;
            LED.tier1();

        } else if (Math.abs(Setpoints.Extension.TIER2_POSITION - extensionPosition) <= 0.05 &&
                Math.abs(Setpoints.Rotation.TIER2_POSITION - rotationPosition) <= 0.02) {
            elevatorState = ElevatorState.TIER2;
            LED.tier2();

        } else if (Math.abs(Setpoints.Extension.TIER3_POSITION - extensionPosition) <= 0.05 &&
                Math.abs(Setpoints.Rotation.TIER3_POSITION - rotationPosition) <= 0.02) {
            elevatorState = ElevatorState.TIER3;
            LED.tier3();
        } else if (Math.abs(Setpoints.Extension.PROCESSOR_POSITION - extensionPosition) <= 0.05 &&
        Math.abs(Setpoints.Rotation.PROCESSOR_POSITION - rotationPosition) <= 0.02) {
            elevatorState = ElevatorState.PROCESSOR;
            LED.tier3();
        } else {
            elevatorState = ElevatorState.MOVING;
            LED.moving();
        }
        SmartDashboard.putString("Elevator State", elevatorState.toString());
        // SmartDashboard.putNumber("lzr dis", getLaserDistance());
        // SmartDashboard.putNumber("motor encoder", extensionPosition);
    }
}