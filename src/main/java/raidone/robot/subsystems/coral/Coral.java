package raidone.robot.subsystems.coral;


import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import raidone.robot.subsystems.coral.CoralConstants.CoralState;
import static raidone.robot.subsystems.coral.CoralConstants.*;

/*
 * Coral Intake Skeleton Code
 */
public class Coral extends SubsystemBase {


    /*
     * Constructor
     */
    public Coral() {
    }

    /**
     * Creates a command to intake coral into the robot.
     * This command will run the intake motor until the coral is detected.
     * After the coral is intaked, the command will stop the motors.
     * 
     * @return A Command that will intake coral into the robot.
     */
    public Command coralIntakeIn() {
        return runEnd(() -> INTAKE_MOTOR.setSpeed(INTAKE_SPEED), () -> INTAKE_MOTOR.stop());
    }

    /**
     * Creates a command to release coral from the intake.
     * This command will run the intake motor in reverse until the coral is no
     * longer detected.
     * After the coral is released, the command will pause for a specified amount of
     * time before stopping the motors.
     * 
     * @return A Command that will release coral from the intake.
     */
    public Command coralIntakeOut() {
        return runEnd(() -> INTAKE_MOTOR.setSpeed(RELEASE_SPEED), () -> INTAKE_MOTOR.stop());
    }
    public Command startIntake() {
        return runOnce(() -> INTAKE_MOTOR.setSpeed(INTAKE_SPEED));
    }

    public Command startRelease() {
        return runOnce(() -> INTAKE_MOTOR.setSpeed(RELEASE_SPEED));
    }

    public Command stopCommand() {
        return runOnce(() -> INTAKE_MOTOR.stop());
    }

    /**
     * Periodically updates the state of the coral intake system.
     * Retrieves the current distance from the laser sensor and updates the
     * dashboard.
     * Sets the coral intake status and state based on motor output and distance.
     */
    @Override
    public void periodic() {
        INTAKE_MOTOR.updateIO(CORAL_DATA);
        if (CORAL_DATA.velocity.magnitude() > 0.01) {
            coralState = CoralState.INTAKING;
        } else if (CORAL_DATA.velocity.magnitude() < -0.01) {
            coralState = CoralState.RELEASING;
        } else {
            coralState = CoralState.STOPPED;
        }
        SmartDashboard.putString("Coral State", coralState.toString());
    }
}