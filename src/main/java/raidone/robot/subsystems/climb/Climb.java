package raidone.robot.subsystems.climb;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static raidone.robot.subsystems.climb.ClimbConstants.*;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import static raidone.robot.RobotContainer.LED;

/**
 * Climb subsystem for controlling the climbing mechanism.
 */
public class Climb extends SubsystemBase {

    /**
     * Constructs a Climb subsystem with the specified ClimbIO.
     *
     * @param climbIO The ClimbIO instance to use for input/output operations.
     */
    public Climb() {
    }


    /**
     * Runs the deploy motor with the specified voltage.
     *
     * @param volts The voltage to apply to the deploy motor.
     * @return Command to run the deploy motor.
     */
    public Command runDeploy(double volts) {
        return runOnce(() -> DEPLOY_MOTOR.getRotor().configure(DEPLOY_CONFIGS.DEPLOY_CONFIG.idleMode(IdleMode.kBrake),ResetMode.kResetSafeParameters,PersistMode.kNoPersistParameters))
                .andThen(runEnd(() -> DEPLOY_MOTOR.setSpeed(volts), () -> DEPLOY_MOTOR.stop()));
    }

    /**
     * Runs the winch motor with the specified voltage.
     *
     * @param volts The voltage to apply to the winch motor.
     * @return Command to run the winch motor.
     */
    public Command runWinch(double volts) {
        return runOnce(() -> DEPLOY_MOTOR.getRotor().configure(DEPLOY_CONFIGS.DEPLOY_CONFIG.idleMode(IdleMode.kCoast),ResetMode.kResetSafeParameters,PersistMode.kNoPersistParameters))
                .andThen(runEnd(() -> WINCH_MOTOR.setOpenLoop(volts), () -> WINCH_MOTOR.stop()));
    }



    @Override
    public void periodic() {
        WINCH_MOTOR.updateIO(WINCH_DATA);
        DEPLOY_MOTOR.updateIO(DEPLOY_DATA);
        if (Math.abs(WINCH_DATA.velocity.magnitude()) > 0.01) {
            climbState = ClimbState.WINCHING;
            //LED.winching();
        } else if (Math.abs(DEPLOY_DATA.velocity.magnitude()) > 0.01) {
            climbState = ClimbState.DEPLOYING;
            //LED.deploying();
        } else if (Math.abs(DEPLOY_DATA.position.magnitude() - CLIMB_SETPOINTS.DEPLOY_POSITION) < 1) {
            climbState = ClimbState.READY;
            LED.climbReady();
        } else {
            climbState = ClimbState.STOPPED;
            //LED.climbStop();
        }
        SmartDashboard.putString("ClimbState", climbState.toString());
        SmartDashboard.putNumber("climb mag", ClimbConstants.DEPLOY_MOTOR.getRotor().getEncoder().getPosition());
    }
}