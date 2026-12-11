package raidone.robot.subsystems.coral;


import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import raidone.lib.motors.R0SparkMax;
import raidone.lib.motors.R0MotorIO.MotorIO;

public class CoralConstants {

    public static final double INTAKE_SPEED = -1;
    public static final double RELEASE_SPEED = 0.94;
    public static R0SparkMax INTAKE_MOTOR=new R0SparkMax(INTAKE_CONFIGS.MOTOR_ID, MotorType.kBrushless, INTAKE_CONFIGS.config);
    public static final MotorIO CORAL_DATA = new MotorIO();

    public static enum CoralState {
        INTAKING,
        RELEASING,
        STOPPED,
        UNDETERMINED
    }

    public static CoralState coralState = CoralState.UNDETERMINED;
    
    public static class INTAKE_CONFIGS {
    public static final int MOTOR_ID = 1;
    public static final int STALL_CURRENT_LIMIT = 25;
    public static final int FREE_CURRENT_LIMIT = 30;
    public static final EncoderConfig ENCODER_CONFIG = new EncoderConfig()
            .positionConversionFactor(1000)
            .velocityConversionFactor(1000);
    public static final ClosedLoopConfig CLOSED_LOOP_CONFIG = new ClosedLoopConfig()
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(1.0, 0.0, 0.0);
    public static SparkMaxConfig config = (SparkMaxConfig) (new SparkMaxConfig()
            .inverted(true)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(STALL_CURRENT_LIMIT, FREE_CURRENT_LIMIT)
            .apply(ENCODER_CONFIG)
            .apply(CLOSED_LOOP_CONFIG));
    }
}