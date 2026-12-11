package raidone.robot.subsystems.climb;

import com.ctre.phoenix6.configs.CommutationConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorArrangementValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.SoftLimitConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import raidone.lib.motors.R0FXSRotor;
import raidone.lib.motors.R0SparkMax;
import raidone.lib.motors.R0MotorIO.MotorIO;

public class ClimbConstants {

        public static final R0FXSRotor WINCH_MOTOR = new R0FXSRotor(0, "rio", WINCH_CONFIGS.WINCH_CONFIG);
        public static final R0SparkMax DEPLOY_MOTOR = new R0SparkMax(DEPLOY_CONFIGS.ID, MotorType.kBrushless,
                        DEPLOY_CONFIGS.DEPLOY_CONFIG);
        public static final MotorIO WINCH_DATA = new MotorIO();
        public static final MotorIO DEPLOY_DATA = new MotorIO();

        public static enum ClimbState {
                READY,
                DEPLOYING,
                WINCHING,
                STOPPED,
                UNDETERMINED
        }

        public static ClimbState climbState = ClimbState.UNDETERMINED;

        public static class WINCH_CONFIGS {
                public static int WINCH_ID = 0;
                // TODO: SET WINCH LIMITS
                public static double CURRENT_LIMIT = 70, EPSILON = 0.1;
                public static MotorOutputConfigs WINCH_OUT_CONFIGS = new MotorOutputConfigs()
                                .withInverted(InvertedValue.Clockwise_Positive).withNeutralMode(NeutralModeValue.Brake);
                public static CurrentLimitsConfigs WINCH_CURRENT_LIMITS = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(WINCH_CONFIGS.CURRENT_LIMIT).withStatorCurrentLimitEnable(true)
                                .withSupplyCurrentLimit(40).withSupplyCurrentLimitEnable(true);
                public static HardwareLimitSwitchConfigs WINCH_HARDWARE_LIMIT_CONFIGS = new HardwareLimitSwitchConfigs()
                                .withForwardLimitEnable(false).withReverseLimitEnable(false);
                public static CommutationConfigs WINCH_MOTOR_ARRANGEMENT = new CommutationConfigs()
                                .withMotorArrangement(MotorArrangementValue.Minion_JST);
                public static TalonFXSConfiguration WINCH_CONFIG = new TalonFXSConfiguration()
                                .withCommutation(WINCH_MOTOR_ARRANGEMENT)
                                .withMotorOutput(WINCH_OUT_CONFIGS).withCurrentLimits(WINCH_CURRENT_LIMITS)
                                .withHardwareLimitSwitch(WINCH_HARDWARE_LIMIT_CONFIGS);
        }



        public static class DEPLOY_CONFIGS {
                public static int ID = 7, CURRENT_LIMIT = 30;
                // TODO: SET DEPLOY LIMITS
                public static double FORWARD_LIMIT = -100,
                                REVERSE_LIMIT = -28500;
                public static final SoftLimitConfig DEPLOY_SOFT_LIMITS = new SoftLimitConfig()
                                .forwardSoftLimit(DEPLOY_CONFIGS.FORWARD_LIMIT)
                                .forwardSoftLimitEnabled(false)
                                .reverseSoftLimit(DEPLOY_CONFIGS.REVERSE_LIMIT)
                                .reverseSoftLimitEnabled(false);
        
                public static final EncoderConfig DEPLOY_ENCODER_CONFIG = new EncoderConfig()
                                .positionConversionFactor(1)
                                .velocityConversionFactor(1);
                public static SparkMaxConfig DEPLOY_CONFIG = (SparkMaxConfig) (new SparkMaxConfig()
                                .inverted(true)
                                .idleMode(IdleMode.kCoast)
                                .smartCurrentLimit(DEPLOY_CONFIGS.CURRENT_LIMIT)
                                .apply(DEPLOY_SOFT_LIMITS)
                                .apply(DEPLOY_ENCODER_CONFIG));

        }

        public static class CLIMB_SETPOINTS {
                // TODO: Add correct setpoints
                public static final double STARTING_POSITION = 0.0,
                                MATCH_POSITION = 0,
                                DEPLOY_POSITION = -27.2,
                                WINCH_FINAL_POSITION = 0.0,
                                DEPLOY_FINAL_POSITION = 0;
        }
}