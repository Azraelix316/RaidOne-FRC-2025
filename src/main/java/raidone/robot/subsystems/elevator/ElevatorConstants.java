package raidone.robot.subsystems.elevator;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import au.grapplerobotics.LaserCan;
import au.grapplerobotics.interfaces.LaserCanInterface.RangingMode;
import au.grapplerobotics.interfaces.LaserCanInterface.RegionOfInterest;
import au.grapplerobotics.interfaces.LaserCanInterface.TimingBudget;
import raidone.lib.motors.R0TalonFXCC;
import raidone.lib.motors.R0TalonFXRotor;
import raidone.lib.motors.R0MotorIO.MotorIO;

public class ElevatorConstants {

        public static final R0TalonFXRotor EXTENSION_MOTOR = new R0TalonFXRotor(16, "rio",
                        ConfigExtension.EXTENSION_CONFIG);

        public static final R0TalonFXRotor EXTENSION_FOLLOWER_MOTOR = new R0TalonFXRotor(17, "rio",
                        ConfigExtension.EXTENSION_CONFIG);

        public static final R0TalonFXCC ROTATION_MOTOR = new R0TalonFXCC(15, 14, "rio", ConfigRotation.ROTATION_CONFIG,
                        ConfigRotation.ENCODER_CONFIG);
        public static final LaserCan LASER_CAN = new LaserCan(5);
        public static final MotorIO EXT_DATA = new MotorIO();
        public static final MotorIO ROT_DATA = new MotorIO();

        public static enum ElevatorState {
                HOME,
                INTAKE,
                TIER1,
                TIER2,
                TIER3,
                MOVING,
                UNDETERMINED,
                PROCESSOR
        }

        public static ElevatorState elevatorState = ElevatorState.UNDETERMINED;

        public static void applyLaserConfig() {
                try {
                        LASER_CAN.setRegionOfInterest(new RegionOfInterest(8, 5, 4, 4));
                } catch (Exception e) {
                        System.err.println("Failed to set Region of Interest: " + e.getMessage());
                }

                try {
                        LASER_CAN.setRangingMode(RangingMode.SHORT);
                } catch (Exception e) {
                        System.err.println("Failed to set Ranging Mode: " + e.getMessage());
                }

                try {
                        LASER_CAN.setTimingBudget(TimingBudget.TIMING_BUDGET_100MS);
                } catch (Exception e) {
                        System.err.println("Failed to set Timing Budget: " + e.getMessage());
                }
        }

        public static void applyFollowerConfig() {
                try {
                        EXTENSION_FOLLOWER_MOTOR.configureFollowerControl(16, false);
                        EXTENSION_FOLLOWER_MOTOR.follow();
                } catch (Exception e) {
                        System.err.println("Failed to set as follower motor" + e.getMessage());
                }
        }

        public static class ConfigExtension {
                // Configs for elevator extension, split into up and down configs if necessary

                // values for elevator mapping with laser can

                public static final double MIN_ROTATION = 0;
                public static final double MAX_ROTATION = 3.154;

                public static final double MIN_DISTANCE = 6;
                public static final double MAX_DISTANCE = 396;

                public static final CurrentLimitsConfigs CURRENT_LIMITS_CONFIGS = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(70)
                                .withSupplyCurrentLimit(30)
                                .withStatorCurrentLimitEnable(true)
                                .withSupplyCurrentLimitEnable(true);

                public static final FeedbackConfigs FEEDBACK_CONFIGS = new FeedbackConfigs()
                                .withRotorToSensorRatio(1)
                                .withSensorToMechanismRatio(9);

                public static final HardwareLimitSwitchConfigs HARD_LIMIT_CONFIGS = new HardwareLimitSwitchConfigs()
                                .withForwardLimitEnable(false)
                                .withReverseLimitEnable(false);

                public static final MotorOutputConfigs MOTOR_OUTPUT_CONFIGS = new MotorOutputConfigs()
                                .withInverted(InvertedValue.CounterClockwise_Positive)
                                .withNeutralMode(NeutralModeValue.Coast);

                public static final MotionMagicConfigs MOTION_MAGIC_CONFIGS = new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(8.3)
                                .withMotionMagicAcceleration(35)
                                .withMotionMagicJerk(0);
                public static final Slot0Configs SLOT0_CONFIGS = new Slot0Configs()
                                .withKS(0.03)
                                .withKV(1.25)
                                .withKG(0.24)
                                .withKA(0.0)
                                .withKP(5.0)
                                .withKI(0.0)
                                .withKD(3.0);

                public static final TalonFXConfiguration EXTENSION_CONFIG = new TalonFXConfiguration()
                                .withCurrentLimits(CURRENT_LIMITS_CONFIGS)
                                .withFeedback(FEEDBACK_CONFIGS)
                                .withHardwareLimitSwitch(HARD_LIMIT_CONFIGS)
                                .withMotorOutput(MOTOR_OUTPUT_CONFIGS)
                                .withMotionMagic(MOTION_MAGIC_CONFIGS)
                                .withSlot0(SLOT0_CONFIGS);
        }

        public static class ConfigRotation {
                // Configs for elevator rotation

                public static final CurrentLimitsConfigs CURRENT_LIMITS_CONFIGS = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(60)
                                .withSupplyCurrentLimit(30)
                                .withStatorCurrentLimitEnable(true)
                                .withSupplyCurrentLimitEnable(true);

                public static final FeedbackConfigs FEEDBACK_CONFIGS = new FeedbackConfigs()
                                .withRotorToSensorRatio(1)
                                .withSensorToMechanismRatio(2);

                public static final HardwareLimitSwitchConfigs HARD_LIMIT_CONFIGS = new HardwareLimitSwitchConfigs()
                                .withForwardLimitEnable(false)
                                .withReverseLimitEnable(false);

                public static final SoftwareLimitSwitchConfigs SOFT_LIMIT_CONFIGS = new SoftwareLimitSwitchConfigs()
                                .withForwardSoftLimitEnable(true)
                                .withForwardSoftLimitThreshold(0.1)
                                .withReverseSoftLimitEnable(true)
                                .withReverseSoftLimitThreshold(-0.08374);

                public static final MotorOutputConfigs MOTOR_OUTPUT_CONFIGS = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Brake)
                                .withInverted(InvertedValue.Clockwise_Positive);

                public static final MotionMagicConfigs MOTION_MAGIC_CONFIGS = new MotionMagicConfigs()
                                .withMotionMagicCruiseVelocity(0.3)
                                .withMotionMagicAcceleration(0.5)
                                .withMotionMagicJerk(0);
                public static final Slot0Configs SLOT0_CONFIGS = new Slot0Configs()
                                .withKS(0.25)
                                .withKV(30.0)
                                .withKG(0.0)
                                .withKA(0.0)
                                .withKP(80.0)
                                .withKI(0.0)
                                .withKD(0.0);

                public static TalonFXConfiguration ROTATION_CONFIG = new TalonFXConfiguration()
                                .withCurrentLimits(CURRENT_LIMITS_CONFIGS)
                                .withFeedback(FEEDBACK_CONFIGS)
                                .withHardwareLimitSwitch(HARD_LIMIT_CONFIGS)
                                .withMotorOutput(MOTOR_OUTPUT_CONFIGS)
                                .withMotionMagic(MOTION_MAGIC_CONFIGS)
                                .withSlot0(SLOT0_CONFIGS);

                public static final CANcoderConfiguration ENCODER_CONFIG = new CANcoderConfiguration()
                                .withMagnetSensor(new MagnetSensorConfigs()
                                                .withMagnetOffset(-0.04248046875)
                                                .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive));
        }

        public static class Setpoints {
                public static class Extension {
                        public static final double DC_HOME_POSITION = 0.076;
                        public static final double INTAKE_POSITION = 1.888916 - 0.10; //1.675
                        // Below positions are accurate to manual
                        public static final double DESCORE_HIGH_POSITION_A = 1.65 + 0.15; //1.65
                        public static final double DESCORE_HIGH_POSITION_B = 2.02 + 0.15; //2.02
                        public static final double DESCORE_LOW_POSITION_A = 0.0786132; //0.0786132
                        public static final double DESCORE_LOW_POSITION_B = 0.460; //0.9206054
                        public static final double TIER1_POSITION = 0.095 - 0.05;
                        public static final double TIER2_POSITION = 0.677; //0.67
                        public static final double TIER3_POSITION = 2.55; //2.54
                        public static final double PROCESSOR_POSITION = 0.073; //home pos
                        public static final double DESCORE_FAST_POSITION = 2.302; //2.302

                }

                public static class Rotation {
                        public static final double DC_HOME_POSITION = 0.076;
                        public static final double INTAKE_POSITION = 0.026123; //0.027
                        public static final double SCORE_POSITION = 0;
                        public static final double CLIMB_POSITION = -0.025;
                        public static final double DESCORE_HIGH_POSITION = -0.0017 - 0.02; // 0.005
                        public static final double DESCORE_LOW_POSITION = -0.003662 - 0.02; //0.01185546
                        public static final double TIER1_POSITION = 0.0498 + 0.01;
                        public static final double TIER2_POSITION = 0.0498; //0.042
                        public static final double TIER3_POSITION = 0.03; //0.024
                        public static final double PROCESSOR_POSITION = -0.07617; //-0.06 //soft limit -0.08374
                        public static final double DESCORE_FAST_POSITION = 0.0122; //0.0183
                }
        }
}

