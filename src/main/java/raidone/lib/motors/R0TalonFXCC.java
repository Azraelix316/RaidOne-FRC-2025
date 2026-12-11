package raidone.lib.motors;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

/**
 * This class represents creation of TalonFX with the integrated sensor
 */
public class R0TalonFXCC implements R0MotorIO {

    private TalonFX motor;
    private TalonFXConfiguration motorConfig;
    private DutyCycleOut openLoopDC;
    private VelocityVoltage velocityVolt;
    private PositionVoltage positionVolt;
    private MotionMagicVoltage mmPositionVolt;
    private CANcoder encoder;
    private CANcoderConfiguration encoderConfig;

    /**
     * create the FX with id and default bus name
     * 
     * @param id the CAN ID of the motor
     */
    public R0TalonFXCC(int motorID, int encoderID) {
        this(motorID, encoderID, "");
    }

    /**
     * create the FX with id and bus name and default configuration
     * 
     * @param id      the CAN ID of the motor
     * @param busName the bus name of the motor, empty string for default
     */
    public R0TalonFXCC(int motorID, int encoderID, String busName) {
        this(motorID, encoderID, busName, null, null);
    }

    /**
     * create the FX with id, bus name, and configuration
     * 
     * @param id      the CAN ID of the motor
     * @param busName the bus name of the motor, empty string for default
     * @param config  the configuration of the motor, null for default
     */
    public R0TalonFXCC(int motorID, int encoderID, String busName, TalonFXConfiguration motorConfig, CANcoderConfiguration encoderConfig) {
        if (motorConfig == null) {
            motorConfig = new TalonFXConfiguration();
            motorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
            motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
            motorConfig.Feedback.RotorToSensorRatio = 1.0;
            motorConfig.Feedback.SensorToMechanismRatio = 1.0;
            motorConfig.CurrentLimits.StatorCurrentLimit = 30.0;
            motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
            motorConfig.CurrentLimits.SupplyCurrentLimit = 30.0;
            motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
            motorConfig.CurrentLimits.SupplyCurrentLowerTime = 0.5;
            motorConfig.CurrentLimits.SupplyCurrentLowerLimit = 40.0;
        }

        if (encoderConfig == null) {
            encoderConfig = new CANcoderConfiguration();
            encoderConfig.MagnetSensor.MagnetOffset = 0.0;
            encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;

        }

        this.motor = new TalonFX(motorID, busName);
        this.encoder = new CANcoder(encoderID, busName);

        // always true about the encoder, no need to default as all values always exist and need to be declared
        motorConfig.Feedback.FeedbackRemoteSensorID = encoderID;
        motorConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;

        this.motorConfig = motorConfig;
        this.encoderConfig = encoderConfig;

        // configure the swerve requests
        this.configureVelocityControl(null);
        this.configurePositionControl(null);
        this.configureMotionMagicPositionControl(null);
        this.configureOpenLoopControl(null);
        this.motor.getConfigurator().apply(this.motorConfig);
        this.encoder.getConfigurator().apply(this.encoderConfig);
    }

    /**
     * configure the velocity control request for the motor. call this method before
     * using the set
     * methods, to dynamically change the control request before the control is
     * applied.
     * 
     * @param velocityControl the control request for velocity control, null for
     *                        default
     */
    public void configureVelocityControl(VelocityVoltage velocityControl) {
        if (velocityControl == null) {
            velocityControl = new VelocityVoltage(0.0);
            velocityControl.EnableFOC = true;
            velocityControl.Slot = 0;
        }
        this.velocityVolt = velocityControl;
    }

    /**
     * configure the position control request for the motor. call this method before
     * using the set methods, to dynamically change the control request before the
     * control is
     * applied.
     * 
     * @param positionControl the control request for position control, null for
     *                        default
     */
    public void configurePositionControl(PositionVoltage positionControl) {
        if (positionControl == null) {
            positionControl = new PositionVoltage(0.0);
            positionControl.EnableFOC = true;
            positionControl.Slot = 0;
        }
        this.positionVolt = positionControl;
    }
    public MotionMagicVoltage getMMVolt() {
        return this.mmPositionVolt;
        }

    /**
     * configure the motion magic position control request for the motor. call this
     * method before
     * using the set methods, to dynamically change the control request before the
     * control is
     * applied.
     * 
     * @param positionControl the control request for position control, null for
     *                        default
     */
    public void configureMotionMagicPositionControl(MotionMagicVoltage mmPositionControl) {
        if (mmPositionControl == null) {
            mmPositionControl = new MotionMagicVoltage(0.0);
            mmPositionControl.EnableFOC = true;
            mmPositionControl.Slot = 0;
        }
        this.mmPositionVolt = mmPositionControl;
    }
    /**
     * configure the duty cycle control request for the motor. call this method before
     * using the set methods, to dynamically change the control request before the control is
     * applied.
     * 
     * @param positionControl the control request for position control, null for
     *                        default
     */
    public void configureOpenLoopControl(DutyCycleOut dutyCycleControl) {
        if(dutyCycleControl == null) {
            dutyCycleControl = new DutyCycleOut(0.0);
            dutyCycleControl.EnableFOC = true;
        }
        this.openLoopDC = dutyCycleControl;
    }
    /**
     * implement the updateIO method using integrated sensor
     */
    @Override
    public void updateIO(MotorIO io) {
        io.acceleration = motor.getAcceleration().getValue();
        io.velocity = motor.getVelocity().getValue();
        io.position = motor.getPosition().getValue();
        io.statorCurrent = motor.getStatorCurrent().getValue();
        io.supplyCurrent = motor.getSupplyCurrent().getValue();
    }

    /**
     * Get the motor configuration.
     * 
     * @return the TalonFXConfiguration object
     */
    public TalonFXConfiguration getMotorConfig() {
        return this.motorConfig;
    }

    /**
     * Get the encoder configuration.
     * 
     * @return the CANcoderConfiguration object
     */
    public CANcoderConfiguration getEncoderConfig() {
        return this.encoderConfig;
    }

    /**
     * Get the motor instance.
     * 
     * @return the TalonFX object
     */
    public TalonFX getMotor() {
        return this.motor;
    }

    /**
     * Get the encoder instance.
     * 
     * @return the CANcoder object
     */
    public CANcoder getEncoder() {
        return this.encoder;
    }

    /**
     * implement the setOpenLoop method using duty cycle
     */
    @Override
    public void setOpenLoop(double output) {
        this.motor.setControl(this.openLoopDC.withOutput(output));
    }

    /**
     * implement the setVelocity method using MotionMagicVelocityVoltage
     */
    @Override
    public void setVelocity(AngularVelocity velocity) {
        this.motor.setControl(this.velocityVolt.withVelocity(velocity));
    }

    /**
     * implement the setPosition method using MotionMagicVoltage
     */
    @Override
    public void setPosition(Angle position) {
        this.motor.setControl(this.positionVolt.withPosition(position));
    }

    @Override
    public void setProfiledPosition(Angle position) {
        this.motor.setControl(this.mmPositionVolt.withPosition(position));
    }

    @Override
    public void stop() {
        this.motor.stopMotor();;
    }
}
