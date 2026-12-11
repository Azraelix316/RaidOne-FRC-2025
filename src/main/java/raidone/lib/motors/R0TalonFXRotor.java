package raidone.lib.motors;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

/**
 * This class represents creation of TalonFX with the integrated sensor
 */
public class R0TalonFXRotor implements R0MotorIO {
  private TalonFX motor;
  private TalonFXConfiguration config;
  private DutyCycleOut openLoopDC;
  private VelocityVoltage velocityVolt;
  private PositionVoltage positionVolt;
  private MotionMagicVoltage mmPositionVolt;
  private Follower follower;

  /**
   * create the FX with id and default bus name
   * 
   * @param id the CAN ID of the motor
   */
  public R0TalonFXRotor(int id) {
    this(id, "");
  }

  /**
   * create the FX with id and bus name and default configuration
   * 
   * @param id      the CAN ID of the motor
   * @param busName the bus name of the motor, empty string for default
   */
  public R0TalonFXRotor(int id, String busName) {
    this(id, busName, null);
  }

  /**
   * create the FX with id, bus name, and configuration
   * 
   * @param id      the CAN ID of the motor
   * @param busName the bus name of the motor, empty string for default
   * @param config  the configuration of the motor, null for default
   */
  public R0TalonFXRotor(int id, String busName, TalonFXConfiguration config) {
    if (config == null) {
      config = new TalonFXConfiguration();
      config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
      config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
      config.Feedback.RotorToSensorRatio = 1.0;
      config.Feedback.SensorToMechanismRatio = 1.0;
      config.CurrentLimits.StatorCurrentLimit = 30.0;
      config.CurrentLimits.StatorCurrentLimitEnable = true;
      config.CurrentLimits.SupplyCurrentLimit = 30.0;
      config.CurrentLimits.SupplyCurrentLimitEnable = true;
      config.CurrentLimits.SupplyCurrentLowerTime = 0.5;
      config.CurrentLimits.SupplyCurrentLowerLimit = 40.0;
    }
    this.motor = new TalonFX(id, busName);
    this.config = config;
    this.configureVelocityControl(null);
    this.configurePositionControl(null);
    this.configureMotionMagicPositionControl(null);
    this.configureOpenLoopControl(null);
    this.motor.getConfigurator().apply(this.config);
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
   * Configures a follower control by passing in a motor ID and the motor
   * inversion RELATIVE TO THE LEADER (true is inverted).
   * 
   * @param motorID        the ID of the leader motor
   * @param motorInversion the motor inversion relative to the leader
   */
  public void configureFollowerControl(int motorID, boolean motorInversion) {
    this.follower = new Follower(motorID, motorInversion);
  }

  /**
   * Configures the follower control by passing in a follower request.
   * 
   * @param followerControl A pre-configured Follower object.
   */
  public void configureFollowerControl(Follower followerControl) {
    this.follower = followerControl;
  }

  /**
   * Sets this motor to a followe request - this motor will follow a leader motor.
   */
  public void follow() {
    this.motor.setControl(this.follower);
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
    return this.config;
  }

    /**
     * Get the motor instance.
     * 
     * @return the TalonFX object
     */
    public TalonFX getMotor() {
        return this.motor;
    }

    public MotionMagicVoltage getMMVolt() {
    return this.mmPositionVolt;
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
    this.motor.stopMotor();
  }
}
