package raidone.lib.motors;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

public class R0SparkMax implements R0MotorIO {
    private SparkMax rotor;
    private SparkMaxConfig config;

    /**
     * Creates a new SparkMAX motor controller with the specified ID and motor type.
     * Uses a default config, noninverted, coast, with 30 Amp stator/supply current
     * limits.
     * Used for NEO motors.
     * 
     * @param id        The ID of the SparkMAX motor controller
     * @param motorType The type of motor connected to the SparkMAX
     */
    public R0SparkMax(int id, MotorType motorType) {
        this(id, motorType, null);
    }

    /**
     * Creates a new SparkMAX motor controller with the specified ID, motor type,
     * and config.
     * Generate the config in constants and then pass it in.
     * Used for NEO motors.
     * 
     * @param id        The ID of the SparkMAX motor controller
     * @param motorType The type of motor connected to the SparkMAX
     * @param config    The configuration of the SparkMAX motor controller (generate
     *                  this beforehand)
     */
    public R0SparkMax(int id, MotorType motorType, SparkMaxConfig config) {
        if (config == null) {
            config = new SparkMaxConfig();
            config.idleMode(IdleMode.kBrake);
            config.smartCurrentLimit(30, 30);
            config.inverted(false);
            config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        }
        this.rotor = new SparkMax(id, motorType);
        this.config = config;
        this.rotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    /**
     * Stops motor movement.
     * Rotor can be restarted with setSpeed or setVelocity without having to
     * reenable the motor.
     */
    public void stop() {
        this.rotor.stopMotor();
    }

    /**
     * Returns the SparkMAX motor controller object.
     * Useful to make direct changes.
     * 
     * @return SparkMAX object
     */
    public SparkMax getRotor() {
        return this.rotor;
    }

    /**
     * Returns the current configuration of the SparkMAX motor controller.
     * 
     * @return SparkMaxConfig object with the current configuration
     */
    public SparkMaxConfig getConfig() {
        return this.config;
    }

    /**
     * Applies a new configuration to the SparkMAX motor controller.
     * Useful for changing the brake mode, current limits, or sensor type.
     * 
     * @param config SparkMaxConfig object with the new configuration
     */
    //TODO: Fix persist error
    public void applyConfig(SparkMaxConfig config) {
        this.rotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateIO(MotorIO io) {
        io.velocity = Units.RPM.of(this.rotor.getEncoder().getVelocity());
        io.position = Units.Rotations.of(this.rotor.getEncoder().getPosition());
        io.statorCurrent = Units.Amps.of(this.rotor.getOutputCurrent());
        io.supplyCurrent = Units.Amps.of(this.rotor.getOutputCurrent());
        io.acceleration = null;
    }

    /**
     * Sets the speed of the SparkMAX from [-1,1].
     * Useful in situations where a motor is being controlled by a joystick or the
     * speed needs to be mapped.
     * Uses the internal SparkMAX speed controller.
     * 
     * @param speed The speed of the SparkMAX from [-1,1]
     */
    public void setSpeed(double speed) {
        this.rotor.set(speed);
    }

    @Override
    public void setOpenLoop(double output) {
        this.rotor.setVoltage(output);
    }

    @Override
    public void setVelocity(AngularVelocity velocity) {
        this.rotor.getClosedLoopController().setReference(velocity.magnitude(), ControlType.kVelocity);
    }

    @Override
    public void setPosition(Angle position) {
        this.rotor.getClosedLoopController().setReference(position.magnitude(), ControlType.kPosition);
    }

    @Override
    public void setProfiledPosition(Angle position) {
        //TODO: Profiled position on NEO (Smart motion).
    }

}
