package raidone.lib.motors;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;

public interface R0MotorIO {
    @AutoLog
    public static class MotorIO {
        public AngularVelocity velocity;
        public AngularAcceleration acceleration;
        public Angle position;
        public Current statorCurrent;
        public Current supplyCurrent;
    }

    /**
     * Updates the motor IO data
     */
    void updateIO(MotorIO io);

    /**
     * Sets the motor output to open loop
     */
    void setOpenLoop(double output);

    /**
     * Sets the motor output to velocity control
     */
    void setVelocity(AngularVelocity velocity);

    /**
     * Sets the motor output to position control
     */
    void setPosition(Angle position);

    /**
     * Sets the motor output to position control
     */
    void setProfiledPosition(Angle position);

    /**
     * Stops the motor
     */
    void stop();
}