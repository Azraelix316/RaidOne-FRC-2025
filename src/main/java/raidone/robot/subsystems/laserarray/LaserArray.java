package raidone.robot.subsystems.laserarray;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import static raidone.robot.subsystems.laserarray.LaserArrayConstants.*;

public class LaserArray extends SubsystemBase {
    private boolean[] statuses;
    private int[] distances;

    public LaserArray() {
        statuses = new boolean[4];
        distances = new int[4];
        this.getDistances();
    }

    public boolean[] getStatuses() {
        statuses[0] = L.withinThreshold();
        statuses[1] = ML.withinThreshold();
        statuses[2] = MR.withinThreshold();
        statuses[3] = R.withinThreshold();

        return statuses;
    }

    /**
     * Gets the distance measurement from all of the laser sensors.
     * 
     * @return the distances in millimeters as an integer array. Measurement will
     *         return as 9999999 if invalid.
     */
    public int[] getDistances() {
        distances[0] = L.getDistanceMm();
        distances[1] = ML.getDistanceMm();
        distances[2] = MR.getDistanceMm();
        distances[3] = R.getDistanceMm();

        return distances;
    }

    public void updateValues() {
        this.getDistances();
        this.getStatuses();

        SmartDashboard.putBoolean("LaserCan Left", statuses[0]);
        SmartDashboard.putBoolean("LaserCan Middle Left", statuses[1]);
        SmartDashboard.putBoolean("LaserCan Middle Right", statuses[2]);
        SmartDashboard.putBoolean("LaserCan Right", statuses[3]);

        SmartDashboard.putNumber("Dist Left", distances[0]);
        SmartDashboard.putNumber("Dist Middle Left", distances[1]);
        SmartDashboard.putNumber("Dist Middle Right", distances[2]);
        SmartDashboard.putNumber("Dist Right", distances[3]);
    }

    @Override
    public void periodic() {    
        //updateValues();
    }
}