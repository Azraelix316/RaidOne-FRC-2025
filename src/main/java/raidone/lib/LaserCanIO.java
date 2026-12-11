package raidone.lib;

import au.grapplerobotics.ConfigurationFailedException;
import au.grapplerobotics.interfaces.LaserCanInterface.Measurement;
import au.grapplerobotics.interfaces.LaserCanInterface.RangingMode;
import au.grapplerobotics.interfaces.LaserCanInterface.RegionOfInterest;
import au.grapplerobotics.interfaces.LaserCanInterface.TimingBudget;
import edu.wpi.first.wpilibj.DriverStation;
import au.grapplerobotics.LaserCan;

public class LaserCanIO {
    private LaserCan laserCan;
    public final int CAN_ID;

    private RegionOfInterest regionOfInterest;

    private Measurement measurement;

    private int threshold;

    public LaserCanIO(int CAN_ID) {
        laserCan = new LaserCan(CAN_ID);
        this.CAN_ID = CAN_ID;
    }

    /**
     * Gets the distance in mm from the sensor
     *
     * @return The distance in mm, -1 if the sensor cannot be found
     */
    public int getDistanceMm() {
        measurement = laserCan.getMeasurement();

        return measurement != null && measurement.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT ? measurement.distance_mm : 9999999;
    }

    /**
     * Returns true if the LaserCan finds an object within the distance threshold
     *
     * @return if there is an object within the distance threshold
     */
    public boolean withinThreshold() {
        measurement = laserCan.getMeasurement();

        return measurement != null ? measurement.distance_mm <= threshold : false;
    }

    /**
     * Sets the reigon of interest for the lasercan
     *
     * @param x the x start position for the reigon
     * @param y the y start position for the reigon
     * @param w the width of the reigon
     * @param h the height of the reigon
     * @return the current LaserCanIO Object
     */
    public LaserCanIO withRegionOfInterest(int x, int y, int w, int h) {
        regionOfInterest = new RegionOfInterest(x, y, w, h);

        try {
            laserCan.setRegionOfInterest(regionOfInterest);
        } catch (ConfigurationFailedException e) {
            DriverStation.reportError("LaserCan " + CAN_ID + ": RegionOfInterest Configuration failed! " + e, true);
        }

        return this;
    }

    /**
     * Sets the ranging mode of the LaserCan
     *
     * @param rangingMode the new ranging mode
     * @return the current LaserCanIO Object
     */
    public LaserCanIO withRangingMode(RangingMode rangingMode) {
        try {
            laserCan.setRangingMode(rangingMode);
        } catch (ConfigurationFailedException e) {
            System.out.println("LaserCan " + CAN_ID + ": RangingMode Configuration failed! " + e);
        }
        return this;
    }

    /**
     * Sets the timing budget of the LaserCan
     *
     * @param timingBudget the new timing budget
     * @return the current LaserCanIO Object
     */
    public LaserCanIO withTimingBudget(TimingBudget timingBudget) {
        try {
            laserCan.setTimingBudget(timingBudget);
        } catch (ConfigurationFailedException e) {
            DriverStation.reportError("LaserCan " + CAN_ID + ": TimingBudget Configuration failed! " + e, true);
        }
        return this;
    }

    /**
     * Sets the distance threshold of the LaserCan
     *
     * @param threshold the new threshold in milimeters
     * @return the current LaserCanIO object
     */
    public LaserCanIO withThreshold(int threshold) {
        this.threshold = threshold;
        return this;
    }
}
