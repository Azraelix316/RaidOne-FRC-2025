package raidone.robot.subsystems.laserarray;

import raidone.lib.LaserCanIO;
import au.grapplerobotics.interfaces.LaserCanInterface.*;

public class LaserArrayConstants {
        public static final String LaserCanL = null;

       
        public static final LaserCanIO L = new LaserCanIO(1)
                        .withRangingMode(RangingMode.SHORT)
                        .withRegionOfInterest(8, 8, 4, 4)
                        .withTimingBudget(TimingBudget.TIMING_BUDGET_33MS)
                        .withThreshold(240);

        public static final LaserCanIO ML = new LaserCanIO(2)
                        .withRangingMode(RangingMode.SHORT)
                        .withRegionOfInterest(8, 8, 4, 4)
                        .withTimingBudget(TimingBudget.TIMING_BUDGET_33MS)
                        .withThreshold(150);

        public static final LaserCanIO MR = new LaserCanIO(3)
                        .withRangingMode(RangingMode.SHORT)
                        .withRegionOfInterest(8, 8, 4, 4)
                        .withTimingBudget(TimingBudget.TIMING_BUDGET_33MS)
                        .withThreshold(130);

        public static final LaserCanIO R = new LaserCanIO(4)
                        .withRangingMode(RangingMode.SHORT)
                        .withRegionOfInterest(8, 8, 4, 4)
                        .withTimingBudget(TimingBudget.TIMING_BUDGET_33MS)
                        .withThreshold(270);
}