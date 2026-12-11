package raidone.robot;

import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import raidone.robot.commands.Cloos;
import raidone.robot.commands.SwerveDriveRequests;

import static raidone.robot.subsystems.elevator.ElevatorConstants.Setpoints;
import static raidone.robot.RobotContainer.ELEVATOR;
import static raidone.robot.RobotContainer.CORAL;

public class OperatorControls {
        // the controller for the operator
        private static final CommandGenericHID operatorController = new CommandGenericHID(1);
        private static final Trigger L1 = operatorController.button(10);
        private static final Trigger L2 = operatorController.button(8);
        private static final Trigger L3 = operatorController.button(11);
        private static final Trigger IP = operatorController.button(9);
        private static final Trigger HD = operatorController.button(13);
        private static final Trigger LD = operatorController.button(12);
        private static final Trigger HOME = operatorController.button(1);

        private static final Trigger ER = operatorController.button(14); // ELEVATOR reset

        public static final Trigger POST_SWITCH = operatorController.button(4);
        public static final Trigger MANUAL_SWITCH = operatorController.button(3);
        private static final Trigger EXTEND = operatorController.button(5);
        private static final Trigger RETRACT = operatorController.button(6);
        private static final Trigger PIVOTIN = operatorController.button(2);
        private static final Trigger PIVOTOUT = operatorController.button(15);

        /**
         * method to configure the contols bindings for the operator
         */
        public static void bind() {
                L1.and(POST_SWITCH.negate()).onTrue(ELEVATOR
                                .moveTo(Setpoints.Extension.TIER1_POSITION, Setpoints.Rotation.TIER1_POSITION));
                L1.and(POST_SWITCH).onTrue(ELEVATOR
                                .moveTo(Setpoints.Extension.TIER1_POSITION, Setpoints.Rotation.TIER1_POSITION));
                L2.onTrue(ELEVATOR.moveTo(Setpoints.Extension.TIER2_POSITION, Setpoints.Rotation.TIER2_POSITION));
                L3.onTrue(ELEVATOR.moveTo(Setpoints.Extension.TIER3_POSITION, Setpoints.Rotation.TIER3_POSITION));
                IP.onTrue(ELEVATOR.moveTo(Setpoints.Extension.INTAKE_POSITION, Setpoints.Rotation.INTAKE_POSITION)
                                .alongWith(CORAL.startIntake()));

                HOME.onTrue(ELEVATOR.moveTo(Setpoints.Extension.DC_HOME_POSITION, Setpoints.Rotation.DC_HOME_POSITION)
                                .alongWith(CORAL.stopCommand()));
                ER.onTrue(ELEVATOR.resetMotorEncoder());
                LD.and(MANUAL_SWITCH).onTrue(Cloos.descoreLow(ELEVATOR, CORAL));
                LD.and(MANUAL_SWITCH.negate()).onTrue(Cloos.algaeFastDescore(ELEVATOR, CORAL));
                HD.onTrue(Cloos.descoreHigh(ELEVATOR, CORAL));
                EXTEND.and(MANUAL_SWITCH.negate())
                                .onTrue(Commands.runOnce(() -> ELEVATOR.trimUp()).andThen(ELEVATOR.reMove()));
                RETRACT.and(MANUAL_SWITCH.negate())
                                .onTrue(Commands.runOnce(() -> ELEVATOR.trimDown()).andThen(ELEVATOR.reMove()));
                PIVOTOUT.and(MANUAL_SWITCH.negate())
                                .onTrue(Commands.runOnce(() -> ELEVATOR.trimForward()).andThen(ELEVATOR.reMove()));
                PIVOTIN.and(MANUAL_SWITCH.negate())
                                .onTrue(Commands.runOnce(() -> ELEVATOR.trimBack()).andThen(ELEVATOR.reMove()));
                EXTEND.and(MANUAL_SWITCH).whileTrue(ELEVATOR.openLoopExtension(0.16));
                RETRACT.and(MANUAL_SWITCH).whileTrue(ELEVATOR.openLoopExtension(-0.16));
                PIVOTOUT.and(MANUAL_SWITCH).whileTrue(ELEVATOR.openLoopRotation(-0.25));
                PIVOTIN.and(MANUAL_SWITCH).whileTrue(ELEVATOR.openLoopRotation(0.25));

        }
}