package raidone.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import raidone.robot.subsystems.coral.Coral;
import raidone.robot.subsystems.elevator.Elevator;
import raidone.robot.subsystems.elevator.ElevatorConstants.Setpoints;

public class Cloos {
        public static Command descoreLow(Elevator elevator, Coral coral) {
                return Commands.parallel(elevator.moveTo(Setpoints.Extension.DESCORE_LOW_POSITION_A,
                                Setpoints.Rotation.DESCORE_LOW_POSITION), coral.coralIntakeOut())
                                .withTimeout(0.6).andThen(
                                                Commands.parallel(
                                                                elevator.moveTo(Setpoints.Extension.DESCORE_LOW_POSITION_B,
                                                                                Setpoints.Rotation.DESCORE_LOW_POSITION),
                                                                coral.coralIntakeOut()))
                                .withTimeout(1.2)
                                .andThen(elevator.moveSequenceRot(Setpoints.Extension.DC_HOME_POSITION,
                                                Setpoints.Rotation.DC_HOME_POSITION));

        }
        public static Command Processor(Elevator elevator) {
                return elevator.moveTo(Setpoints.Extension.PROCESSOR_POSITION, Setpoints.Rotation.PROCESSOR_POSITION).withTimeout(1.8);
        }
        public static Command autoDescoreLow(Elevator elevator, Coral coral) {
                return Commands.parallel(elevator.moveTo(Setpoints.Extension.DESCORE_LOW_POSITION_A,
                                Setpoints.Rotation.DESCORE_LOW_POSITION), coral.coralIntakeOut())
                                .withTimeout(0.6).andThen(
                                                Commands.parallel(
                                                                elevator.moveTo(Setpoints.Extension.DESCORE_LOW_POSITION_B,
                                                                                Setpoints.Rotation.DESCORE_LOW_POSITION),
                                                                coral.coralIntakeOut()))
                                .withTimeout(1.0)
                                .andThen(elevator.moveSequenceRot(Setpoints.Extension.DC_HOME_POSITION,
                                                Setpoints.Rotation.DC_HOME_POSITION));

        }

        public static Command descoreHigh(Elevator elevator, Coral coral) {
                return (elevator.moveTo(Setpoints.Extension.DESCORE_HIGH_POSITION_A,
                                Setpoints.Rotation.DESCORE_HIGH_POSITION)
                                .andThen(Commands.waitSeconds(0.75))).andThen(
                                                Commands.parallel(
                                                                elevator.moveTo(Setpoints.Extension.DESCORE_HIGH_POSITION_B,
                                                                                Setpoints.Rotation.DESCORE_HIGH_POSITION),
                                                                coral.coralIntakeOut()))
                                .withTimeout(1.25)
                                .andThen(elevator.moveSequenceRot(Setpoints.Extension.DC_HOME_POSITION,
                                                Setpoints.Rotation.DC_HOME_POSITION));

        }

        public static Command algaeFastDescore(Elevator elevator, Coral coral) {
                return elevator.moveSequenceExt(Setpoints.Extension.DESCORE_FAST_POSITION, -0.003)
                        .andThen(coral.coralIntakeOut()
                        .alongWith(elevator.moveTo(Setpoints.Extension.DC_HOME_POSITION, Setpoints.Rotation.DC_HOME_POSITION))
                        .withTimeout(0.8));
        }

        public static Command algaeFastDescoreAuto1(Elevator elevator, Coral coral) {
                return elevator.moveSequenceExt(Setpoints.Extension.DESCORE_FAST_POSITION, -0.003)
                        .alongWith(coral.coralIntakeOut()).withTimeout(0.8);
        }
        public static Command algaeFastDescoreAuto2(Elevator elevator, Coral coral) {
                return elevator.moveTo(Setpoints.Extension.DC_HOME_POSITION, Setpoints.Rotation.DC_HOME_POSITION)
                .alongWith(coral.coralIntakeOut())
                .withTimeout(0.8);
        }

        
}
