package raidone.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.SignalLogger;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import raidone.robot.subsystems.LED.LED;
import raidone.robot.commands.Cloos;
import raidone.robot.commands.SwerveDriveRequests;
import raidone.robot.subsystems.climb.Climb;
import raidone.robot.subsystems.coral.Coral;
import raidone.robot.subsystems.elevator.Elevator;
import raidone.robot.subsystems.elevator.ElevatorConstants.Setpoints;
import raidone.robot.subsystems.laserarray.LaserArray;
import raidone.robot.subsystems.swerve.Limelight;
import raidone.robot.subsystems.swerve.Swerve;
import raidone.robot.subsystems.swerve.Telemetry;
import raidone.robot.subsystems.swerve.TunerConstants;

public class RobotContainer {
    public static final Swerve swerve = TunerConstants.createDrivetrain();
    private SendableChooser<Command> autoChooser;

    public static final Elevator ELEVATOR = new Elevator();
    public static final Coral CORAL = new Coral();
    public static final Climb CLIMB = new Climb();
    public static final LED LED = new LED();
    public static final Swerve SWERVE = TunerConstants.createDrivetrain();
    public static final Limelight LIMELIGHTS = new Limelight();
    public static final LaserArray LASER_ARRAY = new LaserArray();
    private final Telemetry LOGGER = new Telemetry(TunerConstants.MaxSpeed.in(MetersPerSecond));

    /**
     * Getter function for swerve subsystem.
     * 
     * @return Swerve subsystem instance
     */
    public static Swerve getSwerve() {
        if (swerve == null) {
            return TunerConstants.createDrivetrain();
        }
        return swerve;
    }

    /**
     * Constructs a new RobotContainer and configures button bindings.
     */
    public RobotContainer() {
        // ! instantiate the subsystems by calling getters
        SignalLogger.start();
        SWERVE.registerTelemetry(LOGGER::telemeterize);
        // * configure the bindings
        DriverControls.bind();
        OperatorControls.bind();

        registerAutoCommands();

        SWERVE.configAutoBuilder();

        configureAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);

    }

    private void configureAutoChooser() {
        autoChooser = AutoBuilder.buildAutoChooser("none");
    }

    private void registerAutoCommands() {

        NamedCommands.registerCommand("T2",
                ELEVATOR.moveTo(Setpoints.Extension.TIER2_POSITION, Setpoints.Rotation.TIER2_POSITION)
                        .withTimeout(0.5));

        NamedCommands.registerCommand("T3",
                ELEVATOR.moveTo(Setpoints.Extension.TIER3_POSITION, Setpoints.Rotation.TIER3_POSITION)
                        .withTimeout(0.75));

        NamedCommands.registerCommand("Home",
                ELEVATOR.moveTo(Setpoints.Extension.DC_HOME_POSITION, Setpoints.Rotation.DC_HOME_POSITION)
                        .withTimeout(1));

        NamedCommands.registerCommand("Out", CORAL.coralIntakeOut().withTimeout(1));
        NamedCommands.registerCommand("In", CORAL.coralIntakeIn().withTimeout(1));

        NamedCommands.registerCommand("Intake",
                ELEVATOR.moveTo(Setpoints.Extension.INTAKE_POSITION, Setpoints.Rotation.INTAKE_POSITION)
                        .withTimeout(1));

        NamedCommands.registerCommand("Descore1", Cloos.algaeFastDescoreAuto1(ELEVATOR, CORAL));
        NamedCommands.registerCommand("Descore2", Cloos.algaeFastDescoreAuto2(ELEVATOR, CORAL));

        NamedCommands.registerCommand("HoldDS", Cloos.autoDescoreLow(ELEVATOR, CORAL)
                .withTimeout(1.5));

        NamedCommands.registerCommand("HighDS", Cloos.descoreHigh(ELEVATOR, CORAL));

        NamedCommands.registerCommand("Process", Cloos.Processor(ELEVATOR).withTimeout(1.5));

        NamedCommands.registerCommand("AlignLeft", SwerveDriveRequests.laserAlignLeft());
        NamedCommands.registerCommand("AlignRight", SwerveDriveRequests.laserAlignRight());
    }

    /**
     * Returns the autonomous command to be run. This will be run in autonomous
     * mode.
     * 
     * @return the autonomous command to be run
     */
    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
