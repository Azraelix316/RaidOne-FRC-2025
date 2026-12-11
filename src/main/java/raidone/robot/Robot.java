package raidone.robot;

import com.pathplanner.lib.commands.FollowPathCommand;

import au.grapplerobotics.CanBridge;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
	private Command mAutonomousCommand;

	private RobotContainer mRobotContainer;

	public Robot() {
		CanBridge.runTCP();
	}

	@Override
	public void robotInit() {
		mRobotContainer = new RobotContainer();
  FollowPathCommand.warmupCommand().schedule();

	}

	@Override
	public void robotPeriodic() {
		CommandScheduler.getInstance().run();
	}

	@Override
	public void disabledInit() {
	}

	@Override
	public void disabledPeriodic() {

	}

	@Override
	public void disabledExit() {
	}

	@Override
	public void autonomousInit() {
		mAutonomousCommand = mRobotContainer.getAutonomousCommand();
		if (mAutonomousCommand != null) {
			mAutonomousCommand.schedule();
		}
	}

	@Override
	public void autonomousPeriodic() {
	}

	@Override
	public void autonomousExit() {}

	@Override
	public void teleopInit() {
		if (mAutonomousCommand != null) {
			mAutonomousCommand.cancel();
		}
	}

	@Override
	public void teleopPeriodic() {
	
	}

	@Override
	public void teleopExit() {
	}

	@Override
	public void testInit() {
		CommandScheduler.getInstance().cancelAll();
	}

	@Override
	public void testPeriodic() {
	}

	@Override
	public void testExit() {
	}
}
