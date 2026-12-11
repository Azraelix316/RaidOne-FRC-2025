# RAIDONE-FRC-2025
Code for team 8503 in the 2025 FRC game REEFSCAPE. 

## NOTABLE CHANGES FROM 2024
<ul>
<li>Major changes to a wrapper-based structure to create motors and make general methods</li>
<li>Addition of Limelight on R1 for the first time</li>
<li>Change to Phoenix Swerve Builder instead of custom swerve</li>
<li>SysID to tune drivetrain</li>
<li>Addition of LEDs</li>
<li>Addition of LaserCANs</li>
<li>Migrated all dependencies to 2025</li>
</ul>

## ROBOT OVERVIEW
For REEFSCAPE, R1 used a vareity of subsystems: an elevator on a pivot to score and load coral on L3-L1 and descore algae, with a deep cage climb for the endgame, and prototypes of a ground algae intake and L1 ground intake. We had a lot of success, seeding 4th at the Canadian Regional and seeding 1st at the New Taipei Regional, and for the first time in it's history R1 managed to make Worlds in Houston. While we didn't make playoffs, it was still an amazing experience which taught us a lot for the 2026 season. 

## CODE OVERVIEW
The code is structured with the command-based paradigm recommended by WPIlib, with each subsystem in a seperate folder. With the addition of library files, every motor is accessed via a wrapper that creates an IO object that then implements general methods such as setting a voltage or duty cycle output. <br>   <br>This allows us to utilize the same methods without having to worry about specific implementations of each motor - every motor we use, whether it's a Neo or TalonFX will have the same behavior when we call the setVoltage method without worrying about whether to use ``` .setControl(DutyCycleOut) ``` or ```.setSpeed(DutyCycleOut)``` which made coding a lot more streamlined. <br><br>
Furthermore, for every motor we also create a MotorIO object that is implemented with AutoLog for future AdvantageKit integration. The MotorIO object is used to access data and is used for our statebuilder, to recognize the state of the robot at any time. 