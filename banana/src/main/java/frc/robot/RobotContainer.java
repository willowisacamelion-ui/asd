// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CANFuelSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandPS5Controller joystick = new CommandPS5Controller(Constants.OperatorConstants.DRIVER_CONTROLLER_PORT);
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /* Path follower */
    private final SendableChooser<Command> autoChooser;

    final CANFuelSubsystem ballSubsystem = new CANFuelSubsystem();

    public RobotContainer() {
        NamedCommands.registerCommand("Launch", ballSubsystem.launchCommand());
        NamedCommands.registerCommand("SpinUp", ballSubsystem.spinUpCommand());
        NamedCommands.registerCommand("Eject", ballSubsystem.ejectCommand());
        NamedCommands.registerCommand("Intake", ballSubsystem.intakeCommand());
        NamedCommands.registerCommand("Stop", ballSubsystem.stopCommand());
        autoChooser = AutoBuilder.buildAutoChooser("Left Auto");
        SmartDashboard.putData("Auto Mode", autoChooser);

        configureBindings();

        // Warmup PathPlanner to avoid Java pauses
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
    }

    private void configureBindings() {

        // ── BALL SUBSYSTEM DEFAULT COMMAND ───────────────────────────────────────────
        // A single default command polls all button states every loop so both motors
        // can be controlled independently and simultaneously without command conflicts.
        //
        // Single controller mode (driver controller only):
        //   Feeder:   L1 held = intake  | L2 held = feeder eject only | R1 held = full eject | neither = stop
        //   Launcher: R2 held = run     | R1 held = full eject (reversed)                    | neither = stop
        //
        // R1 reverses BOTH rollers for a full eject and takes priority.
        // L2 ejects the feeder only (launcher stays off).
        // R2 + L1 or L2 can be combined freely since motors are set independently.

        ballSubsystem.setDefaultCommand(ballSubsystem.run(() -> {
            if (DriverStation.isAutonomousEnabled()) {
                return;
            }

            boolean feederIntake = joystick.L1().getAsBoolean();
            boolean feederEject  = joystick.L2().getAsBoolean();
            boolean launcherRun  = joystick.R2().getAsBoolean();
            boolean fullEject    = joystick.R1().getAsBoolean();

            // Full eject (R1) takes priority over all other controls
            if (fullEject) {
                ballSubsystem.setFeederVoltage(-ballSubsystem.getIntakeFeederVoltage());
                ballSubsystem.setLauncherVoltage(-ballSubsystem.getLaunchingLauncherVoltage());
                return;
            }

            // Feeder roller - L1 intake and L2 feeder-eject cancel each other if both held
            if (feederIntake && !feederEject) {
                ballSubsystem.setFeederVoltage(ballSubsystem.getIntakeFeederVoltage());
            } else if (feederEject && !feederIntake) {
                ballSubsystem.setFeederVoltage(-ballSubsystem.getIntakeFeederVoltage());
            } else {
                ballSubsystem.setFeederVoltage(0);
            }

            // Launcher roller - fully independent of feeder
            if (launcherRun) {
                ballSubsystem.runLauncherClosedLoop();
            } else {
                ballSubsystem.setLauncherVoltage(0);
            }
        }));

        // ── DRIVING ──────────────────────────────────────────────────────────────────
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() -> drive
                .withVelocityX(-joystick.getLeftY() * MaxSpeed)             // Drive forward with left stick Y
                .withVelocityY(-joystick.getLeftX() * MaxSpeed)             // Drive left with left stick X
                .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Rotate with right stick X
            ));

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true));

        // Cross - holds to orient/point wheels toward left stick direction
        joystick.cross().whileTrue(
            drivetrain.applyRequest(
                () -> point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))));

        // PS button - resets field-centric heading
        joystick.PS().onTrue(Commands.runOnce(drivetrain::seedFieldCentric, drivetrain));

        // D-pad creep forward/backward
        joystick.povUp().whileTrue(drivetrain.applyRequest(() -> forwardStraight.withVelocityX(0.5).withVelocityY(0)));
        joystick.povDown().whileTrue(drivetrain.applyRequest(() -> forwardStraight.withVelocityX(-0.5).withVelocityY(0)));

        // SysId routines
        joystick.create().and(joystick.triangle()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.create().and(joystick.square()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.options().and(joystick.triangle()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.options().and(joystick.square()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        /* Run the path selected from the auto chooser */
        return autoChooser.getSelected();
    }
}
