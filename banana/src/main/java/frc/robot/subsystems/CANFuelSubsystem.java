package frc.robot.subsystems;

import static frc.robot.Constants.FuelConstants.*;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class CANFuelSubsystem extends SubsystemBase {
  private static final double kConfigEpsilon = 1e-9;

  private enum AutoAction {
    STOP,
    INTAKE,
    EJECT,
    SPIN_UP,
    LAUNCH
  }

  private final SparkMax feederRoller;
  private final SparkMax intakeLauncherRoller;
  private final SparkMaxConfig launcherConfig;

  private final RelativeEncoder launcherEncoder;
  private final SparkClosedLoopController launcherPID;

  private double launchRpm = SHOOTER_LAUNCH_RPM;
  private double launcherP = SHOOTER_PID_P;
  private double launcherI = SHOOTER_PID_I;
  private double launcherD = SHOOTER_PID_D;
  private double launcherFF = SHOOTER_VELOCITY_FF;
  private double launcherToleranceRpm = SHOOTER_AT_SPEED_TOLERANCE_RPM;
  private double intakeFeederVoltage = INTAKING_FEEDER_VOLTAGE;
  private double launchFeederVoltage = LAUNCHING_FEEDER_VOLTAGE;
  private double spinUpFeederVoltage = SPIN_UP_FEEDER_VOLTAGE;
  private AutoAction autoAction = AutoAction.STOP;

  public CANFuelSubsystem() {
    intakeLauncherRoller = new SparkMax(INTAKE_LAUNCHER_MOTOR_ID, MotorType.kBrushless);
    feederRoller = new SparkMax(FEEDER_MOTOR_ID, MotorType.kBrushed);

    SparkMaxConfig feederConfig = new SparkMaxConfig();
    feederConfig.smartCurrentLimit(FEEDER_MOTOR_CURRENT_LIMIT);

    feederRoller.configure(
        feederConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    launcherConfig = new SparkMaxConfig();
    launcherConfig.smartCurrentLimit(LAUNCHER_MOTOR_CURRENT_LIMIT);
    launcherConfig.inverted(LAUNCHER_MOTOR_INVERTED);
    launcherConfig.openLoopRampRate(0.2);
    launcherConfig.closedLoop
        .pid(launcherP, launcherI, launcherD)
        .outputRange(-1.0, 1.0)
        .velocityFF(launcherFF);

    intakeLauncherRoller.configure(
        launcherConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    launcherEncoder = intakeLauncherRoller.getEncoder();
    launcherPID = intakeLauncherRoller.getClosedLoopController();

    SmartDashboard.putNumber("Shooter Launch RPM", launchRpm);
    SmartDashboard.putNumber("Shooter P", launcherP);
    SmartDashboard.putNumber("Shooter I", launcherI);
    SmartDashboard.putNumber("Shooter D", launcherD);
    SmartDashboard.putNumber("Shooter FF", launcherFF);
    SmartDashboard.putNumber("Shooter RPM Tolerance", launcherToleranceRpm);
    SmartDashboard.putNumber("Feeder Intake Voltage", intakeFeederVoltage);
    SmartDashboard.putNumber("Feeder Launch Voltage", launchFeederVoltage);
    SmartDashboard.putNumber("Feeder SpinUp Voltage", spinUpFeederVoltage);
  }

  public void launch() {
    runLauncherClosedLoop();

    if (Math.abs(launcherEncoder.getVelocity() - launchRpm) <= launcherToleranceRpm) {
      setFeederVoltage(launchFeederVoltage);
    } else {
      setFeederVoltage(spinUpFeederVoltage);
    }
  }

  public void intake() {
    setLauncherVoltage(INTAKING_INTAKE_VOLTAGE);
    setFeederVoltage(intakeFeederVoltage);
  }

  public void eject() {
    setLauncherVoltage(-LAUNCHING_LAUNCHER_VOLTAGE);
    setFeederVoltage(-intakeFeederVoltage);
  }

  public void stop() {
    intakeLauncherRoller.stopMotor();
    feederRoller.stopMotor();
  }

  public void spinUp() {
    runLauncherClosedLoop();
    setFeederVoltage(spinUpFeederVoltage);
  }

  public void runLauncherClosedLoop() {
    launcherPID.setSetpoint(launchRpm, ControlType.kVelocity);
  }

  public void setFeederVoltage(double voltage) {
    feederRoller.setVoltage(voltage);
  }

  public void setLauncherVoltage(double voltage) {
    intakeLauncherRoller.setVoltage(voltage);
  }

  public double getIntakeFeederVoltage() {
    return intakeFeederVoltage;
  }

  public double getLaunchingLauncherVoltage() {
    return LAUNCHING_LAUNCHER_VOLTAGE;
  }

  public double getLaunchRpm() {
    return launchRpm;
  }

  public Command launchCommand() {
    return runOnce(() -> autoAction = AutoAction.LAUNCH);
  }

  public Command spinUpCommand() {
    return runOnce(() -> autoAction = AutoAction.SPIN_UP);
  }

  public Command intakeCommand() {
    return runOnce(() -> autoAction = AutoAction.INTAKE);
  }

  public Command ejectCommand() {
    return runOnce(() -> autoAction = AutoAction.EJECT);
  }

  public Command stopCommand() {
    return runOnce(() -> autoAction = AutoAction.STOP);
  }

  @Override
  public void periodic() {
    launchRpm = SmartDashboard.getNumber("Shooter Launch RPM", launchRpm);
    double requestedP = SmartDashboard.getNumber("Shooter P", launcherP);
    double requestedI = SmartDashboard.getNumber("Shooter I", launcherI);
    double requestedD = SmartDashboard.getNumber("Shooter D", launcherD);
    double requestedFF = SmartDashboard.getNumber("Shooter FF", launcherFF);
    launcherToleranceRpm =
        SmartDashboard.getNumber("Shooter RPM Tolerance", launcherToleranceRpm);
    intakeFeederVoltage =
        SmartDashboard.getNumber("Feeder Intake Voltage", intakeFeederVoltage);
    launchFeederVoltage =
        SmartDashboard.getNumber("Feeder Launch Voltage", launchFeederVoltage);
    spinUpFeederVoltage =
        SmartDashboard.getNumber("Feeder SpinUp Voltage", spinUpFeederVoltage);

    if (Math.abs(requestedP - launcherP) > kConfigEpsilon
        || Math.abs(requestedI - launcherI) > kConfigEpsilon
        || Math.abs(requestedD - launcherD) > kConfigEpsilon
        || Math.abs(requestedFF - launcherFF) > kConfigEpsilon) {
      launcherP = requestedP;
      launcherI = requestedI;
      launcherD = requestedD;
      launcherFF = requestedFF;

      launcherConfig.closedLoop
          .pid(launcherP, launcherI, launcherD)
          .outputRange(-1.0, 1.0)
          .velocityFF(launcherFF);

      intakeLauncherRoller.configure(
          launcherConfig,
          ResetMode.kNoResetSafeParameters,
          PersistMode.kNoPersistParameters);
    }

    if (DriverStation.isDisabled()) {
      stop();
      autoAction = AutoAction.STOP;
    } else if (DriverStation.isAutonomousEnabled()) {
      switch (autoAction) {
        case INTAKE:
          intake();
          break;
        case EJECT:
          eject();
          break;
        case SPIN_UP:
          spinUp();
          break;
        case LAUNCH:
          launch();
          break;
        case STOP:
        default:
          stop();
          break;
      }
    }

    SmartDashboard.putNumber("Shooter Target RPM", launchRpm);
    SmartDashboard.putNumber("Launcher RPM", launcherEncoder.getVelocity());
    SmartDashboard.putNumber("Launcher RPM Error", launchRpm - launcherEncoder.getVelocity());
    SmartDashboard.putNumber("Launcher Applied Output", intakeLauncherRoller.getAppliedOutput());
    SmartDashboard.putNumber("Feeder Applied Output", feederRoller.getAppliedOutput());
  }
}
