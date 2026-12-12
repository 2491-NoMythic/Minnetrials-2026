// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ForwardLimitSourceValue;
import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.ReverseLimitSourceValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
  private static final String twoCookieOvenB = "Two Cookie Oven 🟦";
  private static final String twoCookieOvenR = "Two Cookie Oven 🟥";
  private static final String oneCookieOvenB = "One Cookie Oven 🟦";
  private static final String oneCookieOvenR = "One Cookie Oven 🟥";
  private static final String oneCookieLeft = "One Cookie Left ";
  private static final String oneCookieRight = "One Cookie Right";
  private static final String twoCookieRight = "Two Cookie Right";
  private static final String twoCookieLeft = "Two Cookie Left";
  private String m_autoSelected;
  private final SendableChooser<String> m_chooser = new SendableChooser<>();

  TalonFX lDriveMotor;
  TalonFX rDriveMotor;
  TalonFX endEffectorMotor;
  TalonFX endEffectorRotator;
  TalonFX leftElevatorMotor;
  TalonFX rightElevatorMotor;
  

  private final XboxController driveController;
  private final XboxController operatorController;
  
  private int state;
  private Timer autoTimer;
  private double mulTplIR;
  private double leftXDeadzone;
  private double leftYDeadzone;

  //constants
  private static final int L_DRIVE_MOTOR = 2;
  private static final int R_DRIVE_MOTOR = 1;
  private static final int END_EFFECTOR_MOTOR = 6;
  private static final int END_EFFECTOR_ROTATOR = 5;
  private static final int LEFT_ELEVATOR_MOTOR = 3;
  private static final int RIGHT_ELEVATOR_MOTOR = 4;
  private static final double END_EFFECTOR_90_DEGREES = 17;
  private static final double DEADZONE_SIZE = 0.05;
  private static final double DRIVE_INPUT_SCALER = 1 / (1 - DEADZONE_SIZE);
  private static final double END_EFFECTOR_SPEED = 0.3;
  private static final double ELEVATOR_SPEED = 0.1;
  private static final double ELEVATOR_UP = 40;
  private static final double DRIVE_LIMIT_HEIGHT = 10;
  private static final double mulTplIR_SLOW = 0.05;
  private static final double mulTplIR_FAST = 1;
  private static final double LOW_RACK_HEIGHT = 20;
  private static final double AUTO_DRIVE_SPEED = 2491;
  private static final double TURN_90_TIME = 2491;
  private static final double INTAKE_TIME = 2491;
  private static final double TWO_COOKIE_DRIVE1 = 2491;
  private static final double TWO_COOKIE_DRIVE2 = 2491;
  private static final double ONE_COOKIE_DRIVE1 = 2491;
  private static final double OVEN_BACKUP1 = 2491;
  private static final double OVEN_BACKUP2 = 2491;

  public enum RobotSide{
    left,
    right,
    both,
  }

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    lDriveMotor = new TalonFX(L_DRIVE_MOTOR);
    var lDriveMotorConfigs = new TalonFXConfiguration();
      lDriveMotorConfigs.HardwareLimitSwitch.ForwardLimitEnable = false;
      lDriveMotorConfigs.HardwareLimitSwitch.ReverseLimitEnable = false;
      lDriveMotorConfigs.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    lDriveMotor.getConfigurator().apply(lDriveMotorConfigs);

    rDriveMotor = new TalonFX(R_DRIVE_MOTOR);
    var rDriveMotorConfigs = new TalonFXConfiguration();
      rDriveMotorConfigs.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    rDriveMotor.getConfigurator().apply(rDriveMotorConfigs);

    endEffectorMotor = new TalonFX(END_EFFECTOR_MOTOR);

    endEffectorRotator = new TalonFX(END_EFFECTOR_ROTATOR);
    var endEffectorRotatorConfigs = new TalonFXConfiguration();
      endEffectorRotatorConfigs.Slot0.kP = 0.4;
    endEffectorRotator.getConfigurator().apply(endEffectorRotatorConfigs);

    leftElevatorMotor = new TalonFX(LEFT_ELEVATOR_MOTOR);
    rightElevatorMotor = new TalonFX(RIGHT_ELEVATOR_MOTOR);
    var elevatorConfigs = new TalonFXConfiguration();
      elevatorConfigs.HardwareLimitSwitch.ForwardLimitSource = ForwardLimitSourceValue.RemoteTalonFX;
      elevatorConfigs.HardwareLimitSwitch.ForwardLimitRemoteSensorID = L_DRIVE_MOTOR;
      elevatorConfigs.HardwareLimitSwitch.ReverseLimitSource = ReverseLimitSourceValue.RemoteTalonFX;
      elevatorConfigs.HardwareLimitSwitch.ReverseLimitRemoteSensorID = L_DRIVE_MOTOR;
      elevatorConfigs.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
      elevatorConfigs.HardwareLimitSwitch.ForwardLimitAutosetPositionEnable = true;
      elevatorConfigs.HardwareLimitSwitch.ReverseLimitAutosetPositionEnable = true;
      elevatorConfigs.HardwareLimitSwitch.ReverseLimitAutosetPositionValue = 0;
      elevatorConfigs.HardwareLimitSwitch.ForwardLimitAutosetPositionValue = ELEVATOR_UP;
      elevatorConfigs.HardwareLimitSwitch.ForwardLimitType = ForwardLimitTypeValue.NormallyClosed;
      elevatorConfigs.HardwareLimitSwitch.ReverseLimitType = ReverseLimitTypeValue.NormallyClosed;
      elevatorConfigs.Slot0.kP = 0.08;
      elevatorConfigs.Slot0.kI = 0.015;
      elevatorConfigs.Slot0.kG = 0.275;
      elevatorConfigs.Slot0.kS = 0.125;
      elevatorConfigs.Slot0.kV = 0.01;
    rightElevatorMotor.getConfigurator().apply(elevatorConfigs);


    leftElevatorMotor.setControl(new Follower(RIGHT_ELEVATOR_MOTOR, MotorAlignmentValue.Opposed));

    
    driveController = new XboxController(0);
    operatorController = new XboxController(1);

    state = 0;
    autoTimer = new Timer();
    

    m_chooser.addOption("One Cookie Oven 🟦", oneCookieOvenB);
    m_chooser.addOption("One Cookie Oven 🟥", oneCookieOvenR);
    m_chooser.addOption("Two Cookie Oven 🟦", twoCookieOvenB);
    m_chooser.addOption("Two Cookie Oven 🟥", twoCookieOvenR);
    m_chooser.addOption("One Cookie Left ", oneCookieLeft);
    m_chooser.addOption("One Cookie Right", oneCookieRight);
    m_chooser.addOption("Two Cookie Left", twoCookieLeft);
    m_chooser.addOption("Two Cookie Right", twoCookieRight);
    SmartDashboard.putData("Auto choices", m_chooser);


    lDriveMotor.setNeutralMode(NeutralModeValue.Coast);
    rDriveMotor.setNeutralMode(NeutralModeValue.Coast);
    endEffectorMotor.setNeutralMode(NeutralModeValue.Coast);
    endEffectorRotator.setNeutralMode(NeutralModeValue.Coast);
    leftElevatorMotor.setNeutralMode(NeutralModeValue.Brake);
    rightElevatorMotor.setNeutralMode(NeutralModeValue.Brake);
  }

  

  
   

  /** ---------------------------------------------------------------------------------------------------------
   * ⬇️This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating. 
   */
  @Override
  public void robotPeriodic() {}

  /**
   * This autonomous (along with the chooser code above) shows how to select between different
   * autonomous modes using the dashboard. The sendable chooser code works with the Java
   * SmartDashboard. If you prefer the LabVIEW Dashboard, remove all of the chooser code and
   * uncomment the getString line to get the auto name from the text box below the Gyro
   *
   * <p>You can add additional auto modes by adding additional comparisons to the switch structure
   * below with additional strings. If using the SendableChooser make sure to add them to the
   * chooser code above as well.
   */
  @Override
  public void autonomousInit() {
    m_autoSelected = m_chooser.getSelected();
    // m_autoSelected = SmartDashboard.getString("Auto Selector", kDefaultAuto);
    System.out.println("Auto selected: " + m_autoSelected);

    autoTimer.reset();
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    switch (m_autoSelected) {

      case twoCookieLeft:
        twoCookieLeft();
        break;
      case twoCookieRight:
        twoCookieRight();
        break;
      case oneCookieLeft:
        oneCookieLeft();
        break;
      case oneCookieRight:
        oneCookieRight();
        break;
      case oneCookieOvenB:
        oneCookieOvenBlue();
        break;
      case oneCookieOvenR:
        oneCookieOvenRed();
        break;
      case twoCookieOvenB:
        twoCookieOvenBlue();
        break; 
      case twoCookieOvenR:
        twoCookieOvenRed();
        break;
      default:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        if (autoTimer.get() > 1) {
          driveAuto(RobotSide.both, 0.0);
        }
        break;
    }
  }


  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {}

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {   
    //drive slower if the elevator is up
    if (rightElevatorMotor.getPosition().getValueAsDouble() > DRIVE_LIMIT_HEIGHT) {
      mulTplIR = mulTplIR_SLOW;
    } else  {
      mulTplIR = mulTplIR_FAST;
    }

    applyDeadzone();

    // Drive control using the left joystick on the drive controller. Forwad, backward, turn, or a combination
    lDriveMotor.set(mulTplIR * (leftYDeadzone - leftXDeadzone));
    rDriveMotor.set(mulTplIR * (leftYDeadzone + leftXDeadzone));

    // Front end effector control using the left bumper button on the operator controller
    if (driveController.getLeftBumperButton()) {
      endEffectorMotor.set(END_EFFECTOR_SPEED);

    } else if (driveController.getRightBumperButton()) {
      endEffectorMotor.set(-END_EFFECTOR_SPEED);

    } else {
      endEffectorMotor.stopMotor();
    }

    // End effector rotator control
    if (operatorController.getAButton()) {
      //endEffectorRotator.setPosition(0);
      endEffectorRotator.setControl(new PositionVoltage(0));

    } else if (operatorController.getBButton()) {
      //endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
      endEffectorRotator.setControl(new PositionVoltage(END_EFFECTOR_90_DEGREES));
    }


    // Elevator control
    if (operatorController.getRightTriggerAxis() > 0.5) {
      //go up if the elevator is not at the top limit
      rightElevatorMotor.set(ELEVATOR_SPEED);

    } else if (operatorController.getLeftTriggerAxis() > 0.5) {
      //go down if the elevator is not at the bottom limit
      rightElevatorMotor.set(-ELEVATOR_SPEED);

    } else if (operatorController.getRightStickButton()) {
      // the elevator goes allll the way down ):
      rightElevatorMotor.setControl(new PositionVoltage(0));
    
    } else if (operatorController.getLeftStickButton()) {
      // the elevator goes aaaal the way up (:
      rightElevatorMotor.setControl(new PositionVoltage(ELEVATOR_UP));

    } else if (operatorController.getLeftBumperButton()) {
      // the elvatorrr goes aalll the way to the low cooling rack height set point ¯\_(ツ)_/¯
      rightElevatorMotor.setControl(new PositionVoltage(LOW_RACK_HEIGHT));

    } else {
      rightElevatorMotor.stopMotor();
    }
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
    
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {}

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {}

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {}


  public void applyDeadzone() {
    if (driveController.getLeftX() < DEADZONE_SIZE && driveController.getLeftX() > -DEADZONE_SIZE) {
      leftXDeadzone = 0;
    } else if (driveController.getLeftX() > 0) {
      leftXDeadzone = (driveController.getLeftX() - DEADZONE_SIZE) * DRIVE_INPUT_SCALER;
    } else {
      leftXDeadzone = (driveController.getLeftX() + DEADZONE_SIZE) * DRIVE_INPUT_SCALER;
    }

    if (driveController.getLeftY() < DEADZONE_SIZE && driveController.getLeftY() > -DEADZONE_SIZE) {
      leftYDeadzone = 0;
    } else if (driveController.getLeftY() > 0) {
      leftYDeadzone = (driveController.getLeftY() - DEADZONE_SIZE) * DRIVE_INPUT_SCALER;
    } else {
      leftYDeadzone = (driveController.getLeftY() + DEADZONE_SIZE) * DRIVE_INPUT_SCALER;
    }
  }

  //Turn left, turn right, drive straight, or stop. For Autonomous.
  public void driveAuto(RobotSide robotSide, Double Speed) {
    switch (robotSide) {
      case left:
        lDriveMotor.set(Speed);
        rDriveMotor.set(0.0);
        break;
      case right:
        rDriveMotor.set(Speed);
        lDriveMotor.set(0.0);
        break;
      case both:
        lDriveMotor.set(Speed);
        rDriveMotor.set(Speed);
        break;
      default:
        lDriveMotor.stopMotor();
        rDriveMotor.stopMotor();
        break;
      }
    }
  
  // Two Cookie Oven Blue Auto
  public void twoCookieOvenBlue() {
    switch (state) {
      case 0:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        state++;
        break;
      case 1:
        if (autoTimer.get() > TWO_COOKIE_DRIVE1) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 2:
        if (autoTimer.get() > INTAKE_TIME) {
          endEffectorMotor.stopMotor();
          driveAuto(RobotSide.left, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 3:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, 0.0);
          rightElevatorMotor.set(ELEVATOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 4:
        if (rightElevatorMotor.getPosition().getValueAsDouble() > ELEVATOR_UP) {
          rightElevatorMotor.stopMotor();
          endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
          driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 5:
        if (autoTimer.get() > TWO_COOKIE_DRIVE2) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(-END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 6:
        if (autoTimer.get() > INTAKE_TIME) {
          endEffectorMotor.stopMotor();
          driveAuto(RobotSide.both, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 7:
        if (autoTimer.get() > OVEN_BACKUP1) {
          rightElevatorMotor.setPosition(0);
          driveAuto(RobotSide.right, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 8:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 9:
        if (autoTimer.get() > OVEN_BACKUP2) {
          driveAuto(RobotSide.both, 0.0);
          state++;
        }
        break;
      case 10:
        break;   
      default:
        break;
    }
  }

  // Two Cookie Oven Red Auto
  public void twoCookieOvenRed() {
    switch (state) {
      case 0:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        state++;
        break;
      case 1:
        if (autoTimer.get() > TWO_COOKIE_DRIVE1) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 2:
        if (autoTimer.get() > INTAKE_TIME) {
          endEffectorMotor.stopMotor();
          driveAuto(RobotSide.right, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 3:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, 0.0);
          rightElevatorMotor.set(ELEVATOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 4:
        if (rightElevatorMotor.getPosition().getValueAsDouble() > ELEVATOR_UP) {
          rightElevatorMotor.stopMotor();
          endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
          driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 5:
        if (autoTimer.get() > TWO_COOKIE_DRIVE2) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(-END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 6:
        if (autoTimer.get() > INTAKE_TIME) {
          endEffectorMotor.stopMotor();
          driveAuto(RobotSide.both, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 7:
        if (autoTimer.get() > 2491) {
          rightElevatorMotor.setPosition(OVEN_BACKUP1);
          driveAuto(RobotSide.left, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 8:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 9:
        if (autoTimer.get() > OVEN_BACKUP2) {
          driveAuto(RobotSide.both, 0.0);
          state++;
        }
        break;
      case 10:
        break;   
      default:
        break;
    }
  }

  // One Cookie Oven Blue Auto
  public void oneCookieOvenBlue() {
    switch (state) {
      case 0:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        state++;
        break;
      case 1: 
        if (autoTimer.get() > ONE_COOKIE_DRIVE1) {
          driveAuto(RobotSide.both, 0.0);
          rightElevatorMotor.set(ELEVATOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 2:
        if (rightElevatorMotor.getPosition().getValueAsDouble() > ELEVATOR_UP) {
          rightElevatorMotor.stopMotor();
          endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
          driveAuto(RobotSide.right, AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 3:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(-END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 4:
        if (autoTimer.get() > INTAKE_TIME) {
          endEffectorMotor.stopMotor();
          driveAuto(RobotSide.both, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 5:
        if (autoTimer.get() > OVEN_BACKUP1) {
          rightElevatorMotor.setPosition(0);
          driveAuto(RobotSide.right, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 6:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 7:
        if (autoTimer.get() > OVEN_BACKUP2) {
          driveAuto(RobotSide.both, 0.0);
          state++;
        }
        break;
      case 8:
        break;   
      default:
        break;
    }
  }

  // One Cookie Oven Red Auto
  public void oneCookieOvenRed() {
     switch (state) {
      case 0:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        state++;
        break;
      case 1: 
        if (autoTimer.get() > 2491) {
          driveAuto(RobotSide.both, ONE_COOKIE_DRIVE1);
          rightElevatorMotor.set(ELEVATOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 2:
        if (rightElevatorMotor.getPosition().getValueAsDouble() > ELEVATOR_UP) {
          rightElevatorMotor.stopMotor();
          endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
          driveAuto(RobotSide.left, AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 3:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(-END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 4:
        if (autoTimer.get() > INTAKE_TIME) {
          endEffectorMotor.stopMotor();
          driveAuto(RobotSide.both, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 5:
        if (autoTimer.get() > OVEN_BACKUP1) {
          rightElevatorMotor.setPosition(0);
          driveAuto(RobotSide.left, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 6:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 7:
        if (autoTimer.get() > OVEN_BACKUP2) {
          driveAuto(RobotSide.both, 0.0);
          state++;
        }
        break;
      case 8:
        break;   
      default:
        break;
    }
  }

  // One Cookie Left Auto
  public void oneCookieLeft() {
    switch (state) {
      case 0:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        state++;
        break;
      case 1: 
        if (autoTimer.get() > ONE_COOKIE_DRIVE1) {
          driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
          rightElevatorMotor.set(ELEVATOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 2:
        if (rightElevatorMotor.getPosition().getValueAsDouble() > ELEVATOR_UP) {
          rightElevatorMotor.stopMotor();
          endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
          driveAuto(RobotSide.left, AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 3:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(-END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 4:
        break;   
      default:
        break;
    }
  }

  // One Cookie Right Auto
  public void oneCookieRight() {
    switch (state) {
      case 0:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        state++;
        break;
      case 1: 
        if (autoTimer.get() > ONE_COOKIE_DRIVE1) {
          driveAuto(RobotSide.both, 0.0);
          rightElevatorMotor.set(ELEVATOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 2:
        if (rightElevatorMotor.getPosition().getValueAsDouble() > ELEVATOR_UP) {
          rightElevatorMotor.stopMotor();
          endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
          driveAuto(RobotSide.right, AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 3:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(-END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 4:
        break;   
      default:
        break;
    }
  }

  // Two Cookie Left Auto
  public void twoCookieLeft() {
    switch (state) {
      case 0:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        state++;
        break;
      case 1:
        if (autoTimer.get() > TWO_COOKIE_DRIVE1) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 2:
        if (autoTimer.get() > INTAKE_TIME) {
          endEffectorMotor.stopMotor();
          driveAuto(RobotSide.right, -AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 3:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, 0.0);
          rightElevatorMotor.set(ELEVATOR_SPEED);  
          autoTimer.reset();
          state++;
        }
        break;
      case 4:
        if (rightElevatorMotor.getPosition().getValueAsDouble() > ELEVATOR_UP) {
          rightElevatorMotor.stopMotor();
          endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
          driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);        
          autoTimer.reset();  
          state++;
        }
        break;
      case 5:
        if (autoTimer.get() > TWO_COOKIE_DRIVE2) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(-END_EFFECTOR_SPEED);
          state++;
        }
        break;
      case 6:
        break;
      default:
        break;
    }
  }

  // Two Cookie Right Auto
  public void twoCookieRight() {
    switch (state) {
      case 0:
        autoTimer.start();
        driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
        state++;
        break;
      case 1:
        if (autoTimer.get() > TWO_COOKIE_DRIVE1) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(END_EFFECTOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 2:
        if (autoTimer.get() > INTAKE_TIME) {
          endEffectorMotor.stopMotor();
          driveAuto(RobotSide.left, -AUTO_DRIVE_SPEED);
          autoTimer.reset();  
          state++;
        }
        break;
      case 3:
        if (autoTimer.get() > TURN_90_TIME) {
          driveAuto(RobotSide.both, 0.0);
          rightElevatorMotor.set(ELEVATOR_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 4:
        if (rightElevatorMotor.getPosition().getValueAsDouble() > ELEVATOR_UP) {
          rightElevatorMotor.stopMotor();
          endEffectorRotator.setPosition(END_EFFECTOR_90_DEGREES);
          driveAuto(RobotSide.both, AUTO_DRIVE_SPEED);
          autoTimer.reset();
          state++;
        }
        break;
      case 5:
        if (autoTimer.get() > TWO_COOKIE_DRIVE2) {
          driveAuto(RobotSide.both, 0.0);
          endEffectorMotor.set(-END_EFFECTOR_SPEED);
          state++;
        }
        break;
      case 6:
        break;
      default:
        break;
    }
  }
}
