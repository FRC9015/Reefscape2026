// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.MotorIDConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIOTalonFX;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO.ElevatorIOInputs.ElevatorState;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.endeffector.EndEffector;
import frc.robot.subsystems.endeffector.EndEffectorIOTalonFX;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final EndEffector endEffector;
  private final Elevator elevator;

  private final Climber climb;

  // Controller
  private final CommandXboxController operatorController = new CommandXboxController(1);
  private final CommandXboxController driverController = new CommandXboxController(0);

  // Triggers
  private final Trigger elevatorToggle;

  // Elevator state
  private ElevatorState selectedElevatorState = ElevatorState.Default;

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));

        endEffector =
            new EndEffector(
                new EndEffectorIOTalonFX(1)); // Motor id needs to be fixed, just a placeholder rn.
        elevator =
            new Elevator(
                new ElevatorIOTalonFX(
                    MotorIDConstants.ELEVATOR_MOTOR_ID1,
                    MotorIDConstants.ELEVATOR_MOTOR_ID2,
                    MotorIDConstants.ELEVATOR_ENCODER_ID,
                    4));
        climb =
            new Climber(
                7,
                new ClimberIOTalonFX(
                    MotorIDConstants.CLIMBER_TOP_MOTOR_ID,
                    MotorIDConstants.CLIMBER_MOTOR_ID1,
                    MotorIDConstants.CLIMBER_MOTOR_ID2,
                    MotorIDConstants.SERVO_CHANNE1,
                    MotorIDConstants.SERVO_CHANNE2));

        elevatorToggle = new Trigger(() -> elevator.getToggle());

        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));

        endEffector =
            new EndEffector(
                new EndEffectorIOTalonFX(1)); // Motor id needs to be fixed, just a placeholder rn.
        elevator =
            new Elevator(
                new ElevatorIOTalonFX(
                    MotorIDConstants.ELEVATOR_MOTOR_ID1,
                    MotorIDConstants.ELEVATOR_MOTOR_ID2,
                    MotorIDConstants.ELEVATOR_ENCODER_ID,
                    4));
        climb =
            new Climber(
                7,
                new ClimberIOTalonFX(
                    MotorIDConstants.CLIMBER_TOP_MOTOR_ID,
                    MotorIDConstants.CLIMBER_MOTOR_ID1,
                    MotorIDConstants.CLIMBER_MOTOR_ID2,
                    MotorIDConstants.SERVO_CHANNE1,
                    MotorIDConstants.SERVO_CHANNE2));

        elevatorToggle = new Trigger(() -> elevator.getToggle());

        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});

        endEffector =
            new EndEffector(
                new EndEffectorIOTalonFX(1)); // Motor id needs to be fixed, just a placeholder rn.
        elevator =
            new Elevator(
                new ElevatorIOTalonFX(
                    MotorIDConstants.ELEVATOR_MOTOR_ID1,
                    MotorIDConstants.ELEVATOR_MOTOR_ID2,
                    MotorIDConstants.ELEVATOR_ENCODER_ID,
                    4));
        climb =
            new Climber(
                7,
                new ClimberIOTalonFX(
                    MotorIDConstants.CLIMBER_TOP_MOTOR_ID,
                    MotorIDConstants.CLIMBER_MOTOR_ID1,
                    MotorIDConstants.CLIMBER_MOTOR_ID2,
                    MotorIDConstants.SERVO_CHANNE1,
                    MotorIDConstants.SERVO_CHANNE2));
        elevatorToggle = new Trigger(() -> elevator.getToggle());

        break;
    }

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -driverController.getLeftY(),
            () -> -driverController.getLeftX(),
            () -> -driverController.getRightX()));

    // Lock to 0° when A button is held
    driverController
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -driverController.getLeftY(),
                () -> -driverController.getLeftX(),
                () -> Rotation2d.kZero));

    // Switch to X pattern when X button is pressed
    driverController.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Reset gyro to 0° when B button is pressed
    driverController
        .b()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));

    driverController.rightBumper().onTrue(climb.servoRetractCommand());
    driverController.leftTrigger().whileTrue(climb.down());
    driverController.povDown().whileTrue(climb.down());
    driverController.povUp().whileTrue(climb.up());
    driverController.rightTrigger().whileTrue(climb.topMotor());

    operatorController.rightBumper().whileTrue(endEffector.runEffector(4));

    operatorController.povDown().onTrue(elevator.executePreset(ElevatorState.Default));
    operatorController.povLeft().onTrue(elevator.executePreset(ElevatorState.CoralL2));
    operatorController.povRight().onTrue(elevator.executePreset(ElevatorState.CoralL3));
    operatorController.povUp().onTrue(elevator.executePreset(ElevatorState.CoralL4));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
