// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.AutoPivotFeed;
import frc.robot.commands.AutoPivotHigh;
import frc.robot.commands.AutoPivotOven;
import frc.robot.commands.AutoPivotStart;
import frc.robot.commands.Autos;
import frc.robot.commands.ExampleCommand;
import frc.robot.commands.ManualDeplolyWithinReason;
import frc.robot.commands.ManualDeploy;
import frc.robot.commands.ManualPivot;
import frc.robot.commands.ManualReverse;
import frc.robot.commands.MidDeploy;
import frc.robot.commands.ReverseScore;
import frc.robot.commands.RunIntake;
import frc.robot.commands.RunOuttake;
import frc.robot.commands.RunScore;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Score;
import pabeles.concurrency.IntOperatorTask.Max;
import frc.robot.Telemetry;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.simulation.SendableChooserSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import com.pathplanner.lib.auto.AutoBuilder;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

  private Score score;
  private Intake intake;
  private Field2d field;
  private Elevator elevator;
  private boolean inStart = false;
    
    private static final Field2d field2d = new Field2d();
    private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain(field);

  private final double MaxSpeed = Constants.Drive.MAX_SPEED_MPS / Constants.Drive.SPEED_DIVISOR;
  private final double MaxAngularRate = Constants.Drive.MAX_ANGULAR_RATE_RPS;
    // The robot's subsystems and commands are defined here...
  private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();

  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * Constants.Drive.DEADBAND_PERCENT).withRotationalDeadband(MaxAngularRate * Constants.Drive.DEADBAND_PERCENT)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    private final Telemetry logger = new Telemetry(MaxSpeed);

  private final CommandXboxController Player1 = new CommandXboxController(0);
  private final CommandXboxController Player2 = new CommandXboxController(1);
  private final GenericHID Player3 = new GenericHID(2);

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

    public int BottonOneArcade = 12;
    public int BottonTenArcade = 5;
    public int BottonThreeArcade = 4;
    public int BottonTwoArcade = 11;
    public int BottonSelectArcade =10;
    public int BottonFiveArcade = 9;
    public int BottonEightArcade = 6;
    public int BottonNineArcade = 7;
    public int BottonSixArcade = 8;
    public int BottonHumanArcade = 3;
    public int BottonFourArcade = 2;
    public int BottonSevenArcade = 1;

  private final SendableChooser<Command> autoChooser;


  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    intake = new Intake();
    score = new Score();
    elevator = new Elevator();


  autoChooser = new SendableChooser<>();
  autoChooser.addOption("move", new SequentialCommandGroup(
    drivetrain.applyRequest(() -> drive.withVelocityY(0.4 * MaxSpeed)
                              .withVelocityX(0 * MaxSpeed)
                              .withRotationalRate(0 * MaxAngularRate)
    ).withTimeout(4.0),
    drivetrain.applyRequest(() -> drive.withVelocityY(0 * MaxSpeed)
                              .withVelocityX(0 * MaxSpeed)
                              .withRotationalRate(0 * MaxAngularRate)
    )
  ));
    autoChooser.addOption("Move with intake", new SequentialCommandGroup (
      drivetrain.applyRequest(() -> drive.withVelocityY(0.4 * MaxSpeed)
                              .withVelocityX(0 * MaxSpeed)
                              .withRotationalRate(0 * MaxAngularRate)
    ).withTimeout(2.5),
    drivetrain.applyRequest(() -> drive.withVelocityY(0 * MaxSpeed)
                              .withVelocityX(0 * MaxSpeed)
                              .withRotationalRate(0 * MaxAngularRate)
    ).withTimeout(1.0),
    
    new ManualDeploy(intake, -Constants.Intake.AutoDeploySpeed).withTimeout(0.60)
    ));
    


    SmartDashboard.putData("Auto Chooser", autoChooser);

    configureBindings();}

public double getLeftY()
    {
        double player1 = Player1.getLeftY();
        double player2 = Player2.getLeftY();

        double max = Math.abs(player1) > Math.abs(player2) ? player1 : player2;
        return max;
    }

    public double getLeftX()
    {
        double player1 = Player1.getLeftX();
        double player2 = Player2.getLeftX();

        double max = Math.abs(player1) > Math.abs(player2) ? player1 : player2;
        return max;
    }

    public double getRightX()
    {
        double player1 = Player1.getRightX();
        double player2 = Player2.getRightX();

        double max = Math.abs(player1) > Math.abs(player2) ? player1 : player2;
        return max;
        }

        // Driver commands in SI units, scaled and signed exactly like the default drive command in
    // configureBindings(). AimAtHub / AutoShoot use these so the driver keeps translation control.
    private double driverVelocityX()
    {
        return -getLeftY() * (Constants.Drive.MAX_SPEED_MPS / Constants.Drive.SPEED_DIVISOR);
    }

    private double driverVelocityY()
    {
        return -getLeftX() * (Constants.Drive.MAX_SPEED_MPS / Constants.Drive.SPEED_DIVISOR);
    }

    private double driverRotationRate()
    {
        return -getRightX() * MaxAngularRate;
    }
  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   * 
   */
  private void configureDrivetrain() {
        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );
        

        drivetrain.registerTelemetry(logger::telemeterize);
    }

 private void configureBindings() {

    JoystickButton BottonOne = new JoystickButton(Player3, BottonOneArcade);
    JoystickButton BottonTwo = new JoystickButton(Player3, BottonTwoArcade);
    JoystickButton BottonThree = new JoystickButton(Player3, BottonThreeArcade);
    JoystickButton BottonFour = new JoystickButton(Player3, BottonFourArcade);
    JoystickButton BottonFive = new JoystickButton(Player3, BottonFiveArcade);
    JoystickButton BottonSix = new JoystickButton(Player3, BottonSixArcade);
    JoystickButton BottonSeven = new JoystickButton(Player3, BottonSevenArcade);
    JoystickButton BottonEight = new JoystickButton(Player3, BottonEightArcade);
    JoystickButton BottonNine = new JoystickButton(Player3, BottonNineArcade);
    JoystickButton BottonTen = new JoystickButton(Player3, BottonTenArcade);
    JoystickButton BottonSelect = new JoystickButton(Player3, BottonSelectArcade);
    JoystickButton BottonHuman = new JoystickButton(Player3, BottonHumanArcade);

    configureDrivetrain();
 drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() -> 
                drive.withVelocityX(-(getLeftY()) * ((Constants.Drive.MAX_SPEED_MPS) / Constants.Drive.SPEED_DIVISOR)) // Drive forward with negative Y (forward)
                    .withVelocityY(-(getLeftX()) * ((Constants.Drive.MAX_SPEED_MPS) / Constants.Drive.SPEED_DIVISOR)) // Drive left with negative X (left)
                    .withRotationalRate(-(getRightX()) * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );
        
    // Schedule `Examp
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));

    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
    Player1.leftTrigger().whileTrue(Commands.parallel(
      new ManualDeplolyWithinReason(intake, Constants.Intake.DeploySpeed),
      Commands.startEnd(() -> intake.outtake(), () -> intake.stopWheels())
    ));
    Player1.start().onTrue(drivetrain.runOnce(() -> drivetrain.seedFieldCentric()));
    Player1.x().onTrue(stowPosition());//reset the pos you drive in
    Player1.b().whileTrue(new RunOuttake(intake)); //Intake
    Player1.rightTrigger().whileTrue(new ReverseScore(score));//shoot
    Player1.povDown().whileTrue(new ManualDeploy(intake, -.3));// moves the intake down manualy
    Player1.a().whileTrue(new ManualPivot(score, Constants.Score.PivotSpeed)); //Moves Score down manualy
    Player1.rightBumper().whileTrue(new ManualReverse(score, -Constants.Score.PivotSpeed));//eat caroot
    Player1.povUp().whileTrue(new ManualDeploy(intake, Constants.Intake.DeploySpeed));// manualy moves intake up
    Player1.rightBumper().whileTrue(new ManualReverse(score, -Constants.Score.PivotSpeed));//Manualyu moves Score up
    Player1.leftBumper().onTrue(maxPosition());
    Player1.y().whileTrue(new RunIntake(intake));
   
   
    Player2.a().onTrue(Commands.runOnce(() -> toggleStart()));
    Player2.y().onTrue(ovenPosition());

    Player2.b().onTrue(firstPosition());//level 1;
    //Player2.b().whileTrue(maxPosition());//level 3;
    Player2.x().onTrue( middlePosition());// level 2;
    Player2.povUp().onTrue(stowPosition());// only use if told 
    Player2.leftBumper().whileTrue(new ManualDeploy(intake, -Constants.Intake.DeploySpeed));// moves the intake down manualy
    Player2.povRight().whileTrue(new ManualPivot(score, Constants.Score.PivotSpeed)); //Moves Score down manualy
    Player2.leftTrigger().whileTrue(new ManualReverse(score, -Constants.Score.PivotSpeed));//eat caroot
    Player2.rightBumper().whileTrue(new ManualDeploy(intake, Constants.Intake.DeploySpeed));// manualy moves intake up
    Player2.povLeft().whileTrue(new ManualReverse(score, -Constants.Score.PivotSpeed));//Manualyu moves Score up
    //Player1.x().whileTrue(new RunIntake(intake));
    //Player1.x().onTrue(Commands.runOnce(() -> stowPosition()));
    //Player1.x().whileTrue(maxPosition());
    //Player1.leftTrigger().whileTrue(new RunOuttake(intake)); //Intake
   // Player1.rightTrigger().whileTrue(new RunScore(score));
    //Player1.y().onTrue(Commands.runOnce(() -> toggleStart()));
   /*  Player1.b().whileTrue(Commands.parallel(
      new ManualDeplolyWithinReason(intake, Constants.Intake.DeploySpeed),
      Commands.startEnd(() -> intake.outtake(), () -> intake.stopWheels())
    ));
    //Player1.povDown().whileTrue(new ManualDeploy(intake, Constants.Intake.DeploySpeed));
    //Player1.y().whileTrue(new ManualDeploy(intake, -Constants.Intake.DeploySpeed));
    //Player1.a().whileTrue(new ManualPivot(score, Constants.Score.PivotSpeed));
    //Player1.rightBumper().whileTrue(new ManualReverse(score, -Constants.Score.PivotSpeed));
   // Player1.povDown().whileTrue( middlePosition());
    //Player1.left().whileTrue(new ReverseScore(score));
    //Player1.rightBumper().whileTrue(new AutoPivotStart(score, Constants.Score.PivotSpeed));
   // Player1.y().whileTrue(new ManualDeploy(intake, -Constants.Intake.DeploySpeed));// moves the intake down manualy


    Player2.a().onTrue(Commands.runOnce(() -> toggleStart()));
    //Player2.b().whileTrue(maxPosition());//level 3;
    Player2.x().whileTrue( middlePosition());// level 2;
    Player2.povUp().onTrue(stowPosition());// only use if told 
    Player2.leftBumper().whileTrue(new ManualDeploy(intake, -Constants.Intake.DeploySpeed));// moves the intake down manualy
    Player2.povRight().whileTrue(new ManualPivot(score, Constants.Score.PivotSpeed)); //Moves Score down manualy
    Player2.leftTrigger().whileTrue(new ManualReverse(score, -Constants.Score.PivotSpeed));//eat caroot
    Player2.rightBumper().whileTrue(new ManualDeploy(intake, Constants.Intake.DeploySpeed));// manualy moves intake up
    Player2.povLeft().whileTrue(new ManualReverse(score, -Constants.Score.PivotSpeed));//Manualyu moves Score up
*/



    BottonOne.onTrue(new AutoPivotFeed(score, Constants.Score.PivotSpeed));
    BottonTwo.onTrue(new AutoPivotHigh(score, Constants.Score.PivotSpeed));
    BottonThree.onTrue(new AutoPivotOven(score, Constants.Score.PivotSpeed));
    BottonFour.whileTrue(new ManualPivot(score,Constants.Score.PivotSpeed));
    BottonFive.whileTrue(new ManualPivot(score,-Constants.Score.PivotSpeed));
    //BottonSix elevator up
    //BottonSeven elevator down
    BottonEight.onTrue(new ManualDeplolyWithinReason(intake, -Constants.Intake.AutoDeploySpeed));
    BottonNine.whileTrue(new ManualDeploy(intake, Constants.Intake.DeploySpeed));
    BottonTen.whileTrue(new ManualDeploy(intake, -Constants.Intake.DeploySpeed));
    // BottonSelect.onTrue(new AutoPivotStart(score, Constants.Score.PivotSpeed));
    //BottonSelect.onTrue(startPosition());
    BottonHuman.onTrue(new ManualDeplolyWithinReason(intake, -Constants.Intake.AutoDeploySpeed));


  }

private Command pivotThenElevator(double pivotDeg, Elevator.Setpoint elevatorTarget){
  Trigger pivotSettled = new Trigger(
    () -> Math.abs(score.getAngleEncoder() - pivotDeg) < 3).debounce(0.3);
  return Commands.parallel(
    score.run(() -> score.holdAt(pivotDeg)).finallyDo(() -> score.stoppivot()),
    Commands.waitUntil(pivotSettled)
    .andThen(elevator.goToSetpoint(() -> elevatorTarget))
  );
  
}

  private Command startPosition(){
    return Commands.parallel(
      pivotThenElevator(Constants.Score.PivotStartMin, Elevator.Setpoint.start),
      Commands.startEnd(() -> score.score(), () -> score.stopscore())
    );
  }
    private Command firstPosition(){
    return pivotThenElevator(Constants.Score.PivotMiddleDeg, Elevator.Setpoint.First);
  }
  private Command middlePosition(){
    return pivotThenElevator(Constants.Score.PivotMiddleDeg, Elevator.Setpoint.Middle);
  }

  private Command maxPosition(){
    return pivotThenElevator(Constants.Score.PivotMiddleDeg, Elevator.Setpoint.Top);

  }
  private Command stowPosition(){
    return score.run(() -> score.holdAt(Constants.Score.PivotMiddleDeg))
      .until(() -> Math.abs(score.getAngleEncoder() - Constants.Score.PivotMiddleDeg) < 2)
      .withTimeout(3)
      .finallyDo(() -> score.stoppivot());
  }
  private Command ovenPosition(){
    return Commands.sequence(
      new MidDeploy(intake, Constants.Intake.DeploySpeed)
      .until(() -> intake.getAngleEncoder() >= Constants.Intake.PRETTYDEPLOY_MID),
      pivotThenElevator(Constants.Score.PrettyPivotOvenMax, Elevator.Setpoint.start)
    );
      
  }


  private void toggleStart(){
    inStart = !inStart;
    if (inStart) {
      CommandScheduler.getInstance().schedule(startPosition());
    } else {
      CommandScheduler.getInstance().schedule(stowPosition());
    }
  }
  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    //return Autos.exampleAuto(m_exampleSubsystem);
    return autoChooser.getSelected();

  }

  public void seedFieldOrient() {
        drivetrain.seedFieldCentric();
    }
}
