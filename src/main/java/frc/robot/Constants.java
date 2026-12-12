// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.generated.TunerConstants;
import edu.wpi.first.math.geometry.Translation2d;
import static edu.wpi.first.units.Units.*;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class CAN_IDS{

    public static final int IntakeWheels = 20;
    public static final int IntakeArm = 21;
    public static final int ElevatorLeft = 22;
    public static final int ElevatorRight = 23;
    public static final int PivotMotor = 24;
    public static final int ScoreMotor = 25;

    public static final int PivotEncoder = 26;
    public static final int ScoreEncoder = 27;
    public static final int ElevatorEncoder = 28;

    public static final int CarrotRange = 29;
    public static final int ScoreRange = 30;


  }

  public static class CurrentLimits{

    public static final double DRIVE_STATOR_AMPS = 40.0;
    public static final double DRIVE_SUPPLY_AMPS = 40.0;
    public static final double STEER_STATOR_AMPS = 40.0;
    public static final double STEER_SUPPLY_AMPS = 30.0;
  }

  public static class Drive 
  {
   public static final double MAX_SPEED_MPS      = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
   /** Max angular rate (rad/s) — 0.75 rotations/sec, matches teleop drive default command. */
   public static final double MAX_ANGULAR_RATE_RPS = RotationsPerSecond.of(2.0).in(RadiansPerSecond);

   /** Fraction of max speed/rate applied as joystick deadband. */
   public static final double DEADBAND_PERCENT   = 0.14;

   // --- Speed scaling (used in drive default command) ---
   /** Current speed divisor (1.0 = full speed). Increase for a slower mode. */
   public static final double SPEED_DIVISOR      = 1.0;
  }

   public static class Intake {

    public static final double INTAKE_SPEED = 0.8;
    public static final double DEPLOY_SLOT0_KP = 5.0;
    public static final double DEPLOY_SLOT1_KP = 1.5;
    public static final double DeploySpeed = 0.4;
    public static final double AutoDeploySpeed = 0.4;

    public static final double DEPLOY_MIN = 2.0;
    public static final double DEPLOY_MAX = 0.1;
    public static final double PRETTYDEPLOY_MAX = 30.0;
    public static final double PRETTYDEPLOY_MID = 110.0;
    public static final double BALL_POSITION = 4;

  }

public static class Score{

  public static final double ScoreSpeed = 0.8;
  public static final double ScoreSpeedreverse = 0.6;

  public static final double PivotMax = 0.0;
  public static final double PrettyPivotHighMax = 0.0;
  public static final double PivotHighMin = 0.0;
  public static final double PivotFeedMin = 0.0;
  public static final double PrettyPivotFeedMax = 0.0;
  public static final double PivotOvenMin = 1.0;
  public static final double PrettyPivotOvenMax = 20.0;
  public static final double PivotStartMin = 0.0;
  public static final double PrettyPivotStartMax = 30.0;
  public static final double PivotSpeed = 0.15;
  // public static final double PivotKG = 1.0;
  public static final double PivotKG = 0;

  public static final double PivotLevelDeg = 53.0;
  public static final double PivotKD = 0.0;
  public static final double PivotKP = 0.2;
  public static final double PivotKI = 0.15;
  public static final double PivotMiddleDeg = 60.0;

}

}
