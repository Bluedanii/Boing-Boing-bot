// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Inches;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Score extends SubsystemBase {

  private final TalonFX PivotMotor;
  private final TalonFX ScoreMotor;
  private final CANcoder ScoreEncoder;
  private final CANrange ScoreRange;

  private final StatusSignal<edu.wpi.first.units.measure.Angle> m_ScorePosition;
  private final VoltageOut m_voltageOut = new VoltageOut(.5);
  

  private final PIDController pivotPid =
  new PIDController(Constants.Score.PivotKP, Constants.Score.PivotKI, Constants.Score.PivotKD);



  /** Creates a new Score. */
  public Score() {

    PivotMotor = new TalonFX(Constants.CAN_IDS.PivotMotor,"Bunny");
    ScoreMotor = new TalonFX(Constants.CAN_IDS.ScoreMotor,"Bunny");
    ScoreEncoder = new CANcoder(Constants.CAN_IDS.ScoreEncoder,"Bunny");
    ScoreRange = new CANrange(Constants.CAN_IDS.ScoreRange,"Bunny");

     Slot0Configs slot0ConfigsUp = new Slot0Configs();
    slot0ConfigsUp.kP = Constants.Intake.DEPLOY_SLOT0_KP;
    slot0ConfigsUp.kI = 0.0;
    slot0ConfigsUp.kD = 0.0;

    Slot1Configs slot1ConfigsDown = new Slot1Configs();
    slot1ConfigsDown.kP = Constants.Intake.DEPLOY_SLOT1_KP;
    slot1ConfigsDown.kI = 0.0;
    slot1ConfigsDown.kD = 0.0;


    m_ScorePosition = PivotMotor.getPosition();

    pivotPid.setIZone(10);
    pivotPid.setIntegratorRange(-3.5, 0.1);
  }

public void score(){
  ScoreMotor.set(Constants.Score.ScoreSpeedreverse);
}

public void reversescore(){
  ScoreMotor.set(-Constants.Score.ScoreSpeed);
}

public void stopscore(){
  ScoreMotor.set(0);
}


public void manualPivot(){
  PivotMotor.set(Constants.Score.PivotSpeed);
}

public void manualReverse(){
  PivotMotor.set(-Constants.Score.ScoreSpeed);
}

public void holdAt(double targetDeg){
  double angle = getAngleEncoder();
  double gravityVolts = Constants.Score.PivotKG
    * Math.cos(Math.toRadians(angle - Constants.Score.PivotLevelDeg));
  double pidVolts = pivotPid.calculate(angle, targetDeg);
  double volts = MathUtil.clamp(pidVolts + gravityVolts, -3.75, 1.75);
  if (angle >= 80 && volts > 0) volts = 0;
  PivotMotor.setControl(m_voltageOut.withOutput(-volts));
}

public void autopivotstart(double speed){
  holdAt(Constants.Score.PivotStartMin);
 /* double currentAngle = getAngleEncoder();
  if (currentAngle <= Constants.Score.PivotStartMin && speed < 0) {
    stoppivot();
  }
  // Safety Check: If we are at/past the maximum limit and trying to move higher (positive speed)
  else if (currentAngle >= Constants.Score.PrettyPivotStartMax && speed > 0) {
    stoppivot();
  } 
  else {
    // Safe to move
    PivotMotor.set(Constants.Score.PivotSpeed);
  }*/
}

public void autopivotoven(double speed){
  holdAt(Constants.Score.PrettyPivotOvenMax);
 /*  double currentAngle = getAngleEncoder();
  if (currentAngle <= Constants.Score.PivotOvenMin && speed < 0) {
    stoppivot();
  }
  // Safety Check: If we are at/past the maximum limit and trying to move higher (positive speed)
  else if (currentAngle >= Constants.Score.PrettyPivotOvenMax && speed > 0) {
    stoppivot();
  } 
  else {
    // Safe to move
    PivotMotor.set(speed);
  }*/
}

public void autopivothigh(double speed){
  double currentAngle = getAngleEncoder();
  if (currentAngle <= Constants.Score.PivotHighMin && speed < 0) {
    stoppivot();
  }
  // Safety Check: If we are at/past the maximum limit and trying to move higher (positive speed)
  else if (currentAngle >= Constants.Score.PrettyPivotHighMax && speed > 0) {
    stoppivot();
  } 
  else {
    // Safe to move
    PivotMotor.set(Constants.Score.PivotSpeed);
  }
}

public void autopivotfeed(double speed){
  double currentAngle = getAngleEncoder();
  if (currentAngle <= Constants.Score.PivotFeedMin && speed < 0) {
    stoppivot();
  }
  // Safety Check: If we are at/past the maximum limit and trying to move higher (positive speed)
  else if (currentAngle >= Constants.Score.PrettyPivotFeedMax && speed > 0) {
    stoppivot();
  } 
  else {
    // Safe to move
    PivotMotor.set(Constants.Score.PivotSpeed);
  }
}

public void resetscore(double speed){
double currentAngle = getAngleEncoder();


}

public void stoppivot(){
  PivotMotor.set(0);
}

public void deployBrake() {
    MotorOutputConfigs motorOutput = new MotorOutputConfigs();
    motorOutput.NeutralMode = NeutralModeValue.Brake;
    PivotMotor.getConfigurator().apply(motorOutput, 0.0);
    motorOutput.Inverted = InvertedValue.Clockwise_Positive;
  }

public double getAngleEncoder() {
  double deg = (ScoreEncoder.getPosition().getValueAsDouble() - Constants.Score.PivotMax) * 360 ;
  return MathUtil.inputModulus(deg, -90, 270);
    }
  
    public double getCarrotDistance() {
  return (ScoreRange.getDistance().getValueAsDouble() * 39.37);
}

    @Override

  public void periodic() {
     // This method will be called once per scheduler run
    SmartDashboard.putNumber("Score encoder read raw", ScoreEncoder.getPosition().getValueAsDouble());
    //SmartDashboard.putNumber("deploy encoder read pretty",
    SmartDashboard.putNumber("Score Encoder get", getAngleEncoder());
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("ScoreRange value", getCarrotDistance());
  }
}
