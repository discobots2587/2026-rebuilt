// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.IntakeConstants.IntakeArmSetPoints;
import frc.robot.Constants.IntakeConstants.IntakeSetPoints;


public class Intake extends SubsystemBase {
  private final SparkMax intakeMotor;
  private final SparkMax intakeFollowerMotor;
  private final SparkMax intakeArmMotor;
  private final SparkMax intakeArmFollowerMotor;
  // Encoder and closed-loop controller for the intake arm
  private RelativeEncoder intakeArmEncoder;
  private SparkClosedLoopController intakeArmController;
  // Safety limits (rotations) and default timeout (seconds)
  private double m_minIntakeArmRotations = -2.0; // tune to your mechanism
  private double m_maxIntakeArmRotations = 20.0; // tune to your mechanism
  private double m_moveTimeoutSeconds = 3.0;

  public Intake() {
    // initializing motors
    intakeMotor = new SparkMax(IntakeConstants.kIntakeMotorCanId, SparkMax.MotorType.kBrushless);
    intakeFollowerMotor = new SparkMax(IntakeConstants.kIntakeMotorFollowerCanId, SparkMax.MotorType.kBrushless);
    intakeArmMotor = new SparkMax(IntakeConstants.kIntakeArmMotorCanId, SparkMax.MotorType.kBrushless);
    intakeArmFollowerMotor = new SparkMax(IntakeConstants.kIntakeArmMotorFollowerCanId, SparkMax.MotorType.kBrushless);

    intakeMotor.configure(Configs.IntakeSubsystem.intakeMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    intakeFollowerMotor.configure(Configs.IntakeSubsystem.intakeFollowerMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    intakeArmMotor.configure(Configs.IntakeSubsystem.intakeArmMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    intakeArmFollowerMotor.configure(Configs.IntakeSubsystem.intakeArmFollowerMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

  // Initialize encoder and closed-loop controller for intake arm
  intakeArmEncoder = intakeArmMotor.getEncoder();
  intakeArmController = intakeArmMotor.getClosedLoopController();
  // Optionally zero the encoder at startup
  intakeArmEncoder.setPosition(0);

  // Publish safety limits to SmartDashboard for tuning
  SmartDashboard.putNumber("IntakeArm/MinRotations", m_minIntakeArmRotations);
  SmartDashboard.putNumber("IntakeArm/MaxRotations", m_maxIntakeArmRotations);
  SmartDashboard.putNumber("IntakeArm/MoveTimeout", m_moveTimeoutSeconds);

  }

  private void setIntakePower(double power){
    intakeMotor.set(power);
    intakeFollowerMotor.set(power);
  }
  //set speed for the arm motor 
  private void setIntakeArmPower(double power){
    intakeArmMotor.set(power);
  }

  private void setIntakeArmFollowerPower(double power){
    intakeArmFollowerMotor.set(power);
  }

  //command to run the motors (if command interrupted the motors will stop)

  public Command runIntakeCommand(){
    return this.startEnd(
      () -> {
      this.setIntakePower(IntakeSetPoints.kIntake);
      }, () ->{
        this.setIntakePower(0);
      }).withName("Intaking");
  }
  //command to run the motors in (if command interrupted the motors will stop)
  public Command runOuttakeCommand(){
    return this.startEnd(
      () -> {
      this.setIntakePower(IntakeSetPoints.kExtake);
      }, () ->{
        this.setIntakePower(0);
      }).withName("Outtaking");
  }
  public Command runRaiseCommand(){
      return this.startEnd(
        
        () -> {
        this.setIntakeArmPower(IntakeArmSetPoints.kRaise);
        this.setIntakePower(IntakeSetPoints.kIntake);
        // this.setIntakeArmFollowerPower(IntakeArmSetPoints.kRaise);
        }, () ->{
          this.setIntakeArmPower(0);
          this.setIntakeArmFollowerPower(0);
          this.setIntakePower(0);
        }).withName("Raising Arm");
    }
  public Command runLowerCommand(){
      return this.startEnd(
        () -> {
        this.setIntakeArmPower(IntakeArmSetPoints.kLower);
        this.setIntakePower(IntakeSetPoints.kIntake);
        // this.setIntakeArmFollowerPower(IntakeArmSetPoints.kLower);
        }, () ->{
          this.setIntakeArmPower(0);
          this.setIntakeArmFollowerPower(0);
          this.setIntakePower(0);
        }).withName("Lowering Arm");
    }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Intake/ Applied Output", intakeMotor.getAppliedOutput());
    SmartDashboard.putNumber("IntakeArm/Applied Output", intakeArmMotor.getAppliedOutput());
  
    // Read possible updated limits from dashboard
    m_minIntakeArmRotations = SmartDashboard.getNumber("IntakeArm/MinRotations", m_minIntakeArmRotations);
    m_maxIntakeArmRotations = SmartDashboard.getNumber("IntakeArm/MaxRotations", m_maxIntakeArmRotations);
    m_moveTimeoutSeconds = SmartDashboard.getNumber("IntakeArm/MoveTimeout", m_moveTimeoutSeconds);

  }
}
