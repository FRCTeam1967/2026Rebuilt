// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Elevator extends SubsystemBase {

   private TalonFX leftMotor;
  private TalonFX rightMotor;
  private double rotations;
  private DigitalInput sensor;
  private boolean atZero;

  public Elevator() {
  
    leftMotor = new TalonFX(Constants.Elevator.LEFT_MOTOR_IDX);
    rightMotor = new TalonFX(Constants.Elevator.RIGHT_MOTOR_IDX);
    sensor = new DigitalInput(Constants.Elevator.SENSOR_ID);
    var talonFXConfigs = new TalonFXConfiguration();

   var slot0Configs = talonFXConfigs.Slot0;
    slot0Configs.kS = Constants.Elevator.kS; 
    slot0Configs.kV = Constants.Elevator.kV; 
    slot0Configs.kA = Constants.Elevator.kA; 
    slot0Configs.kP = Constants.Elevator.kP; 
    slot0Configs.kI = Constants.Elevator.kI;
    slot0Configs.kD = Constants.Elevator.kD;

    leftMotor.getConfigurator().apply(talonFXConfigs);
    rightMotor.getConfigurator().apply(talonFXConfigs);

}

  public void stopMotors(){
    leftMotor.stopMotor();
    rightMotor.stopMotor();
  }

  public void moveTo(double inches){
    rotations = inches * (Constants.Elevator.GEAR_RATIO/Constants.Elevator.SPROCKET_PITCH_CIRCUMFERENCE);
    MotionMagicVoltage request = new MotionMagicVoltage (rotations);
    leftMotor.setControl(request);
    rightMotor.setControl(request);
  }

  public boolean atHeight(){
    double currentPosition = leftMotor.getRotorPosition().getValueAsDouble();
    double targetPosition = rotations;
    double error = Math.abs(currentPosition-targetPosition);
    return (error < Constants.Elevator.ERROR_THRESHOLD);
  }

  public double getHeight() {
    double rotorPos = (rightMotor.getRotorPosition().getValueAsDouble() + leftMotor.getRotorPosition().getValueAsDouble())/2;
    return rotorPos * (Constants.Elevator.SPROCKET_PITCH_CIRCUMFERENCE/Constants.Elevator.GEAR_RATIO);
  }



  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}


