// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;

import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ElevatorPivot extends SubsystemBase {

  private TalonFX elevatorPivotMotor;
  private CANcoder absEncoder; 
  public double revsToMove;
  private boolean synced = false;


  public ElevatorPivot() {
    elevatorPivotMotor = new TalonFX(Constants.ElevatorPivot.ELEVATOR_PIVOT_ID);
    absEncoder = new CANcoder(Constants.ElevatorPivot.ABS_ENCODER_ID);

    var talonFXConfigs = new TalonFXConfiguration();

    var slot0Configs = talonFXConfigs.Slot0;
    slot0Configs.kS = Constants.ElevatorPivot.kS; 
    slot0Configs.kV = Constants.ElevatorPivot.kV; 
    slot0Configs.kA = Constants.ElevatorPivot.kA; 
    slot0Configs.kP = Constants.ElevatorPivot.kP; 
    slot0Configs.kI = Constants.ElevatorPivot.kI;
    slot0Configs.kD = Constants.ElevatorPivot.kD;
     
    CANcoderConfiguration ccdConfigs = new CANcoderConfiguration();

    ccdConfigs.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    ccdConfigs.MagnetSensor.MagnetOffset = 0.337646484375;

  }


  public void stop() {
      elevatorPivotMotor.stopMotor();
   }

   /** creates a Motion Magic request, sets target position to revsToMove 
    * @param - revolutions
   */
   public void moveTo(double revolutions) {
      revsToMove = revolutions*(Constants.ElevatorPivot.GEAR_RATIO); 
      MotionMagicVoltage request = (new MotionMagicVoltage(revsToMove)).withFeedForward(0.0);
      elevatorPivotMotor.setControl(request);
   }

    /** zeroes the motor (sets its position to 0) */
   public void resetEncoders() { 
      elevatorPivotMotor.setPosition(0);
   }

   /** checks if the position the motor is at is within error threshold of the end goal */
   public boolean isReached() {
      return Math.abs(((elevatorPivotMotor.getRotorPosition().getValueAsDouble()/Constants.ElevatorPivot.GEAR_RATIO)*360) - (revsToMove*360)) < 5.0;
   }

   public void maintainPosition() {
      moveTo(Constants.ElevatorPivot.ELEVATOR_PIVOT_ID);
   }
   
   /** checks if pivot has surpassed hard stop
    * if limit has been reached, sets pivot motor speed to 0 */
  
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
