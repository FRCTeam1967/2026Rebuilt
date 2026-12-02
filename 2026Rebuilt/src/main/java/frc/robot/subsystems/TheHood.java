// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import dev.doglog.DogLog;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotContainer;

// WELCOME TO DA HOOD

public class TheHood extends SubsystemBase {

  private final HoodInputsAutoLogged inputs = new HoodInputsAutoLogged(); 

  private final TalonFX hoodMotor;
  private final CANcoder absEncoder;

  public double revsToMove;

  public double currentPos;

  private final CANBus canbus = RobotContainer.CANBus;

  private InterpolatingDoubleTreeMap angleTable;
  private MotionMagicVoltage request;
  private MotionMagicVoltage maintainRequest;


  public TheHood() {
    hoodMotor = new TalonFX(Constants.Hood.HOOD_MOTOR_ID);
    absEncoder = new CANcoder(Constants.Hood.HOOD_CANCODER_ID);
    angleTable = new InterpolatingDoubleTreeMap();

    CANcoderConfiguration ccdConfigs = new CANcoderConfiguration();
    request = (new MotionMagicVoltage(revsToMove));
    maintainRequest = (new MotionMagicVoltage(currentPos));
    ccdConfigs.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive; //change for hood testing
    ccdConfigs.MagnetSensor.MagnetOffset = 
    -0.402099609375;//=0.241455078125; //-0.408935546875
    ccdConfigs.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.9;

    var talonFXConfigs = new TalonFXConfiguration();

    talonFXConfigs.Slot0.kS = Constants.Hood.kS;
    talonFXConfigs.Slot0.kV = Constants.Hood.kV;
    talonFXConfigs.Slot0.kA = Constants.Hood.kA;
    talonFXConfigs.Slot0.kP = Constants.Hood.kP;
    talonFXConfigs.Slot0.kI = Constants.Hood.kI;
    talonFXConfigs.Slot0.kD = Constants.Hood.kD;

    talonFXConfigs.MotionMagic.MotionMagicCruiseVelocity = Constants.Hood.CRUISE_VELOCITY;
    talonFXConfigs.MotionMagic.MotionMagicAcceleration = Constants.Hood.ACCELERATION;
    talonFXConfigs.MotionMagic.MotionMagicJerk = Constants.Hood.JERK;

    talonFXConfigs.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
    talonFXConfigs.Feedback.SensorToMechanismRatio = 1.0;
    talonFXConfigs.Feedback.RotorToSensorRatio = 1.0;

    //current limits
    var limitConfigs = new CurrentLimitsConfigs();
    limitConfigs.StatorCurrentLimit = 120;
    limitConfigs.StatorCurrentLimitEnable = true;

    hoodMotor.getConfigurator().apply(talonFXConfigs);
    hoodMotor.getConfigurator().apply(limitConfigs);
    hoodMotor.setNeutralMode(NeutralModeValue.Brake);

    absEncoder.getConfigurator().apply(ccdConfigs);

    setRelToAbs();
    populateTreeMap();
  }

  /**
   * @param revolutions - converted to revs
   * creates and sets a MotionMagicVoltage request with revs
   */
  public void moveTo(double revolutions) {
    revsToMove = revolutions*(Constants.Hood.GEAR_RATIO); 
    //.withFeedForward(0.12); //changed this from 0.0 to 0.12 (value of kV)
    hoodMotor.setControl(request.withPosition(revsToMove));
  }

  /**
   * sets current position of motor to current position of encoder </p>
   * USE AS RESET ENCODER IF NEEDED IN PERIODIC (add an if in periodic, instead of creating a new method)
   */
  public void setRelToAbs(){
    //this should take care of the initial "set zero" method 
    //because the abs encoder will be zero at the start too
    hoodMotor.setPosition(getAbsPos()*Constants.Hood.GEAR_RATIO);
  }

  /**
   * stop motor obviously :)
   */
  public void stop() {
    hoodMotor.stopMotor();
  }

  /**
   * @return position of absolute encoder
   */
  public double getAbsPos() {
    return (absEncoder.getAbsolutePosition().getValueAsDouble());
  }

  /**
   * @return position of absolute encoder in degrees
   */
  public double getAbsDeg() {
    // return (getAbsPos() * 360 >= 359.0 ? 0 : getAbsPos() * 360);
    return getAbsPos() * 360.0;
  }

  /**
   * @return true if the motor's position is within error threshold of the end goal
   */
  public boolean isReached() {
    return getAbsDeg() >= Constants.Hood.HOOD_MAX * 360;///Math.abs(((hoodMotor.getPosition().getValueAsDouble()/Constants.Hood.GEAR_RATIO)*360) - (revsToMove*360)) < 10.0;
  }

  /**
   * populates angle tables with given distance and hood angles
   */
  private void populateTreeMap() {
    //distance from hub (m), hood angle
    angleTable.put(1.0, 20.0); //example
  }

  //TODO: call this in robot container when setting speed
  /**
   * @param distanceToHub
   * @return angle of the hood based on distance in tree map
   */
  public double getNecessaryAngle(double distanceToHub) {
    return angleTable.get(distanceToHub);
  }

  /**
   * log value of absolute encoder to doglog
   */
  public void logRequest(){
     //DogLog.log("HoodRequest", Constants.Hood.HOOD_ANGLE);
  }

  /**
   * creates and sets a MotionMagicVoltage request with current position of motor
   */
  public void maintainPosition() {
    currentPos = hoodMotor.getPosition().getValueAsDouble();
    hoodMotor.setControl(maintainRequest.withPosition(currentPos));
  }

  // public void maintainPosition() {
  //     moveTo(Constants.Hood.HOOD_HOLD_DEG);
  //  }

  @Override
  public void periodic() {
    //resetEncoder();
     double realPosition = hoodMotor.getPosition().getValueAsDouble();
     //DogLog.log("Hood/Position (deg)", ((position/Constants.Hood.GEAR_RATIO)*360));
     //DogLog.log("Hood/AbsEnc (deg)", getAbsDeg()); 

    SmartDashboard.putNumber("Hood/Hood Position (deg)", (realPosition/Constants.Hood.GEAR_RATIO)*360);
     Logger.recordOutput("Hood/Hood Position (deg)", (realPosition/Constants.Hood.GEAR_RATIO)*360);
    // DogLog.log("Hood/target", revsToMove);
    // DogLog.log("Hood/at Target?", isReached());
    // DogLog.log("Hood/Rotor Rotations", position);
    
    if (Constants.Hood.verboseLogging) {
      // DogLog.log("Hood/stator current", hoodMotor.getStatorCurrent().getValueAsDouble());
    }

    if (Constants.currentMode != Constants.Mode.REPLAY) {

        inputs.motorPosition =
            hoodMotor.getPosition().getValueAsDouble();

        inputs.absolutePosition =
            absEncoder.getAbsolutePosition().getValueAsDouble();

        inputs.motorVelocity =
            hoodMotor.getVelocity().getValueAsDouble();

        inputs.motorVoltage =
            hoodMotor.getMotorVoltage().getValueAsDouble();
    }

    Logger.processInputs("Hood", inputs);

    double position = inputs.motorPosition;

    double angleDegrees =
        (position / Constants.Hood.GEAR_RATIO) * 360.0;

    SmartDashboard.putNumber("Hood/Hood Position (deg)", angleDegrees);

    Logger.recordOutput("Hood/Hood Position (deg)", angleDegrees);

    Logger.recordOutput("Hood/Hood Position Double Replay Test (deg)", angleDegrees * 2.0);
  }
  public void configDashboard(ShuffleboardTab tab){
    tab.addNumber("Hood Position",() -> (hoodMotor.getRotorPosition().getValueAsDouble())/Constants.Hood.GEAR_RATIO*360).withWidget(BuiltInWidgets.kTextView).withPosition(4,1).withSize(1,1);
  }
  
}
