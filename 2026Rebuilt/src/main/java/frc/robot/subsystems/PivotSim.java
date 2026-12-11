package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import dev.doglog.DogLog;

public final class PivotSim {
  // asked mech for measurements from cad
  private final SingleJointedArmSim pivotSim = new SingleJointedArmSim(
    DCMotor.getKrakenX60(1),
    Constants.Pivot.GEAR_RATIO,
    Constants.Pivot.MOMENT_OF_INERTIA_KG_METERS_SQUARED,
    Constants.Pivot.ARM_LENGTH_METERS,
    Constants.Pivot.MIN_ANGLE_RADIANS,
    Constants.Pivot.MAX_ANGLE_RADIANS,
    true,
    Constants.Pivot.STARTING_ANGLE_RADIANS
  );

  // poses for AdvantageScope
  private final StructArrayPublisher<Pose3d> componentPosesPublisher = NetworkTableInstance.getDefault()
    .getTable("Robot/Pivot")
    .getStructArrayTopic("ComponentPoses", Pose3d.struct)
    .publish();

  private final TalonFXSimState motorSim;
  private final CANcoderSimState encoderSim;

  public PivotSim(TalonFX motor, CANcoder encoder) {
    motorSim = motor.getSimState();
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);

    encoderSim = encoder.getSimState();

    motorSim.Orientation = ChassisReference.CounterClockwise_Positive;
    encoderSim.Orientation = ChassisReference.CounterClockwise_Positive;

    updateSupplyVoltage();
    updateEncoders();
    publishPose();
  }

  public void simulationPeriodic() {
    updateSupplyVoltage();

    pivotSim.setInputVoltage(motorSim.getMotorVoltage());
    pivotSim.update(0.020); // 20 ms

    updateEncoders();
    publishPose();
  }

  private void updateSupplyVoltage() {
    double batteryVoltage = RobotController.getBatteryVoltage();

    motorSim.setSupplyVoltage(batteryVoltage);
    DogLog.log("Pivot Sim/Motor Voltage", motorSim.getMotorVoltage());
    encoderSim.setSupplyVoltage(batteryVoltage);
  }

  private void updateEncoders() {
    double pivotPositionRotations = Units.radiansToRotations(pivotSim.getAngleRads());
    double pivotRPS = Units.radiansToRotations(pivotSim.getVelocityRadPerSec());

    motorSim.setRawRotorPosition(pivotPositionRotations * Constants.Pivot.GEAR_RATIO);
    motorSim.setRotorVelocity(pivotRPS * Constants.Pivot.GEAR_RATIO);

    encoderSim.setRawPosition(pivotPositionRotations - Constants.Pivot.MAGNET_OFFSET);
    encoderSim.setVelocity(pivotRPS);
  }

  // for AdvantageScope
  private void publishPose() {   
    double angle = pivotSim.getAngleRads();
    Rotation3d rotation = new Rotation3d(0.0, angle, 0.0);

    Translation3d pivotTranslation = Constants.Pivot.SHAFT_POSITION.minus(Constants.Pivot.SHAFT_POSITION.rotateBy(rotation));
    Rotation3d pivotRotation = Constants.Pivot.PIVOT_SIM_ROTATION.rotateBy(rotation);
    Pose3d pivotPose = new Pose3d(pivotTranslation, pivotRotation);
    
    componentPosesPublisher.set(new Pose3d[] {pivotPose});
  }
}