// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static final class VisionConstants {
    //fill mount measurements
    public record CameraConfig(String name, Transform3d robotToCamera) {}

    public static final CameraConfig[] kCameras = {
      camera("FrontLeft", 0.30, 0.30, 45),
      camera("FrontRight", 0.30, -0.30, -45),
      camera("RearLeft", -0.30, 0.30, 135),
      camera("RearRight", -0.30, -0.30, -135)
    };

    private static CameraConfig camera(String name, double x, double y, double yawDegrees) {
      return new CameraConfig(name, new Transform3d(
          new Translation3d(x, y, 0.45),
          new Rotation3d(0, 0, Math.toRadians(yawDegrees))));
    }

    private VisionConstants() {}
  }

  public static final class LocalizationConstants {
    //fill in actual module locations
    public static final SwerveDriveKinematics kKinematics = new SwerveDriveKinematics(
        new Translation2d(0.30, 0.30), new Translation2d(0.30, -0.30),
        new Translation2d(-0.30, 0.30), new Translation2d(-0.30, -0.30));
    // initial tuning values
    public static final double kMaxDistanceMeters = 5.0;
    public static final double kMaxAmbiguity = 0.20;
    public static final double kMaxMultiTagReprojectionErrorPixels = 2.0;
    public static final double kMaxVisionSpeedMetersPerSecond = 4.0;
    public static final double kMaxVisionOmegaRadiansPerSecond = 3.0;
    public static final double kMaxHeightMeters = 0.50;
    public static final double kMaxAgeSeconds = 0.50;
    public static final double kValidTimeoutSeconds = 0.50;
    private LocalizationConstants() {}
  }

  public static final class HubAlignmentConstants {
    public static final Translation2d kBlueHub = new Translation2d(4.625, 4.030);
    public static final double kP = 4.0;
    public static final double kMaxOmegaRadiansPerSecond = 2.0;
    public static final double kToleranceRadians = Math.toRadians(2.0);
    public static final double kShooterHeadingOffsetRadians = 0.0;
    public static final double kMinTargetDistanceMeters = 0.10;
    private HubAlignmentConstants() {}
  }

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class Elevator{
    public static final double kP = 3;
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kS = 0.25;
    public static final double kV = 0.12;
    public static final double kA = 0.01;

    public static final int LEFT_MOTOR_IDX = 1;
    public static final int RIGHT_MOTOR_IDX = 3;
    public static final int SENSOR_ID = 4;

    public static final double CRUISE_VELOCITY = 160;//175; //80//50;
    public static final double ACCELERATION = 240;//250; //80 //300//150; //200 //100
    public static final double JERK = 350;//350; //120 //150 //600 //1000 //1600 <---how fast the acceleration is reached
    public static final double FEED_FORWARD = 0;

    public static final double GEAR_RATIO = 7/1;
    public static final double SPROCKET_PITCH_CIRCUMFERENCE = 1.76*Math.PI;

    public static final double ERROR_THRESHOLD = 0.05;


  


  }

  public static class ElevatorPivot{
    public static final int ELEVATOR_PIVOT_ID = 0; //placeholder
    public static final int ABS_ENCODER_ID = 1; //placeholder

    public static final double kP = 3;
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kS = 0.25;
    public static final double kV = 0.12;
    public static final double kA = 0.01;

    public static final double GEAR_RATIO = 7/1;
    public static final double CRUISE_VELOCITY = 100.0;
    public static final double ACCELERATION = 200.0;
    public static final double JERK = 1700.0;

    
    public static final double DEGREES_TO_REVOLUTIONS = 1.0/360.0;

  }
}