// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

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

  public static class CanIds  {
    public static final int kTestMotor_ID = 9;
    public static final int kIntake_ID = 10; // TODO: replace with the real CAN ID
  }
  
  public static class VisionID {
    public static final String CCD_ID= "limelight";
  }
  public static class VisionConstants {
    public static final float kP = 1;
    public static final float kI = 0;
    public static final float kD = 0;
    public static final float MaxAngSpeed = 5;
    public static final float tx = 2;
  }

  // Elevator
  public static class ElevatorConstants {
    public static final int LeftMotor_ID = 43;
    public static final int RightMotor_ID = 44;

    public static final double kTop = 6;
    public static final double kMid = 4; 
    public static final double kDow = 0.5; 

    public static final double kp = 45;
    public static final double ki = 0;
    public static final double kd = 0.05;
    public static final double ks = 0.2;
    public static final double kv = 1.5;
    public static final double ka = 0;
    public static final double kg = 4;
        
    // public static final double kp1 = 1;
    // public static final double ki1 = 0;
    // public static final double kd1 = 0;
    // public static final double ks1 = 0;
    // public static final double kv1 = 0;
    // public static final double ka1 = 0;
    // public static final double kg1 = 0;

    public static final double kvelocity = 2;
    public static final double kacc = 30;
    public static final double kJerk = 100;
  }

  public static class TestMotorConstants {
    public static final double kStatorCurrentLimit = 100; // Amps
    public static final double kSensorToMechanismRatio = 1;

    public static final double kS = 0.25;
    public static final double kV = 0.12;
    public static final double kA = 0.01;
    public static final double kP = 10;
    public static final double kI = 0;
    public static final double kD = 0.1;

    public static final double kCruiseVelocity = 1; // rotations per second
    public static final double kAcceleration = 10; // rotations per second^2
    public static final double kJerk = 100; // rotations per second^3
    public static final double kExpo_kV = 0.12 * kSensorToMechanismRatio;
    public static final double kExpo_kA = 0.10 * kSensorToMechanismRatio;

    public static final double kMaxDegrees = 720;
    public static final double kMinDegrees = -720;
  }

  public static class IntakeConstants {
    public static final double kStatorCurrentLimit = 40; // Amps
  }

  public static class FieldConstants {
    // Blue alliance perspective; auto-flipped for Red via AutoBuilder.pathfindToPoseFlipped
    // TODO: replace with the real home coordinates (meters/degrees)
    public static final Pose2d kHomePose = new Pose2d(1.5, 4.0, Rotation2d.fromDegrees(0));
  }

}
