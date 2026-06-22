// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.subsystems.AprilTagPhotonCamera.PhotonCameraConstants;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import java.util.Set;
import java.util.stream.Stream;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import static java.util.stream.Collectors.toUnmodifiableSet;


/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */

public final class Constants {

  public static final class DriveConstants {

    // Driving Parameters - Note that these are not the maximum capable speeds of
    // the robot, rather the allowed maximum speeds
    public static final double kMaxSpeedMetersPerSecond = 4.8;
    public static final double kMaxAngularSpeed = 2 * Math.PI; // radians per second

    // Chassis configuration
    public static final double kTrackWidth = Units.inchesToMeters(26.5);
    // Distance between centers of right and left wheels on robot
    public static final double kWheelBase = Units.inchesToMeters(26.5);
    // Distance between front and back wheels on robot
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Angular offsets of the modules relative to the chassis in radians
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    // SPARK MAX CAN IDs
    public static int year = 2026;

    public static int kFrontLeftDrivingCanId = 30;
    public static int kRearLeftDrivingCanId = 40;
    public static int kFrontRightDrivingCanId = 20;
    public static int kRearRightDrivingCanId = 10;

    public static int kFrontLeftTurningCanId = 31;
    public static int kRearLeftTurningCanId = 41;
    public static int kFrontRightTurningCanId = 21;
    public static int kRearRightTurningCanId = 11;

    

    static {
      if (year == 2025) {
        kFrontLeftDrivingCanId = 30;
        kRearLeftDrivingCanId = 40;
        kFrontRightDrivingCanId = 20;
        kRearRightDrivingCanId = 10;

        kFrontLeftTurningCanId = 31;
        kRearLeftTurningCanId = 41;
        kFrontRightTurningCanId = 21;
        kRearRightTurningCanId = 11;
      }
    }

    public static final boolean kGyroReversed = false;
  }

  public static final class ModuleConstants {
    // The MAXSwerve module can be configured with one of three pinion gears: 12T,
    // 13T, or 14T. This changes the drive speed of the module (a pinion gear with
    // more teeth will result in a robot that drives faster).
    public static final int kDrivingMotorPinionTeeth = 14;

    // Calculations required for driving motor conversion factors and feed forward
    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = 0.0762;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 teeth on the wheel's bevel gear, 22 teeth on the first-stage spur gear, 15
    // teeth on the bevel pinion
    public static final double kDrivingMotorReduction = (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    public static final double kDriveWheelFreeSpeedRps = (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters)
        / kDrivingMotorReduction;
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;
    public static final double kDriveDeadband = 0.05;
    public static final double kTriggerButtonThreshold = 0.2;
  }

  public static final class AutoConstants {
    public static final double kMaxSpeedMetersPerSecond = 3;
    public static final double kMaxAccelerationMetersPerSecondSquared = 3;
    public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;

    public static final double kPXController = 1;
    public static final double kPYController = 1;
    public static final double kPThetaController = 1;

    // Constraint for the motion profiled robot angle controller
    public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
        kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
  }

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676;
  }

  //EVERYTHING BELOW IS NON-DT RELATED  
  
  public static final class IntakeConstants {
    public static final int kIntakeMotorCanId = 55; 
    public static final int kIntakeMotorFollowerCanId = 59;
    public static final int kIntakeArmMotorCanId = 51; 
    public static final int kIntakeArmMotorFollowerCanId = 52; 

    public static final class IntakeSetPoints {
      public static final double kIntake = 1; // adjust motor speed later
      public static final double kExtake = -1; // adjust motor speed later
    }

    public static final class IntakeArmSetPoints {
      public static final double kRaise = .15; // adjust motor speed later
      public static final double kLower = -.15; // adjust motor speed later
      public static final double kStallCurrentThreshehold = 20;

      
    }
  }
  public static final class HoodSubsystemConstants{
    public static final int kHoodCanID = 9; // SPARK Flex CAN ID
    public static final double kHoodP = 0.2; //TODO: Redo with new ratio 
    public static final double kHoodI = 0.0;
    public static final double kHoodD = 0.0;


    public static final class HoodMotorSetPoints {
      public static final double kMove = 0.5; //for duty cycle
      public static final double kBackMove = -0.5; //For duty cycle

      /*
      PLEASE READ THIS BEFORE RUNNING THE HOOD
      For the following values, calculate how many rotations are needed based on total ratio or system. 
      The total reduction is 10.5:1 --> Every 10.5 rotations, the HOOD rotates one revolution
      */
      public static final double kUp = -1;
      public static final double kDown = 0;
    }

  }

  public static final class ShooterSubsystemConstants { //shares constants with the Spindexer Subsystem
    public static final int kFeederMotorCanId = 6; // SPARK Flex CAN ID
    public static final int kFlywheelMotorCanId = 5; // SPARK Flex CAN ID (Right)
    public static final int kFlywheelFollowerMotorCanId = 7; // SPARK Flex CAN ID (Left)

    //PIDF for feeder
    public static final double kFeedP = 0.0;
    public static final double kFeedI = 0.0;
    public static final double kFeedD = 0.0;
    public static final double kFeedFF = 0.01;

    //target rpm
    public static final class FeederSetpoints {
      public static final double kFeed = 500.0;
    }


    //PIDF for flywheel
    public static final double kShootP = 0.0;
    public static final double kShootI = 0.0;
    public static final double kShootD = 0.0;
    public static final double kShootFF = 0.1;

    //target rpm
    public static final class FlywheelSetpoints {
     public static double kShoot = 2000.0;
      
    }


    public static final class HubTarget {
      public static final double kTargetX = 0.0; //was 0.024
      public static final double kTargetY = 0; //change to 1.5
      public static final double kTargetYTol = 0.02; //Was 0.005
      public static final double kTargetXTol = 0.02;

      public static final Set<Integer> FIDUCIAL_IDS = Stream.of(25,26, 9,10).collect(toUnmodifiableSet());
    }

    
  }

  public static final class SpindexerSubsystemConstants{
      public static final int kSpindexerMotorCanID = 8;

      public static final double kSpinP = 0.000;
      public static final double kSpinI = 0.0;
      public static final double kSpinD = 0.0;
      public static final double kSpinFF = 0.008;//(1.0 / 5700.0);



      public static final class SpindexerSetPoints{
        public static double kSpinMotor = -200.0;
      }

  } 

  public static final class ClimberSubsystemConstants {
    public static final int kClimberMotorCanId = 60; 

    public static final int kClimberLimitSwitchPort = 0;  // dio port for limit switch

    public static final class ClimberSetPoints {
      public static final double kRaiseHook = 0.4; // was 80%
      public static final double kLowerHook = -0.3; // was 80%
      public static final int kLevel1 = 30;// in inches??
      


      //tune these

      public static final float kMaxExtensionRotations = 50.0f;
      public static final float kMinExtensionRotations = 0.0f;


    }
  }

  public static final class VisionConstants {
    public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(0.5, 0.5, Double.MAX_VALUE);
    public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.1, 0.1, Double.MAX_VALUE);
    public static final Matrix<N3, N1> MULTI_TAG_TELEOP_STD_DEVS = VecBuilder.fill(0.01, 0.01, Double.MAX_VALUE);
    public static final Matrix<N3, N1> SINGLE_TAG_PRECISE_STD_DEVS = VecBuilder.fill(0.05, 0.05, Double.MAX_VALUE);

    public static final PhotonCameraConstants CAMERA_CONSTANTS = new PhotonCameraConstants();
    static {
      CAMERA_CONSTANTS.WIDTH = 1600;
      CAMERA_CONSTANTS.HEIGHT = 1304;
      CAMERA_CONSTANTS.FOV = 95.39;
      CAMERA_CONSTANTS.FPS = 35;
      CAMERA_CONSTANTS.AVG_LATENCY = 30;
      CAMERA_CONSTANTS.STDDEV_LATENCY = 15;
    }
      // Camera names matching the PhotonVision UI
    public static final String[] CAMERA_NAMES = {
      "Front",
      "LSide"
    };

    // Transformations relative to the robot center (Symmetric Front-Left / Front-Right config)
    public static final Transform3d[] ROBOT_TO_CAMS = new Transform3d[] {
        // Front Camera
        new Transform3d(
            new Translation3d(
              Inches.of(2.25).in(Meters),  // X: Front 2.25
              Inches.of(14).in(Meters),  // Y: Left -12.5
              Inches.of(23.5).in(Meters)  // Z: Up
              
            ),
            new Rotation3d(0, 0, 0)
        ),
        // LSide Camera
        new Transform3d(
          new Translation3d(
            Inches.of(2.25).in(Meters),   // X:  Front 3
            Inches.of(-14).in(Meters),  // Y:  Right 15
            Inches.of(23.5).in(Meters)   // Z: Up 18.5
          ),
          new Rotation3d(0, 0, 0) //Math.PI/2
        ),
    };
  }
}
