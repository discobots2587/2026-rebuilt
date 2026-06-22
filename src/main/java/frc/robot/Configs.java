package frc.robot;

import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.LimitSwitchConfig;
import com.revrobotics.spark.config.LimitSwitchConfig.Type;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.motorcontrol.Spark;
import frc.robot.Constants.ModuleConstants;

public final class Configs {
    public static final class MAXSwerveModule {
        public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
        public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

        static {
            // Use module constants to calculate conversion factors and feed forward gain.
            double drivingFactor = ModuleConstants.kWheelDiameterMeters * Math.PI
                    / ModuleConstants.kDrivingMotorReduction;
            double turningFactor = 2 * Math.PI;
            double nominalVoltage = 12.0;
            double drivingVelocityFeedForward = nominalVoltage / ModuleConstants.kDriveWheelFreeSpeedRps;

            drivingConfig
                    .idleMode(IdleMode.kBrake)
                    .smartCurrentLimit(50);
            drivingConfig.encoder
                    .positionConversionFactor(drivingFactor) // meters
                    .velocityConversionFactor(drivingFactor / 60.0); // meters per second
            drivingConfig.closedLoop
                    .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                    // These are example gains you may need to them for your own robot!
                    .pid(0.04, 0, 0)
                    .outputRange(-1, 1)
                    .feedForward.kV(drivingVelocityFeedForward);

            turningConfig
                    .idleMode(IdleMode.kBrake)
                    .smartCurrentLimit(20);

            turningConfig.absoluteEncoder
                    // Invert the turning encoder, since the output shaft rotates in the opposite
                    // direction of the steering motor in the MAXSwerve Module.
                    .inverted(true)
                    .positionConversionFactor(turningFactor) // radians
                    .velocityConversionFactor(turningFactor / 60.0) // radians per second
                    // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
                    .apply(AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2);

            turningConfig.closedLoop
                    .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                    // These are example gains you may need to them for your own robot!
                    .pid(1, 0, 0)
                    .outputRange(-1, 1)
                    // Enable PID wrap around for the turning motor. This will allow the PID
                    // controller to go through 0 to get to the setpoint i.e. going from 350 degrees
                    // to 10 degrees will go through 0 rather than the other direction which is a
                    // longer route.
                    .positionWrappingEnabled(true)
                    .positionWrappingInputRange(0, turningFactor);
        }
    }
    public static final class IntakeSubsystem {
        public static final SparkMaxConfig intakeMotorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig intakeFollowerMotorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig intakeArmMotorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig intakeArmFollowerMotorConfig = new SparkMaxConfig();

        static {
                intakeMotorConfig.inverted(true).idleMode(IdleMode.kBrake).smartCurrentLimit(20); //change later
                intakeFollowerMotorConfig.apply(intakeMotorConfig).follow(Constants.IntakeConstants.kIntakeMotorCanId, true);
                //intakeFollowerMotorConfig.inverted(false).idleMode(IdleMode.kBrake).smartCurrentLimit(20); //change later
                intakeArmMotorConfig.inverted(false).idleMode(IdleMode.kCoast).smartCurrentLimit(20); //change later
                // intakeArmFollowerMotorConfig.inverted(true).idleMode(IdleMode.kBrake).smartCurrentLimit(20); //change later
                intakeArmFollowerMotorConfig.apply(intakeArmMotorConfig).follow(Constants.IntakeConstants.kIntakeArmMotorCanId, true);



        }
    }
    public static final class ClimberSubsystem {
        public static final SparkMaxConfig climberMotorConfig = new SparkMaxConfig();

        static {
                climberMotorConfig.inverted(false).idleMode(IdleMode.kBrake).smartCurrentLimit(40); //change later

                climberMotorConfig.limitSwitch.reverseLimitSwitchEnabled(true).reverseLimitSwitchType(Type.kNormallyOpen);
                climberMotorConfig.limitSwitch.forwardLimitSwitchEnabled(true).reverseLimitSwitchType(Type.kNormallyOpen);
        }
    }


    public static final class ShooterSubsystem {
        public static final SparkMaxConfig flywheelConfig = new SparkMaxConfig();
        public static final SparkMaxConfig flywheelFollowerConfig = new SparkMaxConfig();
        public static final SparkMaxConfig feederConfig = new SparkMaxConfig();
        public static final SparkMaxConfig hoodConfig = new SparkMaxConfig() ;
    
        static {
          // Configure basic setting of the flywheel motors -- might need to be inverted
          flywheelConfig
            .closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .p(Constants.ShooterSubsystemConstants.kFeedP)
            .i(Constants.ShooterSubsystemConstants.kFeedI)
            .d(Constants.ShooterSubsystemConstants.kFeedD)
            .velocityFF(Constants.ShooterSubsystemConstants.kFeedFF);
            flywheelConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(20);

          // Configure the follower flywheel motor to follow the main flywheel motor
          flywheelFollowerConfig.apply(flywheelConfig).follow(Constants.ShooterSubsystemConstants.kFlywheelMotorCanId, true);

          // Configure basic setting of the feeder motor
          feederConfig
          .closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder)
          .p(Constants.ShooterSubsystemConstants.kFeedP)
          .i(Constants.ShooterSubsystemConstants.kFeedI)
          .d(Constants.ShooterSubsystemConstants.kFeedD)
          .velocityFF(Constants.ShooterSubsystemConstants.kFeedFF);


          hoodConfig
            .closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .p(Constants.HoodSubsystemConstants.kHoodP)
            .i(Constants.HoodSubsystemConstants.kHoodI)
            .d(Constants.HoodSubsystemConstants.kHoodD);
            hoodConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(20);
        }
      }
      
 public static final class SpindexerSubsystem{
        public static final SparkMaxConfig spindexerConfig = new SparkMaxConfig();
        static{
        spindexerConfig
        .closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .p(Constants.SpindexerSubsystemConstants.kSpinP)
        .i(Constants.SpindexerSubsystemConstants.kSpinI)
        .d(Constants.SpindexerSubsystemConstants.kSpinD)
        .velocityFF(Constants.SpindexerSubsystemConstants.kSpinFF);
        spindexerConfig.idleMode(IdleMode.kCoast).smartCurrentLimit(80);
        }
        }
}



