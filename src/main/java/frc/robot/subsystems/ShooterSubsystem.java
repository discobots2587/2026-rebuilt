package frc.robot.subsystems;

//library imports
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants;
import frc.robot.Constants.ShooterSubsystemConstants;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class ShooterSubsystem extends SubsystemBase{

    private final SparkMax shooterMotor = new SparkMax(ShooterSubsystemConstants.kFlywheelMotorCanId, SparkMax.MotorType.kBrushless);
    private RelativeEncoder shooterEncoder = shooterMotor.getEncoder();
    private SparkClosedLoopController shooterController = shooterMotor.getClosedLoopController();

    private final SparkMax shooterFollowerMotor = new SparkMax(ShooterSubsystemConstants.kFlywheelFollowerMotorCanId, SparkMax.MotorType.kBrushless);
    private RelativeEncoder shooterFollowerEncoder = shooterFollowerMotor.getEncoder();
    private SparkClosedLoopController shooterFollwerController = shooterFollowerMotor.getClosedLoopController();

    private final SparkMax feederMotor = new SparkMax(ShooterSubsystemConstants.kFeederMotorCanId, SparkMax.MotorType.kBrushless);
    private RelativeEncoder feederEncoder = feederMotor.getEncoder();
    private SparkClosedLoopController feederController = feederMotor.getClosedLoopController();

    public ShooterSubsystem(){
        shooterMotor.configure(Configs.ShooterSubsystem.flywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        shooterFollowerMotor.configure(Configs.ShooterSubsystem.flywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        feederMotor.configure(Configs.ShooterSubsystem.feederConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        shooterEncoder.setPosition(0);
        shooterFollowerEncoder.setPosition(0);
        feederEncoder.setPosition(0);
    }
    public void setFlywheelVelocity(double v){
        shooterController.setSetpoint(v, ControlType.kVelocity);
    }
    public void setFeederVelocity(double v){
        feederController.setSetpoint(v, ControlType.kVelocity);
    }

    public Command shoot(){
        return this.startEnd(() -> {
            this.setFeederVelocity(Constants.ShooterSubsystemConstants.FeederSetpoints.kFeed);
            this.setFlywheelVelocity(Constants.ShooterSubsystemConstants.FlywheelSetpoints.kShoot);
        },() -> { this.setFeederVelocity(0);
        this.setFlywheelVelocity(0); });
    }
    @Override
    public void periodic() {
       SmartDashboard.putNumber("Shooter | velocity", shooterEncoder.getVelocity());
       SmartDashboard.putNumber("Shoooter | voltage", shooterMotor.getBusVoltage());
       SmartDashboard.putNumber("Shooter | applied output", shooterMotor.getAppliedOutput());
       SmartDashboard.putNumber("Shooter | output current", shooterMotor.getOutputCurrent());

       SmartDashboard.putNumber("ShooterFollower | velocity", shooterFollowerEncoder.getVelocity());
       SmartDashboard.putNumber("ShooterFollower | voltage", shooterFollowerMotor.getBusVoltage());
       SmartDashboard.putNumber("ShooterFollower | applied output", shooterFollowerMotor.getAppliedOutput());
       SmartDashboard.putNumber("ShooterFollower | output current", shooterFollowerMotor.getOutputCurrent());

       SmartDashboard.putNumber("Feeder | velocity", feederEncoder.getVelocity());
       SmartDashboard.putNumber("Feeder | voltage", feederMotor.getBusVoltage());
       SmartDashboard.putNumber("Feeder | applied output", feederMotor.getAppliedOutput());
       SmartDashboard.putNumber("Feeder | output current", feederMotor.getOutputCurrent());

    }
}