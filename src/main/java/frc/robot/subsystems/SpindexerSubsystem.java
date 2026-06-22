package frc.robot.subsystems;

//library imports
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

//robot imports
import frc.robot.Constants.SpindexerSubsystemConstants;
import frc.robot.Configs;

public class SpindexerSubsystem extends SubsystemBase{
    private final SparkMax spindexerMotor = new SparkMax(SpindexerSubsystemConstants.kSpindexerMotorCanID, SparkMax.MotorType.kBrushless);
    private RelativeEncoder spindexerEncoder = spindexerMotor.getEncoder();
    private  SparkClosedLoopController spindexerController = spindexerMotor.getClosedLoopController();

    public SpindexerSubsystem(){
        spindexerMotor.configure(Configs.SpindexerSubsystem.spindexerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
       
        spindexerEncoder.setPosition(0);
    }

    public void setSpindexerVelocity(double v){
        spindexerController.setSetpoint(v, ControlType.kVelocity);
    }

    public Command spin(){
        return this.startEnd( () -> {
             this.setSpindexerVelocity(SpindexerSubsystemConstants.SpindexerSetPoints.kSpinMotor);
        },
        () -> {
            this.setSpindexerVelocity(0);
    });
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Spindexer | velocity", spindexerEncoder.getVelocity());
        
    SmartDashboard.putNumber("Spindexer | voltage", spindexerMotor.getBusVoltage());
    SmartDashboard.putNumber("Spindexer | applied output", spindexerMotor.getAppliedOutput());
    SmartDashboard.putNumber("Spindexer | output current", spindexerMotor.getOutputCurrent());
    

    }
}


