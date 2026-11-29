package frc.robot.subsystems;
import org.littletonrobotics.junction.Logger;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.driverConstants;

public class ArmSubsystem extends SubsystemBase{

    private static final double degPerRotation = 360.0/driverConstants.kgearRatio;

    private final SparkMax armMotor = new SparkMax(ArmConstants.karmMotorCanId,MotorType.kBrushless);
    private final RelativeEncoder armEncoder = armMotor.getEncoder();
    private final PIDController armPid = new PIDController(0.02, 0.0, 0.0);

    private double targetAngleDeg = ArmConstants.kminAngleDeg;   

    
    public ArmSubsystem(){
        SparkMaxConfig config = new SparkMaxConfig();
        config.smartCurrentLimit(40);
        config.encoder.positionConversionFactor(degPerRotation);
        config.inverted(false);
        

        armMotor.configure(config,ResetMode.kResetSafeParameters,PersistMode.kPersistParameters);

        armEncoder.setPosition(ArmConstants.kminAngleDeg);
    }

    public void resetToZero(){
        armEncoder.setPosition(0);
        targetAngleDeg = ArmConstants.kminAngleDeg;
    }

    public double getangleDeg(){
        return armEncoder.getPosition();
    }

    public double gettargetAngleDeg(){
        return targetAngleDeg;
    }

    public void settargetAngleDeg(double angleDeg){
        targetAngleDeg = MathUtil.clamp(angleDeg, ArmConstants.kminAngleDeg, ArmConstants.kmaxAngleDeg);
    }
    
    @Override
    public void periodic(){
        double currentAngleDeg = getangleDeg();
        double output = armPid.calculate(currentAngleDeg,targetAngleDeg);
        double safeOutput =MathUtil.clamp(output,-0.35,0.35);
        armMotor.set(safeOutput);
        
        Logger.recordOutput(("Arm/AngleDeg"), currentAngleDeg);
        Logger.recordOutput(("Arm/TargetAngleDeg"), targetAngleDeg);
        Logger.recordOutput(("Arm/Output"), safeOutput);
    }
}
