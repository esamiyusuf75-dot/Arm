package frc.robot.subsystems;

import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.driverConstants;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.XboxController;

public class ArcadeDriveSubsystem extends SubsystemBase{
  private final AHRS navX = new AHRS(NavXComType.kMXP_SPI);

  private final SparkMax leftMotor = new SparkMax(driverConstants.kleftMotorCanId,MotorType.kBrushless);
  private final SparkMax rightMotor = new SparkMax(driverConstants.krightMotorCanId,MotorType.kBrushless);
  
  private final DifferentialDrive drive = new DifferentialDrive(leftMotor,rightMotor);

  private final SparkMaxSim leftMotorSim = new SparkMaxSim(leftMotor,DCMotor.getNEO(1));
  private final SparkMaxSim rightMotorSim = new SparkMaxSim(rightMotor,DCMotor.getNEO(1));

  private final DifferentialDrivetrainSim simDifferentalDriveTrain = DifferentialDrivetrainSim.createKitbotSim
  (DifferentialDrivetrainSim.KitbotMotor.kSingleNEOPerSide,
  DifferentialDrivetrainSim.KitbotGearing.k10p71,
  DifferentialDrivetrainSim.KitbotWheelSize.kSixInch,
  null);

  private DifferentialDriveOdometry odometry;
  
  private double kGearRatio = 10.71;
  private double kWheelDiameterMeters = Units.inchesToMeters(6.0);
  private double conversationFactor = (Math.PI*kWheelDiameterMeters)/kGearRatio;
  
  private final XboxController controller = new XboxController(2);

  private final SendableChooser<Pose2d> autoposeChooser = new SendableChooser<Pose2d>();

  public ArcadeDriveSubsystem(){
    
    autoposeChooser.setDefaultOption("center",(new Pose2d(3.5,4.0,Rotation2d.fromDegrees(0.0))));
    autoposeChooser.addOption("left",(new Pose2d(3.5,5.1,Rotation2d.fromDegrees(0.0))));
    autoposeChooser.addOption("right",(new Pose2d(3.5,2.9,Rotation2d.fromDegrees(0.0))));
    SmartDashboard.putData("autoposeChooser",autoposeChooser);
    
    SparkMaxConfig rightConfig = new SparkMaxConfig();
    SparkMaxConfig leftConfig = new SparkMaxConfig();
    
    rightConfig.inverted(true);
    leftConfig.inverted(false);

    leftConfig.encoder.positionConversionFactor(conversationFactor);
    leftConfig.encoder.velocityConversionFactor(conversationFactor/60);
    leftConfig.idleMode(IdleMode.kBrake);

    rightConfig.encoder.positionConversionFactor(conversationFactor);
    rightConfig.encoder.velocityConversionFactor(conversationFactor/60);
    rightConfig.idleMode(IdleMode.kBrake);

    rightMotor.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    leftMotor.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    odometry = new DifferentialDriveOdometry(getRotation2d(),leftMotorDistance(),rightMotorDistance());
  }
  
  public void arcadeDrive(double xSpeed ,double ySpeed){
    drive.arcadeDrive(-controller.getLeftY(),-controller.getRightX());
  }

  public Rotation2d getRotation2d(){
    return navX.getRotation2d();
  }

  public double leftMotorDistance(){
    return leftMotor.getEncoder().getPosition();
  }
  
  public double rightMotorDistance(){
    return rightMotor.getEncoder().getPosition();
  }

  public double rightMotorVelocity(){
    return rightMotor.getEncoder().getVelocity();
  }

  public double leftMotorVelocity(){
    return leftMotor.getEncoder().getVelocity();
  }

  @Override
  public void periodic(){
    odometry.update(getRotation2d(),leftMotorDistance(),rightMotorDistance());
    
    SmartDashboard.putNumber("leftMotor position",leftMotorDistance());
    SmartDashboard.putNumber("leftMotor velocity",leftMotorVelocity());

    SmartDashboard.putNumber("rightMotor position",rightMotorDistance());
    SmartDashboard.putNumber("rightMotor velocity",rightMotorVelocity());
  }
  @Override
  public void simulationPeriodic(){
    //buranın mantığı anlamadım
  }
}