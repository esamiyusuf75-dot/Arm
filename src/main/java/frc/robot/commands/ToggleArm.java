
package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.ArmConstants;
import frc.robot.subsystems.ArmSubsystem;



public class ToggleArm extends Command {
  private final ArmSubsystem armSubsystem;

  public ToggleArm(ArmSubsystem armSubsystem) {
    this.armSubsystem = armSubsystem;
    addRequirements(armSubsystem);
  }

  @Override
  public void initialize(){
    double currentTarget = armSubsystem.gettargetAngleDeg();

    if(currentTarget>=ArmConstants.kmaxAngleDeg){
      armSubsystem.settargetAngleDeg(ArmConstants.kminAngleDeg);
    }else{
      armSubsystem.settargetAngleDeg(ArmConstants.kmaxAngleDeg);
    }
  }
  
  @Override
  public boolean isFinished(){
    return true;
  }
}
