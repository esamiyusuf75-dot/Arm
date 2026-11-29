// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.driverConstants;
import frc.robot.commands.ToggleArm;
import frc.robot.subsystems.ArcadeDriveSubsystem;

import frc.robot.subsystems.ArmSubsystem;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  public final ArcadeDriveSubsystem arcadeDriveSubsystem = new ArcadeDriveSubsystem();
  public final ArmSubsystem armSubsystem = new ArmSubsystem();
  public final XboxController controller = new XboxController(driverConstants.kcontrollerCanId);

  public RobotContainer() {
    configureBindings(); 
  }
    
  private void configureBindings() {
    arcadeDriveSubsystem.setDefaultCommand(
        new RunCommand(
            () -> arcadeDriveSubsystem.arcadeDrive(
                -controller.getLeftY(),
                -controller.getRightX()
            ),
            arcadeDriveSubsystem
        )
    );
    new JoystickButton(controller, XboxController.Button.kA.value)
    .onTrue(new ToggleArm(armSubsystem));

  }


}
