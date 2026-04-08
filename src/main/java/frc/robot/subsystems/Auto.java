// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Auto extends SubsystemBase {
  /** Creates a new Auto. */
  CommandSwerveDrivetrain drivetrain;
  public Auto(CommandSwerveDrivetrain mCommandSwerveDrivetrain) {
    drivetrain = mCommandSwerveDrivetrain;

  }
  public String pickAuto(){
    if(drivetrain.getState().Pose.getX() > 4.75){
      return "Left auto";
    }else if(drivetrain.getState().Pose.getX() < 2.5){
      return "Right auto";
    }else{
      return "Middle right";
    }
   
  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
