// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class BlinkinLights extends SubsystemBase {
  /** Creates a new BlinkinLights. */
  private Spark blinkin;
  private int currentPattern;
  private double[] availablePatterns = {Constants.LightConstants.LIGHTCHASEPTTRN, Constants.LightConstants.STROBEPTTRN, Constants.LightConstants.LARSONPTTRN};

  public BlinkinLights(int motorId) {
    blinkin = new Spark(motorId);
    setPattern(0.89);
    System.out.println("print");
  }

  public void setPattern(double sparkValue) {
    blinkin.set(sparkValue);
    System.out.println("print");
  }

  public Command setPatternCommand() {
    currentPattern += 1;
    if (currentPattern > availablePatterns.length - 1) currentPattern = 0;
    return Commands.runOnce(() -> setPattern(0.89));
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
