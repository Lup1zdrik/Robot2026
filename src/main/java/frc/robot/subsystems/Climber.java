// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Climber extends SubsystemBase {
  private SparkMax masterMotor;
  private SparkMax slaveMotor;
  private RelativeEncoder encoder;
  private static Climber climberInstance;
  public Climber() {
    masterMotor = new SparkMax(11, MotorType.kBrushless);
    slaveMotor = new SparkMax(12, MotorType.kBrushless);

    SparkMaxConfig masterConfig = new SparkMaxConfig();
    masterConfig.inverted(true);
    masterMotor.configure(masterConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    SparkMaxConfig slaveConfig = new SparkMaxConfig();
    slaveConfig.follow(masterMotor, true);
    slaveMotor.configure(slaveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    encoder = masterMotor.getEncoder();
  }
  public void elevate(double speed){
    masterMotor.set(speed);
  }
  public double getPosition(){
    return encoder.getPosition();
  }
  public static Climber getInstance(){
    if (climberInstance == null)
      climberInstance = new Climber();
    return climberInstance;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
