// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;;

public class Arm extends SubsystemBase {
	/** Creates a new Arm. */
	private final SparkMax ownerMotor;
	private final SparkMax SlaveMotor;
	private final AbsoluteEncoder encoder;
	private final PIDController pidController;
	private boolean constrain;
	private static Arm instance;

	public Arm() {
		// Initialize the Arm motor
		ownerMotor = new SparkMax(ArmConstants.MOTOR_ID2, ArmConstants.MOTOR_TYPE);
		SlaveMotor = new SparkMax(ArmConstants.MOTOR_ID1, ArmConstants.MOTOR_TYPE);
		constrain = true;

		// Configure the owner motor and its absolute encoder. In the new REVLib API
		// all settings are applied through a configuration object.
		SparkMaxConfig ownerConfig = new SparkMaxConfig();
		ownerConfig
			.idleMode(IdleMode.kBrake)
			.smartCurrentLimit(ArmConstants.ARM_CURRENT_LIMIT);
		ownerConfig.absoluteEncoder
			.positionConversionFactor(ArmConstants.CONVERT_RATE)
			.zeroOffset(ArmConstants.ENCODER_OFFSET)
			.inverted(true);
		ownerMotor.configure(ownerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

		// Configure the slave motor to follow the owner motor (inverted).
		SparkMaxConfig slaveConfig = new SparkMaxConfig();
		slaveConfig.follow(ownerMotor, true);
		SlaveMotor.configure(slaveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

		// Initialize the Arm encoder
		encoder = ownerMotor.getAbsoluteEncoder();

		// Initialize the PID controller for Arm pid control
		pidController = new PIDController(ArmConstants.PID_P,ArmConstants.PID_I ,ArmConstants.PID_D);
		pidController.setTolerance(1);
    }
    
    /**
     * the angle that the arm needs to be in in order to shoot to speaker
     * @param distance distance from robot to apriltag
     * @return the angle that the arm needs to be
     */
	public void swtichArmConstrain(){
		this.constrain = !this.constrain;
	}
	public void setSetpoint(double setpoint){
		pidController.setSetpoint(setpoint);
	}

    public static Arm getInstance(){
      if (instance == null)
        instance = new Arm();
      return instance;
    }

    public PIDController getCurrentPidController() {
        return pidController;
    }

    public double getAngleByDistanceSpeaker(double distance){
        distance = distance * 10;
        return -4.28 + 8.27E-3 * distance + 2.53E-5 * Math.pow(distance, 2) - 2.02E-8 * Math.pow(distance, 3) + 6.2E-12 * Math.pow(distance, 4) - 6.0E-16 * Math.pow(distance, 5);
    }

	public void setSpeed(double speed) {
		if(constrain){
			if(!((getPosition() > ArmConstants.MAX_DEGREES && speed > 0 && getPosition() < 350)
				|| ((getPosition() < ArmConstants.MIN_DEGREES || getPosition() > 350) && speed < 0 ))){ //software stop
					if((getPosition() < 30 && speed < 0) || (getPosition() > 70 && speed > 0)){ //Slowmode near edge
						ownerMotor.set(speed * ArmConstants.SLOW_SPEED);
					}
					else{
						ownerMotor.set(speed * ArmConstants.SPEED);
					}	
			}
			else{
				ownerMotor.set(0);
			}
		}
		else{
			ownerMotor.set(speed * ArmConstants.NO_CONSTRAIN_SPEED);
		}
		}

	public void setSpeedByMeasurement(double measurement){
		double output = pidController.calculate(measurement);
		output = output > 0.4 ? 0.4 : output;
		output = output < -0.4 ? -0.4 : output;
		ownerMotor.set(output);
	}

    // Stop the Arm motor by setting the speed to 0
    public void stop() {
        setSpeed(0);
    }

	public boolean atSetpoint(){
		return pidController.atSetpoint();
	}

    // Get the current position of the Arm motor
    public double getPosition() {
        return encoder.getPosition();
    }


	// Get the applied output of the Arm motor
	public double getAppliedOutput() {
		return ownerMotor.getAppliedOutput();
	}
	@Override
	public void periodic() {
	// This method will be called once per scheduler run
	SmartDashboard.putNumber("Arm encoder", encoder.getPosition());
	SmartDashboard.putBoolean("is constrain", constrain);
	}
}

