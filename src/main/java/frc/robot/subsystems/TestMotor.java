// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

public class TestMotor extends SubsystemBase {
  private final TalonFX m_fx = new TalonFX(Constants.CanIds.kTestMotor_ID);
  private final MotionMagicExpoVoltage m_mmReq = new MotionMagicExpoVoltage(0);
  private double RRR = 0;

  private final TalonFXConfiguration cfg = new TalonFXConfiguration()
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withStatorCurrentLimit(Amps.of(Constants.TestMotorConstants.kStatorCurrentLimit))
              .withStatorCurrentLimitEnable(true)
      )
      .withFeedback(
          new FeedbackConfigs()
              .withSensorToMechanismRatio(Constants.TestMotorConstants.kSensorToMechanismRatio)
      )
      .withSlot0(
          new Slot0Configs()
              .withKS(Constants.TestMotorConstants.kS) // Add kS V output to overcome static friction
              .withKV(Constants.TestMotorConstants.kV) // A velocity target of 1 rps results in kV V output
              .withKA(Constants.TestMotorConstants.kA) // An acceleration of 1 rps/s requires kA V output
              .withKP(Constants.TestMotorConstants.kP) // A position error of 0.2 rotations results in kP*0.2 V output
              .withKI(Constants.TestMotorConstants.kI) // No output for integrated error
              .withKD(Constants.TestMotorConstants.kD) // A velocity error of 1 rps results in kD V output
      )
      .withMotionMagic(
          new MotionMagicConfigs()
              .withMotionMagicCruiseVelocity(RotationsPerSecond.of(Constants.TestMotorConstants.kCruiseVelocity))
              .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(Constants.TestMotorConstants.kAcceleration))
              .withMotionMagicJerk(RotationsPerSecondPerSecond.per(Second).of(Constants.TestMotorConstants.kJerk))
              .withMotionMagicExpo_kV(Volts.per(Rotations.per(Second)).ofNative(Constants.TestMotorConstants.kExpo_kV))
              .withMotionMagicExpo_kA(Volts.per(Rotations.per(Second).per(Second)).ofNative(Constants.TestMotorConstants.kExpo_kA))
      )
      .withSoftwareLimitSwitch(
          new SoftwareLimitSwitchConfigs()
              .withForwardSoftLimitEnable(true)
              .withForwardSoftLimitThreshold(Degrees.of(Constants.TestMotorConstants.kMaxDegrees))
              .withReverseSoftLimitEnable(true)
              .withReverseSoftLimitThreshold(Degrees.of(Constants.TestMotorConstants.kMinDegrees))
      );

  // ----------------------------------------------------------------------------------------------------
  /** Creates a new ExampleSubsystem. */
  public TestMotor() {
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5; ++i) {
      status = m_fx.getConfigurator().apply(cfg);
      if (status.isOK()) break;
    }
    if (!status.isOK()) {
      System.out.println("Could not configure device. Error: " + status.toString());
    }
  }

  // ----------------------------------------------------------------------------------------------------
  public boolean atTarget() {
    return Math.abs(m_fx.getPosition().getValueAsDouble() * 360 - RRR) < 2; // 2 degree tolerance
  }

  public Command goAngle(double DD){
    return Commands.runOnce(() -> RRR = DD, this)
        .andThen(Commands.waitUntil(this::atTarget));
  }

  public Command addAngle(double DD){
    return Commands.runOnce(() -> RRR = RRR + DD, this);
  }

  // ----------------------------------------------------------------------------------------------------
  /**
   * Example command factory method.
   *
   * @return a command
   */
  public Command exampleMethodCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          /* one-time action goes here */
        });
  }

  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    if (RRR > Constants.TestMotorConstants.kMaxDegrees) RRR = Constants.TestMotorConstants.kMaxDegrees;
    if (RRR < Constants.TestMotorConstants.kMinDegrees) RRR = Constants.TestMotorConstants.kMinDegrees;
    m_fx.setControl(m_mmReq.withPosition(Degrees.of(RRR)).withSlot(0));
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
