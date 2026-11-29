package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Elevator extends SubsystemBase {
  private final TalonFX m_left = new TalonFX(Constants.ElevatorConstants.LeftMotor_ID);
  private final TalonFX m_right = new TalonFX(Constants.ElevatorConstants.RightMotor_ID);

  private final MotionMagicVoltage m_mmReq = new MotionMagicVoltage(0);
  private double m_targetRotations = 0;

  private final TalonFXConfiguration cfg = new TalonFXConfiguration()
      .withMotorOutput(
          new MotorOutputConfigs()
              .withNeutralMode(NeutralModeValue.Brake)
      )
      .withCurrentLimits(
          new CurrentLimitsConfigs()
              .withStatorCurrentLimit(Amps.of(80)) // TODO: adjust for actual motor
              .withStatorCurrentLimitEnable(true)
      )
      .withSlot0(
          new Slot0Configs()
              .withKP(Constants.ElevatorConstants.kp)
              .withKI(Constants.ElevatorConstants.ki)
              .withKD(Constants.ElevatorConstants.kd)
              .withKS(Constants.ElevatorConstants.ks)
              .withKV(Constants.ElevatorConstants.kv)
              .withKA(Constants.ElevatorConstants.ka)
              .withKG(Constants.ElevatorConstants.kg)
              .withGravityType(GravityTypeValue.Elevator_Static) // Vertical elevator, so Elevator_Static instead of Arm_Cosine
      )
      .withMotionMagic(
          new MotionMagicConfigs()
              .withMotionMagicCruiseVelocity(RotationsPerSecond.of(Constants.ElevatorConstants.kvelocity))
              .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(Constants.ElevatorConstants.kacc))
              .withMotionMagicJerk(RotationsPerSecondPerSecond.per(Second).of(Constants.ElevatorConstants.kJerk))
      )
      .withSoftwareLimitSwitch(
          new SoftwareLimitSwitchConfigs()
              .withForwardSoftLimitEnable(false) // TODO: enable and set threshold once real limits are known
              .withReverseSoftLimitEnable(false)
      );

  public Elevator() {
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5; ++i) {
      status = m_left.getConfigurator().apply(cfg);
      if (status.isOK()) break;
    }
    if (!status.isOK()) {
      System.out.println("Could not configure left elevator motor. Error: " + status.toString());
    }

    status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5; ++i) {
      status = m_right.getConfigurator().apply(cfg);
      if (status.isOK()) break;
    }
    if (!status.isOK()) {
      System.out.println("Could not configure right elevator motor. Error: " + status.toString());
    }

    // Right motor follows the left motor; they're mounted mirrored, so direction is opposed
    m_right.setControl(new Follower(Constants.ElevatorConstants.LeftMotor_ID, MotorAlignmentValue.Opposed));
  }

  // ----------------------------------------------------------------------------------------------------
  public boolean atTarget() {
    return Math.abs(m_left.getPosition().getValueAsDouble() - m_targetRotations) < 0.1; // TODO: tune tolerance for actual precision
  }

  public Command goTo(double rotations) {
    return Commands.runOnce(() -> m_targetRotations = rotations, this)
        .andThen(Commands.waitUntil(this::atTarget));
  }

  public Command top() { return goTo(Constants.ElevatorConstants.kTop); }
  public Command mid() { return goTo(Constants.ElevatorConstants.kMid); }
  public Command down() { return goTo(Constants.ElevatorConstants.kDow); }

  @Override
  public void periodic() {
    m_left.setControl(m_mmReq.withPosition(Rotations.of(m_targetRotations)).withSlot(0));
  }
}
