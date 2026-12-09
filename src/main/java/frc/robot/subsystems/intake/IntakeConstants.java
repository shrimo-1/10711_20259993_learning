package frc.robot.subsystems.intake;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.lib.io.MotorIOPhoenix6.ClosedLoopOutput;
import frc.robot.lib.io.MotorIOPhoenix6.MotorIOPhoenix6Config;
import frc.robot.lib.io.MotorIOPhoenix6.NeutralMode;
import frc.robot.lib.io.MotorIOSim.MotorIOSimConfig;

/** 吸取/吐球滚轮（IntakeLeft / IntakeRight / IntakeHorizontal）的 CAN ID 与开环电压配置。 */
public final class IntakeConstants {
  public static final String CAN_BUS = "rio";

  public static final int INTAKE_LEFT_ID = 53;
  public static final int INTAKE_RIGHT_ID = 52;
  public static final int INTAKE_HORIZONTAL_ID = 54;

  /** 沿用原项目配置的齿比；当前滚轮使用开环电压控制。 */
  public static final double ROTOR_TO_MECHANISM_RATIO =
      (50.0 / 9.0) * (38.0 / 12.0) * (38.0 / 12.0);

  // 吐球第一档提速至 ±5.5V（初测 ±4.5V，原比赛 ±7.0V）；吸球保持原车推力避免 Coral 卡半路堵转
  public static final double EJECT_FORWARD_VOLTS = 5.5;
  public static final double EJECT_REVERSE_VOLTS = -5.5;
  public static final double INTAKE_ROLLER_VOLTS = 7.0;
  public static final double INTAKE_HORIZONTAL_VOLTS = 8.0;

  public static final MotorIOPhoenix6Config INTAKE_LEFT_CONFIG =
      new MotorIOPhoenix6Config(INTAKE_LEFT_ID, CAN_BUS)
          .withRotorToMechanismRatio(ROTOR_TO_MECHANISM_RATIO)
          .withInverted(false)
          .withNeutralMode(NeutralMode.BRAKE)
          .withCurrentLimits(30.0, 60.0)
          .withSlot0(10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
          .withClosedLoopOutput(ClosedLoopOutput.TORQUE_CURRENT_FOC)
          .withPeakTorqueLimit(200.0, -200.0)
          .withOpenLoopOnly();

  public static final MotorIOPhoenix6Config INTAKE_RIGHT_CONFIG =
      new MotorIOPhoenix6Config(INTAKE_RIGHT_ID, CAN_BUS)
          .withRotorToMechanismRatio(ROTOR_TO_MECHANISM_RATIO)
          .withInverted(true)
          .withNeutralMode(NeutralMode.BRAKE)
          .withCurrentLimits(30.0, 60.0)
          .withSlot0(10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
          .withClosedLoopOutput(ClosedLoopOutput.TORQUE_CURRENT_FOC)
          .withPeakTorqueLimit(200.0, -200.0)
          .withOpenLoopOnly();

  public static final MotorIOPhoenix6Config INTAKE_HORIZONTAL_CONFIG =
      new MotorIOPhoenix6Config(INTAKE_HORIZONTAL_ID, CAN_BUS)
          .withRotorToMechanismRatio(ROTOR_TO_MECHANISM_RATIO)
          .withInverted(true)
          .withNeutralMode(NeutralMode.BRAKE)
          .withCurrentLimits(30.0, 60.0)
          .withSlot0(10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
          .withClosedLoopOutput(ClosedLoopOutput.TORQUE_CURRENT_FOC)
          .withPeakTorqueLimit(200.0, -200.0)
          .withOpenLoopOnly();

  public static final MotorIOSimConfig INTAKE_SIM_CONFIG =
      new MotorIOSimConfig()
          .withGearbox(DCMotor.getKrakenX60Foc(1))
          .withGearing(ROTOR_TO_MECHANISM_RATIO)
          .withMomentOfInertia(0.01)
          .withVelocityGains(16.0, 0.0)
          .withPositionGains(16.0, 0.0);

  private IntakeConstants() {}
}
