package frc.robot.subsystems.wrist;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.lib.io.MotorIOPhoenix6.ClosedLoopOutput;
import frc.robot.lib.io.MotorIOPhoenix6.GravityMode;
import frc.robot.lib.io.MotorIOPhoenix6.MotorIOPhoenix6Config;
import frc.robot.lib.io.MotorIOPhoenix6.NeutralMode;
import frc.robot.lib.io.MotorIOSim.MotorIOSimConfig;

/** 末端手腕（Wrist）硬件 CAN ID、齿比、闭环增益与初测安全 Motion Magic 配置。 */
public final class WristConstants {
  public static final String CAN_BUS = "rio";

  public static final int WRIST_ID = 51;

  public static final double ROTOR_TO_MECHANISM_RATIO =
      (50.0 / 9.0) * (38.0 / 12.0) * (38.0 / 12.0);

  public static final double ANGLE_TOLERANCE_DEG = 4.0;

  /** 手腕超时卡阻判定阈值（高电流低速时立即停机撤销闭环请求）。 */
  public static final double STALL_CURRENT_THRESHOLD_AMPS = 25.0;
  public static final double STALL_MAX_VELOCITY_ROT_PER_SEC = 0.02;

  // 第一档 1/2 比赛速度 Motion Magic 参数（初测值：0.5 / 1.0；原比赛满速：1.3 rot/s, 2.6 rot/s^2）
  public static final double MOTION_MAGIC_CRUISE_VEL_ROT_PER_SEC = 0.75;
  public static final double MOTION_MAGIC_ACCEL_ROT_PER_SEC_SQ = 1.5;
  public static final double MOTION_MAGIC_JERK_ROT_PER_SEC_CUBED = 12.0;

  public static final MotorIOPhoenix6Config WRIST_CONFIG =
      new MotorIOPhoenix6Config(WRIST_ID, CAN_BUS)
          .withRotorToMechanismRatio(ROTOR_TO_MECHANISM_RATIO)
          .withInverted(true)
          .withNeutralMode(NeutralMode.BRAKE)
          .withCurrentLimits(30.0, 60.0)
          // Slot0: (kP, kI, kD, kS, kV, kA, kG) —— TorqueCurrentFOC 单位为安培
          .withSlot0(250.0, 0.0, 40.0, 0.0, 0.0, 0.0, 0.0)
          .withClosedLoopOutput(ClosedLoopOutput.TORQUE_CURRENT_FOC)
          .withPeakTorqueLimit(200.0, -200.0)
          .withGravityMode(GravityMode.ARM_COSINE)
          .withMotionMagic(
              MOTION_MAGIC_CRUISE_VEL_ROT_PER_SEC,
              MOTION_MAGIC_ACCEL_ROT_PER_SEC_SQ,
              MOTION_MAGIC_JERK_ROT_PER_SEC_CUBED);

  public static final MotorIOSimConfig WRIST_SIM_CONFIG =
      new MotorIOSimConfig()
          .withGearbox(DCMotor.getKrakenX60Foc(1))
          .withGearing(ROTOR_TO_MECHANISM_RATIO)
          .withMomentOfInertia(0.01)
          .withVelocityGains(16.0, 0.0)
          .withPositionGains(16.0, 0.0);

  private WristConstants() {}
}
