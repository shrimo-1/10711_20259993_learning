package frc.robot.subsystems.pivot;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.lib.io.MotorIOPhoenix6.ClosedLoopOutput;
import frc.robot.lib.io.MotorIOPhoenix6.GravityMode;
import frc.robot.lib.io.MotorIOPhoenix6.MotorIOPhoenix6Config;
import frc.robot.lib.io.MotorIOPhoenix6.NeutralMode;
import frc.robot.lib.io.MotorIOSim.MotorIOSimConfig;

/** 主臂俯仰（Pivot）硬件 CAN ID、齿比、闭环增益与初测安全 Motion Magic 配置。 */
public final class PivotConstants {
  public static final String CAN_BUS = "rio";

  // 主电机 20 + 两颗同向从电机 21/22
  public static final int PIVOT1_ID = 20;
  public static final int PIVOT2_ID = 21;
  public static final int PIVOT3_ID = 22;

  public static final double ROTOR_TO_MECHANISM_RATIO = 120.83;

  public static final double ANGLE_TOLERANCE_DEG = 3.0;

  // 软件堵转保护阈值（防止低位机械卡点顶满 60A x 3 = 180A 持续烧电机）
  public static final double STALL_CURRENT_THRESHOLD_AMPS = 45.0;
  public static final double STALL_MAX_VELOCITY_ROT_PER_SEC = 0.015;
  public static final double STALL_DURATION_SEC = 0.6;

  // 第一档 1/2 比赛速度 Motion Magic 参数（初测值：0.125 / 0.4；原比赛满速：0.25 rot/s, 1.0 rot/s^2）
  public static final double MOTION_MAGIC_CRUISE_VEL_ROT_PER_SEC = 0.15;
  public static final double MOTION_MAGIC_ACCEL_ROT_PER_SEC_SQ = 0.55;
  public static final double MOTION_MAGIC_JERK_ROT_PER_SEC_CUBED = 4.0;

  public static final MotorIOPhoenix6Config PIVOT_CONFIG =
      new MotorIOPhoenix6Config(PIVOT1_ID, CAN_BUS)
          .withRotorToMechanismRatio(ROTOR_TO_MECHANISM_RATIO)
          .withInverted(true)
          .withNeutralMode(NeutralMode.BRAKE)
          .withCurrentLimits(30.0, 60.0)
          // Slot0: (kP, kI, kD, kS, kV, kA, kG) —— TorqueCurrentFOC 单位为安培
          .withSlot0(330.0, 0.0, 78.0, 0.2, 0.0, 0.0, 11.0)
          .withClosedLoopOutput(ClosedLoopOutput.TORQUE_CURRENT_FOC)
          .withPeakTorqueLimit(200.0, -200.0)
          .withGravityMode(GravityMode.ARM_COSINE)
          .withMotionMagic(
              MOTION_MAGIC_CRUISE_VEL_ROT_PER_SEC,
              MOTION_MAGIC_ACCEL_ROT_PER_SEC_SQ,
              MOTION_MAGIC_JERK_ROT_PER_SEC_CUBED)
          .withFollower(PIVOT2_ID, false)
          .withFollower(PIVOT3_ID, false);

  public static final MotorIOSimConfig PIVOT_SIM_CONFIG =
      new MotorIOSimConfig()
          .withGearbox(DCMotor.getKrakenX60Foc(3))
          .withGearing(ROTOR_TO_MECHANISM_RATIO)
          .withMomentOfInertia(0.01)
          .withVelocityGains(16.0, 0.0)
          .withPositionGains(16.0, 0.0);

  private PivotConstants() {}
}
