package frc.robot.subsystems.extension;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.lib.io.MotorIOPhoenix6.ClosedLoopOutput;
import frc.robot.lib.io.MotorIOPhoenix6.GravityMode;
import frc.robot.lib.io.MotorIOPhoenix6.MotorIOPhoenix6Config;
import frc.robot.lib.io.MotorIOPhoenix6.NeutralMode;
import frc.robot.lib.io.MotorIOSim.MotorIOSimConfig;

/** 伸缩臂（Extension）硬件 CAN ID、级联换算、闭环增益与初测安全 Motion Magic 配置。 */
public final class ExtensionConstants {
  public static final String CAN_BUS = "rio";

  // 主电机 23 + 两颗同向从电机 24/25
  public static final int EXTENSION1_ID = 23;
  public static final int EXTENSION2_ID = 24;
  public static final int EXTENSION3_ID = 25;

  public static final double ROTOR_TO_MECHANISM_RATIO =
      (32.0 / 16.0) * (40.0 / 26.0) * (50.0 / 20.0) * (62.0 / 76.0);

  public static final double K_DRUM_DIAMETER_METERS = 0.032549;
  public static final double K_CASCADE_COEFFICIENT = 2.0;

  public static final double ROTATIONS_PER_METER =
      1.0 / K_CASCADE_COEFFICIENT / (Math.PI * K_DRUM_DIAMETER_METERS);

  public static final double POSITION_TOLERANCE_METERS = 0.03;

  /** 低于该伸出长度即认为伸缩臂已安全收回，可放心翻转 Pivot（留出零点微偏余量，远低于 L2 0.25m）。 */
  public static final double SAFE_RETRACTED_THRESHOLD_METERS = 0.12;

  /**
   * 缩臂阶段超时后仍允许翻转 Pivot 的最大零点微偏上限（米）。
   * 超过该长度说明伸缩臂真实伸出卡阻或断连，超时后必须停机报故障，绝不带长臂强掰 Pivot。
   */
  public static final double TIMEOUT_SAFE_PIVOT_MAX_METERS = 0.20;

  /**
   * 低位缩回 Brake 保持的滞回角度区间（度）：
   * Pivot 低于进入角（15°）且已安全缩回时改用 Brake 锁刹，避免固定 +7.8A 重力前馈把水平伸缩臂顶出；
   * 抬过退出角（20°，与离地安全角一致）后再恢复闭环锁零，避免边界来回抽搐。
   */
  public static final double LOW_PIVOT_HOLD_STOP_ENTER_DEG = 15.0;

  public static final double LOW_PIVOT_HOLD_STOP_EXIT_DEG = 20.0;

  /** 吸球轻压回拉（Extension.in）的电压与堵转停机阈值（Kraken X60 在 -0.18V 堵转电流约 4.5~6A）。 */
  public static final double INTAKE_HOLD_IN_VOLTS = -0.18;

  public static final double INTAKE_HOLD_STALL_CURRENT_AMPS = 4.0;

  // 第一档 1/2 比赛速度 Motion Magic 参数（初测值：0.7 / 2.0；原比赛满速：2.0 m/s, 7.0 m/s^2）
  public static final double MOTION_MAGIC_CRUISE_VEL_MPS = 1.05;
  public static final double MOTION_MAGIC_ACCEL_MPS_SQ = 3.2;
  public static final double MOTION_MAGIC_JERK_MPS_CUBED = 24.0;

  public static final MotorIOPhoenix6Config EXTENSION_CONFIG =
      new MotorIOPhoenix6Config(EXTENSION1_ID, CAN_BUS)
          .withRotorToMechanismRatio(ROTOR_TO_MECHANISM_RATIO)
          .withInverted(true)
          .withNeutralMode(NeutralMode.BRAKE)
          .withGravityMode(GravityMode.ELEVATOR_STATIC)
          .withCurrentLimits(30.0, 60.0)
          // Slot0: (kP, kI, kD, kS, kV, kA, kG) —— TorqueCurrentFOC 单位为安培
          .withSlot0(9.0, 0.0, 2.6, 0.1, 0.0, 0.0, 7.8)
          .withMotionMagic(
              MOTION_MAGIC_CRUISE_VEL_MPS * ROTATIONS_PER_METER,
              MOTION_MAGIC_ACCEL_MPS_SQ * ROTATIONS_PER_METER,
              MOTION_MAGIC_JERK_MPS_CUBED * ROTATIONS_PER_METER)
          .withClosedLoopOutput(ClosedLoopOutput.TORQUE_CURRENT_FOC)
          .withPeakTorqueLimit(200.0, -200.0)
          .withFollower(EXTENSION2_ID, false)
          .withFollower(EXTENSION3_ID, false);

  public static final MotorIOSimConfig EXTENSION_SIM_CONFIG =
      new MotorIOSimConfig()
          .withGearbox(DCMotor.getKrakenX60Foc(3))
          .withGearing(ROTOR_TO_MECHANISM_RATIO)
          .withMomentOfInertia(0.01)
          .withVelocityGains(16.0, 0.0)
          .withPositionGains(16.0, 0.0);

  private ExtensionConstants() {}
}
