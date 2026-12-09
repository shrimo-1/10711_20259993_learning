package frc.robot.commands.AlignToCoralCommand;

/** AlignToCoralCommand 与 AutoScoreCoralCommand 共用的几何停靠偏移、PID 增益与安全限速常量。 */
public final class AlignToCoralCommandConstants {
  /** 停靠时车体中心到 AprilTag 所在平面的法向距离（实测理想放球约 0.536m，多留约 2.4cm 防撞余量）。 */
  public static final double FORWARD_OFFSET_METERS = 0.56;

  /** 横向偏移（米，面对 Tag 时向左为正）：居中与左右支杆偏移常量。 */
  public static final double CENTER_LATERAL_OFFSET_METERS = 0.0;

  public static final double LEFT_BRANCH_LATERAL_OFFSET_METERS = 0.164;
  public static final double RIGHT_BRANCH_LATERAL_OFFSET_METERS = -0.164;

  /** 允许锁定目标的合理前向距离范围（米），防止轴向约定不匹配时产生反向或非法目标点。 */
  public static final double MIN_LOCK_FORWARD_METERS = 0.15;

  public static final double MAX_LOCK_FORWARD_METERS = 4.0;

  // 场坐标向量距离 + 航向 PID 增益（配合梯形规划前馈速度）
  public static final double TRANSLATION_KP = 2.2;
  public static final double TRANSLATION_KI = 0.0;
  public static final double TRANSLATION_KD = 0.05;

  public static final double ROTATION_KP = 3.5;
  public static final double ROTATION_KI = 0.0;
  public static final double ROTATION_KD = 0.10;

  // 第一档 1/2 比赛速度对准上限（初测值：1.0 m/s, 1.8 m/s^2, 1.5 rad/s, 3.0 rad/s^2）
  public static final double MAX_LINEAR_SPEED_MPS = 1.5;
  public static final double MAX_LINEAR_ACCEL_MPS_SQ = 2.6;
  public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 2.2;
  public static final double MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ = 4.5;

  // 防斜撞两段平滑退距：车身偏角仍较大时先在更安全的前向退距处转正平行，偏角收敛后再直推贴近
  public static final double APPROACH_STANDOFF_START_ANGLE_DEG = 6.0;
  public static final double APPROACH_STANDOFF_FULL_ANGLE_DEG = 18.0;
  public static final double APPROACH_STAGING_EXTRA_FORWARD_METERS = 0.25;

  // 到位判据与去抖（贴合实车稳态精度，避免因 3cm / 2.5° 过严卡死不吐球）
  public static final double POSITION_TOLERANCE_METERS = 0.04;
  public static final double ANGLE_TOLERANCE_DEGREES = 3.0;
  public static final double AT_TARGET_DEBOUNCE_SECS = 0.08;

  /** 到位锁轮后若被撞偏超过容差的该倍数，自动退回对准重新修偏。 */
  public static final double REENGAGE_TOLERANCE_MULTIPLIER = 2.0;

  /** 距离已锁定目标小于该距离时冻结视觉目标点刷新，防止贴近边缘丢帧/噪声打断到位去抖。 */
  public static final double TARGET_FREEZE_DISTANCE_METERS = 0.35;

  /** 视觉观测有效时间窗口（秒），超过即视为旧帧不再更新目标点，改由融合里程计走完最后一段。 */
  public static final double MAX_OBSERVATION_AGE_SECS = 0.25;

  /**
   * 尚未进入近距离冻结区（> 0.35m）时允许锁定 Tag 连续失联的最长容忍时长（秒）。
   * 超过后认为远处已丢 Tag，全自动接近应立即退出、交还手控并安全收臂，禁止盲冲出料。
   */
  public static final double LOCKED_TAG_LOSS_TIMEOUT_SEC = 0.50;

  /** 持续可见 Tag 时目标位姿指数平滑系数（0~1），兼顾越近越准与抗单帧 PnP 抖动。 */
  public static final double TARGET_SMOOTHING_ALPHA = 0.25;

  private AlignToCoralCommandConstants() {}
}
