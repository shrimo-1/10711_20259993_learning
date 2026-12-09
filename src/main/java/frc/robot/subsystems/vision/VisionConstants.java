package frc.robot.subsystems.vision;

/** Limelight MegaTag2 全场视觉定位与距离标准差查表常量（配套 2025 Reefscape AndyMark .fmap）。 */
public final class VisionConstants {
  public static final String LIMELIGHT_NAME = "limelight";

  /** Limelight 4 IMU 模式 1：使用外部 Pigeon2 航向并同步 seed 内部 IMU。 */
  public static final int LIMELIGHT_IMU_MODE_EXTERNAL_AND_SEED = 1;

  /** 机器人高速运动或快速旋转时视觉易产生运动模糊，超过阈值则跳过当帧 MegaTag2 融合。 */
  public static final double MAX_LINEAR_SPEED_MPS = 2.0;

  public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 2.5;

  /** 自动用 MegaTag1 初始化地图坐标系时，要求底盘基本静止的最大速度门槛。 */
  public static final double SEED_MAX_LINEAR_SPEED_MPS = 0.15;

  public static final double SEED_MAX_ANGULAR_SPEED_RAD_PER_SEC = 0.25;

  /** 超出该距离的 AprilTag 噪声过大，直接丢弃（用于 MegaTag2 融合与多 Tag 锚定）。 */
  public static final double MAX_VALID_DISTANCE_METERS = 4.0;

  /** 单 Tag 静止初始化（MegaTag1）最大允许距离（米），防止 2m+ 远距单 Tag PnP 航向漂移锁死整场朝向。 */
  public static final double SEED_MAX_SINGLE_TAG_DISTANCE_METERS = 1.80;

  /** 静止初始化（MegaTag1）时的单 Tag 模糊度上限，严格拦截视角镜像翻转与低置信度远距解算。 */
  public static final double MAX_SEED_SINGLE_TAG_AMBIGUITY = 0.20;

  /** 静止初始化需连续收到相互自洽的 MegaTag1 帧数，避免单帧偶发跳变错误重设航向。 */
  public static final int SEED_REQUIRED_CONSISTENT_FRAMES = 3;

  /** 静止初始化相邻帧一致性容差（米 / 度），同时用于限制与窗口首帧的累计漂移。 */
  public static final double SEED_MAX_FRAME_JUMP_METERS = 0.25;

  public static final double SEED_MAX_FRAME_JUMP_DEG = 10.0;

  /** 静止初始化单帧最大曝光年龄与窗口内允许的最大帧间隔（秒），防止陈旧帧或跨断档拼接。 */
  public static final double SEED_MAX_FRAME_AGE_SEC = 0.30;

  public static final double SEED_MAX_FRAME_GAP_SEC = 0.50;

  /** MegaTag2 单帧最大曝光年龄、重锚后最小等待缓冲及历史航向/XY 一致性门控。 */
  public static final double MT2_MAX_FRAME_AGE_SEC = 0.30;

  public static final double MT2_POST_SEED_SETTLE_SEC = 0.08;

  public static final double MT2_MAX_YAW_MISMATCH_DEG = 5.0;

  public static final double MT2_MAX_ODOMETRY_JUMP_METERS = 2.0;

  /** Disabled 静止时，若视觉稳定位姿与当前底盘位姿相差超过该阈值（如搬架、抱车或初锚偏角），自动重锚。 */
  public static final double DISABLED_RESEED_DISTANCE_METERS = 0.25;

  public static final double DISABLED_RESEED_ANGLE_DEG = 5.0;

  /** 2025 Reefscape AndyMark 合法场地坐标边界（留 0.5 m 容差，拦截异常飞点）。 */
  public static final double FIELD_MIN_X_METERS = -0.5;

  public static final double FIELD_MAX_X_METERS = 18.0;

  public static final double FIELD_MIN_Y_METERS = -0.5;

  public static final double FIELD_MAX_Y_METERS = 9.0;

  /** 航向完全信任 Pigeon2 陀螺仪（与 2026Rebuilt-Offseason 一致），避免视觉航向噪声干扰底盘。 */
  public static final double THETA_STD_DEV_RAD = 99999999.0;

  /** 多 Tag 时 XY 标准差下限（米），避免过度覆盖轮子里程计导致抽动。 */
  public static final double MIN_XY_STD_DEV_METERS = 0.03;

  /** 超过该时间 Limelight 心跳（hb）未变化即判定断连（微秒）。 */
  public static final long CONNECTED_TIMEOUT_US = 250_000L;

  /**
   * 距离 -> 单 Tag XY 位置标准差（米）查找数组。
   * 每行格式：{ 距离(m), xyStdDev(m) }，按距离严格升序排列，查询时分段线性插值。
   * 距离越近标准差越小（越信任视觉），距离越远标准差越大（越信任轮子里程计积分）。
   */
  public static final double[][] DISTANCE_TO_XY_STD_DEV = {
    {0.5, 0.05},
    {1.0, 0.10},
    {2.0, 0.28},
    {3.0, 0.65},
    {4.0, 1.50}
  };

  /** 根据距离（米）从数组线性插值返回单 Tag XY 标准差（米）。 */
  public static double interpolateXYStdDev(double distanceMeters) {
    double[][] table = DISTANCE_TO_XY_STD_DEV;
    if (distanceMeters <= table[0][0]) {
      return table[0][1];
    }
    int last = table.length - 1;
    if (distanceMeters >= table[last][0]) {
      return table[last][1];
    }
    for (int i = 0; i < last; i++) {
      double d0 = table[i][0];
      double d1 = table[i + 1][0];
      if (distanceMeters <= d1) {
        double t = (distanceMeters - d0) / (d1 - d0);
        return table[i][1] + t * (table[i + 1][1] - table[i][1]);
      }
    }
    return table[last][1];
  }

  /** 按平均 Tag 距离与可见 Tag 数量计算 XY 融合标准差（多 Tag 自动提升置信度）。 */
  public static double computeXYStdDev(double avgTagDistanceMeters, int tagCount) {
    double baseStdDev = interpolateXYStdDev(avgTagDistanceMeters);
    int safeTagCount = Math.max(1, tagCount);
    return Math.max(MIN_XY_STD_DEV_METERS, baseStdDev / Math.sqrt(safeTagCount));
  }

  /** 判断视觉位姿是否落在合理的 2025 Reefscape 场地范围内。 */
  public static boolean isWithinFieldBounds(double xMeters, double yMeters) {
    return xMeters >= FIELD_MIN_X_METERS
        && xMeters <= FIELD_MAX_X_METERS
        && yMeters >= FIELD_MIN_Y_METERS
        && yMeters <= FIELD_MAX_Y_METERS;
  }

  private VisionConstants() {}
}
