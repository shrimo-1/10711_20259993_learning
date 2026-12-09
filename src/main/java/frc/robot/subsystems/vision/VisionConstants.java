package frc.robot.subsystems.vision;

/** Limelight MegaTag1 视觉定位与距离置信度查表常量。 */
public final class VisionConstants {
  public static final String LIMELIGHT_NAME = "limelight";

  /** 机器人高速运动或快速旋转时视觉易产生运动模糊，超过阈值则跳过当帧融合。 */
  public static final double MAX_LINEAR_SPEED_MPS = 2.0;

  public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 2.5;

  /** 超出该距离的 AprilTag 噪声过大，直接丢弃。 */
  public static final double MAX_VALID_DISTANCE_METERS = 4.0;

  /** 单 Tag 时 PnP 模糊度高于该阈值则丢弃，兼顾边缘视角识别与防视角翻转跳变。 */
  public static final double MAX_SINGLE_TAG_AMBIGUITY = 0.45;

  /** 航向完全信任 Pigeon2 陀螺仪（与 Offseason / 原 9993 一致），避免单 Tag PnP 与 POV Up 冲突。 */
  public static final double THETA_STD_DEV_RAD = 99999999.0;

  /**
   * 是否启用 MegaTag1 场坐标（.fmap）里程计融合。
   * 练习室自由摆放木箱时，木箱物理朝向与开机陀螺仪存在固定夹角（实测相差约 116°），
   * 强行把官方 .fmap 绝对 XY 融进底盘里程计会与轮子推算互相撕扯，导致对准拉偏甚至撞箱。
   * 练习架场景默认关闭（仅保留 targetpose_robotspace 局部对准 + 干净的 100Hz 轮子里程计，roboRIO CAN 2.0）；
   * 到正式赛场对齐 .fmap 地图后改为 true 即可启用下方 DISTANCE_TO_XY_STD_DEV 距离置信度融合。
   */
  public static final boolean ENABLE_MEGATAG1_ODOMETRY_FUSION = false;

  /** 超过该时间 Limelight 心跳（hb）未变化即判定断连（微秒）。 */
  public static final long CONNECTED_TIMEOUT_US = 250_000L;

  /**
   * 距离 -> XY 位置置信度标准差（deviation）查找数组。
   * 每行格式：{ 距离(m), xyStdDev(m) }，按距离严格升序排列，查询时分段线性插值。
   * 距离越近标准差越小（越信任视觉），距离越远标准差越大。
   */
  public static final double[][] DISTANCE_TO_XY_STD_DEV = {
    {0.5, 0.05},
    {1.0, 0.10},
    {2.0, 0.28},
    {3.0, 0.65},
    {4.0, 1.50}
  };

  /**
   * Limelight targetpose_robotspace 6 维数组的坐标轴约定。
   * 实车已于 Disabled 下实测核对（约 1m 左偏与理想右侧放球截图）：
   * - OPENCV_Z_FORWARD: [tx右正, ty下正, tz前正, pitch, yaw(绕下轴), roll]（实车验证吻合）
   * - ROBOT_X_FORWARD_YAW5: [x前正, y右正, z上正, roll, pitch, yaw(绕上轴)]
   * - ROBOT_X_FORWARD_YAW4: [x前正, y右正, z上正, pitch, yaw(绕下轴), roll]
   */
  public enum TargetPoseAxisConvention {
    OPENCV_Z_FORWARD(2, 0, -1.0, 4, -1.0),
    ROBOT_X_FORWARD_YAW5(0, 1, -1.0, 5, 1.0),
    ROBOT_X_FORWARD_YAW4(0, 1, -1.0, 4, -1.0);

    public final int forwardIndex;
    public final int lateralIndex;
    public final double leftSign;
    public final int yawIndex;
    public final double yawSign;

    TargetPoseAxisConvention(
        int forwardIndex, int lateralIndex, double leftSign, int yawIndex, double yawSign) {
      this.forwardIndex = forwardIndex;
      this.lateralIndex = lateralIndex;
      this.leftSign = leftSign;
      this.yawIndex = yawIndex;
      this.yawSign = yawSign;
    }
  }

  public static final TargetPoseAxisConvention TARGET_AXIS_CONVENTION =
      TargetPoseAxisConvention.OPENCV_Z_FORWARD;

  /** 根据距离（米）从数组线性插值返回 XY 位置标准差（米）。 */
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

  private VisionConstants() {}
}
