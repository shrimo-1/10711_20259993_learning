package frc.robot.commands.AutoScoreCoralCommand;

import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants.CoralLevel;

/** AutoScoreCoralCommand 的全局场地目标、360° 底盘对准限速/防撞退距、并行抬臂窗口（带滞回）与自动吐球/收回常量。 */
public final class AutoScoreCoralCommandConstants {
  // ---------- 场地模式与 Reef AprilTag 集合（配套 2025 Reefscape AndyMark .fmap） ----------

  /**
   * true：练习室单木架模式，只瞄准 PRACTICE_REEF_TAG_ID（避免车离架稍偏时误追虚拟地图中的相邻 Tag）；
   * false：正式赛场模式，自动从红蓝 12 个 Reef Tag 中选择距离当前机器人最近的一面。
   */
  public static final boolean PRACTICE_SINGLE_TAG_MODE = true;

  public static final int PRACTICE_REEF_TAG_ID = 7;

  public static final int[] FULL_FIELD_REEF_TAG_IDS = {
    6, 7, 8, 9, 10, 11, 17, 18, 19, 20, 21, 22
  };

  // ---------- 几何停靠与左右支杆偏移 ----------

  /**
   * 停靠时车体中心到 AprilTag 所在平面的法向距离（米）。
   * 由理想左放球实测（0.495 m）扣除偏角投影求得约 0.515 m。
   */
  public static final double FORWARD_OFFSET_METERS = 0.515;

  /**
   * 横向偏移（米，面对 Tag 时向左为正）：左、右支杆偏移常量。
   * 后续标定好相机外参或上正式赛场标准对称 Reef 时，可统一调回对称值 ±0.164 m。
   */
  public static final double LEFT_BRANCH_LATERAL_OFFSET_METERS = 0.255;

  public static final double RIGHT_BRANCH_LATERAL_OFFSET_METERS = -0.124;

  /** Reef 放球支杆侧别（LT 左支杆，RT 右支杆）。 */
  public enum BranchSide {
    LEFT(LEFT_BRANCH_LATERAL_OFFSET_METERS),
    RIGHT(RIGHT_BRANCH_LATERAL_OFFSET_METERS);

    /** 面对 AprilTag 时向左为正的横向偏移（米）。 */
    public final double lateralOffsetMeters;

    BranchSide(double lateralOffsetMeters) {
      this.lateralOffsetMeters = lateralOffsetMeters;
    }
  }

  /** 开机默认全自动放球档位（第一阶段仅开放 L2 与 L3）。 */
  public static final CoralLevel DEFAULT_LEVEL = CoralLevel.L2;

  // ---------- 底盘全局对准控制与 360° 防撞退距 ----------

  // 场坐标二维向量滞后补偿制动包络 + 静止态条件克静摩擦补偿 + 航向梯形 PID 增益
  // 实车 driveGains kP=0.1, kS=0：
  // 1) 高速减速存在约 0.10s 速度跟踪滞后且有效刹车加速度约 1.4~1.5 m/s^2，
  //    故用保守规划减速度 1.15 m/s^2 + 0.10s 滞后补偿提前柔和减速，避免远距冲刺超调撞箱；
  // 2) 仅当车体实测速度已陷入地毯静摩擦死区（<= 0.10~0.20 m/s）时才叠加 0.22 m/s 破静摩擦底速，
  //    避免带着惯性滑入最后几厘米时被底速推过头。
  public static final double TRANSLATION_KP = 2.2;
  public static final double APPROACH_BRAKE_DECEL_MPS_SQ = 1.15;
  public static final double CONTROL_LATENCY_COMPENSATION_SEC = 0.10;
  public static final double MIN_TRANSLATION_SPEED_MPS = 0.22;
  public static final double TRANSLATION_STICTION_FADE_START_METERS = 0.020;
  public static final double TRANSLATION_STICTION_FADE_END_METERS = 0.055;
  public static final double STICTION_ASSIST_SPEED_FULL_MPS = 0.12;
  public static final double STICTION_ASSIST_SPEED_ZERO_MPS = 0.28;

  public static final double ROTATION_KP = 3.5;
  public static final double ROTATION_KI = 0.0;
  public static final double ROTATION_KD = 0.10;
  public static final double MIN_ROTATION_SPEED_RAD_PER_SEC = 0.22;
  public static final double ROTATION_STICTION_FADE_START_DEG = 1.2;
  public static final double ROTATION_STICTION_FADE_END_DEG = 2.8;
  public static final double STICTION_ASSIST_OMEGA_FULL_RAD_PER_SEC = 0.10;
  public static final double STICTION_ASSIST_OMEGA_ZERO_RAD_PER_SEC = 0.20;

  // 第一档 1/2 比赛速度对准上限
  public static final double MAX_LINEAR_SPEED_MPS = 1.5;
  public static final double MAX_LINEAR_ACCEL_MPS_SQ = 2.6;
  /** 仅在带速接管发现前缘净空不足时启用的紧急法向制动减速度上限（不用于正向加速）。 */
  public static final double EMERGENCY_BRAKE_ACCEL_MPS_SQ = 6.0;
  public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 2.2;
  public static final double MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ = 4.5;

  // 车体含 Bumper 外廓半长（0.90m x 0.90m 方车）与前缘最小安全净空，用于带速接管制动包络计算
  public static final double ROBOT_HALF_SIZE_METERS = 0.45;
  public static final double MIN_WALL_CLEARANCE_METERS = 0.03;

  // 防斜撞与 360° 大偏角安全旋转退距：
  // 偏角 6°~18° 平滑外退 0.25m；偏角 18°~45° 继续外退至 0.42m（车心距木架约 0.935m），
  // 给 0.90m x 0.90m 方车（对角半长 0.64m）留足原地转身净空，转正后再直推贴近。
  public static final double APPROACH_STANDOFF_START_ANGLE_DEG = 6.0;
  public static final double APPROACH_STANDOFF_MID_ANGLE_DEG = 18.0;
  public static final double APPROACH_STAGING_MID_EXTRA_FORWARD_METERS = 0.25;
  public static final double APPROACH_STANDOFF_FULL_ANGLE_DEG = 45.0;
  public static final double APPROACH_STAGING_FULL_EXTRA_FORWARD_METERS = 0.42;

  // 绕背防穿模分段绕行保护：
  // 正面轻微超调（xLocal <= 0.20m）直接沿法向退离；
  // 真正处于木架侧翼/背面（xLocal > 0.20m，距 Tag 平面不足 0.315m）时锁存绕行侧，
  // 先纯横向撤出至安全外走廊，整车越过侧向净空后再沿外通道退过木架正面安全线，最后切回正面回正贴靠。
  public static final double BEHIND_FACE_X_THRESHOLD_METERS = 0.20;
  public static final double BYPASS_LATERAL_CLEARANCE_METERS = 1.25;
  public static final double BYPASS_LATERAL_WAYPOINT_METERS = 1.35;
  public static final double BYPASS_LATERAL_HYSTERESIS_METERS = 0.10;
  public static final double BYPASS_FRONT_EXIT_X_METERS = -0.37;

  // 底盘到位判据、去抖与滞回
  public static final double POSITION_TOLERANCE_METERS = 0.045;
  public static final double ANGLE_TOLERANCE_DEGREES = 3.0;
  public static final double AT_TARGET_DEBOUNCE_SECS = 0.08;

  /** 到位锁轮后若被撞偏超过容差的该倍数，自动退回对准重新修偏。 */
  public static final double REENGAGE_TOLERANCE_MULTIPLIER = 2.0;

  // ---------- 机械臂并行预抬与伸展窗口（带滞回与 360° 航向保护） ----------

  /** 进入预抬窗口的距离与航向角上限：车背对大幅转身期间严禁提前抬臂扫掠，转进 45° 内再预抬 Pivot/Wrist。 */
  public static final double PRE_STAGE_DISTANCE_METERS = 1.20;

  public static final double PRE_STAGE_MAX_ANGLE_ERROR_DEG = 45.0;

  public static final double PRE_STAGE_EXIT_DISTANCE_METERS = 1.45;

  public static final double PRE_STAGE_EXIT_ANGLE_ERROR_DEG = 65.0;

  /** 进入并行伸出 Extension 窗口的距离与航向角阈值：车身先基本摆正平行再伸臂，防斜撞支架。 */
  public static final double EXTEND_DISTANCE_METERS = 0.45;

  public static final double EXTEND_MAX_ANGLE_ERROR_DEG = 10.0;

  /** 伸臂窗口滞回退出阈值，防止边界抖动导致伸缩臂来回抽搐。 */
  public static final double EXTEND_EXIT_DISTANCE_METERS = 0.62;

  public static final double EXTEND_EXIT_ANGLE_ERROR_DEG = 18.0;

  // ---------- 自动吐球机械臂到位容差与稳定兜底（与 ScoreCoralCommandConstants 同源统一） ----------

  public static final double ARM_READY_EXTENSION_TOLERANCE_METERS =
      ScoreCoralCommandConstants.AUTO_READY_EXTENSION_TOLERANCE_METERS;
  public static final double ARM_READY_PIVOT_TOLERANCE_DEG =
      ScoreCoralCommandConstants.AUTO_READY_PIVOT_TOLERANCE_DEG;
  public static final double ARM_READY_WRIST_TOLERANCE_DEG =
      ScoreCoralCommandConstants.AUTO_READY_WRIST_TOLERANCE_DEG;

  public static final double ARM_FALLBACK_EXTENSION_TOLERANCE_METERS =
      ScoreCoralCommandConstants.AUTO_FALLBACK_EXTENSION_TOLERANCE_METERS;
  public static final double ARM_FALLBACK_PIVOT_TOLERANCE_DEG =
      ScoreCoralCommandConstants.AUTO_FALLBACK_PIVOT_TOLERANCE_DEG;
  public static final double ARM_FALLBACK_WRIST_TOLERANCE_DEG =
      ScoreCoralCommandConstants.AUTO_FALLBACK_WRIST_TOLERANCE_DEG;

  public static final double ARM_SETTLE_FALLBACK_TIMEOUT_SEC =
      ScoreCoralCommandConstants.AUTO_SETTLE_FALLBACK_TIMEOUT_SEC;

  /** 底盘锁轮后等待机械臂到位/吐球的最长独立超时（秒）。 */
  public static final double ALIGNED_ARM_READY_TIMEOUT_SEC = 2.5;

  /** 伸臂锁存后即使底盘反复脱锁也必须有界退出的最长等待时长（秒），防止 Wrist 卡阻或反复脱锁无限等待。 */
  public static final double EXTEND_UNREADY_TIMEOUT_SEC = 3.5;

  /** APPROACHING 阶段总最长等待时长（秒），防止底盘受阻无法锁轮时无限卡在接近态。 */
  public static final double APPROACH_MAX_DURATION_SEC = 10.0;

  /** 全自动到位并锁轮后的自动吐球时长（秒）。 */
  public static final double AUTO_EJECT_DURATION_SEC =
      ScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC;

  /** STOW_EXTENSION 最长等待时长（秒）。 */
  public static final double STOW_EXTENSION_TIMEOUT_SEC = 2.5;

  /** STOW_ARM 最长等待时长（秒）。 */
  public static final double STOW_ARM_TIMEOUT_SEC = ScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC;

  /** 第一阶段仅允许 L2 / L3，若传入其他档位或 null 则回退至默认 L2。 */
  public static CoralLevel sanitizeLevel(CoralLevel requested) {
    if (requested == CoralLevel.L2 || requested == CoralLevel.L3) {
      return requested;
    }
    return DEFAULT_LEVEL;
  }

  private AutoScoreCoralCommandConstants() {}
}
