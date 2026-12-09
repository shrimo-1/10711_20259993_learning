package frc.robot.commands.ScoreCoralCommand;

import frc.robot.subsystems.intake.IntakeConstants;

/** ScoreCoralCommand 的档位位姿、收回位姿与计时常量。 */
public final class ScoreCoralCommandConstants {
  /** Coral 放置档位定义（伸缩长度、主臂角、手腕角、吐球电压与先缩臂标志）。 */
  public enum CoralLevel {
    L2(0.25, 45.0, 60.0, IntakeConstants.EJECT_FORWARD_VOLTS, false),
    L2_BACK(0.0, 135.0, 90.0, IntakeConstants.EJECT_REVERSE_VOLTS, true),
    L3(0.55, 60.0, 60.0, IntakeConstants.EJECT_FORWARD_VOLTS, false),
    L4(0.95, 75.0, 90.0, IntakeConstants.EJECT_FORWARD_VOLTS, false);

    /** 目标伸缩臂伸出长度（米）。 */
    public final double extensionMeters;
    /** 目标主臂角度（度）。 */
    public final double pivotDegrees;
    /** 目标手腕角度（度）。 */
    public final double wristDegrees;
    /** 该档位吐球电压（伏，正负决定前后出球方向）。 */
    public final double ejectVolts;
    /** 切向该档位前是否必须先将伸缩臂缩回安全长度（用于 L2_BACK 等跨大角度翻转档位）。 */
    public final boolean retractExtensionBeforePivot;

    CoralLevel(
        double extensionMeters,
        double pivotDegrees,
        double wristDegrees,
        double ejectVolts,
        boolean retractExtensionBeforePivot) {
      this.extensionMeters = extensionMeters;
      this.pivotDegrees = pivotDegrees;
      this.wristDegrees = wristDegrees;
      this.ejectVolts = ejectVolts;
      this.retractExtensionBeforePivot = retractExtensionBeforePivot;
    }
  }

  // ---------- 安全收起（STOW）目标姿态与实用到位容差 ----------

  public static final double STOW_EXTENSION_METERS = 0.0;
  public static final double STOW_PIVOT_DEGREES = 60.0;
  public static final double STOW_WRIST_DEGREES = 30.0;

  /** 收回态实用容差：容纳伸缩臂静态偏差与 Wrist 向下重力下垂（实测目标 30° 下垂至 11°~20°），上限仍严格把关防止早退。 */
  public static final double STOW_EXTENSION_TOLERANCE_METERS = 0.06;

  public static final double STOW_PIVOT_TOLERANCE_DEG = 3.0;
  public static final double STOW_WRIST_MIN_DEGREES = 8.0;
  public static final double STOW_WRIST_MAX_DEGREES = 34.0;

  // ---------- 自动放球实用到位容差与稳定兜底（与 AutoScoreCoralCommand 共用） ----------

  public static final double AUTO_READY_EXTENSION_TOLERANCE_METERS = 0.06;
  public static final double AUTO_READY_PIVOT_TOLERANCE_DEG = 5.0;
  public static final double AUTO_READY_WRIST_TOLERANCE_DEG = 16.0;

  public static final double AUTO_FALLBACK_EXTENSION_TOLERANCE_METERS = 0.08;
  public static final double AUTO_FALLBACK_PIVOT_TOLERANCE_DEG = 8.0;
  public static final double AUTO_FALLBACK_WRIST_TOLERANCE_DEG = 24.0;
  public static final double AUTO_SETTLE_FALLBACK_TIMEOUT_SEC = 0.8;

  // ---------- 机构防碰撞安全区间与阶段超时 ----------

  /** Pivot 低于该角度（贴地吸球侧）或高于上限（后仰侧）时禁止先伸出 Extension，需先转入安全区间再伸臂。 */
  public static final double SAFE_EXTEND_MIN_PIVOT_DEGREES = 25.0;

  public static final double SAFE_EXTEND_MAX_PIVOT_DEGREES = 95.0;

  /** Pivot 抬过该角度离地后才转动 Wrist，防止贴地状态下手腕抢先回翻顶死地面或前 Bumper。 */
  public static final double SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES = 20.0;

  /** 前置缩臂与前置转臂阶段超时上限（秒），卡阻或断连时及时停机退出，绝不跳过安全联锁。 */
  public static final double RETRACT_FOR_PIVOT_TIMEOUT_SEC = 2.5;

  public static final double PIVOT_BEFORE_EXTEND_TIMEOUT_SEC = 2.5;

  /** STOW_EXTENSION 阶段最长等待时长（秒），零点微偏可放行收臂，真实长臂卡阻则停机报故障。 */
  public static final double STOW_EXTENSION_TIMEOUT_SEC = 2.5;

  /** STOW_ARM 阶段最长等待时长（秒），需覆盖初测限速下 L2_BACK(135°) -> STOW(60°) 的收回时间。 */
  public static final double STOW_ARM_TIMEOUT_SEC = 2.8;

  /** 自动模式到位后持续吐球的时长（秒，与 AutoScoreCoralCommand 共用，配合 ±5.5V 吐球电压）。 */
  public static final double AUTO_EJECT_DURATION_SEC = 0.35;

  private ScoreCoralCommandConstants() {}
}
