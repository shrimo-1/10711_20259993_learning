package frc.robot.commands.AutoScoreCoralCommand;

import frc.robot.commands.AlignToCoralCommand.AlignToCoralCommandConstants;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants.CoralLevel;

/** AutoScoreCoralCommand 的左右支杆偏移、并行抬臂窗口（带滞回）与自动吐球/收回计时常量。 */
public final class AutoScoreCoralCommandConstants {
  /** Reef 放球支杆侧别（LT 左支杆，RT 右支杆）。 */
  public enum BranchSide {
    LEFT(AlignToCoralCommandConstants.LEFT_BRANCH_LATERAL_OFFSET_METERS),
    RIGHT(AlignToCoralCommandConstants.RIGHT_BRANCH_LATERAL_OFFSET_METERS);

    /** 面对 AprilTag 时向左为正的横向偏移（米）。 */
    public final double lateralOffsetMeters;

    BranchSide(double lateralOffsetMeters) {
      this.lateralOffsetMeters = lateralOffsetMeters;
    }
  }

  /** 开机默认全自动放球档位（第一阶段仅开放 L2 与 L3）。 */
  public static final CoralLevel DEFAULT_LEVEL = CoralLevel.L2;

  /**
   * 距离目标停靠点小于该阈值时，提前将 Pivot 与 Wrist 预抬至目标角（此时 Extension 仍保持缩回）。
   * 兼顾与底盘移动并行提速及低重心防撞。
   */
  public static final double PRE_STAGE_DISTANCE_METERS = 1.20;

  /** 进入并行伸出 Extension 窗口的距离阈值（米，L2/L3 重心适中，近距伸臂可与精对准同时到位）。 */
  public static final double EXTEND_DISTANCE_METERS = 0.45;

  /** 进入并行伸出 Extension 窗口的最大航向角误差（度），车身先基本摆正平行再伸臂，防斜撞支架。 */
  public static final double EXTEND_MAX_ANGLE_ERROR_DEG = 10.0;

  /** 伸臂窗口滞回退出距离（米）：进入伸臂态后仅当退远超过该距离才缩回，防止 0.45m 边界抖动导致伸缩臂来回抽搐。 */
  public static final double EXTEND_EXIT_DISTANCE_METERS = 0.62;

  /** 伸臂窗口滞回退出航向角误差（度）：进入伸臂态后仅当偏角超过该值才缩回。 */
  public static final double EXTEND_EXIT_ANGLE_ERROR_DEG = 18.0;

  // ---------- 自动吐球机械臂到位容差与稳定兜底（与 ScoreCoralCommandConstants 同源统一） ----------
  // 实车日志显示：Wrist 当前 kG = 0 存在约 10°~15° 重力下垂，Extension 存在约 4~5.5cm 稳态误差。
  // 放宽自动吐球判定并在底盘锁轮且伸臂锁存同时成立后加稳定超时兜底（同时保留 Wrist 安全上限拦截）。

  public static final double ARM_READY_EXTENSION_TOLERANCE_METERS =
      ScoreCoralCommandConstants.AUTO_READY_EXTENSION_TOLERANCE_METERS;
  public static final double ARM_READY_PIVOT_TOLERANCE_DEG =
      ScoreCoralCommandConstants.AUTO_READY_PIVOT_TOLERANCE_DEG;
  public static final double ARM_READY_WRIST_TOLERANCE_DEG =
      ScoreCoralCommandConstants.AUTO_READY_WRIST_TOLERANCE_DEG;

  /** 兜底放行吐球时的宽松机械臂保护上限（仅当底盘已锁轮且伸臂已锁存并等待超时才触发，Wrist 超限仍严格拦截）。 */
  public static final double ARM_FALLBACK_EXTENSION_TOLERANCE_METERS =
      ScoreCoralCommandConstants.AUTO_FALLBACK_EXTENSION_TOLERANCE_METERS;

  public static final double ARM_FALLBACK_PIVOT_TOLERANCE_DEG =
      ScoreCoralCommandConstants.AUTO_FALLBACK_PIVOT_TOLERANCE_DEG;

  public static final double ARM_FALLBACK_WRIST_TOLERANCE_DEG =
      ScoreCoralCommandConstants.AUTO_FALLBACK_WRIST_TOLERANCE_DEG;

  /** 底盘已锁轮且已进入伸臂锁存后，若因稳态误差一直未达标，等待超过该时长且三轴在安全上限内才兜底放行吐球（秒）。 */
  public static final double ARM_SETTLE_FALLBACK_TIMEOUT_SEC =
      ScoreCoralCommandConstants.AUTO_SETTLE_FALLBACK_TIMEOUT_SEC;

  /**
   * 底盘锁轮后等待机械臂到位/吐球的最长独立超时（秒）。
   * 若因 Wrist 卡死（如停在 122° 被安全上限拦截）等原因超时仍未就绪，立即禁止出料、交还手控并安全收臂。
   */
  public static final double ALIGNED_ARM_READY_TIMEOUT_SEC = 2.5;

  /** 全自动到位并锁轮后的自动吐球时长（秒，与 ScoreCoralCommandConstants 保持同源统一）。 */
  public static final double AUTO_EJECT_DURATION_SEC =
      ScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC;

  /** STOW_EXTENSION 最长等待时长（秒），防零点微偏导致卡死。 */
  public static final double STOW_EXTENSION_TIMEOUT_SEC = 2.5;

  /** STOW_ARM 最长等待时长（秒），防稳态误差导致命令无法结束。 */
  public static final double STOW_ARM_TIMEOUT_SEC = 2.5;

  /** 第一阶段仅允许 L2 / L3，若传入其他档位或 null 则回退至默认 L2。 */
  public static CoralLevel sanitizeLevel(CoralLevel requested) {
    if (requested == CoralLevel.L2 || requested == CoralLevel.L3) {
      return requested;
    }
    return DEFAULT_LEVEL;
  }

  private AutoScoreCoralCommandConstants() {}
}
