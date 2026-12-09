package frc.robot.commands.ScoreCoralCommand;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants.CoralLevel;
import frc.robot.subsystems.extension.Extension;
import frc.robot.subsystems.extension.ExtensionConstants;
import frc.robot.subsystems.intake.IntakeLeft;
import frc.robot.subsystems.intake.IntakeRight;
import frc.robot.subsystems.pivot.Pivot;
import frc.robot.subsystems.wrist.Wrist;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * 单 Command 状态机驱动完整的 Coral 放置流程：
 * RETRACT_FOR_PIVOT / PIVOT_BEFORE_EXTEND (按需) -> AIM -> READY -> EJECT -> STOW_EXTENSION -> STOW_ARM -> DONE
 *
 * - 手控点按模式：点按档位键展开并保持；在 AIM 或 READY 状态下按住吐球键（RB）立即吐球，
 *   松开吐球键或点按取消键（POV Down）后自动执行 STOW_EXTENSION -> STOW_ARM 安全分步收回；
 *   收回途中再次点按同一档位键可立即重新展开。
 * - 自动模式：采用实用容差与稳定兜底到位进入 READY，自动吐满固定时长后安全收回并结束。
 * - 全阶段覆盖 Pivot 堵转停机保护、低位 Extension Brake 防顶出，以及缩臂/转臂超时保护停机。
 */
public class ScoreCoralCommand extends Command {
  public enum State {
    /** 切向后仰档位（如 L2_BACK）前，先将伸缩臂缩回安全阈值以内。 */
    RETRACT_FOR_PIVOT,
    /** 从贴地侧或后仰侧切向前伸档位时，先保持伸缩臂缩回并转动 Pivot 至安全伸臂区间。 */
    PIVOT_BEFORE_EXTEND,
    /** 三轴并行运动至目标档位姿态（手控模式下此阶段也可直接按 RB 吐球）。 */
    AIM,
    /** 已抵达目标档位姿态，等待吐球触发（自动模式将立即转入 EJECT）。 */
    READY,
    /** 驱动左右滚轮按当前档位方向吐出 Coral。 */
    EJECT,
    /** 收回第一步：停止滚轮并将伸缩臂缩回安全阈值（真实伸出超时直接停机报故障，绝不带长臂翻转）。 */
    STOW_EXTENSION,
    /** 收回第二步：将 Pivot 与 Wrist 归位至安全收起姿态（Pivot 离地后再收 Wrist）。 */
    STOW_ARM,
    /** 放置与收回全部完成或保护中止，命令结束。 */
    DONE
  }

  // ---------- 子系统与配置参数 ----------

  private final Extension extension;
  private final Pivot pivot;
  private final Wrist wrist;
  private final IntakeLeft intakeLeft;
  private final IntakeRight intakeRight;

  private final CoralLevel targetLevel;
  private final BooleanSupplier retriggerSupplier;
  private final BooleanSupplier ejectSupplier;
  private final BooleanSupplier cancelSupplier;
  private final DoubleSupplier timeSupplier;
  private final boolean autoEjectAndStow;
  private final double autoEjectDurationSec;
  private final double stowExtensionTimeoutSec;
  private final double stowArmTimeoutSec;

  // ---------- 阶段计时与运行期状态 ----------

  private double stateEnteredTimeSec = 0.0;
  private double retractHoldPivotDeg = Double.NaN;
  private double retractHoldWristDeg = Double.NaN;
  private boolean lastRetriggerPressed = false;
  private boolean stowExtensionTimedOut = false;
  private boolean extensionRetractAborted = false;
  private boolean stowArmTimedOut = false;
  private boolean retractForPivotTimedOut = false;
  private boolean pivotBeforeExtendTimedOut = false;
  private boolean pivotStallAborted = false;
  private State state = State.AIM;

  // ---------- 构造器 ----------

  /** 手控点按模式：点按展开保持，按住 ejectSupplier 吐球，松开吐球键或触发 cancelSupplier 安全收回。 */
  public ScoreCoralCommand(
      CoralLevel targetLevel,
      BooleanSupplier retriggerSupplier,
      BooleanSupplier ejectSupplier,
      BooleanSupplier cancelSupplier) {
    this(
        targetLevel,
        retriggerSupplier,
        ejectSupplier,
        cancelSupplier,
        Timer::getFPGATimestamp,
        false,
        ScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
        ScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
        ScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
        Extension.mInstance,
        Pivot.mInstance,
        Wrist.mInstance,
        IntakeLeft.mInstance,
        IntakeRight.mInstance);
  }

  /** 自动模式：展开到位 -> 自动吐球 -> 安全分步收回 -> 结束。 */
  public ScoreCoralCommand(CoralLevel targetLevel) {
    this(
        targetLevel,
        () -> false,
        () -> true,
        () -> false,
        Timer::getFPGATimestamp,
        true,
        ScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
        ScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
        ScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
        Extension.mInstance,
        Pivot.mInstance,
        Wrist.mInstance,
        IntakeLeft.mInstance,
        IntakeRight.mInstance);
  }

  public ScoreCoralCommand(
      CoralLevel targetLevel,
      BooleanSupplier retriggerSupplier,
      BooleanSupplier ejectSupplier,
      BooleanSupplier cancelSupplier,
      boolean autoEjectAndStow,
      double autoEjectDurationSec,
      double stowArmTimeoutSec,
      Extension extension,
      Pivot pivot,
      Wrist wrist,
      IntakeLeft intakeLeft,
      IntakeRight intakeRight) {
    this(
        targetLevel,
        retriggerSupplier,
        ejectSupplier,
        cancelSupplier,
        Timer::getFPGATimestamp,
        autoEjectAndStow,
        autoEjectDurationSec,
        ScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
        stowArmTimeoutSec,
        extension,
        pivot,
        wrist,
        intakeLeft,
        intakeRight);
  }

  public ScoreCoralCommand(
      CoralLevel targetLevel,
      BooleanSupplier retriggerSupplier,
      BooleanSupplier ejectSupplier,
      BooleanSupplier cancelSupplier,
      boolean autoEjectAndStow,
      double autoEjectDurationSec,
      double stowExtensionTimeoutSec,
      double stowArmTimeoutSec,
      Extension extension,
      Pivot pivot,
      Wrist wrist,
      IntakeLeft intakeLeft,
      IntakeRight intakeRight) {
    this(
        targetLevel,
        retriggerSupplier,
        ejectSupplier,
        cancelSupplier,
        Timer::getFPGATimestamp,
        autoEjectAndStow,
        autoEjectDurationSec,
        stowExtensionTimeoutSec,
        stowArmTimeoutSec,
        extension,
        pivot,
        wrist,
        intakeLeft,
        intakeRight);
  }

  public ScoreCoralCommand(
      CoralLevel targetLevel,
      BooleanSupplier retriggerSupplier,
      BooleanSupplier ejectSupplier,
      BooleanSupplier cancelSupplier,
      DoubleSupplier timeSupplier,
      boolean autoEjectAndStow,
      double autoEjectDurationSec,
      double stowExtensionTimeoutSec,
      double stowArmTimeoutSec,
      Extension extension,
      Pivot pivot,
      Wrist wrist,
      IntakeLeft intakeLeft,
      IntakeRight intakeRight) {
    this.targetLevel = targetLevel;
    this.retriggerSupplier = retriggerSupplier;
    this.ejectSupplier = ejectSupplier;
    this.cancelSupplier = cancelSupplier;
    this.timeSupplier = timeSupplier;
    this.autoEjectAndStow = autoEjectAndStow;
    this.autoEjectDurationSec = autoEjectDurationSec;
    this.stowExtensionTimeoutSec = stowExtensionTimeoutSec;
    this.stowArmTimeoutSec = stowArmTimeoutSec;
    this.extension = extension;
    this.pivot = pivot;
    this.wrist = wrist;
    this.intakeLeft = intakeLeft;
    this.intakeRight = intakeRight;
    addRequirements(extension, pivot, wrist, intakeLeft, intakeRight);
  }

  // ---------- Command 生命周期 ----------

  @Override
  public void initialize() {
    double now = timeSupplier.getAsDouble();
    stowExtensionTimedOut = false;
    extensionRetractAborted = false;
    stowArmTimedOut = false;
    retractForPivotTimedOut = false;
    pivotBeforeExtendTimedOut = false;
    pivotStallAborted = false;
    pivot.resetStallTimer();
    lastRetriggerPressed = !autoEjectAndStow && retriggerSupplier.getAsBoolean();
    enterStartState(now);
    logState(false);
  }

  @Override
  public void execute() {
    double now = timeSupplier.getAsDouble();
    boolean retriggerPressed = !autoEjectAndStow && retriggerSupplier.getAsBoolean();
    boolean retriggerRisingEdge = retriggerPressed && !lastRetriggerPressed;
    lastRetriggerPressed = retriggerPressed;

    boolean canceled = !autoEjectAndStow && cancelSupplier.getAsBoolean();
    boolean wantsEject = autoEjectAndStow || ejectSupplier.getAsBoolean();

    switch (state) {
      case RETRACT_FOR_PIVOT -> {
        stopRollers();
        if (canceled) {
          enterStowExtension(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandRetractExtensionOnly();
        if (extension.isSafeToPivot()) {
          stateEnteredTimeSec = now;
          pivot.resetStallTimer();
          boolean targetExtendsArm =
              targetLevel.extensionMeters > ExtensionConstants.SAFE_RETRACTED_THRESHOLD_METERS;
          state = (targetExtendsArm && !isPivotSafeToExtend()) ? State.PIVOT_BEFORE_EXTEND : State.AIM;
        } else if ((now - stateEnteredTimeSec)
            >= ScoreCoralCommandConstants.RETRACT_FOR_PIVOT_TIMEOUT_SEC) {
          retractForPivotTimedOut = true;
          extension.stop();
          state = State.DONE;
        }
      }

      case PIVOT_BEFORE_EXTEND -> {
        stopRollers();
        if (canceled) {
          enterStowExtension(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        // 低位贴地侧（< 25°）或后仰侧（> 95°）切向前伸档位时，先保持伸缩臂缩回（低位 Brake 防顶出），等 Pivot 进入安全区间再伸臂。
        extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
        if (pivot.hasValidPositionFeedback()) {
          pivot.setAngle(targetLevel.pivotDegrees);
        } else {
          pivot.stop();
        }
        if (!wrist.hasValidPositionFeedback()) {
          wrist.stop();
        } else if (pivot.hasValidPositionFeedback()
            && pivot.getAngleDegrees()
                >= ScoreCoralCommandConstants.SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES) {
          wrist.setAngle(targetLevel.wristDegrees);
        }
        if (isPivotSafeToExtend()) {
          stateEnteredTimeSec = now;
          state = State.AIM;
        } else if ((now - stateEnteredTimeSec)
            >= ScoreCoralCommandConstants.PIVOT_BEFORE_EXTEND_TIMEOUT_SEC) {
          pivotBeforeExtendTimedOut = true;
          pivot.handleMotionTimeout(pivot.getAngleDegrees());
          wrist.holdCurrentAngleOrStop();
          state = State.DONE;
        }
      }

      case AIM -> {
        if (canceled) {
          enterStowExtension(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandTargetArmPose();
        if (!autoEjectAndStow && wantsEject) {
          // 手控允许直接按 RB 吐球，不被三轴严格容差卡死。
          enterEject(now);
          break;
        }
        stopRollers();
        boolean ready =
            autoEjectAndStow
                ? (isAtAutoTargetPose() || isAutoArmReadyByFallback(now))
                : isAtTargetPose();
        if (ready) {
          stateEnteredTimeSec = now;
          state = State.READY;
        }
      }

      case READY -> {
        if (canceled) {
          enterStowExtension(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandTargetArmPose();
        if (wantsEject) {
          enterEject(now);
          break;
        }
        stopRollers();
      }

      case EJECT -> {
        if (canceled) {
          enterStowExtension(now);
          break;
        }
        if (!autoEjectAndStow && !wantsEject) {
          // 手控点按模式：松开 RB 立即停滚轮并安全分步收回。
          enterStowExtension(now);
          break;
        }
        if (autoEjectAndStow && (now - stateEnteredTimeSec) >= autoEjectDurationSec) {
          enterStowExtension(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandTargetArmPose();
        intakeLeft.set(targetLevel.ejectVolts);
        intakeRight.set(targetLevel.ejectVolts);
      }

      case STOW_EXTENSION -> {
        stopRollers();
        if (retriggerRisingEdge) {
          enterStartState(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandRetractExtensionOnly();
        if (extension.isSafeToPivot()) {
          enterStowArm(now);
        } else if ((now - stateEnteredTimeSec) >= stowExtensionTimeoutSec) {
          stowExtensionTimedOut = true;
          if (extension.isNearZeroForTimeoutPivot()) {
            enterStowArm(now);
          } else {
            extensionRetractAborted = true;
            extension.stop();
            state = State.DONE;
          }
        }
      }

      case STOW_ARM -> {
        stopRollers();
        if (retriggerRisingEdge) {
          enterStartState(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandStowArmPose();
        if (isAtStowPose()) {
          state = State.DONE;
        } else if ((now - stateEnteredTimeSec) >= stowArmTimeoutSec) {
          stowArmTimedOut = true;
          pivot.handleMotionTimeout(ScoreCoralCommandConstants.STOW_PIVOT_DEGREES);
          if (!wrist.isWithinAngleBand(
              ScoreCoralCommandConstants.STOW_WRIST_MIN_DEGREES,
              ScoreCoralCommandConstants.STOW_WRIST_MAX_DEGREES)) {
            wrist.handleMotionTimeout();
          }
          state = State.DONE;
        }
      }

      case DONE -> stopRollers();
    }

    logState(wantsEject);
  }

  @Override
  public boolean isFinished() {
    return state == State.DONE;
  }

  @Override
  public void end(boolean interrupted) {
    stopRollers();
    if (interrupted && state != State.DONE) {
      // 被抢占或取消时立即撤销硬件锁存的伸出与放置目标（如刚下发的 L4 0.95m），防止后续进入等待态仍继续动作。
      extension.stop();
      pivot.holdCurrentAngleOrStop();
      wrist.holdCurrentAngleOrStop();
    }
    Logger.recordOutput("ScoreCoral/EndReason", interrupted ? "interrupted" : "finished");
  }

  public State getState() {
    return state;
  }

  public CoralLevel getTargetLevel() {
    return targetLevel;
  }

  public boolean isPivotStallAborted() {
    return pivotStallAborted;
  }

  public boolean isExtensionRetractAborted() {
    return extensionRetractAborted;
  }

  // ---------- 状态切换与机构联动护栏 ----------

  /** 根据当前伸缩长度、反馈有效性与 Pivot 角度选择安全的起始状态，避免伸臂态翻转或反馈失联时转臂。 */
  private void enterStartState(double now) {
    stateEnteredTimeSec = now;
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;
    stowExtensionTimedOut = false;
    extensionRetractAborted = false;
    stowArmTimedOut = false;
    retractForPivotTimedOut = false;
    pivotBeforeExtendTimedOut = false;
    pivotStallAborted = false;
    pivot.resetStallTimer();
    boolean targetExtendsArm =
        targetLevel.extensionMeters > ExtensionConstants.SAFE_RETRACTED_THRESHOLD_METERS;
    if (!extension.hasValidPositionFeedback()
        || (targetLevel.retractExtensionBeforePivot && !extension.isSafeToPivot())) {
      captureRetractHoldAngles();
      state = State.RETRACT_FOR_PIVOT;
      commandRetractExtensionOnly();
    } else if (targetExtendsArm && !isPivotSafeToExtend()) {
      state = State.PIVOT_BEFORE_EXTEND;
    } else {
      state = State.AIM;
    }
  }

  private boolean isPivotSafeToExtend() {
    if (!pivot.hasValidPositionFeedback()) {
      return false;
    }
    double angle = pivot.getAngleDegrees();
    return angle >= ScoreCoralCommandConstants.SAFE_EXTEND_MIN_PIVOT_DEGREES
        && angle <= ScoreCoralCommandConstants.SAFE_EXTEND_MAX_PIVOT_DEGREES;
  }

  private void enterEject(double now) {
    stateEnteredTimeSec = now;
    intakeLeft.set(targetLevel.ejectVolts);
    intakeRight.set(targetLevel.ejectVolts);
    state = State.EJECT;
  }

  private void enterStowExtension(double now) {
    stopRollers();
    stowExtensionTimedOut = false;
    extensionRetractAborted = false;
    stateEnteredTimeSec = now;
    pivot.resetStallTimer();
    captureRetractHoldAngles();
    commandRetractExtensionOnly();
    state = State.STOW_EXTENSION;
  }

  private void enterStowArm(double now) {
    stateEnteredTimeSec = now;
    pivot.resetStallTimer();
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;
    commandStowArmPose();
    state = State.STOW_ARM;
  }

  private void abortOnPivotStall() {
    stopRollers();
    pivotStallAborted = true;
    // 故障退出时三轴同步切入 Brake 停机，彻底撤销 Extension 伸出与 Wrist 闭环目标。
    pivot.stopForStall();
    extension.stop();
    wrist.stop();
    state = State.DONE;
  }

  private void captureRetractHoldAngles() {
    retractHoldPivotDeg = pivot.hasValidPositionFeedback() ? pivot.getAngleDegrees() : Double.NaN;
    retractHoldWristDeg = wrist.hasValidPositionFeedback() ? wrist.getAngleDegrees() : Double.NaN;
  }

  private void commandRetractExtensionOnly() {
    extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
    if (!Double.isNaN(retractHoldPivotDeg) && pivot.hasValidPositionFeedback()) {
      pivot.setAngle(retractHoldPivotDeg);
    } else {
      pivot.stop();
    }
    if (!Double.isNaN(retractHoldWristDeg) && wrist.hasValidPositionFeedback()) {
      wrist.setAngle(retractHoldWristDeg);
    } else {
      wrist.stop();
    }
  }

  /** 驱动收回姿态：低位防伸缩臂顶出，Pivot 反馈有效且离地后再收 Wrist，防止手腕抢先回翻顶地。 */
  private void commandStowArmPose() {
    extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
    if (pivot.hasValidPositionFeedback()) {
      pivot.setAngle(ScoreCoralCommandConstants.STOW_PIVOT_DEGREES);
    } else {
      pivot.stop();
    }
    if (!wrist.hasValidPositionFeedback()) {
      wrist.stop();
    } else if (pivot.hasValidPositionFeedback()
        && pivot.getAngleDegrees() >= ScoreCoralCommandConstants.SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES) {
      wrist.setAngle(ScoreCoralCommandConstants.STOW_WRIST_DEGREES);
    }
  }

  /** 驱动目标档位姿态：目标伸缩为 0 时低位采用 Brake 防顶出，每轴按有效反馈决定输出。 */
  private void commandTargetArmPose() {
    if (targetLevel.extensionMeters <= 1e-6) {
      extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
    } else if (extension.hasValidPositionFeedback() && isPivotSafeToExtend()) {
      extension.setMeters(targetLevel.extensionMeters);
    } else {
      extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
    }
    if (pivot.hasValidPositionFeedback()) {
      pivot.setAngle(targetLevel.pivotDegrees);
    } else {
      pivot.stop();
    }
    if (!wrist.hasValidPositionFeedback()) {
      wrist.stop();
    } else if (pivot.hasValidPositionFeedback()
        && pivot.getAngleDegrees() >= ScoreCoralCommandConstants.SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES) {
      wrist.setAngle(targetLevel.wristDegrees);
    }
  }

  private boolean isAtTargetPose() {
    return extension.atMeters(targetLevel.extensionMeters)
        && pivot.atAngle(targetLevel.pivotDegrees)
        && wrist.atAngle(targetLevel.wristDegrees);
  }

  private boolean isAtAutoTargetPose() {
    return extension.atMeters(
            targetLevel.extensionMeters,
            ScoreCoralCommandConstants.AUTO_READY_EXTENSION_TOLERANCE_METERS)
        && pivot.atAngle(
            targetLevel.pivotDegrees, ScoreCoralCommandConstants.AUTO_READY_PIVOT_TOLERANCE_DEG)
        && wrist.atAngle(
            targetLevel.wristDegrees, ScoreCoralCommandConstants.AUTO_READY_WRIST_TOLERANCE_DEG);
  }

  private boolean isAutoArmReadyByFallback(double now) {
    if ((now - stateEnteredTimeSec) < ScoreCoralCommandConstants.AUTO_SETTLE_FALLBACK_TIMEOUT_SEC) {
      return false;
    }
    return extension.atMeters(
            targetLevel.extensionMeters,
            ScoreCoralCommandConstants.AUTO_FALLBACK_EXTENSION_TOLERANCE_METERS)
        && pivot.atAngle(
            targetLevel.pivotDegrees, ScoreCoralCommandConstants.AUTO_FALLBACK_PIVOT_TOLERANCE_DEG)
        && wrist.atAngle(
            targetLevel.wristDegrees,
            ScoreCoralCommandConstants.AUTO_FALLBACK_WRIST_TOLERANCE_DEG);
  }

  private boolean isAtStowPose() {
    return extension.atMeters(
            ScoreCoralCommandConstants.STOW_EXTENSION_METERS,
            ScoreCoralCommandConstants.STOW_EXTENSION_TOLERANCE_METERS)
        && pivot.atAngle(
            ScoreCoralCommandConstants.STOW_PIVOT_DEGREES,
            ScoreCoralCommandConstants.STOW_PIVOT_TOLERANCE_DEG)
        && wrist.isWithinAngleBand(
            ScoreCoralCommandConstants.STOW_WRIST_MIN_DEGREES,
            ScoreCoralCommandConstants.STOW_WRIST_MAX_DEGREES);
  }

  private void stopRollers() {
    intakeLeft.stop();
    intakeRight.stop();
  }

  private void logState(boolean ejectPressed) {
    Logger.recordOutput("ScoreCoral/Level", targetLevel.name());
    Logger.recordOutput("ScoreCoral/State", state.name());
    Logger.recordOutput("ScoreCoral/EjectPressed", ejectPressed);
    Logger.recordOutput("ScoreCoral/EjectVolts", targetLevel.ejectVolts);
    Logger.recordOutput("ScoreCoral/AtTarget", isAtTargetPose());
    Logger.recordOutput("ScoreCoral/StowExtensionTimedOut", stowExtensionTimedOut);
    Logger.recordOutput("ScoreCoral/ExtensionRetractAborted", extensionRetractAborted);
    Logger.recordOutput("ScoreCoral/StowArmTimedOut", stowArmTimedOut);
    Logger.recordOutput("ScoreCoral/RetractForPivotTimedOut", retractForPivotTimedOut);
    Logger.recordOutput("ScoreCoral/PivotBeforeExtendTimedOut", pivotBeforeExtendTimedOut);
    Logger.recordOutput("ScoreCoral/PivotStallAborted", pivotStallAborted);
    Logger.recordOutput(
        "ScoreCoral/ExtensionErrorMeters", targetLevel.extensionMeters - extension.getMeters());
    Logger.recordOutput(
        "ScoreCoral/PivotErrorDeg", targetLevel.pivotDegrees - pivot.getAngleDegrees());
    Logger.recordOutput(
        "ScoreCoral/WristErrorDeg", targetLevel.wristDegrees - wrist.getAngleDegrees());
  }
}
