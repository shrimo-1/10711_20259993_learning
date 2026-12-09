package frc.robot.commands.IntakeInCommand;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants;
import frc.robot.subsystems.canrange.CanRangeBackMiddle;
import frc.robot.subsystems.extension.Extension;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.intake.IntakeHorizontal;
import frc.robot.subsystems.intake.IntakeLeft;
import frc.robot.subsystems.intake.IntakeRight;
import frc.robot.subsystems.pivot.Pivot;
import frc.robot.subsystems.wrist.Wrist;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Coral 吸取状态机命令：
 * RETRACT_FOR_INTAKE (按需) -> INTAKING -> HOLDING (检测到 Coral 后锁存) -> RETRACTING -> DONE
 *
 * RETRACT_FOR_INTAKE 阶段即使中途松手也必须先等伸缩臂缩回安全阈值，绝不带长臂翻转 Pivot；
 * 松开吸球键后进入 RETRACTING，先停滚轮并抬起 Pivot，等 Pivot >= 20° 离地后再收回 Wrist，
 * 并通过 Pivot 子系统共用堵转计时器与超时停机保护避免卡点烧电机。
 */
public class IntakeInCommand extends Command {
  public enum State {
    /** 伸缩臂未完全缩回时先缩回，此阶段绝不转动 Pivot。 */
    RETRACT_FOR_INTAKE,
    /** 下放至贴地吸球姿态并开启三组滚轮，直至后中 CANrange 检测到 Coral。 */
    INTAKING,
    /** 检测到 Coral 后锁存停滚轮并微抬至保持姿态，继续按住按键不会重复吸取。 */
    HOLDING,
    /** 松开按键后先停滚轮抬 Pivot，待 Pivot >= 20° 离地后再收 Wrist 至结束姿态。 */
    RETRACTING,
    /** 安全收回完成或保护中止，命令结束。 */
    DONE
  }

  // ---------- 子系统与运行模式 ----------

  private final Extension extension;
  private final Pivot pivot;
  private final Wrist wrist;
  private final IntakeHorizontal intakeHorizontal;
  private final IntakeLeft intakeLeft;
  private final IntakeRight intakeRight;
  private final CanRangeBackMiddle backMiddleSensor;
  private final BooleanSupplier intakeHeldSupplier;
  private final DoubleSupplier timeSupplier;
  private final double retractTimeoutSec;
  private final boolean liftArmOnInterrupt;

  private double retractForIntakeEnteredTimeSec = Double.NaN;
  private double retractEnteredTimeSec = Double.NaN;
  private double retractHoldPivotDeg = Double.NaN;
  private double retractHoldWristDeg = Double.NaN;
  private boolean extensionRetractAborted = false;
  private boolean retractTimedOut = false;
  private boolean pivotStallAborted = false;
  private State state = State.INTAKING;

  /** 自动模式：外部超时中断时安全抬臂归位至 END 位姿。 */
  public IntakeInCommand() {
    this(
        () -> true,
        IntakeInCommandConstants.RETRACT_TIMEOUT_SEC,
        true,
        Extension.mInstance,
        Pivot.mInstance,
        Wrist.mInstance,
        IntakeHorizontal.mInstance,
        IntakeLeft.mInstance,
        IntakeRight.mInstance,
        CanRangeBackMiddle.mInstance);
  }

  /** 手控模式：松开按键走内部 RETRACTING -> DONE 安全抬臂；被其他命令抢占时不覆写接管姿态。 */
  public IntakeInCommand(BooleanSupplier intakeHeldSupplier) {
    this(
        intakeHeldSupplier,
        IntakeInCommandConstants.RETRACT_TIMEOUT_SEC,
        false,
        Extension.mInstance,
        Pivot.mInstance,
        Wrist.mInstance,
        IntakeHorizontal.mInstance,
        IntakeLeft.mInstance,
        IntakeRight.mInstance,
        CanRangeBackMiddle.mInstance);
  }

  public IntakeInCommand(
      BooleanSupplier intakeHeldSupplier,
      double retractTimeoutSec,
      Extension extension,
      Pivot pivot,
      Wrist wrist,
      IntakeHorizontal intakeHorizontal,
      IntakeLeft intakeLeft,
      IntakeRight intakeRight,
      CanRangeBackMiddle backMiddleSensor) {
    this(
        intakeHeldSupplier,
        retractTimeoutSec,
        false,
        extension,
        pivot,
        wrist,
        intakeHorizontal,
        intakeLeft,
        intakeRight,
        backMiddleSensor);
  }

  public IntakeInCommand(
      BooleanSupplier intakeHeldSupplier,
      double retractTimeoutSec,
      boolean liftArmOnInterrupt,
      Extension extension,
      Pivot pivot,
      Wrist wrist,
      IntakeHorizontal intakeHorizontal,
      IntakeLeft intakeLeft,
      IntakeRight intakeRight,
      CanRangeBackMiddle backMiddleSensor) {
    this(
        intakeHeldSupplier,
        Timer::getFPGATimestamp,
        retractTimeoutSec,
        liftArmOnInterrupt,
        extension,
        pivot,
        wrist,
        intakeHorizontal,
        intakeLeft,
        intakeRight,
        backMiddleSensor);
  }

  public IntakeInCommand(
      BooleanSupplier intakeHeldSupplier,
      DoubleSupplier timeSupplier,
      double retractTimeoutSec,
      boolean liftArmOnInterrupt,
      Extension extension,
      Pivot pivot,
      Wrist wrist,
      IntakeHorizontal intakeHorizontal,
      IntakeLeft intakeLeft,
      IntakeRight intakeRight,
      CanRangeBackMiddle backMiddleSensor) {
    this.intakeHeldSupplier = intakeHeldSupplier;
    this.timeSupplier = timeSupplier;
    this.retractTimeoutSec = retractTimeoutSec;
    this.liftArmOnInterrupt = liftArmOnInterrupt;
    this.extension = extension;
    this.pivot = pivot;
    this.wrist = wrist;
    this.intakeHorizontal = intakeHorizontal;
    this.intakeLeft = intakeLeft;
    this.intakeRight = intakeRight;
    this.backMiddleSensor = backMiddleSensor;
    addRequirements(extension, pivot, wrist, intakeHorizontal, intakeLeft, intakeRight);
  }

  @Override
  public void initialize() {
    double now = timeSupplier.getAsDouble();
    retractForIntakeEnteredTimeSec = Double.NaN;
    retractEnteredTimeSec = Double.NaN;
    extensionRetractAborted = false;
    retractTimedOut = false;
    pivotStallAborted = false;
    pivot.resetStallTimer();
    if (!extension.isSafeToPivot()) {
      retractForIntakeEnteredTimeSec = now;
      captureRetractHoldAngles();
      state = State.RETRACT_FOR_INTAKE;
      commandRetractExtensionOnly();
    } else if (backMiddleSensor.hasGamePiece()) {
      state = State.HOLDING;
    } else {
      state = State.INTAKING;
    }
    logState();
  }

  @Override
  public void execute() {
    double now = timeSupplier.getAsDouble();
    boolean intakeHeld = intakeHeldSupplier.getAsBoolean();

    switch (state) {
      case RETRACT_FOR_INTAKE -> {
        stopAllRollers();
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandRetractExtensionOnly();
        if (extension.isSafeToPivot()) {
          if (!intakeHeld) {
            enterRetracting(now);
          } else {
            pivot.resetStallTimer();
            state = backMiddleSensor.hasGamePiece() ? State.HOLDING : State.INTAKING;
          }
        } else if (!Double.isNaN(retractForIntakeEnteredTimeSec)
            && (now - retractForIntakeEnteredTimeSec)
                >= ScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC) {
          if (!intakeHeld && extension.isNearZeroForTimeoutPivot()) {
            enterRetracting(now);
          } else {
            extensionRetractAborted = true;
            extension.stop();
            state = State.DONE;
          }
        }
      }

      case INTAKING -> {
        if (!intakeHeld) {
          enterRetracting(now);
        } else if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
        } else if (backMiddleSensor.hasGamePiece()) {
          pivot.resetStallTimer();
          state = State.HOLDING;
          applySafeLiftOutputs(
              IntakeInCommandConstants.HOLD_PIVOT_DEGREES,
              IntakeInCommandConstants.HOLD_WRIST_DEGREES);
        } else {
          extension.in();
          if (pivot.hasValidPositionFeedback()) {
            pivot.setAngle(IntakeInCommandConstants.INTAKE_PIVOT_DEGREES);
          } else {
            pivot.stop();
          }
          if (wrist.hasValidPositionFeedback()) {
            wrist.setAngle(IntakeInCommandConstants.INTAKE_WRIST_DEGREES);
          } else {
            wrist.stop();
          }
          intakeHorizontal.in();
          intakeLeft.set(IntakeConstants.INTAKE_ROLLER_VOLTS);
          intakeRight.set(IntakeConstants.INTAKE_ROLLER_VOLTS);
        }
      }

      case HOLDING -> {
        if (!intakeHeld) {
          enterRetracting(now);
        } else if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
        } else {
          applySafeLiftOutputs(
              IntakeInCommandConstants.HOLD_PIVOT_DEGREES,
              IntakeInCommandConstants.HOLD_WRIST_DEGREES);
        }
      }

      case RETRACTING -> {
        if (intakeHeld && extension.isSafeToPivot()) {
          retractEnteredTimeSec = Double.NaN;
          pivot.resetStallTimer();
          state = backMiddleSensor.hasGamePiece() ? State.HOLDING : State.INTAKING;
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        applySafeLiftOutputs(
            IntakeInCommandConstants.END_PIVOT_DEGREES, IntakeInCommandConstants.END_WRIST_DEGREES);
        boolean atEndPose =
            pivot.atAngle(
                    IntakeInCommandConstants.END_PIVOT_DEGREES,
                    ScoreCoralCommandConstants.STOW_PIVOT_TOLERANCE_DEG)
                && wrist.isWithinAngleBand(
                    ScoreCoralCommandConstants.STOW_WRIST_MIN_DEGREES,
                    ScoreCoralCommandConstants.STOW_WRIST_MAX_DEGREES);
        boolean timedOut =
            !Double.isNaN(retractEnteredTimeSec)
                && (now - retractEnteredTimeSec) >= retractTimeoutSec;
        if (atEndPose) {
          state = State.DONE;
        } else if (timedOut) {
          retractTimedOut = true;
          pivot.handleMotionTimeout(IntakeInCommandConstants.END_PIVOT_DEGREES);
          if (!wrist.isWithinAngleBand(
              ScoreCoralCommandConstants.STOW_WRIST_MIN_DEGREES,
              ScoreCoralCommandConstants.STOW_WRIST_MAX_DEGREES)) {
            wrist.handleMotionTimeout();
          }
          state = State.DONE;
        }
      }

      case DONE -> stopAllRollers();
    }

    logState();
  }

  @Override
  public boolean isFinished() {
    return state == State.DONE;
  }

  @Override
  public void end(boolean interrupted) {
    stopAllRollers();
    if (interrupted && liftArmOnInterrupt) {
      if (extension.isSafeToPivot()) {
        applySafeLiftOutputs(
            IntakeInCommandConstants.END_PIVOT_DEGREES, IntakeInCommandConstants.END_WRIST_DEGREES);
      } else {
        extension.retract();
      }
    }
  }

  public State getState() {
    return state;
  }

  public boolean isPivotStallAborted() {
    return pivotStallAborted;
  }

  public boolean isExtensionRetractAborted() {
    return extensionRetractAborted;
  }

  // ---------- 状态切换与安全抬臂辅助 ----------

  private void enterRetracting(double now) {
    retractEnteredTimeSec = now;
    pivot.resetStallTimer();
    state = State.RETRACTING;
    applySafeLiftOutputs(
        IntakeInCommandConstants.END_PIVOT_DEGREES, IntakeInCommandConstants.END_WRIST_DEGREES);
  }

  private void abortOnPivotStall() {
    stopAllRollers();
    pivotStallAborted = true;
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

  /** 安全抬臂输出：低位 Brake 防伸缩臂顶出、停全滚轮、抬起 Pivot，仅在 Pivot 反馈有效且离地后才收回 Wrist。 */
  private void applySafeLiftOutputs(double targetPivotDegrees, double targetWristDegrees) {
    extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
    stopAllRollers();
    if (pivot.hasValidPositionFeedback()) {
      pivot.setAngle(targetPivotDegrees);
    } else {
      pivot.stop();
    }
    if (!wrist.hasValidPositionFeedback()) {
      wrist.stop();
    } else if (pivot.hasValidPositionFeedback()
        && pivot.getAngleDegrees()
            >= IntakeInCommandConstants.SAFE_WRIST_RETRACT_MIN_PIVOT_DEGREES) {
      wrist.setAngle(targetWristDegrees);
    }
  }

  private void stopAllRollers() {
    intakeHorizontal.stop();
    intakeLeft.stop();
    intakeRight.stop();
  }

  private void logState() {
    Logger.recordOutput("IntakeIn/State", state.name());
    Logger.recordOutput("IntakeIn/SensorTriggered", backMiddleSensor.hasGamePiece());
    Logger.recordOutput("IntakeIn/ExtensionRetractAborted", extensionRetractAborted);
    Logger.recordOutput("IntakeIn/RetractTimedOut", retractTimedOut);
    Logger.recordOutput("IntakeIn/PivotStallAborted", pivotStallAborted);
  }
}
