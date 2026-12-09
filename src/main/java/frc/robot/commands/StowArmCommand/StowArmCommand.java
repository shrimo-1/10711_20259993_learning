package frc.robot.commands.StowArmCommand;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants;
import frc.robot.subsystems.extension.Extension;
import frc.robot.subsystems.intake.IntakeHorizontal;
import frc.robot.subsystems.intake.IntakeLeft;
import frc.robot.subsystems.intake.IntakeRight;
import frc.robot.subsystems.pivot.Pivot;
import frc.robot.subsystems.wrist.Wrist;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * 机构安全收起状态机（供 Robot.teleopInit() 等安全归位场景使用）：
 * STOW_EXTENSION (按需先缩臂) -> STOW_ARM (Pivot 离地后再收 Wrist，含堵转与超时停机保护) -> DONE
 *
 * 仅占用机械臂与全组滚轮子系统，不占用底盘。低位（Pivot < 15°）采用带滞回的 Brake 保持防止伸缩臂顶出；
 * 缩臂超时若仍处于真实伸出态（> 0.20m）直接停机报故障，绝不带长臂强掰 Pivot；
 * Pivot 堵转超 0.6s 立即停机保护电机；收臂超时若未堵转且在线则保持闭环维持 60°（由 Pivot 后台守卫防卡死），绝不半空断力砸臂。
 */
public class StowArmCommand extends Command {
  public enum State {
    /** 先停全组滚轮并缩回伸缩臂至安全阈值内，此阶段不驱动 Pivot 与 Wrist。 */
    STOW_EXTENSION,
    /** 伸缩臂已安全缩回，抬升/归位 Pivot 至 60°，待 Pivot >= 20° 离地后再将 Wrist 收至 30°。 */
    STOW_ARM,
    /** 三轴安全收起完成或保护中止，命令结束。 */
    DONE
  }

  private final Extension extension;
  private final Pivot pivot;
  private final Wrist wrist;
  private final IntakeHorizontal intakeHorizontal;
  private final IntakeLeft intakeLeft;
  private final IntakeRight intakeRight;
  private final DoubleSupplier timeSupplier;
  private final double stowExtensionTimeoutSec;
  private final double stowArmTimeoutSec;

  private State state = State.STOW_EXTENSION;
  private double stateEnteredTimeSec = 0.0;
  private double retractHoldPivotDeg = Double.NaN;
  private double retractHoldWristDeg = Double.NaN;
  private boolean stowExtensionTimedOut = false;
  private boolean extensionRetractAborted = false;
  private boolean stowArmTimedOut = false;
  private boolean pivotStallAborted = false;

  public StowArmCommand() {
    this(
        Extension.mInstance,
        Pivot.mInstance,
        Wrist.mInstance,
        IntakeHorizontal.mInstance,
        IntakeLeft.mInstance,
        IntakeRight.mInstance,
        Timer::getFPGATimestamp,
        ScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
        ScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC);
  }

  public StowArmCommand(
      Extension extension,
      Pivot pivot,
      Wrist wrist,
      IntakeHorizontal intakeHorizontal,
      IntakeLeft intakeLeft,
      IntakeRight intakeRight,
      DoubleSupplier timeSupplier,
      double stowExtensionTimeoutSec,
      double stowArmTimeoutSec) {
    this.extension = extension;
    this.pivot = pivot;
    this.wrist = wrist;
    this.intakeHorizontal = intakeHorizontal;
    this.intakeLeft = intakeLeft;
    this.intakeRight = intakeRight;
    this.timeSupplier = timeSupplier;
    this.stowExtensionTimeoutSec = stowExtensionTimeoutSec;
    this.stowArmTimeoutSec = stowArmTimeoutSec;
    addRequirements(extension, pivot, wrist, intakeHorizontal, intakeLeft, intakeRight);
  }

  @Override
  public void initialize() {
    double now = timeSupplier.getAsDouble();
    stateEnteredTimeSec = now;
    stowExtensionTimedOut = false;
    extensionRetractAborted = false;
    stowArmTimedOut = false;
    pivotStallAborted = false;
    pivot.resetStallTimer();
    stopRollers();

    if (extension.isSafeToPivot()) {
      state = State.STOW_ARM;
      commandStowArmPose();
    } else {
      captureRetractHoldAngles();
      state = State.STOW_EXTENSION;
      commandRetractExtensionOnly();
    }
    logState();
  }

  @Override
  public void execute() {
    double now = timeSupplier.getAsDouble();
    stopRollers();

    switch (state) {
      case STOW_EXTENSION -> {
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

      case DONE -> {}
    }

    logState();
  }

  @Override
  public boolean isFinished() {
    return state == State.DONE;
  }

  @Override
  public void end(boolean interrupted) {
    stopRollers();
    Logger.recordOutput("StowArm/EndReason", interrupted ? "interrupted" : "finished");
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

  private void enterStowArm(double now) {
    stateEnteredTimeSec = now;
    pivot.resetStallTimer();
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;
    state = State.STOW_ARM;
    commandStowArmPose();
  }

  private void abortOnPivotStall() {
    stopRollers();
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
    intakeHorizontal.stop();
    intakeLeft.stop();
    intakeRight.stop();
  }

  private void logState() {
    Logger.recordOutput("StowArm/State", state.name());
    Logger.recordOutput("StowArm/StowExtensionTimedOut", stowExtensionTimedOut);
    Logger.recordOutput("StowArm/ExtensionRetractAborted", extensionRetractAborted);
    Logger.recordOutput("StowArm/StowArmTimedOut", stowArmTimedOut);
    Logger.recordOutput("StowArm/PivotStallAborted", pivotStallAborted);
  }
}
