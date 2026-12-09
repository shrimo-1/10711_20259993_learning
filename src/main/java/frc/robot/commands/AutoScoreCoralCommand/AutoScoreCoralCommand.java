package frc.robot.commands.AutoScoreCoralCommand;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants.BranchSide;
import frc.robot.commands.AutoScoreCoralCommand.ReefTargetResolver.ResolvedTarget;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants.CoralLevel;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.extension.Extension;
import frc.robot.subsystems.intake.IntakeLeft;
import frc.robot.subsystems.intake.IntakeRight;
import frc.robot.subsystems.pivot.Pivot;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.wrist.Wrist;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * 单 Command 360° 全局位姿全自动 Coral 放置状态机（第一阶段支持 L2 / L3 与 LT 左支杆 / RT 右支杆）：
 * RETRACT_BEFORE_APPROACH (按需) -> WAIT_FOR_LOCALIZATION (按需) -> APPROACHING (全局位姿对准 + 带航向保护并行预抬/伸展)
 * -> EJECTING (锁轮自动吐球) -> STOW_EXTENSION -> STOW_ARM -> DONE
 *
 * 安全与操控特性：
 * - 依赖底盘 MegaTag2 + 里程计全场定位与 2025 AndyMark 场地地图，支持背对、侧对等任意朝向启动；
 * - 伸臂态切入时先在 RETRACT_BEFORE_APPROACH 原地保姿缩臂，绝不带长臂翻转 Pivot；
 * - 大偏角转身期间（> 45°）机械臂保持低重心收拢，不提前预抬扫掠；
 * - 在非自动对准阶段持续透传手控驾驶；任意时刻松开 LT/RT 或按 POV Down 立即停滚轮并安全分步收回。
 */
public class AutoScoreCoralCommand extends Command {
  public enum State {
    /** 启动时伸缩臂未缩回安全阈值，先缩臂（绝不转 Pivot），底盘保持手控。 */
    RETRACT_BEFORE_APPROACH,
    /** 上电尚未完成至少一次视觉地图初始化，等待定位锚定（期间底盘透传手控）。 */
    WAIT_FOR_LOCALIZATION,
    /** 底盘按全局位姿与 360° 防撞退距逼近目标支杆，机械臂按带滞回的距离与航向窗口并行预抬/伸展。 */
    APPROACHING,
    /** 底盘 X-Brake 锁轮且三轴到位，驱动滚轮自动吐出 Coral。 */
    EJECTING,
    /** 安全收回第一步：停滚轮、先将伸缩臂缩回安全阈值以内，底盘立即交还手控可边撤边收。 */
    STOW_EXTENSION,
    /** 安全收回第二步：归位 Pivot 与 Wrist（Pivot >= 20° 离地后再收 Wrist），底盘保持手控。 */
    STOW_ARM,
    /** 全自动放置或安全中止收回全部完成，命令结束。 */
    DONE
  }

  // ---------- 外部依赖与配置 ----------

  private final BranchSide branchSide;
  private final Supplier<CoralLevel> levelSupplier;
  private final BooleanSupplier triggerHeldSupplier;
  private final BooleanSupplier cancelSupplier;
  private final Supplier<Pose2d> poseSupplier;
  private final Supplier<ChassisSpeeds> fieldSpeedSupplier;
  private final BooleanSupplier localizationReadySupplier;
  private final Function<Pose2d, ResolvedTarget> targetResolver;
  private final DoubleSupplier timeSupplier;
  private final Consumer<ChassisSpeeds> fieldSpeedConsumer;
  private final Runnable brakeAction;
  private final Runnable idleAction;
  private final Runnable manualDriveAction;
  private final double autoEjectDurationSec;
  private final double stowExtensionTimeoutSec;
  private final double stowArmTimeoutSec;

  private final Extension extension;
  private final Pivot pivot;
  private final Wrist wrist;
  private final IntakeLeft intakeLeft;
  private final IntakeRight intakeRight;

  private final CoralTargetController targetController = new CoralTargetController();

  // ---------- 运行期状态变量 ----------

  private CoralLevel activeLevel = AutoScoreCoralCommandConstants.DEFAULT_LEVEL;
  private State state = State.WAIT_FOR_LOCALIZATION;
  private double cycleStartTimeSec = 0.0;
  private double stateEnteredTimeSec = 0.0;
  private boolean lastTriggerHeld = false;
  private boolean driveAligned = false;
  private double driveAlignedSinceSec = Double.NaN;
  private double extendLatchedSinceSec = Double.NaN;
  private double armReadySettleSinceSec = Double.NaN;
  private double retractHoldPivotDeg = Double.NaN;
  private double retractHoldWristDeg = Double.NaN;
  private boolean preStageLatched = false;
  private boolean preStageExitedToStow = false;
  private boolean extendLatched = false;
  private boolean armReadyByFallback = false;
  private boolean armReadyTimedOut = false;
  private String armReadyTimeoutReason = "NONE";
  private boolean stowExtensionTimedOut = false;
  private boolean extensionRetractAborted = false;
  private boolean armFeedbackAborted = false;
  private boolean stowArmTimedOut = false;
  private boolean pivotStallAborted = false;
  private String armStage = "HOLD_RETRACTED";

  // ---------- 构造器 ----------

  public AutoScoreCoralCommand(
      CommandSwerveDrivetrain drivetrain,
      Vision vision,
      BranchSide branchSide,
      Supplier<CoralLevel> levelSupplier,
      BooleanSupplier triggerHeldSupplier,
      BooleanSupplier cancelSupplier,
      Runnable manualDriveAction) {
    this(
        branchSide,
        levelSupplier,
        triggerHeldSupplier,
        cancelSupplier,
        drivetrain::getPose,
        drivetrain::getFieldRelativeSpeeds,
        vision::isPoseInitialized,
        pose ->
            ReefTargetResolver.resolveTarget(
                pose,
                branchSide,
                AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS,
                AutoScoreCoralCommandConstants.PRACTICE_SINGLE_TAG_MODE),
        Timer::getFPGATimestamp,
        createFieldSpeedConsumer(drivetrain),
        createBrakeAction(drivetrain),
        createIdleAction(drivetrain),
        manualDriveAction,
        AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
        AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
        AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
        Extension.mInstance,
        Pivot.mInstance,
        Wrist.mInstance,
        IntakeLeft.mInstance,
        IntakeRight.mInstance);
    addRequirements(drivetrain);
  }

  /** 便于离线单元测试注入模拟位姿、定位状态、目标解析、手控透传与机构子系统的构造器。 */
  public AutoScoreCoralCommand(
      BranchSide branchSide,
      Supplier<CoralLevel> levelSupplier,
      BooleanSupplier triggerHeldSupplier,
      BooleanSupplier cancelSupplier,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> fieldSpeedSupplier,
      BooleanSupplier localizationReadySupplier,
      Function<Pose2d, ResolvedTarget> targetResolver,
      DoubleSupplier timeSupplier,
      Consumer<ChassisSpeeds> fieldSpeedConsumer,
      Runnable brakeAction,
      Runnable idleAction,
      Runnable manualDriveAction,
      double autoEjectDurationSec,
      double stowExtensionTimeoutSec,
      double stowArmTimeoutSec,
      Extension extension,
      Pivot pivot,
      Wrist wrist,
      IntakeLeft intakeLeft,
      IntakeRight intakeRight) {
    this.branchSide = branchSide;
    this.levelSupplier = levelSupplier;
    this.triggerHeldSupplier = triggerHeldSupplier;
    this.cancelSupplier = cancelSupplier;
    this.poseSupplier = poseSupplier;
    this.fieldSpeedSupplier = fieldSpeedSupplier;
    this.localizationReadySupplier = localizationReadySupplier;
    this.targetResolver = targetResolver;
    this.timeSupplier = timeSupplier;
    this.fieldSpeedConsumer = fieldSpeedConsumer;
    this.brakeAction = brakeAction;
    this.idleAction = idleAction;
    this.manualDriveAction = manualDriveAction != null ? manualDriveAction : idleAction;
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

  private static Consumer<ChassisSpeeds> createFieldSpeedConsumer(
      CommandSwerveDrivetrain drivetrain) {
    SwerveRequest.FieldCentric fieldDrive =
        new SwerveRequest.FieldCentric()
            .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
            .withDriveRequestType(DriveRequestType.Velocity);
    return speeds ->
        drivetrain.setControl(
            fieldDrive
                .withVelocityX(speeds.vxMetersPerSecond)
                .withVelocityY(speeds.vyMetersPerSecond)
                .withRotationalRate(speeds.omegaRadiansPerSecond));
  }

  private static Runnable createBrakeAction(CommandSwerveDrivetrain drivetrain) {
    SwerveRequest.SwerveDriveBrake brakeRequest = new SwerveRequest.SwerveDriveBrake();
    return () -> drivetrain.setControl(brakeRequest);
  }

  private static Runnable createIdleAction(CommandSwerveDrivetrain drivetrain) {
    SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();
    return () -> drivetrain.setControl(idleRequest);
  }

  // ---------- Command 生命周期 ----------

  @Override
  public void initialize() {
    double now = timeSupplier.getAsDouble();
    Pose2d pose = poseSupplier.get();
    ChassisSpeeds fieldSpeeds = fieldSpeedSupplier.get();
    lastTriggerHeld = triggerHeldSupplier.getAsBoolean();
    restartApproachSession(now, pose, fieldSpeeds);
    logOutputs(pose, 0.0, 0.0, 0.0);
  }

  @Override
  public void execute() {
    double now = timeSupplier.getAsDouble();
    Pose2d pose = poseSupplier.get();
    ChassisSpeeds fieldSpeeds = fieldSpeedSupplier.get();
    boolean triggerHeld = triggerHeldSupplier.getAsBoolean();
    boolean triggerRisingEdge = triggerHeld && !lastTriggerHeld;
    lastTriggerHeld = triggerHeld;
    boolean canceled = cancelSupplier.getAsBoolean();

    double vx = 0.0;
    double vy = 0.0;
    double omega = 0.0;

    switch (state) {
      case RETRACT_BEFORE_APPROACH -> {
        stopRollers();
        manualDriveAction.run();
        if (!triggerHeld || canceled) {
          enterStowExtension(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandRetractExtensionOnly();
        armStage = "RETRACT_BEFORE_APPROACH";
        if (extension.isSafeToPivot()) {
          if (tryLockGlobalTarget(now, pose, fieldSpeeds)) {
            state = State.APPROACHING;
          } else {
            enterWaitForLocalization(now);
          }
        } else if ((now - stateEnteredTimeSec) >= stowExtensionTimeoutSec) {
          stowExtensionTimedOut = true;
          extensionRetractAborted = true;
          extension.stop();
          state = State.DONE;
        }
      }

      case WAIT_FOR_LOCALIZATION -> {
        stopRollers();
        manualDriveAction.run();
        if (!triggerHeld || canceled) {
          if (extension.isSafeToPivot()) {
            commandRetractExtensionOnly();
            state = State.DONE;
          } else {
            enterStowExtension(now);
          }
          break;
        }
        if (!extension.isSafeToPivot()) {
          enterRetractBeforeApproach(now);
          break;
        }
        // 等待定位期间持续接管三轴安全保姿，彻底清除被抢占手动命令可能残留的硬件闭环目标。
        commandRetractExtensionOnly();
        armStage = "WAIT_FOR_LOCALIZATION";
        if (tryLockGlobalTarget(now, pose, fieldSpeeds)) {
          state = State.APPROACHING;
        }
      }

      case APPROACHING -> {
        if (!triggerHeld || canceled) {
          manualDriveAction.run();
          enterStowExtension(now);
          break;
        }
        stopRollers();
        if (!extension.hasValidPositionFeedback()) {
          abortOnExtensionFeedbackLoss();
          break;
        }
        if (!pivot.hasValidPositionFeedback() || !wrist.hasValidPositionFeedback()) {
          abortOnArmFeedbackLoss(now);
          break;
        }

        // 1) 机械臂并行预抬/伸臂前先检查 Pivot 是否持续堵转，防止卡点顶满电流
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }

        // 2) 先更新机械臂滞回窗口并输出机构目标：若长臂已退窗且尚未缩回安全阈值，须优先缩臂并冻结底盘转向。
        boolean retractingExtendedArm = commandParallelArmDuringApproach(pose);

        // 3) 底盘全局位姿二维制动包络对准与锁轮控制（长臂退窗缩臂期间禁止自动转向）
        if (retractingExtendedArm) {
          driveAligned = false;
          driveAlignedSinceSec = Double.NaN;
          armReadySettleSinceSec = Double.NaN;
          targetController.resetAtTargetDebounce();
          targetController.resetMotionControllers(pose, fieldSpeeds);
          brakeAction.run();
        } else {
          if (driveAligned) {
            if (!targetController.isWithinTolerance(
                pose, AutoScoreCoralCommandConstants.REENGAGE_TOLERANCE_MULTIPLIER)) {
              driveAligned = false;
              driveAlignedSinceSec = Double.NaN;
              armReadySettleSinceSec = Double.NaN;
              targetController.resetAtTargetDebounce();
              targetController.resetMotionControllers(pose, fieldSpeeds);
            } else {
              brakeAction.run();
            }
          }

          if (!driveAligned) {
            if (targetController.updateAtTargetDebounce(pose, now)) {
              driveAligned = true;
              driveAlignedSinceSec = now;
              brakeAction.run();
            } else {
              ChassisSpeeds cmdSpeeds = targetController.calculateFieldSpeeds(pose, fieldSpeeds);
              vx = cmdSpeeds.vxMetersPerSecond;
              vy = cmdSpeeds.vyMetersPerSecond;
              omega = cmdSpeeds.omegaRadiansPerSecond;
              fieldSpeedConsumer.accept(cmdSpeeds);
            }
          }
        }

        if (extendLatched) {
          if (Double.isNaN(extendLatchedSinceSec)) {
            extendLatchedSinceSec = now;
          }
        } else {
          extendLatchedSinceSec = Double.NaN;
        }

        // 仅当底盘锁轮与伸臂锁存同时持续成立时才计入稳定兜底时长，任一条件退出立即清零。
        if (driveAligned && extendLatched) {
          if (Double.isNaN(armReadySettleSinceSec)) {
            armReadySettleSinceSec = now;
          }
        } else {
          armReadySettleSinceSec = Double.NaN;
        }

        // 4) 底盘锁轮到位且已进入伸臂态，机械臂到位或稳定超时兜底 -> 自动进入吐球；
        //    否则对锁轮等待、伸臂等待与总接近时长执行有界超时退出，防 Wrist 卡阻或反复脱锁无限挂起。
        boolean armReady = isAtTargetArmPose();
        boolean fallbackReady = !armReady && isArmReadyByFallback(now);
        boolean alignedTimedOut =
            driveAligned
                && !Double.isNaN(driveAlignedSinceSec)
                && (now - driveAlignedSinceSec)
                    >= AutoScoreCoralCommandConstants.ALIGNED_ARM_READY_TIMEOUT_SEC;
        boolean extendTimedOut =
            extendLatched
                && !Double.isNaN(extendLatchedSinceSec)
                && (now - extendLatchedSinceSec)
                    >= AutoScoreCoralCommandConstants.EXTEND_UNREADY_TIMEOUT_SEC;
        boolean approachTimedOut =
            (now - stateEnteredTimeSec) >= AutoScoreCoralCommandConstants.APPROACH_MAX_DURATION_SEC;

        if (driveAligned && extendLatched && (armReady || fallbackReady)) {
          armReadyByFallback = fallbackReady;
          enterEjecting(now);
        } else if (alignedTimedOut || extendTimedOut || approachTimedOut) {
          armReadyTimedOut = true;
          armReadyTimeoutReason =
              alignedTimedOut
                  ? getEjectBlockReason()
                  : (extendTimedOut ? "EXTEND_TIMEOUT_" + getEjectBlockReason() : "APPROACH_TIMEOUT");
          manualDriveAction.run();
          enterStowExtension(now);
        }
      }

      case EJECTING -> {
        if (!triggerHeld || canceled || (now - stateEnteredTimeSec >= autoEjectDurationSec)) {
          manualDriveAction.run();
          enterStowExtension(now);
          break;
        }
        if (!extension.hasValidPositionFeedback()) {
          abortOnExtensionFeedbackLoss();
          break;
        }
        if (!pivot.hasValidPositionFeedback() || !wrist.hasValidPositionFeedback()) {
          abortOnArmFeedbackLoss(now);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        // 吐球期间复用底盘与主臂退出条件：一旦被撞偏脱准或主臂离开安全区间，当拍停滚轮并安全收臂。
        if (!targetController.isWithinTolerance(
                pose, AutoScoreCoralCommandConstants.REENGAGE_TOLERANCE_MULTIPLIER)
            || !isPivotSafeToExtend()) {
          manualDriveAction.run();
          enterStowExtension(now);
          break;
        }
        brakeAction.run();
        commandTargetArmPose();
        intakeLeft.set(activeLevel.ejectVolts);
        intakeRight.set(activeLevel.ejectVolts);
      }

      case STOW_EXTENSION -> {
        stopRollers();
        manualDriveAction.run();
        if (triggerRisingEdge && !canceled) {
          restartApproachSession(now, pose, fieldSpeeds);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandRetractExtensionOnly();
        armStage = "STOW_EXTENSION";
        if (extension.isSafeToPivot()) {
          if (armFeedbackAborted) {
            pivot.holdCurrentAngleOrStop();
            wrist.holdCurrentAngleOrStop();
            state = State.DONE;
          } else {
            enterStowArm(now);
          }
        } else if ((now - stateEnteredTimeSec) >= stowExtensionTimeoutSec) {
          stowExtensionTimedOut = true;
          if (!armFeedbackAborted && extension.isNearZeroForTimeoutPivot()) {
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
        manualDriveAction.run();
        if (triggerRisingEdge && !canceled) {
          restartApproachSession(now, pose, fieldSpeeds);
          break;
        }
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }
        commandStowArmPose();
        armStage = "STOW_ARM";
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

      case DONE -> {
        stopRollers();
        manualDriveAction.run();
      }
    }

    logOutputs(pose, vx, vy, omega);
  }

  @Override
  public boolean isFinished() {
    return state == State.DONE;
  }

  @Override
  public void end(boolean interrupted) {
    stopRollers();
    if (interrupted) {
      idleAction.run();
      if (state != State.DONE) {
        // 被外部抢占或取消时立即撤销硬件锁存的伸出与放置目标，避免残留旧目标继续动作。
        extension.stop();
        pivot.holdCurrentAngleOrStop();
        wrist.holdCurrentAngleOrStop();
      }
    }
    Logger.recordOutput("AutoScore/EndReason", interrupted ? "interrupted" : "finished");
  }

  public State getState() {
    return state;
  }

  public CoralLevel getActiveLevel() {
    return activeLevel;
  }

  public BranchSide getBranchSide() {
    return branchSide;
  }

  public Pose2d getTargetPose() {
    return targetController.getTargetPose();
  }

  public int getLockedTagId() {
    return targetController.getLockedTagId();
  }

  public boolean isPreStageLatched() {
    return preStageLatched;
  }

  public boolean isExtendLatched() {
    return extendLatched;
  }

  public boolean isPivotStallAborted() {
    return pivotStallAborted;
  }

  public boolean isExtensionRetractAborted() {
    return extensionRetractAborted;
  }

  public boolean isArmFeedbackAborted() {
    return armFeedbackAborted;
  }

  public boolean isArmReadyTimedOut() {
    return armReadyTimedOut;
  }

  public String getArmReadyTimeoutReason() {
    return armReadyTimeoutReason;
  }

  // ---------- 目标锁定与机械臂分阶段并行联动 ----------

  private void restartApproachSession(double now, Pose2d pose, ChassisSpeeds fieldSpeeds) {
    activeLevel = AutoScoreCoralCommandConstants.sanitizeLevel(levelSupplier.get());
    cycleStartTimeSec = now;
    stateEnteredTimeSec = now;
    driveAligned = false;
    driveAlignedSinceSec = Double.NaN;
    extendLatchedSinceSec = Double.NaN;
    armReadySettleSinceSec = Double.NaN;
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;
    preStageLatched = false;
    preStageExitedToStow = false;
    extendLatched = false;
    armReadyByFallback = false;
    armReadyTimedOut = false;
    armReadyTimeoutReason = "NONE";
    stowExtensionTimedOut = false;
    extensionRetractAborted = false;
    armFeedbackAborted = false;
    stowArmTimedOut = false;
    pivotStallAborted = false;
    armStage = "HOLD_RETRACTED";
    pivot.resetStallTimer();
    stopRollers();

    targetController.resetSession(pose, fieldSpeeds);

    // 伸臂态（如刚从手动 L4/L3 抢占切入或 Extension 反馈无效）必须先接管三轴原地保姿缩臂。
    if (!extension.isSafeToPivot()) {
      enterRetractBeforeApproach(now);
    } else if (tryLockGlobalTarget(now, pose, fieldSpeeds)) {
      state = State.APPROACHING;
    } else {
      enterWaitForLocalization(now);
    }
  }

  private void enterWaitForLocalization(double now) {
    stateEnteredTimeSec = now;
    pivot.resetStallTimer();
    captureRetractHoldAngles();
    state = State.WAIT_FOR_LOCALIZATION;
    armStage = "WAIT_FOR_LOCALIZATION";
    commandRetractExtensionOnly();
  }

  private boolean tryLockGlobalTarget(double now, Pose2d pose, ChassisSpeeds fieldSpeeds) {
    if (!localizationReadySupplier.getAsBoolean()) {
      return false;
    }
    ResolvedTarget resolved = targetResolver.apply(pose);
    if (resolved == null || resolved.targetPose() == null) {
      return false;
    }
    targetController.lockTarget(resolved.tagId(), resolved.targetPose(), pose, fieldSpeeds);
    driveAligned = false;
    driveAlignedSinceSec = Double.NaN;
    extendLatchedSinceSec = Double.NaN;
    armReadySettleSinceSec = Double.NaN;
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;
    preStageLatched = false;
    preStageExitedToStow = false;
    extendLatched = false;
    armReadyByFallback = false;
    pivot.resetStallTimer();
    stateEnteredTimeSec = now;
    return true;
  }

  private void enterRetractBeforeApproach(double now) {
    stateEnteredTimeSec = now;
    pivot.resetStallTimer();
    captureRetractHoldAngles();
    state = State.RETRACT_BEFORE_APPROACH;
    armStage = "RETRACT_BEFORE_APPROACH";
    commandRetractExtensionOnly();
  }

  /**
   * 更新机械臂并行预抬/伸臂滞回窗口并输出三轴目标。
   * 返回 true 表示当前处于长臂退窗缩回态（未缩至安全阈值前必须冻结底盘自动转向）。
   */
  private boolean commandParallelArmDuringApproach(Pose2d pose) {
    // 双重防撞护栏：尚未进入伸臂锁存态时，若伸缩臂仍伸在安全阈值外，先接管两轴并缩回再允许转 Pivot 或转向。
    if (!extendLatched && !extension.isSafeToPivot()) {
      if (Double.isNaN(retractHoldPivotDeg)) {
        captureRetractHoldAngles();
      }
      commandRetractExtensionOnly();
      armStage = "RETRACT_BEFORE_PIVOT";
      return true;
    }
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;

    double distToTarget = targetController.getPositionErrorMeters(pose);
    double angleErrorDeg = Math.abs(targetController.getAngleErrorDegrees(pose));

    // 带滞回的预抬窗口：既限制距离也限制航向误差，避免背对 180° 大幅转身期间提前抬臂扫掠。
    if (!preStageLatched) {
      if (distToTarget <= AutoScoreCoralCommandConstants.PRE_STAGE_DISTANCE_METERS
          && angleErrorDeg <= AutoScoreCoralCommandConstants.PRE_STAGE_MAX_ANGLE_ERROR_DEG) {
        preStageLatched = true;
        preStageExitedToStow = false;
      }
    } else if (!extendLatched
        && (distToTarget > AutoScoreCoralCommandConstants.PRE_STAGE_EXIT_DISTANCE_METERS
            || angleErrorDeg > AutoScoreCoralCommandConstants.PRE_STAGE_EXIT_ANGLE_ERROR_DEG)) {
      preStageLatched = false;
      preStageExitedToStow = true;
    }

    if (!extendLatched && !preStageLatched) {
      if (preStageExitedToStow) {
        // PRE_STAGE 退出沿撤销已下发的放置角，主动回收到紧凑安全收拢姿，避免大角度转向时甩臂。
        commandStowArmPose();
        armStage = "PRE_STAGE_EXIT_STOW";
      } else {
        extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
        armStage = "HOLD_RETRACTED";
      }
      return false;
    }

    boolean safeToExtend = isPivotSafeToExtend();
    if (!extendLatched) {
      boolean enterWindow =
          distToTarget <= AutoScoreCoralCommandConstants.EXTEND_DISTANCE_METERS
              && angleErrorDeg <= AutoScoreCoralCommandConstants.EXTEND_MAX_ANGLE_ERROR_DEG;
      if (enterWindow && safeToExtend) {
        extendLatched = true;
      }
    } else {
      boolean exitWindow =
          distToTarget > AutoScoreCoralCommandConstants.EXTEND_EXIT_DISTANCE_METERS
              || angleErrorDeg > AutoScoreCoralCommandConstants.EXTEND_EXIT_ANGLE_ERROR_DEG
              || !safeToExtend;
      if (exitWindow) {
        extendLatched = false;
        if (!extension.isSafeToPivot()) {
          // 长臂伸出后被撞偏退窗：当拍先原地锁存当前主臂/手腕并缩回伸缩臂，返回 true 冻结底盘转向。
          captureRetractHoldAngles();
          commandRetractExtensionOnly();
          armStage = "RETRACT_AFTER_WINDOW_EXIT";
          return true;
        }
      }
    }

    // 进入预抬或伸臂窗口：旋转 Pivot，确认主臂反馈有效且离地（>= 20°）后同步转 Wrist。
    pivot.setAngle(activeLevel.pivotDegrees);
    if (pivot.hasValidPositionFeedback()
        && pivot.getAngleDegrees() >= ScoreCoralCommandConstants.SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES) {
      wrist.setAngle(activeLevel.wristDegrees);
    }

    if (extendLatched) {
      if (activeLevel.extensionMeters <= 1e-6) {
        extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
      } else {
        extension.setMeters(activeLevel.extensionMeters);
      }
      armStage = "EXTENDING";
    } else {
      extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
      armStage = "PRE_STAGE";
    }
    return false;
  }

  private void enterEjecting(double now) {
    stateEnteredTimeSec = now;
    armStage = "EJECTING";
    brakeAction.run();
    commandTargetArmPose();
    intakeLeft.set(activeLevel.ejectVolts);
    intakeRight.set(activeLevel.ejectVolts);
    state = State.EJECTING;
  }

  private void enterStowExtension(double now) {
    stopRollers();
    preStageLatched = false;
    preStageExitedToStow = false;
    extendLatched = false;
    driveAligned = false;
    driveAlignedSinceSec = Double.NaN;
    extendLatchedSinceSec = Double.NaN;
    armReadySettleSinceSec = Double.NaN;
    stowExtensionTimedOut = false;
    extensionRetractAborted = false;
    stateEnteredTimeSec = now;
    pivot.resetStallTimer();
    captureRetractHoldAngles();
    armStage = "STOW_EXTENSION";
    commandRetractExtensionOnly();
    state = State.STOW_EXTENSION;
  }

  private void enterStowArm(double now) {
    stateEnteredTimeSec = now;
    pivot.resetStallTimer();
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;
    armStage = "STOW_ARM";
    commandStowArmPose();
    state = State.STOW_ARM;
  }

  private void abortOnPivotStall() {
    stopRollers();
    manualDriveAction.run();
    preStageLatched = false;
    preStageExitedToStow = false;
    extendLatched = false;
    pivotStallAborted = true;
    pivot.stopForStall();
    extension.stop();
    wrist.stop();
    armStage = "PIVOT_STALL_ABORT";
    state = State.DONE;
  }

  private void abortOnExtensionFeedbackLoss() {
    stopRollers();
    manualDriveAction.run();
    preStageLatched = false;
    preStageExitedToStow = false;
    extendLatched = false;
    extensionRetractAborted = true;
    armFeedbackAborted = true;
    captureRetractHoldAngles();
    commandRetractExtensionOnly();
    armStage = "EXTENSION_FEEDBACK_LOSS";
    state = State.DONE;
  }

  private void abortOnArmFeedbackLoss(double now) {
    stopRollers();
    manualDriveAction.run();
    preStageLatched = false;
    preStageExitedToStow = false;
    extendLatched = false;
    armFeedbackAborted = true;
    if (!extension.isSafeToPivot()) {
      // 长臂伸出期间若 Pivot 或 Wrist 反馈失效，先保姿缩回长臂（失联轴停机），绝不带长臂强退。
      enterStowExtension(now);
    } else {
      extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
      pivot.holdCurrentAngleOrStop();
      wrist.holdCurrentAngleOrStop();
      armStage = "ARM_FEEDBACK_LOSS";
      state = State.DONE;
    }
  }

  private void captureRetractHoldAngles() {
    retractHoldPivotDeg = pivot.hasValidPositionFeedback() ? pivot.getAngleDegrees() : Double.NaN;
    retractHoldWristDeg = wrist.hasValidPositionFeedback() ? wrist.getAngleDegrees() : Double.NaN;
  }

  private void commandRetractExtensionOnly() {
    // 统一经由 holdRetracted：真实伸出时闭环回拉，低位（< 15°）或主臂失联已缩回时切 Brake 防 +7.8A 顶出。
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

  private void commandTargetArmPose() {
    if (activeLevel.extensionMeters <= 1e-6) {
      extension.holdRetracted(pivot.hasValidPositionFeedback(), pivot.getAngleDegrees());
    } else if (extension.hasValidPositionFeedback()) {
      extension.setMeters(activeLevel.extensionMeters);
    } else {
      extension.stop();
    }
    if (pivot.hasValidPositionFeedback()) {
      pivot.setAngle(activeLevel.pivotDegrees);
    } else {
      pivot.stop();
    }
    if (!wrist.hasValidPositionFeedback()) {
      wrist.stop();
    } else if (pivot.hasValidPositionFeedback()
        && pivot.getAngleDegrees() >= ScoreCoralCommandConstants.SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES) {
      wrist.setAngle(activeLevel.wristDegrees);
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

  private boolean isPivotSafeToExtend() {
    if (!pivot.hasValidPositionFeedback()) {
      return false;
    }
    double angle = pivot.getAngleDegrees();
    return angle >= ScoreCoralCommandConstants.SAFE_EXTEND_MIN_PIVOT_DEGREES
        && angle <= ScoreCoralCommandConstants.SAFE_EXTEND_MAX_PIVOT_DEGREES;
  }

  private boolean isAtTargetArmPose() {
    return extension.atMeters(
            activeLevel.extensionMeters,
            AutoScoreCoralCommandConstants.ARM_READY_EXTENSION_TOLERANCE_METERS)
        && pivot.atAngle(
            activeLevel.pivotDegrees, AutoScoreCoralCommandConstants.ARM_READY_PIVOT_TOLERANCE_DEG)
        && wrist.atAngle(
            activeLevel.wristDegrees, AutoScoreCoralCommandConstants.ARM_READY_WRIST_TOLERANCE_DEG);
  }

  private boolean isArmReadyByFallback(double now) {
    if (!driveAligned || !extendLatched || Double.isNaN(armReadySettleSinceSec)) {
      return false;
    }
    if ((now - armReadySettleSinceSec)
        < AutoScoreCoralCommandConstants.ARM_SETTLE_FALLBACK_TIMEOUT_SEC) {
      return false;
    }
    return extension.atMeters(
            activeLevel.extensionMeters,
            AutoScoreCoralCommandConstants.ARM_FALLBACK_EXTENSION_TOLERANCE_METERS)
        && pivot.atAngle(
            activeLevel.pivotDegrees,
            AutoScoreCoralCommandConstants.ARM_FALLBACK_PIVOT_TOLERANCE_DEG)
        && wrist.atAngle(
            activeLevel.wristDegrees,
            AutoScoreCoralCommandConstants.ARM_FALLBACK_WRIST_TOLERANCE_DEG);
  }

  private String getEjectBlockReason() {
    if (!driveAligned) {
      return "DRIVE_NOT_ALIGNED";
    }
    if (!extendLatched) {
      return "NOT_EXTENDED";
    }
    if (!extension.atMeters(
        activeLevel.extensionMeters,
        AutoScoreCoralCommandConstants.ARM_READY_EXTENSION_TOLERANCE_METERS)) {
      return "EXTENSION_ERROR";
    }
    if (!pivot.atAngle(
        activeLevel.pivotDegrees, AutoScoreCoralCommandConstants.ARM_READY_PIVOT_TOLERANCE_DEG)) {
      return "PIVOT_ERROR";
    }
    if (!wrist.atAngle(
        activeLevel.wristDegrees, AutoScoreCoralCommandConstants.ARM_READY_WRIST_TOLERANCE_DEG)) {
      return "WRIST_ERROR";
    }
    return "READY";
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

  private void logOutputs(Pose2d currentPose, double vx, double vy, double omega) {
    double elapsedSec = Math.max(0.0, timeSupplier.getAsDouble() - cycleStartTimeSec);
    Logger.recordOutput("AutoScore/State", state.name());
    Logger.recordOutput("AutoScore/Level", activeLevel.name());
    Logger.recordOutput("AutoScore/BranchSide", branchSide.name());
    Logger.recordOutput("AutoScore/BlockReason", targetController.getBlockReason());
    Logger.recordOutput("AutoScore/ArmStage", armStage);
    Logger.recordOutput("AutoScore/PreStageLatched", preStageLatched);
    Logger.recordOutput("AutoScore/ExtendLatched", extendLatched);
    Logger.recordOutput("AutoScore/LockedTagId", targetController.getLockedTagId());
    Logger.recordOutput("AutoScore/TargetPose", targetController.getTargetPose());
    Logger.recordOutput("AutoScore/DriveAligned", driveAligned);
    Logger.recordOutput("AutoScore/ArmReady", isAtTargetArmPose());
    Logger.recordOutput("AutoScore/ArmReadyByFallback", armReadyByFallback);
    Logger.recordOutput("AutoScore/EjectBlockReason", getEjectBlockReason());
    Logger.recordOutput("AutoScore/ArmReadyTimedOut", armReadyTimedOut);
    Logger.recordOutput("AutoScore/ArmReadyTimeoutReason", armReadyTimeoutReason);
    Logger.recordOutput("AutoScore/StowExtensionTimedOut", stowExtensionTimedOut);
    Logger.recordOutput("AutoScore/ExtensionRetractAborted", extensionRetractAborted);
    Logger.recordOutput("AutoScore/StowArmTimedOut", stowArmTimedOut);
    Logger.recordOutput("AutoScore/PivotStallAborted", pivotStallAborted);
    Logger.recordOutput("AutoScore/CycleElapsedSec", elapsedSec);
    Logger.recordOutput(
        "AutoScore/PositionErrorMeters", targetController.getPositionErrorMeters(currentPose));
    Logger.recordOutput(
        "AutoScore/AngleErrorDeg", targetController.getAngleErrorDegrees(currentPose));
    Logger.recordOutput("AutoScore/VxMps", vx);
    Logger.recordOutput("AutoScore/VyMps", vy);
    Logger.recordOutput("AutoScore/OmegaRadPerSec", omega);
  }
}
