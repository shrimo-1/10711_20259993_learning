package frc.robot.commands.AutoScoreCoralCommand;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.commands.AlignToCoralCommand.AlignToCoralCommandConstants;
import frc.robot.commands.AlignToCoralCommand.CoralTargetController;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants.BranchSide;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants.CoralLevel;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.extension.Extension;
import frc.robot.subsystems.intake.IntakeLeft;
import frc.robot.subsystems.intake.IntakeRight;
import frc.robot.subsystems.pivot.Pivot;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.Vision.TargetObservation;
import frc.robot.subsystems.wrist.Wrist;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * 单 Command 全自动 Coral 放置状态机（第一阶段支持 L2 / L3 与 LT 左支杆 / RT 右支杆）：
 * RETRACT_BEFORE_APPROACH (按需) -> WAIT_FOR_TAG -> APPROACHING (底盘对准 + 机械臂滞回并行预抬/伸展)
 * -> EJECTING (锁轮自动吐球) -> STOW_EXTENSION -> STOW_ARM -> DONE
 *
 * 安全与操控特性：
 * - 伸臂态切入时先在 RETRACT_BEFORE_APPROACH 将伸缩臂缩回安全阈值内，绝不带长臂翻转 Pivot；
 * - 在 RETRACT_BEFORE_APPROACH、WAIT_FOR_TAG、STOW_EXTENSION 和 STOW_ARM 阶段持续透传手控驾驶；
 * - 在 APPROACHING 或 EJECTING 任意时刻松开 LT/RT 或按 POV Down，立即停滚轮并安全分步收回，同时交还手控底盘。
 */
public class AutoScoreCoralCommand extends Command {
  public enum State {
    /** 启动时伸缩臂未缩回安全阈值，先缩臂（绝不转 Pivot），底盘保持手控。 */
    RETRACT_BEFORE_APPROACH,
    /** 等待锁定合法的 Reef AprilTag，底盘保持手控方便微调位置。 */
    WAIT_FOR_TAG,
    /** 底盘单轴向量梯形 PID 逼近目标支杆，机械臂按带滞回的距离/航向窗口并行预抬与伸展。 */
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
  private final DoubleFunction<Optional<Pose2d>> poseAtTimestampSampler;
  private final Supplier<TargetObservation> observationSupplier;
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

  private final CoralTargetController targetController;

  // ---------- 运行期状态变量 ----------

  private CoralLevel activeLevel = AutoScoreCoralCommandConstants.DEFAULT_LEVEL;
  private State state = State.WAIT_FOR_TAG;
  private double cycleStartTimeSec = 0.0;
  private double stateEnteredTimeSec = 0.0;
  private boolean lastTriggerHeld = false;
  private boolean driveAligned = false;
  private double driveAlignedSinceSec = Double.NaN;
  private double armReadySettleSinceSec = Double.NaN;
  private double retractHoldPivotDeg = Double.NaN;
  private double retractHoldWristDeg = Double.NaN;
  private boolean extendLatched = false;
  private boolean armReadyByFallback = false;
  private boolean tagLostAborted = false;
  private boolean armReadyTimedOut = false;
  private String armReadyTimeoutReason = "NONE";
  private boolean stowExtensionTimedOut = false;
  private boolean extensionRetractAborted = false;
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
        drivetrain::samplePoseAtFpgaTimestamp,
        vision::getLatestObservation,
        Timer::getFPGATimestamp,
        createFieldSpeedConsumer(drivetrain),
        createBrakeAction(drivetrain),
        createIdleAction(drivetrain),
        manualDriveAction,
        AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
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

  /** 便于离线单元测试注入模拟位姿、历史位姿采样、视觉、手控透传与机构子系统的构造器。 */
  public AutoScoreCoralCommand(
      BranchSide branchSide,
      Supplier<CoralLevel> levelSupplier,
      BooleanSupplier triggerHeldSupplier,
      BooleanSupplier cancelSupplier,
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> fieldSpeedSupplier,
      DoubleFunction<Optional<Pose2d>> poseAtTimestampSampler,
      Supplier<TargetObservation> observationSupplier,
      DoubleSupplier timeSupplier,
      Consumer<ChassisSpeeds> fieldSpeedConsumer,
      Runnable brakeAction,
      Runnable idleAction,
      Runnable manualDriveAction,
      double forwardOffsetMeters,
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
    this.poseAtTimestampSampler = poseAtTimestampSampler;
    this.observationSupplier = observationSupplier;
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
    this.targetController =
        new CoralTargetController(forwardOffsetMeters, branchSide.lateralOffsetMeters);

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
          state = State.WAIT_FOR_TAG;
          stateEnteredTimeSec = now;
          if (targetController.updateTarget(
              observationSupplier.get(), now, pose, fieldSpeeds, poseAtTimestampSampler)) {
            state = State.APPROACHING;
          }
        } else if ((now - stateEnteredTimeSec) >= stowExtensionTimeoutSec) {
          stowExtensionTimedOut = true;
          extensionRetractAborted = true;
          extension.stop();
          state = State.DONE;
        }
      }

      case WAIT_FOR_TAG -> {
        stopRollers();
        manualDriveAction.run();
        if (!triggerHeld || canceled) {
          if (extension.isSafeToPivot()) {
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
        if (targetController.updateTarget(
            observationSupplier.get(), now, pose, fieldSpeeds, poseAtTimestampSampler)) {
          driveAligned = false;
          driveAlignedSinceSec = Double.NaN;
          armReadySettleSinceSec = Double.NaN;
          extendLatched = false;
          armReadyByFallback = false;
          pivot.resetStallTimer();
          stateEnteredTimeSec = now;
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

        // 已锁轮到位后冻结目标点更新，避免近距离视觉噪声把车重新踢出对准容差。
        if (!driveAligned) {
          targetController.updateTarget(
              observationSupplier.get(), now, pose, fieldSpeeds, poseAtTimestampSampler);
          // 尚未进入 0.35m 近距冻结区前若锁定 Tag 有效观测过期丢失，立即退回手控并安全收臂，禁止盲冲出料。
          if (targetController.isLockedTagLostBeforeFreeze(pose, now)) {
            tagLostAborted = true;
            manualDriveAction.run();
            enterStowExtension(now);
            break;
          }
        }

        // 1) 机械臂并行预抬/伸臂前先检查 Pivot 是否持续堵转，防止卡点顶满 180A
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
          break;
        }

        // 2) 底盘有符号二维向量制动包络对准与锁轮控制
        if (driveAligned) {
          if (!targetController.isWithinTolerance(
              pose, AlignToCoralCommandConstants.REENGAGE_TOLERANCE_MULTIPLIER)) {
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
            ChassisSpeeds cmdSpeeds = targetController.calculateFieldSpeeds(pose);
            vx = cmdSpeeds.vxMetersPerSecond;
            vy = cmdSpeeds.vyMetersPerSecond;
            omega = cmdSpeeds.omegaRadiansPerSecond;
            fieldSpeedConsumer.accept(cmdSpeeds);
          }
        }

        // 3) 机械臂按带滞回的距离/航向窗口安全并行预抬与伸展
        commandParallelArmDuringApproach(pose);

        // 仅当底盘锁轮与伸臂锁存同时持续成立时才计入 0.8s 稳定兜底时长，任一条件退出立即清零。
        if (driveAligned && extendLatched) {
          if (Double.isNaN(armReadySettleSinceSec)) {
            armReadySettleSinceSec = now;
          }
        } else {
          armReadySettleSinceSec = Double.NaN;
        }

        // 4) 底盘锁轮到位且已进入伸臂态，机械臂到位或稳定超时兜底 -> 自动进入吐球
        boolean armReady = isAtTargetArmPose();
        boolean fallbackReady = !armReady && isArmReadyByFallback(now);
        if (driveAligned && extendLatched && (armReady || fallbackReady)) {
          armReadyByFallback = fallbackReady;
          enterEjecting(now);
        } else if (driveAligned
            && !Double.isNaN(driveAlignedSinceSec)
            && (now - driveAlignedSinceSec)
                >= AutoScoreCoralCommandConstants.ALIGNED_ARM_READY_TIMEOUT_SEC) {
          // 锁轮后等待机械臂到位超过独立超时（如 Wrist 卡死在 122°），禁止出料、交还手控并安全收臂。
          armReadyTimedOut = true;
          armReadyTimeoutReason = getEjectBlockReason();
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
        if (pivot.checkStallTimeout(now)) {
          abortOnPivotStall();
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
          if (!pivot.atAngle(
              ScoreCoralCommandConstants.STOW_PIVOT_DEGREES,
              ScoreCoralCommandConstants.STOW_PIVOT_TOLERANCE_DEG)) {
            pivot.stop();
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

  public boolean isExtendLatched() {
    return extendLatched;
  }

  public boolean isPivotStallAborted() {
    return pivotStallAborted;
  }

  public boolean isExtensionRetractAborted() {
    return extensionRetractAborted;
  }

  public boolean isTagLostAborted() {
    return tagLostAborted;
  }

  public boolean isArmReadyTimedOut() {
    return armReadyTimedOut;
  }

  public String getArmReadyTimeoutReason() {
    return armReadyTimeoutReason;
  }

  // ---------- 机械臂分阶段并行联动、滞回与安全护栏 ----------

  /** 启动或从收回阶段重触发一轮全自动放球：重新锁存 L2/L3 档位并按伸臂安全状态切入起始态。 */
  private void restartApproachSession(double now, Pose2d pose, ChassisSpeeds fieldSpeeds) {
    activeLevel = AutoScoreCoralCommandConstants.sanitizeLevel(levelSupplier.get());
    cycleStartTimeSec = now;
    stateEnteredTimeSec = now;
    driveAligned = false;
    driveAlignedSinceSec = Double.NaN;
    armReadySettleSinceSec = Double.NaN;
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;
    extendLatched = false;
    armReadyByFallback = false;
    tagLostAborted = false;
    armReadyTimedOut = false;
    armReadyTimeoutReason = "NONE";
    stowExtensionTimedOut = false;
    extensionRetractAborted = false;
    stowArmTimedOut = false;
    pivotStallAborted = false;
    armStage = "HOLD_RETRACTED";
    pivot.resetStallTimer();
    stopRollers();

    targetController.resetSession(pose, fieldSpeeds);

    // 伸臂态（如刚从手动 L4/L3 抢占切入或 Extension 反馈无效）必须先接管三轴原地保姿缩臂，绝不带长臂继续追旧目标。
    if (!extension.isSafeToPivot()) {
      enterRetractBeforeApproach(now);
    } else {
      state = State.WAIT_FOR_TAG;
      if (targetController.updateTarget(
          observationSupplier.get(), now, pose, fieldSpeeds, poseAtTimestampSampler)) {
        state = State.APPROACHING;
      }
    }
  }

  private void enterRetractBeforeApproach(double now) {
    stateEnteredTimeSec = now;
    pivot.resetStallTimer();
    captureRetractHoldAngles();
    state = State.RETRACT_BEFORE_APPROACH;
    armStage = "RETRACT_BEFORE_APPROACH";
    commandRetractExtensionOnly();
  }

  private void commandParallelArmDuringApproach(Pose2d pose) {
    // 双重防撞护栏：尚未进入伸臂锁存态时，若伸缩臂仍伸在安全阈值外，先接管两轴并缩回再允许转 Pivot。
    if (!extendLatched && !extension.isSafeToPivot()) {
      if (Double.isNaN(retractHoldPivotDeg)) {
        captureRetractHoldAngles();
      }
      commandRetractExtensionOnly();
      armStage = "RETRACT_BEFORE_PIVOT";
      return;
    }
    retractHoldPivotDeg = Double.NaN;
    retractHoldWristDeg = Double.NaN;

    double distToTarget = targetController.getPositionErrorMeters(pose);
    double angleErrorDeg = Math.abs(targetController.getAngleErrorDegrees(pose));

    if (!extendLatched && distToTarget > AutoScoreCoralCommandConstants.PRE_STAGE_DISTANCE_METERS) {
      extension.holdRetracted(pivot.getAngleDegrees());
      armStage = "HOLD_RETRACTED";
      return;
    }

    // 进入预抬窗口：提前旋转 Pivot，离地（>= 20°）后同步转 Wrist。
    pivot.setAngle(activeLevel.pivotDegrees);
    if (pivot.getAngleDegrees() >= ScoreCoralCommandConstants.SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES) {
      wrist.setAngle(activeLevel.wristDegrees);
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
      }
    }

    if (extendLatched) {
      if (activeLevel.extensionMeters <= 1e-6) {
        extension.holdRetracted(pivot.getAngleDegrees());
      } else {
        extension.setMeters(activeLevel.extensionMeters);
      }
      armStage = "EXTENDING";
    } else {
      extension.holdRetracted(pivot.getAngleDegrees());
      armStage = "PRE_STAGE";
    }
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
    extendLatched = false;
    driveAligned = false;
    driveAlignedSinceSec = Double.NaN;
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
    extendLatched = false;
    pivotStallAborted = true;
    // 故障退出时三轴同步切入 Brake 停机，彻底撤销 Extension 伸出请求与 Wrist 原闭环目标。
    pivot.stopForStall();
    extension.stop();
    wrist.stop();
    armStage = "PIVOT_STALL_ABORT";
    state = State.DONE;
  }

  private void abortOnExtensionFeedbackLoss() {
    stopRollers();
    manualDriveAction.run();
    extendLatched = false;
    extensionRetractAborted = true;
    captureRetractHoldAngles();
    commandRetractExtensionOnly();
    armStage = "EXTENSION_FEEDBACK_LOSS";
    state = State.DONE;
  }

  /** 切入缩臂阶段时锁存一次当前 Pivot/Wrist 角度，防止上一条被抢占命令的硬件锁存目标继续甩臂。 */
  private void captureRetractHoldAngles() {
    retractHoldPivotDeg = pivot.isConnected() ? pivot.getAngleDegrees() : Double.NaN;
    retractHoldWristDeg = wrist.isConnected() ? wrist.getAngleDegrees() : Double.NaN;
  }

  /** 缩臂期安全输出：仅在反馈有效时收 Extension（失联则停机），同时主动接管 Pivot/Wrist 维持当前姿态。 */
  private void commandRetractExtensionOnly() {
    if (extension.hasValidPositionFeedback()) {
      extension.retract();
    } else {
      extension.stop();
    }
    if (!Double.isNaN(retractHoldPivotDeg) && pivot.isConnected()) {
      pivot.setAngle(retractHoldPivotDeg);
    } else {
      pivot.stop();
    }
    if (!Double.isNaN(retractHoldWristDeg) && wrist.isConnected()) {
      wrist.setAngle(retractHoldWristDeg);
    } else {
      wrist.stop();
    }
  }

  private void commandTargetArmPose() {
    if (activeLevel.extensionMeters <= 1e-6) {
      extension.holdRetracted(pivot.getAngleDegrees());
    } else {
      extension.setMeters(activeLevel.extensionMeters);
    }
    pivot.setAngle(activeLevel.pivotDegrees);
    if (pivot.getAngleDegrees() >= ScoreCoralCommandConstants.SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES) {
      wrist.setAngle(activeLevel.wristDegrees);
    }
  }

  private void commandStowArmPose() {
    extension.holdRetracted(pivot.getAngleDegrees());
    pivot.setAngle(ScoreCoralCommandConstants.STOW_PIVOT_DEGREES);
    if (pivot.getAngleDegrees() >= ScoreCoralCommandConstants.SAFE_WRIST_MOVE_MIN_PIVOT_DEGREES) {
      wrist.setAngle(ScoreCoralCommandConstants.STOW_WRIST_DEGREES);
    }
  }

  private boolean isPivotSafeToExtend() {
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
    Logger.recordOutput("AutoScore/ExtendLatched", extendLatched);
    Logger.recordOutput("AutoScore/LockedTagId", targetController.getLockedTagId());
    Logger.recordOutput("AutoScore/TargetPose", targetController.getTargetPose());
    Logger.recordOutput("AutoScore/DriveAligned", driveAligned);
    Logger.recordOutput("AutoScore/ArmReady", isAtTargetArmPose());
    Logger.recordOutput("AutoScore/ArmReadyByFallback", armReadyByFallback);
    Logger.recordOutput("AutoScore/EjectBlockReason", getEjectBlockReason());
    Logger.recordOutput("AutoScore/TagLostAborted", tagLostAborted);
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
    Logger.recordOutput(
        "AutoScore/ExtensionErrorMeters", activeLevel.extensionMeters - extension.getMeters());
    Logger.recordOutput(
        "AutoScore/PivotErrorDeg", activeLevel.pivotDegrees - pivot.getAngleDegrees());
    Logger.recordOutput(
        "AutoScore/WristErrorDeg", activeLevel.wristDegrees - wrist.getAngleDegrees());
  }
}
