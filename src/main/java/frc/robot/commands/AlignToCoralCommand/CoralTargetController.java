package frc.robot.commands.AlignToCoralCommand;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.Vision.TargetObservation;
import java.util.Optional;
import java.util.function.DoubleFunction;

/**
 * 供 AlignToCoralCommand 与 AutoScoreCoralCommand 共用的视觉目标锁定与底盘对准控制器。
 *
 * - 优先通过历史位姿采样器（samplePoseAt）获取视觉帧曝光时刻的机器人位姿，消除 tl + cl 延迟引起的目标前向拖偏；
 * - 平移采用有符号二维误差向量 + 梯形制动包络 + 二维加速度限幅控制：
 *   偏角较大时平滑沿木箱法向退距并同步转正，偏角收敛后平滑直推贴近，全程严守速度/加速度上限且无标量符号折叠；
 * - 近距离冻结视觉刷新，避免贴近画面下沿时的单 Tag 噪声把目标点刷抖或打断到位去抖。
 */
public final class CoralTargetController {
  private static final double MIN_VECTOR_DISTANCE_METERS = 1e-6;
  private static final double LOOP_PERIOD_SEC = 0.02;
  /** 制动包络保守系数：留出 20% 加速度裕度给轮子执行滞后，防止末端超调撞箱。 */
  private static final double BRAKE_ACCEL_UTILIZATION = 0.80;

  private final double forwardOffsetMeters;
  private final double lateralOffsetMeters;

  private final ProfiledPIDController thetaController =
      new ProfiledPIDController(
          AlignToCoralCommandConstants.ROTATION_KP,
          AlignToCoralCommandConstants.ROTATION_KI,
          AlignToCoralCommandConstants.ROTATION_KD,
          new TrapezoidProfile.Constraints(
              AlignToCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC,
              AlignToCoralCommandConstants.MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ));

  private boolean targetLocked = false;
  private boolean targetFrozenNearGoal = false;
  private int lockedTagId = -1;
  private Pose2d targetPose = Pose2d.kZero;
  private double lastConsumedObservationTime = -1.0;
  private double lastLockedTagSeenTimeSec = Double.NaN;
  private double atTargetSinceSec = Double.NaN;
  private double prevVxField = 0.0;
  private double prevVyField = 0.0;
  private String blockReason = "WAIT_FOR_TAG";

  public CoralTargetController(double forwardOffsetMeters, double lateralOffsetMeters) {
    this.forwardOffsetMeters = forwardOffsetMeters;
    this.lateralOffsetMeters = lateralOffsetMeters;
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** 命令启动时重置锁定状态、去抖计时与控制器初态。 */
  public void resetSession(Pose2d currentPose, ChassisSpeeds fieldSpeeds) {
    targetLocked = false;
    targetFrozenNearGoal = false;
    lockedTagId = -1;
    targetPose = Pose2d.kZero;
    lastConsumedObservationTime = -1.0;
    lastLockedTagSeenTimeSec = Double.NaN;
    atTargetSinceSec = Double.NaN;
    blockReason = "WAIT_FOR_TAG";
    resetMotionControllers(currentPose, fieldSpeeds);
  }

  /**
   * 消费最新一帧视觉观测：未锁定时首次看到合法 Tag 即锁定目标并重置控制器初速度；
   * 已锁定时仅接收同一 Tag 的新鲜帧并做 EMA 平滑微调，返回本周期是否刚完成首次锁定。
   */
  public boolean updateTarget(
      TargetObservation obs,
      double nowSec,
      Pose2d currentRobotPose,
      ChassisSpeeds currentFieldSpeeds,
      DoubleFunction<Optional<Pose2d>> poseAtTimestampSampler) {
    if (obs == null || !obs.valid() || obs.targetPoseRobotSpace().length < 6) {
      if (!targetLocked) {
        blockReason = "NO_OBSERVATION";
      }
      return false;
    }
    if (nowSec - obs.timestampSeconds() > AlignToCoralCommandConstants.MAX_OBSERVATION_AGE_SECS) {
      if (!targetLocked) {
        blockReason = "STALE_OBSERVATION";
      }
      return false;
    }
    if (obs.timestampSeconds() <= lastConsumedObservationTime + 1e-6) {
      return false;
    }
    double tagForward = obs.tagForwardMeters();
    if (tagForward < AlignToCoralCommandConstants.MIN_LOCK_FORWARD_METERS
        || tagForward > AlignToCoralCommandConstants.MAX_LOCK_FORWARD_METERS) {
      if (!targetLocked) {
        blockReason = "INVALID_FORWARD_DISTANCE";
      }
      return false;
    }

    // 优先使用视觉曝光时刻的历史位姿消除运动延迟拖偏，采样失败时回退至当前位姿。
    Pose2d robotPoseAtObservation =
        poseAtTimestampSampler != null
            ? poseAtTimestampSampler.apply(obs.timestampSeconds()).orElse(currentRobotPose)
            : currentRobotPose;

    Pose2d measuredTarget =
        Vision.computeTargetPoseFromObservation(
            robotPoseAtObservation, obs, forwardOffsetMeters, lateralOffsetMeters);

    blockReason = "NONE";
    lastConsumedObservationTime = obs.timestampSeconds();

    if (!targetLocked) {
      targetLocked = true;
      lockedTagId = obs.tagId();
      targetPose = measuredTarget;
      lastLockedTagSeenTimeSec = obs.timestampSeconds();
      targetFrozenNearGoal =
          getPositionErrorMeters(currentRobotPose)
              <= AlignToCoralCommandConstants.TARGET_FREEZE_DISTANCE_METERS;
      atTargetSinceSec = Double.NaN;
      resetMotionControllers(currentRobotPose, currentFieldSpeeds);
      return true;
    }

    if (obs.tagId() == lockedTagId) {
      lastLockedTagSeenTimeSec = obs.timestampSeconds();
      // 已贴近最终停靠点时冻结目标点更新，避免边缘视角噪声反复打断去抖计时。
      if (getPositionErrorMeters(currentRobotPose)
          <= AlignToCoralCommandConstants.TARGET_FREEZE_DISTANCE_METERS) {
        targetFrozenNearGoal = true;
      } else if (!targetFrozenNearGoal) {
        targetPose =
            blendPose(
                targetPose, measuredTarget, AlignToCoralCommandConstants.TARGET_SMOOTHING_ALPHA);
      }
    }
    return false;
  }

  /**
   * 判断尚未进入近距离冻结区（<= 0.35m）前，已锁定 Tag 的有效视觉观测是否已过期丢失。
   * 一旦进入近距离冻结区，后续允许仅靠融合里程计走完最后一段，不再触发远处丢 Tag 中止。
   */
  public boolean isLockedTagLostBeforeFreeze(Pose2d currentPose, double nowSec) {
    if (!targetLocked) {
      return false;
    }
    if (getPositionErrorMeters(currentPose)
        <= AlignToCoralCommandConstants.TARGET_FREEZE_DISTANCE_METERS) {
      targetFrozenNearGoal = true;
    }
    if (targetFrozenNearGoal) {
      return false;
    }
    boolean lost =
        Double.isNaN(lastLockedTagSeenTimeSec)
            || (nowSec - lastLockedTagSeenTimeSec)
                > AlignToCoralCommandConstants.LOCKED_TAG_LOSS_TIMEOUT_SEC;
    if (lost) {
      blockReason = "TAG_LOST";
    }
    return lost;
  }

  /** 用当前机器人位姿与场坐标实际速度初始化二维平移速度记忆与航向梯形控制器，消除行进切入顿挫。 */
  public void resetMotionControllers(Pose2d currentPose, ChassisSpeeds fieldSpeeds) {
    ChassisSpeeds safeSpeeds = fieldSpeeds != null ? fieldSpeeds : new ChassisSpeeds();
    double vx = safeSpeeds.vxMetersPerSecond;
    double vy = safeSpeeds.vyMetersPerSecond;
    double speedNorm = Math.hypot(vx, vy);
    if (speedNorm > AlignToCoralCommandConstants.MAX_LINEAR_SPEED_MPS) {
      double scale = AlignToCoralCommandConstants.MAX_LINEAR_SPEED_MPS / speedNorm;
      vx *= scale;
      vy *= scale;
    }
    prevVxField = vx;
    prevVyField = vy;

    thetaController.reset(
        currentPose.getRotation().getRadians(),
        MathUtil.clamp(
            safeSpeeds.omegaRadiansPerSecond,
            -AlignToCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC,
            AlignToCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC));
  }

  /**
   * 计算场坐标底盘控制速度：
   * 平移直接对有符号二维位移向量应用梯形制动包络（sqrt(2 * a * d) 与比例收敛取小）及二维加速度限幅，
   * 确保偏角退距滑动、超调拉回或视觉微调时均严格受加速度约束，无阶跃冲刺或标量符号折叠。
   */
  public ChassisSpeeds calculateFieldSpeeds(Pose2d currentPose) {
    Translation2d effectiveTarget = computeEffectiveTargetTranslation(currentPose);
    Translation2d toTarget = effectiveTarget.minus(currentPose.getTranslation());
    double distance = toTarget.getNorm();

    double desiredVx = 0.0;
    double desiredVy = 0.0;
    if (distance > MIN_VECTOR_DISTANCE_METERS) {
      double linearSpeed = AlignToCoralCommandConstants.TRANSLATION_KP * distance;
      double brakeAccel =
          AlignToCoralCommandConstants.MAX_LINEAR_ACCEL_MPS_SQ * BRAKE_ACCEL_UTILIZATION;
      double brakeSpeed = Math.sqrt(2.0 * brakeAccel * distance);
      double desiredSpeed =
          Math.min(
              AlignToCoralCommandConstants.MAX_LINEAR_SPEED_MPS,
              Math.min(linearSpeed, brakeSpeed));
      desiredVx = desiredSpeed * (toTarget.getX() / distance);
      desiredVy = desiredSpeed * (toTarget.getY() / distance);
    }

    double dvx = desiredVx - prevVxField;
    double dvy = desiredVy - prevVyField;
    double dvNorm = Math.hypot(dvx, dvy);
    double maxDeltaV = AlignToCoralCommandConstants.MAX_LINEAR_ACCEL_MPS_SQ * LOOP_PERIOD_SEC;
    if (dvNorm > maxDeltaV) {
      double scale = maxDeltaV / dvNorm;
      dvx *= scale;
      dvy *= scale;
    }

    double vx = prevVxField + dvx;
    double vy = prevVyField + dvy;
    double speedNorm = Math.hypot(vx, vy);
    if (speedNorm > AlignToCoralCommandConstants.MAX_LINEAR_SPEED_MPS) {
      double scale = AlignToCoralCommandConstants.MAX_LINEAR_SPEED_MPS / speedNorm;
      vx *= scale;
      vy *= scale;
    }
    prevVxField = vx;
    prevVyField = vy;

    double omegaFeedback =
        thetaController.calculate(
            currentPose.getRotation().getRadians(), targetPose.getRotation().getRadians());
    double omega =
        MathUtil.clamp(
            thetaController.getSetpoint().velocity + omegaFeedback,
            -AlignToCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC,
            AlignToCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC);

    return new ChassisSpeeds(vx, vy, omega);
  }

  /**
   * 偏角未摆正前，将平移目标沿木箱法向平滑外退最多 APPROACH_STAGING_EXTRA_FORWARD_METERS，
   * 优先在安全距离处把车身转正平行、对齐支杆中心线，再直推贴近，防止正方形车角斜撞木箱。
   */
  public Translation2d computeEffectiveTargetTranslation(Pose2d currentPose) {
    double angleErrDeg = Math.abs(getAngleErrorDegrees(currentPose));
    double startDeg = AlignToCoralCommandConstants.APPROACH_STANDOFF_START_ANGLE_DEG;
    double fullDeg = AlignToCoralCommandConstants.APPROACH_STANDOFF_FULL_ANGLE_DEG;
    double standoffScale = MathUtil.clamp((angleErrDeg - startDeg) / (fullDeg - startDeg), 0.0, 1.0);
    if (standoffScale <= 1e-6) {
      return targetPose.getTranslation();
    }
    double extraBackoff =
        standoffScale * AlignToCoralCommandConstants.APPROACH_STAGING_EXTRA_FORWARD_METERS;
    Translation2d backoff =
        new Translation2d(-extraBackoff, 0.0).rotateBy(targetPose.getRotation());
    return targetPose.getTranslation().plus(backoff);
  }

  public boolean isWithinTolerance(Pose2d pose, double multiplier) {
    return getPositionErrorMeters(pose)
            <= AlignToCoralCommandConstants.POSITION_TOLERANCE_METERS * multiplier
        && Math.abs(getAngleErrorDegrees(pose))
            <= AlignToCoralCommandConstants.ANGLE_TOLERANCE_DEGREES * multiplier;
  }

  /** 更新到位去抖计时器，连续满足容差达到阈值后返回 true。 */
  public boolean updateAtTargetDebounce(Pose2d pose, double nowSec) {
    if (isWithinTolerance(pose, 1.0)) {
      if (Double.isNaN(atTargetSinceSec)) {
        atTargetSinceSec = nowSec;
      }
      return (nowSec - atTargetSinceSec) >= AlignToCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS;
    }
    atTargetSinceSec = Double.NaN;
    return false;
  }

  public void resetAtTargetDebounce() {
    atTargetSinceSec = Double.NaN;
  }

  public double getPositionErrorMeters(Pose2d currentPose) {
    return targetLocked
        ? currentPose.getTranslation().getDistance(targetPose.getTranslation())
        : 0.0;
  }

  public double getAngleErrorDegrees(Pose2d currentPose) {
    return targetLocked
        ? targetPose.getRotation().minus(currentPose.getRotation()).getDegrees()
        : 0.0;
  }

  public boolean isTargetLocked() {
    return targetLocked;
  }

  public int getLockedTagId() {
    return lockedTagId;
  }

  public Pose2d getTargetPose() {
    return targetPose;
  }

  public String getBlockReason() {
    return blockReason;
  }

  private static Pose2d blendPose(Pose2d previous, Pose2d measured, double alpha) {
    double x = previous.getX() + alpha * (measured.getX() - previous.getX());
    double y = previous.getY() + alpha * (measured.getY() - previous.getY());
    double angleErrorRad = measured.getRotation().minus(previous.getRotation()).getRadians();
    Rotation2d rot = previous.getRotation().plus(Rotation2d.fromRadians(alpha * angleErrorRad));
    return new Pose2d(x, y, rot);
  }
}
