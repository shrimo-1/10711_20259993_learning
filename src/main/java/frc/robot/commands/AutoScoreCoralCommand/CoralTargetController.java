package frc.robot.commands.AutoScoreCoralCommand;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

/**
 * 供 AutoScoreCoralCommand 使用的全局位姿对准控制器（支持 360° 任意朝向安全逼近）。
 *
 * - 直接消费由底盘融合定位（MegaTag2 + 里程计）与 2025 AndyMark 地图解析出的固定场地目标 Pose2d；
 * - 背面/侧后方采用选侧锁存的分段绕行（先横向撤出木架外廓走廊、再沿外侧通道过面、整车越界后再回正贴靠）；
 * - 正面逼近结合实测法向速度、旋转后车体投影半长与制动余量做实时净空准入，净空不足立即紧急刹停或退离；
 * - 平移与最终输出角速度均逐拍执行加速度限幅，避免 PID 叠加引起角加速度超限或行进切入顿挫。
 */
public final class CoralTargetController {
  private static final double MIN_VECTOR_DISTANCE_METERS = 1e-6;
  private static final double LOOP_PERIOD_SEC = 0.02;

  /** 木架背面分段绕行阶段：先横移出走廊，再沿外通道过面，整车回到正面安全区后解除。 */
  public enum BypassPhase {
    NONE,
    SIDE_CLEAR,
    PASS_FACE
  }

  private final ProfiledPIDController thetaController =
      new ProfiledPIDController(
          AutoScoreCoralCommandConstants.ROTATION_KP,
          AutoScoreCoralCommandConstants.ROTATION_KI,
          AutoScoreCoralCommandConstants.ROTATION_KD,
          new TrapezoidProfile.Constraints(
              AutoScoreCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC,
              AutoScoreCoralCommandConstants.MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ));

  private boolean targetLocked = false;
  private int lockedTagId = -1;
  private Pose2d targetPose = Pose2d.kZero;
  private double atTargetSinceSec = Double.NaN;
  private double prevVxField = 0.0;
  private double prevVyField = 0.0;
  private double prevOmegaRadPerSec = 0.0;
  private BypassPhase bypassPhase = BypassPhase.NONE;
  private double bypassSideSign = 0.0;
  private double bypassHoldHeadingRad = 0.0;
  private String blockReason = "WAIT_FOR_LOCALIZATION";

  public CoralTargetController() {
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** 命令启动时重置锁定状态、绕行阶段、去抖计时与控制器初态。 */
  public void resetSession(Pose2d currentPose, ChassisSpeeds fieldSpeeds) {
    targetLocked = false;
    lockedTagId = -1;
    targetPose = Pose2d.kZero;
    atTargetSinceSec = Double.NaN;
    bypassPhase = BypassPhase.NONE;
    bypassSideSign = 0.0;
    bypassHoldHeadingRad = currentPose.getRotation().getRadians();
    blockReason = "WAIT_FOR_LOCALIZATION";
    resetMotionControllers(currentPose, fieldSpeeds);
  }

  /** 锁定从场地地图解析出的目标 Reef Tag 与停靠位姿，并用当前场速度初始化平滑控制初态。 */
  public void lockTarget(
      int tagId, Pose2d resolvedTargetPose, Pose2d currentPose, ChassisSpeeds fieldSpeeds) {
    targetLocked = true;
    lockedTagId = tagId;
    targetPose = resolvedTargetPose;
    atTargetSinceSec = Double.NaN;
    bypassPhase = BypassPhase.NONE;
    bypassSideSign = 0.0;
    bypassHoldHeadingRad = currentPose.getRotation().getRadians();
    blockReason = "NONE";
    resetMotionControllers(currentPose, fieldSpeeds);
  }

  /** 用当前机器人位姿与场坐标实际速度初始化二维平移与角速度记忆及航向梯形控制器，消除切入顿挫。 */
  public void resetMotionControllers(Pose2d currentPose, ChassisSpeeds fieldSpeeds) {
    ChassisSpeeds safeSpeeds = fieldSpeeds != null ? fieldSpeeds : new ChassisSpeeds();
    double vx = safeSpeeds.vxMetersPerSecond;
    double vy = safeSpeeds.vyMetersPerSecond;
    double speedNorm = Math.hypot(vx, vy);
    if (speedNorm > AutoScoreCoralCommandConstants.MAX_LINEAR_SPEED_MPS) {
      double scale = AutoScoreCoralCommandConstants.MAX_LINEAR_SPEED_MPS / speedNorm;
      vx *= scale;
      vy *= scale;
    }
    prevVxField = vx;
    prevVyField = vy;

    double initialOmega =
        MathUtil.clamp(
            safeSpeeds.omegaRadiansPerSecond,
            -AutoScoreCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC,
            AutoScoreCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC);
    prevOmegaRadPerSec = initialOmega;
    thetaController.reset(currentPose.getRotation().getRadians(), initialOmega);
  }

  /** 按内部记忆速度计算场坐标控制速度（便于离线单测在不注入外部实测速度时调用）。 */
  public ChassisSpeeds calculateFieldSpeeds(Pose2d currentPose) {
    return calculateFieldSpeeds(currentPose, null);
  }

  /**
   * 计算场坐标底盘控制速度：
   * - 背面/侧后方按锁存侧分段执行横向撤出 -> 沿外走廊过面 -> 正面回正贴靠；
   * - 正面逼近结合实测法向速度与车体投影半长执行制动余量准入，净空不足时立即启用法向急刹或退离；
   * - 最终输出的平移速度与角速度均逐拍限幅，严格满足加速度与角加速度约束。
   */
  public ChassisSpeeds calculateFieldSpeeds(Pose2d currentPose, ChassisSpeeds measuredFieldSpeeds) {
    Translation2d localPos = toTargetLocal(currentPose.getTranslation());
    Translation2d effectiveTarget = computeEffectiveTargetTranslation(currentPose);
    Translation2d toTarget = effectiveTarget.minus(currentPose.getTranslation());
    double distance = toTarget.getNorm();

    double desiredVx = 0.0;
    double desiredVy = 0.0;
    double normalBrakeAccel = AutoScoreCoralCommandConstants.APPROACH_BRAKE_DECEL_MPS_SQ;
    double latencySec = AutoScoreCoralCommandConstants.CONTROL_LATENCY_COMPENSATION_SEC;
    double measuredLinearSpeed =
        measuredFieldSpeeds != null
            ? Math.hypot(measuredFieldSpeeds.vxMetersPerSecond, measuredFieldSpeeds.vyMetersPerSecond)
            : Math.hypot(prevVxField, prevVyField);
    double measuredAbsOmega =
        measuredFieldSpeeds != null
            ? Math.abs(measuredFieldSpeeds.omegaRadiansPerSecond)
            : Math.abs(prevOmegaRadPerSec);
    if (distance > MIN_VECTOR_DISTANCE_METERS) {
      double linearSpeed = AutoScoreCoralCommandConstants.TRANSLATION_KP * distance;
      double stictionFloor =
          computeTranslationStictionFloorMps(distance)
              * computeSpeedGate(
                  measuredLinearSpeed,
                  AutoScoreCoralCommandConstants.STICTION_ASSIST_SPEED_FULL_MPS,
                  AutoScoreCoralCommandConstants.STICTION_ASSIST_SPEED_ZERO_MPS);
      double brakeSpeed =
          computeLatencyCompensatedBrakeSpeed(distance, normalBrakeAccel, latencySec);
      double desiredSpeed =
          Math.min(
              AutoScoreCoralCommandConstants.MAX_LINEAR_SPEED_MPS,
              Math.min(Math.max(linearSpeed, stictionFloor), brakeSpeed));
      desiredVx = desiredSpeed * (toTarget.getX() / distance);
      desiredVy = desiredSpeed * (toTarget.getY() / distance);
    }

    // 将期望速度、上一拍记忆速度与实测速度统一投影到目标局部坐标系（+X 朝木架法向，+Y 沿木架切向）
    Translation2d desiredLocal =
        new Translation2d(desiredVx, desiredVy).rotateBy(targetPose.getRotation().unaryMinus());
    Translation2d prevLocal =
        new Translation2d(prevVxField, prevVyField).rotateBy(targetPose.getRotation().unaryMinus());
    double measuredLocalVx = prevLocal.getX();
    if (measuredFieldSpeeds != null) {
      Translation2d measuredLocal =
          new Translation2d(
                  measuredFieldSpeeds.vxMetersPerSecond, measuredFieldSpeeds.vyMetersPerSecond)
              .rotateBy(targetPose.getRotation().unaryMinus());
      measuredLocalVx = measuredLocal.getX();
    }

    double desiredLocalVx = desiredLocal.getX();
    double desiredLocalVy = desiredLocal.getY();
    double angleErrRad = targetPose.getRotation().minus(currentPose.getRotation()).getRadians();
    boolean emergencyNormalBraking = false;
    boolean blockCornerSwingIntoWall = false;

    // 正面逼近区法向净空准入与带速接管急刹护栏：防止手控高速向架切入或偏角甩角撞到 Tag 平面。
    if (bypassPhase == BypassPhase.NONE
        && localPos.getX() <= AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS) {
      double halfExtentX = computeNormalHalfExtentMeters(angleErrRad);
      double frontClearance =
          AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS - localPos.getX() - halfExtentX;
      double incomingSpeed = Math.max(0.0, Math.max(prevLocal.getX(), measuredLocalVx));
      double minClearance = AutoScoreCoralCommandConstants.MIN_WALL_CLEARANCE_METERS;
      double requiredNormalStopDist =
          (incomingSpeed * incomingSpeed) / (2.0 * normalBrakeAccel)
              + incomingSpeed * latencySec
              + minClearance;

      if (frontClearance <= minClearance) {
        emergencyNormalBraking = true;
        blockCornerSwingIntoWall = true;
        double retreatSpeed =
            Math.min(
                AutoScoreCoralCommandConstants.MAX_LINEAR_SPEED_MPS,
                Math.max(0.35, (minClearance - frontClearance) * 4.0));
        desiredLocalVx = Math.min(desiredLocalVx, -retreatSpeed);
      } else if (incomingSpeed > 1e-3 && requiredNormalStopDist > frontClearance) {
        emergencyNormalBraking = true;
        blockCornerSwingIntoWall = true;
        desiredLocalVx = Math.min(desiredLocalVx, 0.0);
      } else {
        double usableClearance = Math.max(0.0, frontClearance - minClearance);
        double maxSafeApproachSpeed =
            computeLatencyCompensatedBrakeSpeed(usableClearance, normalBrakeAccel, latencySec);
        desiredLocalVx = Math.min(desiredLocalVx, maxSafeApproachSpeed);
      }
    }

    double nextLocalVx;
    double nextLocalVy;
    double maxNormalDeltaV = AutoScoreCoralCommandConstants.MAX_LINEAR_ACCEL_MPS_SQ * LOOP_PERIOD_SEC;
    if (emergencyNormalBraking && desiredLocalVx < prevLocal.getX()) {
      double maxBrakeDeltaV =
          AutoScoreCoralCommandConstants.EMERGENCY_BRAKE_ACCEL_MPS_SQ * LOOP_PERIOD_SEC;
      // 紧急制动时必须从上一拍指令继续向下猛砍（绝不向更高的 measuredLocalVx 回拉），切向保持常规加速度限幅。
      nextLocalVx = Math.max(desiredLocalVx, prevLocal.getX() - maxBrakeDeltaV);
      nextLocalVy =
          MathUtil.clamp(
              desiredLocalVy, prevLocal.getY() - maxNormalDeltaV, prevLocal.getY() + maxNormalDeltaV);
    } else {
      double dvxLocal = desiredLocalVx - prevLocal.getX();
      double dvyLocal = desiredLocalVy - prevLocal.getY();
      double dvNorm = Math.hypot(dvxLocal, dvyLocal);
      if (dvNorm > maxNormalDeltaV) {
        double scale = maxNormalDeltaV / dvNorm;
        dvxLocal *= scale;
        dvyLocal *= scale;
      }
      nextLocalVx = prevLocal.getX() + dvxLocal;
      nextLocalVy = prevLocal.getY() + dvyLocal;
    }

    Translation2d fieldVel =
        new Translation2d(nextLocalVx, nextLocalVy).rotateBy(targetPose.getRotation());
    double vx = fieldVel.getX();
    double vy = fieldVel.getY();
    double speedNorm = Math.hypot(vx, vy);
    if (speedNorm > AutoScoreCoralCommandConstants.MAX_LINEAR_SPEED_MPS) {
      double scale = AutoScoreCoralCommandConstants.MAX_LINEAR_SPEED_MPS / speedNorm;
      vx *= scale;
      vy *= scale;
    }
    prevVxField = vx;
    prevVyField = vy;

    // 航向控制：SIDE_CLEAR 横向撤离木架背面走廊期间保持锁存航向不甩尾；
    // 紧急贴墙急刹期间禁止朝增大法向车体投影的方向旋转。
    double desiredHeadingRad =
        bypassPhase == BypassPhase.SIDE_CLEAR
            ? bypassHoldHeadingRad
            : targetPose.getRotation().getRadians();
    double omegaFeedback =
        thetaController.calculate(currentPose.getRotation().getRadians(), desiredHeadingRad);
    double rawOmega = thetaController.getSetpoint().velocity + omegaFeedback;
    if (bypassPhase != BypassPhase.SIDE_CLEAR) {
      double headingErrRad =
          MathUtil.angleModulus(desiredHeadingRad - currentPose.getRotation().getRadians());
      double rotStictionFloor =
          computeRotationStictionFloorRadPerSec(Math.abs(Math.toDegrees(headingErrRad)))
              * computeSpeedGate(
                  measuredAbsOmega,
                  AutoScoreCoralCommandConstants.STICTION_ASSIST_OMEGA_FULL_RAD_PER_SEC,
                  AutoScoreCoralCommandConstants.STICTION_ASSIST_OMEGA_ZERO_RAD_PER_SEC);
      if (rotStictionFloor > 0.0 && Math.abs(rawOmega) < rotStictionFloor) {
        rawOmega = Math.copySign(rotStictionFloor, headingErrRad);
      }
    }
    rawOmega =
        MathUtil.clamp(
            rawOmega,
            -AutoScoreCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC,
            AutoScoreCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC);
    if (blockCornerSwingIntoWall) {
      double currentHalfExtent = computeNormalHalfExtentMeters(angleErrRad);
      double nextErrRad = angleErrRad - rawOmega * LOOP_PERIOD_SEC;
      if (computeNormalHalfExtentMeters(nextErrRad) > currentHalfExtent + 1e-5) {
        rawOmega = 0.0;
      }
    }

    double maxDeltaOmega =
        AutoScoreCoralCommandConstants.MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ * LOOP_PERIOD_SEC;
    double omega =
        MathUtil.clamp(
            rawOmega, prevOmegaRadPerSec - maxDeltaOmega, prevOmegaRadPerSec + maxDeltaOmega);
    omega =
        MathUtil.clamp(
            omega,
            -AutoScoreCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC,
            AutoScoreCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC);
    prevOmegaRadPerSec = omega;

    return new ChassisSpeeds(vx, vy, omega);
  }

  /**
   * 计算 360° 防撞有效平移目标点（含背面分段绕行与正面航向退距）：
   * 1) 车处于木架背面/侧后方（xLocal > 0.08m）时锁存绕行侧，先在 SIDE_CLEAR 纯横向撤离出木架走廊，
   *    整车越过侧向净空后进入 PASS_FACE 沿安全外通道直线退过木架正面，直到整车越过正面退距线再切回正面逼近；
   * 2) 正面半空间按航向误差两段平滑外退（6°->18° 退至 0.25m，18°->45° 退至 0.42m），转正后再直推贴近。
   */
  public Translation2d computeEffectiveTargetTranslation(Pose2d currentPose) {
    Translation2d localPos = toTargetLocal(currentPose.getTranslation());
    double angleErrDeg = Math.abs(getAngleErrorDegrees(currentPose));
    double extraBackoff = computeStandoffBackoffMeters(angleErrDeg);

    updateBypassPhase(localPos, currentPose.getRotation().getRadians());

    if (bypassPhase == BypassPhase.SIDE_CLEAR) {
      double holdX =
          Math.max(localPos.getX(), AutoScoreCoralCommandConstants.BEHIND_FACE_X_THRESHOLD_METERS);
      Translation2d sideClearLocal =
          new Translation2d(
              holdX, bypassSideSign * AutoScoreCoralCommandConstants.BYPASS_LATERAL_WAYPOINT_METERS);
      return toFieldTranslation(sideClearLocal);
    }

    if (bypassPhase == BypassPhase.PASS_FACE) {
      double bypassFrontX =
          Math.max(
              extraBackoff, AutoScoreCoralCommandConstants.APPROACH_STAGING_FULL_EXTRA_FORWARD_METERS);
      Translation2d passFaceLocal =
          new Translation2d(
              -bypassFrontX,
              bypassSideSign * AutoScoreCoralCommandConstants.BYPASS_LATERAL_WAYPOINT_METERS);
      return toFieldTranslation(passFaceLocal);
    }

    if (extraBackoff <= 1e-6) {
      return targetPose.getTranslation();
    }
    return toFieldTranslation(new Translation2d(-extraBackoff, 0.0));
  }

  /** 分段线性计算航向误差对应的安全法向退距（米）。 */
  public static double computeStandoffBackoffMeters(double absAngleErrorDeg) {
    double startDeg = AutoScoreCoralCommandConstants.APPROACH_STANDOFF_START_ANGLE_DEG;
    double midDeg = AutoScoreCoralCommandConstants.APPROACH_STANDOFF_MID_ANGLE_DEG;
    double fullDeg = AutoScoreCoralCommandConstants.APPROACH_STANDOFF_FULL_ANGLE_DEG;
    double midBackoff = AutoScoreCoralCommandConstants.APPROACH_STAGING_MID_EXTRA_FORWARD_METERS;
    double fullBackoff = AutoScoreCoralCommandConstants.APPROACH_STAGING_FULL_EXTRA_FORWARD_METERS;

    if (absAngleErrorDeg <= startDeg) {
      return 0.0;
    }
    if (absAngleErrorDeg <= midDeg) {
      double t = (absAngleErrorDeg - startDeg) / (midDeg - startDeg);
      return t * midBackoff;
    }
    if (absAngleErrorDeg <= fullDeg) {
      double t = (absAngleErrorDeg - midDeg) / (fullDeg - midDeg);
      return midBackoff + t * (fullBackoff - midBackoff);
    }
    return fullBackoff;
  }

  /** 计算方形车体在相对目标偏角下的法向半投影长度（米）。 */
  public static double computeNormalHalfExtentMeters(double angleErrorRad) {
    return AutoScoreCoralCommandConstants.ROBOT_HALF_SIZE_METERS
        * (Math.abs(Math.cos(angleErrorRad)) + Math.abs(Math.sin(angleErrorRad)));
  }

  /** 计算带执行滞后补偿的安全制动包络速度上限（满足 v*t + v^2/(2a) <= dist）。 */
  public static double computeLatencyCompensatedBrakeSpeed(
      double distanceMeters, double decelMpsSq, double latencySec) {
    if (distanceMeters <= 0.0 || decelMpsSq <= 0.0) {
      return 0.0;
    }
    double aT = decelMpsSq * Math.max(0.0, latencySec);
    return Math.max(0.0, -aT + Math.sqrt(aT * aT + 2.0 * decelMpsSq * distanceMeters));
  }

  /** 根据实测速度计算静摩擦补偿使能权重（低速卡死时 1.0，带着惯性滑行时平滑淡出至 0.0）。 */
  public static double computeSpeedGate(double measuredSpeed, double fullSpeed, double zeroSpeed) {
    if (measuredSpeed <= fullSpeed) {
      return 1.0;
    }
    if (measuredSpeed >= zeroSpeed) {
      return 0.0;
    }
    return (zeroSpeed - measuredSpeed) / (zeroSpeed - fullSpeed);
  }

  /** 计算末端平移静摩擦补偿底速（米/秒）：在淡出区间线性衰减至 0，防止目标附近来回抖动。 */
  public static double computeTranslationStictionFloorMps(double distanceMeters) {
    double start = AutoScoreCoralCommandConstants.TRANSLATION_STICTION_FADE_START_METERS;
    double end = AutoScoreCoralCommandConstants.TRANSLATION_STICTION_FADE_END_METERS;
    if (distanceMeters <= start) {
      return 0.0;
    }
    if (distanceMeters >= end) {
      return AutoScoreCoralCommandConstants.MIN_TRANSLATION_SPEED_MPS;
    }
    double t = (distanceMeters - start) / (end - start);
    return t * AutoScoreCoralCommandConstants.MIN_TRANSLATION_SPEED_MPS;
  }

  /** 计算末端小角误差静摩擦补偿角速度（弧度/秒）。 */
  public static double computeRotationStictionFloorRadPerSec(double absAngleErrorDeg) {
    double start = AutoScoreCoralCommandConstants.ROTATION_STICTION_FADE_START_DEG;
    double end = AutoScoreCoralCommandConstants.ROTATION_STICTION_FADE_END_DEG;
    if (absAngleErrorDeg <= start) {
      return 0.0;
    }
    if (absAngleErrorDeg >= end) {
      return AutoScoreCoralCommandConstants.MIN_ROTATION_SPEED_RAD_PER_SEC;
    }
    double t = (absAngleErrorDeg - start) / (end - start);
    return t * AutoScoreCoralCommandConstants.MIN_ROTATION_SPEED_RAD_PER_SEC;
  }

  public boolean isWithinTolerance(Pose2d pose, double multiplier) {
    return getPositionErrorMeters(pose)
            <= AutoScoreCoralCommandConstants.POSITION_TOLERANCE_METERS * multiplier
        && Math.abs(getAngleErrorDegrees(pose))
            <= AutoScoreCoralCommandConstants.ANGLE_TOLERANCE_DEGREES * multiplier;
  }

  /** 更新到位去抖计时器，连续满足容差达到阈值后返回 true。 */
  public boolean updateAtTargetDebounce(Pose2d pose, double nowSec) {
    if (isWithinTolerance(pose, 1.0)) {
      if (Double.isNaN(atTargetSinceSec)) {
        atTargetSinceSec = nowSec;
      }
      return (nowSec - atTargetSinceSec) >= AutoScoreCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS;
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

  public BypassPhase getBypassPhase() {
    return bypassPhase;
  }

  public String getBlockReason() {
    return blockReason;
  }

  private void updateBypassPhase(Translation2d localPos, double currentHeadingRad) {
    double clearThreshold = AutoScoreCoralCommandConstants.BYPASS_LATERAL_CLEARANCE_METERS;
    double reenterSideThreshold =
        clearThreshold - AutoScoreCoralCommandConstants.BYPASS_LATERAL_HYSTERESIS_METERS;

    switch (bypassPhase) {
      case NONE -> {
        if (localPos.getX() > AutoScoreCoralCommandConstants.BEHIND_FACE_X_THRESHOLD_METERS) {
          bypassSideSign = localPos.getY() >= 0.0 ? 1.0 : -1.0;
          bypassHoldHeadingRad = currentHeadingRad;
          if (Math.abs(localPos.getY()) < clearThreshold) {
            bypassPhase = BypassPhase.SIDE_CLEAR;
          } else {
            bypassPhase = BypassPhase.PASS_FACE;
          }
        }
      }
      case SIDE_CLEAR -> {
        if (bypassSideSign * localPos.getY() >= clearThreshold) {
          bypassPhase = BypassPhase.PASS_FACE;
        }
      }
      case PASS_FACE -> {
        if (localPos.getX() <= AutoScoreCoralCommandConstants.BYPASS_FRONT_EXIT_X_METERS) {
          bypassPhase = BypassPhase.NONE;
          bypassSideSign = 0.0;
        } else if (bypassSideSign * localPos.getY() < reenterSideThreshold) {
          bypassHoldHeadingRad = currentHeadingRad;
          bypassPhase = BypassPhase.SIDE_CLEAR;
        }
      }
    }
  }

  private Translation2d toTargetLocal(Translation2d fieldTranslation) {
    return fieldTranslation
        .minus(targetPose.getTranslation())
        .rotateBy(targetPose.getRotation().unaryMinus());
  }

  private Translation2d toFieldTranslation(Translation2d localTranslation) {
    return targetPose.getTranslation().plus(localTranslation.rotateBy(targetPose.getRotation()));
  }
}
