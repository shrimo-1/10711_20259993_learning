package frc.robot.subsystems.vision;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.Utils;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.lib.LimelightHelpers;
import frc.robot.lib.LimelightHelpers.PoseEstimate;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

/**
 * Limelight MegaTag2 全场视觉定位子系统。
 *
 * 在 Robot.robotPeriodic（CommandScheduler.run 之前）调用 update(CommandSwerveDrivetrain)：
 * - 仅在 Disabled 静止状态（同时校验轮速与 Pigeon2 世界 Z 角速度）下，用同一连续窗口内 3 帧自洽的低模糊度
 *   MegaTag1 自动调用 drivetrain.resetPose(...) 将底盘坐标系与 2025 AndyMark .fmap 对齐；
 * - 若 Disabled 检测到搬架/抱车大偏差但未攒满 3 帧即 Enabled，则保持 reseedPending 阻止旧位姿自动锁定；
 * - 对齐完成后，每周期写入 Pigeon2 全局航向（NoFlush + 单次 Flush），对每帧 MegaTag2 只处理一次，
 *   按曝光年龄、运动速度、重锚缓冲及 samplePoseAt 历史航向/XY 一致性过滤后再融合进底盘里程计。
 */
public class Vision extends SubsystemBase {
  public static final Vision mInstance = new Vision(VisionConstants.LIMELIGHT_NAME);

  private static final double MAX_FUTURE_TIMESTAMP_SLACK_SEC = 0.05;

  private final String name;
  private final Alert disconnectedAlert;

  private boolean enabled;
  private boolean wasConnected = false;
  private double lastHeartbeat = Double.NaN;
  private long lastHeartbeatChangeUs = 0L;

  private boolean poseInitialized = false;
  private boolean reseedPending = false;
  private boolean suppressAutoReseedInCurrentDisable = false;
  private double poseInitializedAtFpgaSec = Double.NEGATIVE_INFINITY;
  private double lastSeenSeedTimestampSec = -1.0;
  private double lastAcceptedSeedTimestampSec = Double.NaN;
  private Pose2d firstSeedCandidatePose = null;
  private Pose2d lastSeedCandidatePose = null;
  private int consistentSeedCount = 0;

  private double lastSeenMt2TimestampSec = -1.0;
  private double lastFusedEstimateTimestampSec = -1.0;
  private double lastVisionUpdateFpgaSec = Double.NaN;

  private Vision(String name) {
    this(name, Constants.currentMode == Constants.Mode.REAL);
  }

  /** 独立构造器（用于离线单元测试，避免修改全局单例状态）。 */
  public Vision(String name, boolean enabled) {
    super(name);
    this.name = name;
    this.enabled = enabled;
    this.disconnectedAlert =
        new Alert("Disconnected vision camera \"" + name + "\".", AlertType.kWarning);
    if (enabled) {
      LimelightHelpers.SetIMUMode(name, VisionConstants.LIMELIGHT_IMU_MODE_EXTERNAL_AND_SEED);
    }
  }

  /** 每周期刷新连接状态、按需执行 Disabled 静止地图锚定、并融合 MegaTag2 全场位姿进底盘里程计。 */
  public void update(CommandSwerveDrivetrain drivetrain) {
    if (!enabled) {
      return;
    }

    long nowUs = RobotController.getFPGATime();
    double nowSec = Timer.getFPGATimestamp();
    boolean connected = updateHeartbeat(LimelightHelpers.getHeartbeat(name), nowUs);
    disconnectedAlert.set(!connected);
    Logger.recordOutput("Vision/Connected", connected);
    Logger.recordOutput("Vision/PoseInitialized", isPoseInitialized());
    Logger.recordOutput("Vision/ReseedPending", reseedPending);

    if (!connected) {
      wasConnected = false;
      resetSeedFilter();
      Logger.recordOutput("Vision/TV", false);
      Logger.recordOutput("Vision/Accepted", false);
      return;
    }

    // Limelight 若晚于 roboRIO 启动或网络闪断重连，补发一次 IMU 模式配置确保 MegaTag2 使用外部陀螺仪。
    if (!wasConnected) {
      LimelightHelpers.SetIMUMode(name, VisionConstants.LIMELIGHT_IMU_MODE_EXTERNAL_AND_SEED);
      wasConnected = true;
    }

    var driveState = drivetrain.getState();
    Pose2d currentPose = driveState.Pose;
    ChassisSpeeds speeds = driveState.Speeds;
    double gyroYawRateRadPerSec =
        drivetrain.getPigeon2().getAngularVelocityZWorld(false).getValue().in(RadiansPerSecond);
    boolean disabled = DriverStation.isDisabled();
    boolean tv = LimelightHelpers.getTV(name);
    Logger.recordOutput("Vision/TV", tv);

    // 1) 仅在 Disabled 静止时执行 MegaTag1 首次锚定或搬架重锚；Enabled 周期一律拒绝 MT1 硬重置并清空窗口。
    PoseEstimate mt1 = (disabled || tv) ? LimelightHelpers.getBotPoseEstimate_wpiBlue(name) : null;
    recordMegaTag1Diagnostics(mt1, currentPose);

    if (disabled) {
      if (processSeedEstimate(mt1, currentPose, speeds, gyroYawRateRadPerSec, true, nowSec)) {
        drivetrain.resetPose(mt1.pose);
        drivetrain.clearCustomOperatorPerspective();
        currentPose = mt1.pose;
        LimelightHelpers.SetRobotOrientation_NoFlush(
            name, currentPose.getRotation().getDegrees(), 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers.Flush();
        Logger.recordOutput("Vision/SeedPose", mt1.pose);
        Logger.recordOutput("Vision/PoseInitialized", isPoseInitialized());
        Logger.recordOutput("Vision/ReseedPending", reseedPending);
        Logger.recordOutput("Vision/Accepted", false);
        return;
      }
      Logger.recordOutput("Vision/PoseInitialized", isPoseInitialized());
      Logger.recordOutput("Vision/ReseedPending", reseedPending);
    } else {
      suppressAutoReseedInCurrentDisable = false;
      resetSeedFilter();
    }

    if (!isPoseInitialized()) {
      Logger.recordOutput("Vision/Accepted", false);
      return;
    }

    // 2) 每周期先把底盘 Pigeon2 地图航向写入 Limelight（NoFlush + 单次 Flush），再读取 MegaTag2 解算结果。
    double yawDeg = currentPose.getRotation().getDegrees();
    double yawRateDegPerSec = Math.toDegrees(gyroYawRateRadPerSec);
    LimelightHelpers.SetRobotOrientation_NoFlush(name, yawDeg, yawRateDegPerSec, 0.0, 0.0, 0.0, 0.0);
    LimelightHelpers.Flush();

    PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(name);
    Optional<Pose2d> historicalPoseAtExposure =
        mt2 != null
            ? drivetrain.samplePoseAt(Utils.fpgaToCurrentTime(mt2.timestampSeconds))
            : Optional.empty();
    boolean accepted =
        processMegaTag2Estimate(mt2, speeds, gyroYawRateRadPerSec, historicalPoseAtExposure, nowSec);
    Logger.recordOutput("Vision/Accepted", accepted);

    if (accepted) {
      double xyStdDev = VisionConstants.computeXYStdDev(mt2.avgTagDist, mt2.tagCount);
      drivetrain.addVisionMeasurement(
          mt2.pose,
          Utils.fpgaToCurrentTime(mt2.timestampSeconds),
          VecBuilder.fill(xyStdDev, xyStdDev, VisionConstants.THETA_STD_DEV_RAD));

      Logger.recordOutput("Vision/MegaTag2Pose", mt2.pose);
      Logger.recordOutput("Vision/TagCount", mt2.tagCount);
      Logger.recordOutput("Vision/AvgTagDistMeters", mt2.avgTagDist);
      Logger.recordOutput("Vision/XYStdDevMeters", xyStdDev);
    }
  }

  /**
   * 处理 Disabled 静止地图锚定滤波器（轮速单参便捷重载，用于测试未注入独立陀螺仪角速度时）。
   */
  public boolean processSeedEstimate(
      PoseEstimate mt1,
      Pose2d currentPose,
      ChassisSpeeds speeds,
      boolean isDisabled,
      double nowFpgaSec) {
    return processSeedEstimate(
        mt1,
        currentPose,
        speeds,
        speeds != null ? speeds.omegaRadiansPerSecond : 0.0,
        isDisabled,
        nowFpgaSec);
  }

  /**
   * 处理 Disabled 静止地图锚定滤波器：
   * - 任何 Enabled 周期一律拒绝 MT1 硬重置并清空累计窗口；
   * - 同时校验轮速与 Pigeon2 角速度静止，拦截抱车换向；
   * - 要求同一连续窗口内满足帧龄、帧间隔、单 Tag 显式低模糊度、以及相邻帧与窗口首帧双向自洽；
   * - 若已初始化的地图在 Disabled 下检测到搬架大偏差，立即置位 reseedPending，攒满 3 帧完成重锚前阻止旧位姿自动锁定。
   */
  public boolean processSeedEstimate(
      PoseEstimate mt1,
      Pose2d currentPose,
      ChassisSpeeds speeds,
      double gyroYawRateRadPerSec,
      boolean isDisabled,
      double nowFpgaSec) {
    if (!isDisabled) {
      suppressAutoReseedInCurrentDisable = false;
      resetSeedFilter();
      return false;
    }
    if (suppressAutoReseedInCurrentDisable) {
      resetSeedFilter();
      return false;
    }
    if (!isStationaryForSeed(speeds, gyroYawRateRadPerSec)) {
      resetSeedFilter();
      return false;
    }
    if (mt1 == null || mt1.timestampSeconds <= lastSeenSeedTimestampSec + 1e-6) {
      return false;
    }
    lastSeenSeedTimestampSec = mt1.timestampSeconds;

    if (!isValidFrameAge(mt1.timestampSeconds, nowFpgaSec, VisionConstants.SEED_MAX_FRAME_AGE_SEC)
        || !shouldAcceptSeedEstimate(mt1, speeds, gyroYawRateRadPerSec)) {
      resetSeedFilter();
      return false;
    }

    if (poseInitialized) {
      if (!needsDisabledReseed(currentPose, mt1.pose)) {
        reseedPending = false;
        resetSeedFilter();
        return false;
      }
      // 已发现搬架/抱车大偏差：在 3 帧自洽完成重锚前禁止使用旧位姿自动锁定目标。
      reseedPending = true;
    }

    boolean withinGap =
        !Double.isNaN(lastAcceptedSeedTimestampSec)
            && (mt1.timestampSeconds - lastAcceptedSeedTimestampSec)
                <= VisionConstants.SEED_MAX_FRAME_GAP_SEC;
    boolean consistentWithWindow =
        withinGap
            && firstSeedCandidatePose != null
            && lastSeedCandidatePose != null
            && isSeedFrameConsistent(lastSeedCandidatePose, mt1.pose)
            && isSeedFrameConsistent(firstSeedCandidatePose, mt1.pose);

    if (consistentWithWindow) {
      consistentSeedCount++;
    } else {
      firstSeedCandidatePose = mt1.pose;
      consistentSeedCount = 1;
    }
    lastSeedCandidatePose = mt1.pose;
    lastAcceptedSeedTimestampSec = mt1.timestampSeconds;

    if (consistentSeedCount >= VisionConstants.SEED_REQUIRED_CONSISTENT_FRAMES) {
      poseInitialized = true;
      reseedPending = false;
      poseInitializedAtFpgaSec = nowFpgaSec;
      lastVisionUpdateFpgaSec = nowFpgaSec;
      resetSeedFilter();
      return true;
    }
    return false;
  }

  /**
   * 评估并消费单帧 MegaTag2 观测：
   * - 分开已见与已融合时间戳，每帧只处理一次（高速模糊被拒帧不会在停车后重复重试）；
   * - 校验重锚缓冲时长、曝光帧龄、运动速度与陀螺仪角速度；
   * - 若历史位姿采样可用，校验曝光时刻航向差（拦截重锚后仍用旧 yaw 解算的首帧）与合理 XY 跳变上限。
   */
  public boolean processMegaTag2Estimate(
      PoseEstimate mt2,
      ChassisSpeeds speeds,
      double gyroYawRateRadPerSec,
      Optional<Pose2d> historicalPoseAtExposure,
      double nowFpgaSec) {
    if (!isPoseInitialized() || mt2 == null) {
      return false;
    }
    if (mt2.timestampSeconds <= lastSeenMt2TimestampSec + 1e-6) {
      return false;
    }
    lastSeenMt2TimestampSec = mt2.timestampSeconds;

    if (mt2.timestampSeconds <= poseInitializedAtFpgaSec + VisionConstants.MT2_POST_SEED_SETTLE_SEC) {
      return false;
    }
    if (!isValidFrameAge(mt2.timestampSeconds, nowFpgaSec, VisionConstants.MT2_MAX_FRAME_AGE_SEC)) {
      return false;
    }
    if (!shouldAcceptMegaTag2Estimate(mt2, speeds)
        || Math.abs(gyroYawRateRadPerSec) > VisionConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC) {
      return false;
    }

    if (historicalPoseAtExposure != null && historicalPoseAtExposure.isPresent()) {
      Pose2d historicalPose = historicalPoseAtExposure.get();
      double yawDiffDeg =
          Math.abs(mt2.pose.getRotation().minus(historicalPose.getRotation()).getDegrees());
      if (yawDiffDeg > VisionConstants.MT2_MAX_YAW_MISMATCH_DEG) {
        return false;
      }
      double xyJumpMeters = mt2.pose.getTranslation().getDistance(historicalPose.getTranslation());
      if (xyJumpMeters > VisionConstants.MT2_MAX_ODOMETRY_JUMP_METERS) {
        return false;
      }
    }

    lastFusedEstimateTimestampSec = mt2.timestampSeconds;
    lastVisionUpdateFpgaSec = nowFpgaSec;
    return true;
  }

  /** 判断当前 MegaTag1 帧是否可用于静止地图初始化（严格过滤模糊度、超距、飞点与运动）。 */
  public static boolean shouldAcceptSeedEstimate(PoseEstimate estimate, ChassisSpeeds speeds) {
    return shouldAcceptSeedEstimate(
        estimate, speeds, speeds != null ? speeds.omegaRadiansPerSecond : 0.0);
  }

  public static boolean shouldAcceptSeedEstimate(
      PoseEstimate estimate, ChassisSpeeds speeds, double gyroYawRateRadPerSec) {
    if (!isStationaryForSeed(speeds, gyroYawRateRadPerSec) || !hasValidGeometry(estimate)) {
      return false;
    }
    if (estimate.tagCount == 1
        && estimate.avgTagDist > VisionConstants.SEED_MAX_SINGLE_TAG_DISTANCE_METERS) {
      return false;
    }
    double ambiguity = extractSingleTagAmbiguity(estimate);
    return Double.isFinite(ambiguity)
        && ambiguity <= VisionConstants.MAX_SEED_SINGLE_TAG_AMBIGUITY;
  }

  /** 判断当前 MegaTag2 帧是否满足速度、距离与场地范围门控（MegaTag2 已结合外部陀螺仪消除单 Tag 翻转）。 */
  public static boolean shouldAcceptMegaTag2Estimate(PoseEstimate estimate, ChassisSpeeds speeds) {
    if (!hasValidGeometry(estimate) || speeds == null) {
      return false;
    }
    double linearSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    return linearSpeed <= VisionConstants.MAX_LINEAR_SPEED_MPS
        && Math.abs(speeds.omegaRadiansPerSecond) <= VisionConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC;
  }

  /** 基于 Limelight 心跳（hb）自增检测相机在线状态，避免 NT 静态 tv 值导致断连误判。 */
  public boolean updateHeartbeat(double heartbeat, long nowUs) {
    if (Double.isNaN(heartbeat) || heartbeat <= 0.0) {
      return false;
    }
    if (Double.isNaN(lastHeartbeat) || heartbeat != lastHeartbeat) {
      lastHeartbeat = heartbeat;
      lastHeartbeatChangeUs = nowUs;
      return true;
    }
    return (nowUs - lastHeartbeatChangeUs) < VisionConstants.CONNECTED_TIMEOUT_US;
  }

  /** 当前全局位姿是否可信可用：需已完成锚定且不处于待重锚偏差态。 */
  public boolean isPoseInitialized() {
    return poseInitialized && !reseedPending;
  }

  public boolean isReseedPending() {
    return reseedPending;
  }

  public double getPoseInitializedAtFpgaSec() {
    return poseInitializedAtFpgaSec;
  }

  public double getLastFusedEstimateTimestampSec() {
    return lastFusedEstimateTimestampSec;
  }

  public double getLastVisionUpdateFpgaSec() {
    return lastVisionUpdateFpgaSec;
  }

  /**
   * 仅在 Disabled 下使用：把物理摆正后的已知精确地图航向直接写入底盘与 Limelight，
   * 绕过单 Tag MegaTag1 的 PnP 航向误差；随后 0.08s 由 MegaTag2 自动收敛 XY 位置。
   * 在本次 Disabled 周期内抑制自动 MT1 重锚，防止单 Tag 噪声覆写刚校准好的航向。
   */
  public void calibrateHeading(
      CommandSwerveDrivetrain drivetrain,
      Rotation2d exactHeading,
      Translation2d fallbackTranslation) {
    if (!DriverStation.isDisabled() || drivetrain == null || exactHeading == null) {
      return;
    }

    Translation2d initialTranslation = null;
    if (enabled) {
      PoseEstimate mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
      if (hasValidGeometry(mt1)) {
        initialTranslation = mt1.pose.getTranslation();
      }
    }
    if (initialTranslation == null && poseInitialized) {
      initialTranslation = drivetrain.getPose().getTranslation();
    }
    if (initialTranslation == null) {
      initialTranslation =
          fallbackTranslation != null
              ? fallbackTranslation
              : drivetrain.getPose().getTranslation();
    }

    Pose2d calibratedPose = new Pose2d(initialTranslation, exactHeading);
    drivetrain.resetPose(calibratedPose);
    drivetrain.clearCustomOperatorPerspective();

    if (enabled) {
      LimelightHelpers.SetRobotOrientation_NoFlush(
          name, exactHeading.getDegrees(), 0.0, 0.0, 0.0, 0.0, 0.0);
      LimelightHelpers.Flush();
    }

    markManualHeadingCalibrated(Timer.getFPGATimestamp());
    Logger.recordOutput("Vision/SeedPose", calibratedPose);
    Logger.recordOutput("Vision/PoseInitialized", isPoseInitialized());
    Logger.recordOutput("Vision/ReseedPending", reseedPending);
  }

  /** 标记在当前 Disabled 周期已人工校准精确航向，本周期内抑制自动 MT1 覆盖直到下次 Enabled。 */
  public void markManualHeadingCalibrated(double nowFpgaSec) {
    poseInitialized = true;
    reseedPending = false;
    suppressAutoReseedInCurrentDisable = true;
    poseInitializedAtFpgaSec = nowFpgaSec;
    resetSeedFilter();
  }

  /** 由自动阶段 PathPlanner/Choreo 已设置好初始场位姿时可直接标记已初始化。 */
  public void markPoseInitialized(double nowFpgaSec) {
    poseInitialized = true;
    reseedPending = false;
    suppressAutoReseedInCurrentDisable = false;
    poseInitializedAtFpgaSec = nowFpgaSec;
    resetSeedFilter();
  }

  /** 清除地图初始化标志，下次 Disabled 静止看到 Tag 时重新用 MegaTag1 对齐底盘坐标系。 */
  public void resetPoseInitialization() {
    poseInitialized = false;
    reseedPending = false;
    suppressAutoReseedInCurrentDisable = false;
    poseInitializedAtFpgaSec = Double.NEGATIVE_INFINITY;
    resetSeedFilter();
  }

  private static void recordMegaTag1Diagnostics(PoseEstimate mt1, Pose2d currentPose) {
    if (mt1 == null || mt1.pose == null || mt1.tagCount < 1) {
      return;
    }
    double ambiguity = extractSingleTagAmbiguity(mt1);
    Logger.recordOutput("Vision/MegaTag1Pose", mt1.pose);
    Logger.recordOutput("Vision/MT1AvgTagDistMeters", mt1.avgTagDist);
    Logger.recordOutput("Vision/MT1Ambiguity", Double.isFinite(ambiguity) ? ambiguity : -1.0);
    if (currentPose != null) {
      double yawDiffDeg = mt1.pose.getRotation().minus(currentPose.getRotation()).getDegrees();
      Logger.recordOutput("Vision/MT1MinusOdomYawDeg", yawDiffDeg);
    }
  }

  private void resetSeedFilter() {
    firstSeedCandidatePose = null;
    lastSeedCandidatePose = null;
    lastAcceptedSeedTimestampSec = Double.NaN;
    consistentSeedCount = 0;
  }

  private static boolean isValidFrameAge(
      double estimateTimestampSec, double nowFpgaSec, double maxAgeSec) {
    if (!Double.isFinite(estimateTimestampSec) || !Double.isFinite(nowFpgaSec)) {
      return false;
    }
    double ageSec = nowFpgaSec - estimateTimestampSec;
    return ageSec >= -MAX_FUTURE_TIMESTAMP_SLACK_SEC && ageSec <= maxAgeSec;
  }

  private static boolean isStationaryForSeed(ChassisSpeeds speeds, double gyroYawRateRadPerSec) {
    if (speeds == null || !Double.isFinite(gyroYawRateRadPerSec)) {
      return false;
    }
    double linearSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    return linearSpeed <= VisionConstants.SEED_MAX_LINEAR_SPEED_MPS
        && Math.abs(speeds.omegaRadiansPerSecond)
            <= VisionConstants.SEED_MAX_ANGULAR_SPEED_RAD_PER_SEC
        && Math.abs(gyroYawRateRadPerSec) <= VisionConstants.SEED_MAX_ANGULAR_SPEED_RAD_PER_SEC;
  }

  private static boolean hasValidGeometry(PoseEstimate estimate) {
    if (estimate == null || estimate.pose == null || estimate.tagCount < 1) {
      return false;
    }
    double x = estimate.pose.getX();
    double y = estimate.pose.getY();
    if (!Double.isFinite(x) || !Double.isFinite(y) || (x == 0.0 && y == 0.0)) {
      return false;
    }
    if (!VisionConstants.isWithinFieldBounds(x, y)) {
      return false;
    }
    return Double.isFinite(estimate.avgTagDist)
        && estimate.avgTagDist > 0.0
        && estimate.avgTagDist <= VisionConstants.MAX_VALID_DISTANCE_METERS;
  }

  private static boolean needsDisabledReseed(Pose2d currentPose, Pose2d measuredPose) {
    if (currentPose == null) {
      return true;
    }
    double dist = currentPose.getTranslation().getDistance(measuredPose.getTranslation());
    double angleDiffDeg =
        Math.abs(measuredPose.getRotation().minus(currentPose.getRotation()).getDegrees());
    return dist > VisionConstants.DISABLED_RESEED_DISTANCE_METERS
        || angleDiffDeg > VisionConstants.DISABLED_RESEED_ANGLE_DEG;
  }

  private static boolean isSeedFrameConsistent(Pose2d previous, Pose2d current) {
    double dist = previous.getTranslation().getDistance(current.getTranslation());
    double angleDiffDeg =
        Math.abs(current.getRotation().minus(previous.getRotation()).getDegrees());
    return dist <= VisionConstants.SEED_MAX_FRAME_JUMP_METERS
        && angleDiffDeg <= VisionConstants.SEED_MAX_FRAME_JUMP_DEG;
  }

  /**
   * 提取单 Tag PnP 模糊度：
   * - 多 Tag（tagCount >= 2）天然无二义性，返回 0.0；
   * - 单 Tag 必须包含有效的 rawFiducials[0].ambiguity，缺失时返回正无穷拒绝放行。
   */
  public static double extractSingleTagAmbiguity(PoseEstimate estimate) {
    if (estimate == null || estimate.tagCount < 1) {
      return Double.POSITIVE_INFINITY;
    }
    if (estimate.tagCount >= 2) {
      return 0.0;
    }
    if (estimate.rawFiducials == null
        || estimate.rawFiducials.length == 0
        || estimate.rawFiducials[0] == null
        || !Double.isFinite(estimate.rawFiducials[0].ambiguity)) {
      return Double.POSITIVE_INFINITY;
    }
    return estimate.rawFiducials[0].ambiguity;
  }
}
