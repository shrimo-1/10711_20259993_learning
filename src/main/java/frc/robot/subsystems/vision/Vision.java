package frc.robot.subsystems.vision;

import com.ctre.phoenix6.Utils;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.DoubleArrayEntry;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.lib.LimelightHelpers;
import frc.robot.lib.LimelightHelpers.PoseEstimate;
import frc.robot.lib.LimelightHelpers.RawFiducial;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.VisionConstants.TargetPoseAxisConvention;
import java.util.Arrays;
import org.littletonrobotics.junction.Logger;

/**
 * Limelight MegaTag1 视觉定位子系统。
 *
 * 在 Robot.robotPeriodic（CommandScheduler.run 之前）调用 update(CommandSwerveDrivetrain)：
 * - 通过 Limelight 心跳（hb）判定断连，断连时清空旧观测并拦截融合与目标更新；
 * - 对 MegaTag1 位姿按 NT 原子时间戳去重，按距离置信度数组融合进底盘里程计（航向锁给陀螺仪）；
 * - 对 targetpose_robotspace 使用 NT 原子时间戳扣除管线延迟，结合不依赖 .fmap 的 rawfiducials
 *   执行单 Tag 模糊度门控，并解析为前向/左向/朝向供对准与全自动放球命令消费。
 */
public class Vision extends SubsystemBase {
  /** 最近一次有效的单帧主目标观测快照（含原始 6 维数组、解析后的机器人坐标系相对位姿及帧曝光时间戳）。 */
  public record TargetObservation(
      boolean valid,
      int tagId,
      double timestampSeconds,
      double distanceMeters,
      double[] targetPoseRobotSpace,
      double tagForwardMeters,
      double tagLeftMeters,
      double tagFacingYawDeg) {
    public static final TargetObservation EMPTY =
        new TargetObservation(false, -1, 0.0, Double.POSITIVE_INFINITY, new double[6], 0.0, 0.0, 0.0);

    /** 使用默认轴向约定从原始 6 维数组构造观测快照（便于单元测试）。 */
    public TargetObservation(
        boolean valid,
        int tagId,
        double timestampSeconds,
        double distanceMeters,
        double[] targetPoseRobotSpace) {
      this(
          valid,
          tagId,
          timestampSeconds,
          distanceMeters,
          targetPoseRobotSpace,
          targetPoseRobotSpace != null && targetPoseRobotSpace.length >= 6
              ? extractTagForwardMeters(targetPoseRobotSpace, VisionConstants.TARGET_AXIS_CONVENTION)
              : 0.0,
          targetPoseRobotSpace != null && targetPoseRobotSpace.length >= 6
              ? extractTagLeftMeters(targetPoseRobotSpace, VisionConstants.TARGET_AXIS_CONVENTION)
              : 0.0,
          targetPoseRobotSpace != null && targetPoseRobotSpace.length >= 6
              ? extractTagFacingYawDegrees(
                  targetPoseRobotSpace, VisionConstants.TARGET_AXIS_CONVENTION)
              : 0.0);
    }
  }

  public static final Vision mInstance = new Vision(VisionConstants.LIMELIGHT_NAME);

  private final String name;
  private final Alert disconnectedAlert;
  private final DoubleArrayEntry targetPoseRobotSpaceEntry;

  private boolean enabled = true;
  private double lastHeartbeat = Double.NaN;
  private long lastHeartbeatChangeUs = 0L;
  private double lastFusedEstimateTimestampSec = -1.0;
  private long lastTargetServerTimestampUs = 0L;
  private TargetObservation latestObservation = TargetObservation.EMPTY;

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
    this.targetPoseRobotSpaceEntry =
        LimelightHelpers.getLimelightDoubleArrayEntry(name, "targetpose_robotspace");
  }

  /** 每周期读取 Limelight MegaTag1 数据，去重过滤后按距离查表置信度融合进底盘里程计。 */
  public void update(CommandSwerveDrivetrain drivetrain) {
    if (!enabled) {
      return;
    }

    boolean connected =
        updateHeartbeat(LimelightHelpers.getHeartbeat(name), RobotController.getFPGATime());
    disconnectedAlert.set(!connected);
    Logger.recordOutput("Vision/Connected", connected);

    if (!connected) {
      latestObservation = TargetObservation.EMPTY;
      Logger.recordOutput("Vision/FusionEnabled", VisionConstants.ENABLE_MEGATAG1_ODOMETRY_FUSION);
      Logger.recordOutput("Vision/TV", false);
      Logger.recordOutput("Vision/Ambiguity", 0.0);
      Logger.recordOutput("Vision/Accepted", false);
      return;
    }

    ChassisSpeeds speeds = drivetrain.getState().Speeds;
    PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
    RawFiducial[] rawFiducials = LimelightHelpers.getRawFiducials(name);
    int primaryTagId = (int) LimelightHelpers.getFiducialID(name);
    double ambiguity =
        (rawFiducials != null && rawFiducials.length > 0)
            ? extractPrimaryTagAmbiguity(rawFiducials, primaryTagId)
            : extractSingleTagAmbiguity(estimate);

    boolean isNewEstimate =
        estimate != null && estimate.timestampSeconds > lastFusedEstimateTimestampSec + 1e-6;
    boolean fusionEnabled = VisionConstants.ENABLE_MEGATAG1_ODOMETRY_FUSION;
    boolean accepted = fusionEnabled && isNewEstimate && shouldAcceptEstimate(estimate, speeds);
    Logger.recordOutput("Vision/FusionEnabled", fusionEnabled);
    Logger.recordOutput("Vision/TV", LimelightHelpers.getTV(name));
    Logger.recordOutput("Vision/Ambiguity", ambiguity);
    Logger.recordOutput("Vision/Accepted", accepted);

    if (accepted) {
      lastFusedEstimateTimestampSec = estimate.timestampSeconds;
      double xyStdDev = VisionConstants.interpolateXYStdDev(estimate.avgTagDist);
      drivetrain.addVisionMeasurement(
          estimate.pose,
          Utils.fpgaToCurrentTime(estimate.timestampSeconds),
          VecBuilder.fill(xyStdDev, xyStdDev, VisionConstants.THETA_STD_DEV_RAD));

      Logger.recordOutput("Vision/MegaTag1Pose", estimate.pose);
      Logger.recordOutput("Vision/TagCount", estimate.tagCount);
      Logger.recordOutput("Vision/AvgTagDistMeters", estimate.avgTagDist);
      Logger.recordOutput("Vision/XYStdDevMeters", xyStdDev);
      Logger.recordOutput("Vision/ThetaStdDevRad", VisionConstants.THETA_STD_DEV_RAD);
    }

    updateTargetObservation(rawFiducials, estimate);
  }

  /**
   * 更新最新一帧机器人坐标系下的主目标观测（targetpose_robotspace），供对准命令消费。
   *
   * 通过 NT 原子时间戳去重（被拒帧同样推进去重进度避免重复刷日志），记录原始数组与解析后的前向/左向/朝向，
   * 再经过主 Tag ID、基于 rawfiducials（不依赖 .fmap）的模糊度门控与 3D 距离门控，并扣除 tl + cl 延迟。
   */
  private void updateTargetObservation(RawFiducial[] rawFiducials, PoseEstimate estimate) {
    TimestampedDoubleArray atomicTarget = targetPoseRobotSpaceEntry.getAtomic();
    double[] raw = atomicTarget.value;
    long serverTimestampUs = atomicTarget.timestamp;

    if (serverTimestampUs <= lastTargetServerTimestampUs) {
      return;
    }
    // 一旦收到新时间戳即推进去重进度，防止被门控拒绝的旧帧在每个 20ms 周期重复解析刷日志。
    lastTargetServerTimestampUs = serverTimestampUs;

    if (!LimelightHelpers.getTV(name) || raw == null || raw.length < 6) {
      return;
    }
    double[] copy = Arrays.copyOf(raw, 6);
    double parsedForward = extractTagForwardMeters(copy, VisionConstants.TARGET_AXIS_CONVENTION);
    double parsedLeft = extractTagLeftMeters(copy, VisionConstants.TARGET_AXIS_CONVENTION);
    double parsedFacingYaw =
        extractTagFacingYawDegrees(copy, VisionConstants.TARGET_AXIS_CONVENTION);

    Logger.recordOutput("Vision/TargetRobotSpace", copy);
    Logger.recordOutput("Vision/ParsedTagForwardMeters", parsedForward);
    Logger.recordOutput("Vision/ParsedTagLeftMeters", parsedLeft);
    Logger.recordOutput("Vision/ParsedTagFacingYawDeg", parsedFacingYaw);

    int primaryTagId = (int) LimelightHelpers.getFiducialID(name);
    boolean ambiguityOk =
        (rawFiducials != null && rawFiducials.length > 0)
            ? isPrimaryTagAmbiguityAcceptable(rawFiducials, primaryTagId)
            : isSingleTagAmbiguityAcceptable(estimate);
    if (primaryTagId <= 0 || !ambiguityOk) {
      return;
    }

    // 过滤 0 向量异常帧（<= 5cm）和超距噪声帧
    double dist3d = Math.sqrt(copy[0] * copy[0] + copy[1] * copy[1] + copy[2] * copy[2]);
    if (dist3d <= 0.05 || dist3d > VisionConstants.MAX_VALID_DISTANCE_METERS) {
      return;
    }

    double totalLatencyMs =
        LimelightHelpers.getLatency_Pipeline(name) + LimelightHelpers.getLatency_Capture(name);
    double captureTimestampSec = (serverTimestampUs / 1_000_000.0) - (totalLatencyMs / 1000.0);

    latestObservation =
        new TargetObservation(
            true,
            primaryTagId,
            captureTimestampSec,
            dist3d,
            copy,
            parsedForward,
            parsedLeft,
            parsedFacingYaw);

    Logger.recordOutput("Vision/PrimaryTagId", primaryTagId);
    Logger.recordOutput("Vision/ObservationTimestampSec", captureTimestampSec);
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

  /** 判断当前 MegaTag1 观测是否满足速度、距离与模糊度门控条件。 */
  public static boolean shouldAcceptEstimate(PoseEstimate estimate, ChassisSpeeds speeds) {
    if (estimate == null || estimate.pose == null || estimate.tagCount < 1) {
      return false;
    }
    if (estimate.pose.getX() == 0.0 && estimate.pose.getY() == 0.0) {
      return false;
    }
    if (estimate.avgTagDist <= 0.0
        || estimate.avgTagDist > VisionConstants.MAX_VALID_DISTANCE_METERS) {
      return false;
    }
    double linearSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    if (linearSpeed > VisionConstants.MAX_LINEAR_SPEED_MPS
        || Math.abs(speeds.omegaRadiansPerSecond) > VisionConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC) {
      return false;
    }
    return isSingleTagAmbiguityAcceptable(estimate);
  }

  // ---------- targetpose_robotspace 解析与场坐标投影（静态纯函数） ----------

  public static double extractTagForwardMeters(double[] raw, TargetPoseAxisConvention convention) {
    return raw[convention.forwardIndex];
  }

  public static double extractTagLeftMeters(double[] raw, TargetPoseAxisConvention convention) {
    return convention.leftSign * raw[convention.lateralIndex];
  }

  public static double extractTagFacingYawDegrees(
      double[] raw, TargetPoseAxisConvention convention) {
    return convention.yawSign * raw[convention.yawIndex];
  }

  /**
   * 由观测曝光时刻的机器人场坐标与 targetpose_robotspace 计算停靠目标场坐标。
   * 调用方应优先传入通过 samplePoseAt 采样出的历史位姿，避免高速运动时把目标点往前拖偏。
   */
  public static Pose2d computeTargetPoseFromObservation(
      Pose2d robotPoseAtObservation,
      double[] targetPoseRobotSpace,
      double forwardOffsetMeters,
      double lateralOffsetMeters) {
    return computeTargetPoseFromObservation(
        robotPoseAtObservation,
        targetPoseRobotSpace,
        forwardOffsetMeters,
        lateralOffsetMeters,
        VisionConstants.TARGET_AXIS_CONVENTION);
  }

  public static Pose2d computeTargetPoseFromObservation(
      Pose2d robotPoseAtObservation,
      double[] targetPoseRobotSpace,
      double forwardOffsetMeters,
      double lateralOffsetMeters,
      TargetPoseAxisConvention convention) {
    return computeTargetPoseFromRelativeTag(
        robotPoseAtObservation,
        extractTagForwardMeters(targetPoseRobotSpace, convention),
        extractTagLeftMeters(targetPoseRobotSpace, convention),
        extractTagFacingYawDegrees(targetPoseRobotSpace, convention),
        forwardOffsetMeters,
        lateralOffsetMeters);
  }

  public static Pose2d computeTargetPoseFromObservation(
      Pose2d robotPoseAtObservation,
      TargetObservation obs,
      double forwardOffsetMeters,
      double lateralOffsetMeters) {
    return computeTargetPoseFromRelativeTag(
        robotPoseAtObservation,
        obs.tagForwardMeters(),
        obs.tagLeftMeters(),
        obs.tagFacingYawDeg(),
        forwardOffsetMeters,
        lateralOffsetMeters);
  }

  private static Pose2d computeTargetPoseFromRelativeTag(
      Pose2d robotPoseAtObservation,
      double tagForwardRobot,
      double tagLeftRobot,
      double facingYawDegRobot,
      double forwardOffsetMeters,
      double lateralOffsetMeters) {
    Rotation2d facingYawRobot = Rotation2d.fromDegrees(facingYawDegRobot);
    // 从 Tag 沿期望车头朝向反方向退 forwardOffsetMeters，并沿切线方向平移 lateralOffsetMeters。
    Translation2d offsetFromTagInRobot =
        new Translation2d(-forwardOffsetMeters, lateralOffsetMeters).rotateBy(facingYawRobot);
    Translation2d targetInRobot =
        new Translation2d(tagForwardRobot, tagLeftRobot).plus(offsetFromTagInRobot);

    return robotPoseAtObservation.plus(new Transform2d(targetInRobot, facingYawRobot));
  }

  /**
   * 从不依赖 .fmap 的 rawfiducials 数组中提取主 Tag 的单 Tag PnP 模糊度；
   * 优先匹配 primaryTagId，若数组仅含单个 Tag 则直接取其模糊度，无数据时返回 0.0。
   */
  public static double extractPrimaryTagAmbiguity(RawFiducial[] rawFiducials, int primaryTagId) {
    if (rawFiducials == null || rawFiducials.length == 0) {
      return 0.0;
    }
    for (RawFiducial fiducial : rawFiducials) {
      if (fiducial != null && fiducial.id == primaryTagId) {
        return fiducial.ambiguity;
      }
    }
    if (rawFiducials.length == 1 && rawFiducials[0] != null) {
      return rawFiducials[0].ambiguity;
    }
    return 0.0;
  }

  public static boolean isPrimaryTagAmbiguityAcceptable(
      RawFiducial[] rawFiducials, int primaryTagId) {
    return extractPrimaryTagAmbiguity(rawFiducials, primaryTagId)
        <= VisionConstants.MAX_SINGLE_TAG_AMBIGUITY;
  }

  /** 仅当观测为单 Tag 时返回其 PnP 模糊度；多 Tag 解算天然无二义性，返回 0.0。 */
  private static double extractSingleTagAmbiguity(PoseEstimate estimate) {
    if (estimate == null
        || estimate.tagCount != 1
        || estimate.rawFiducials == null
        || estimate.rawFiducials.length == 0) {
      return 0.0;
    }
    return estimate.rawFiducials[0].ambiguity;
  }

  private static boolean isSingleTagAmbiguityAcceptable(PoseEstimate estimate) {
    return extractSingleTagAmbiguity(estimate) <= VisionConstants.MAX_SINGLE_TAG_AMBIGUITY;
  }

  public TargetObservation getLatestObservation() {
    return latestObservation;
  }
}
