package frc.robot.commands.AutoScoreCoralCommand;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants.BranchSide;
import java.util.Optional;

/**
 * 基于 2025 Reefscape AndyMark 官方 AprilTag 地图解析 Reef 放球目标位姿。
 *
 * 与 Limelight 上传的 2025 AndyMark .fmap 共用同一套蓝方原点场地坐标系：
 * - 练习室单架模式（PRACTICE_SINGLE_TAG_MODE = true）：固定解析 Tag 7；
 * - 正式赛场模式（PRACTICE_SINGLE_TAG_MODE = false）：自动选择距当前车体最近的 Reef 面（Tag 6~11 / 17~22）。
 */
public final class ReefTargetResolver {
  public record ResolvedTarget(int tagId, Pose2d tagPose, Pose2d targetPose) {}

  private static final AprilTagFieldLayout FIELD_LAYOUT =
      AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeAndyMark);

  private ReefTargetResolver() {}

  /** 在机器人开机初始化时触发地图 JSON 静态反序列化，避免首次按 LT/RT 时阻塞主循环 4~5 秒。 */
  public static void preload() {
    FIELD_LAYOUT.getTags();
  }

  /** 根据当前机器人全局位姿与选定支杆侧别，解析对应的目标 Reef Tag 及机器人停靠位姿。 */
  public static ResolvedTarget resolveTarget(
      Pose2d robotPose,
      BranchSide branchSide,
      double forwardOffsetMeters,
      boolean practiceSingleTagMode) {
    int[] candidateTagIds =
        practiceSingleTagMode
            ? new int[] {AutoScoreCoralCommandConstants.PRACTICE_REEF_TAG_ID}
            : AutoScoreCoralCommandConstants.FULL_FIELD_REEF_TAG_IDS;

    int bestTagId = -1;
    Pose2d bestTagPose = null;
    double bestDist = Double.POSITIVE_INFINITY;

    for (int tagId : candidateTagIds) {
      Optional<Pose2d> tagPoseOpt = getTagPose2d(tagId);
      if (tagPoseOpt.isEmpty()) {
        continue;
      }
      Pose2d tagPose = tagPoseOpt.get();
      double dist = robotPose.getTranslation().getDistance(tagPose.getTranslation());
      if (dist < bestDist) {
        bestDist = dist;
        bestTagId = tagId;
        bestTagPose = tagPose;
      }
    }

    if (bestTagPose == null) {
      throw new IllegalStateException("Failed to resolve Reef AprilTag pose from 2025 AndyMark layout.");
    }

    Pose2d targetPose =
        computeTargetPoseForTag(bestTagPose, forwardOffsetMeters, branchSide.lateralOffsetMeters);
    return new ResolvedTarget(bestTagId, bestTagPose, targetPose);
  }

  /**
   * 由场地地图中某个 Reef Tag 的 2D 位姿（朝向为 Tag 法线向外）计算机器人正对停靠的目标位姿。
   *
   * - 机器人期望朝向 = Tag 法线反方向（面对 Tag）；
   * - forwardOffsetMeters > 0 表示车中心位于 Tag 正前方（沿 Tag 法线向外）；
   * - lateralOffsetMeters > 0 表示车头正对 Tag 时向左支杆平移，负值表示向右支杆平移。
   */
  public static Pose2d computeTargetPoseForTag(
      Pose2d tagPose, double forwardOffsetMeters, double lateralOffsetMeters) {
    Rotation2d robotTargetHeading = tagPose.getRotation().plus(Rotation2d.k180deg);
    return new Pose2d(tagPose.getTranslation(), robotTargetHeading)
        .transformBy(new Transform2d(-forwardOffsetMeters, lateralOffsetMeters, Rotation2d.kZero));
  }

  public static Optional<Pose2d> getTagPose2d(int tagId) {
    return FIELD_LAYOUT.getTagPose(tagId).map(pose3d -> pose3d.toPose2d());
  }
}
