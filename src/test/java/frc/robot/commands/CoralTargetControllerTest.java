package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants.BranchSide;
import frc.robot.commands.AutoScoreCoralCommand.CoralTargetController;
import frc.robot.commands.AutoScoreCoralCommand.CoralTargetController.BypassPhase;
import frc.robot.commands.AutoScoreCoralCommand.ReefTargetResolver;
import frc.robot.commands.AutoScoreCoralCommand.ReefTargetResolver.ResolvedTarget;
import frc.robot.lib.LimelightHelpers.PoseEstimate;
import frc.robot.lib.LimelightHelpers.RawFiducial;
import frc.robot.lib.io.SensorIO.SensorIOInputs;
import frc.robot.lib.io.SensorIOCANRange;
import frc.robot.lib.io.SensorIOCANRange.SensorIOCANRangeConfig;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.Optional;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class CoralTargetControllerTest {
  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @Test
  void distanceToStdDevArrayInterpolatesScalesByTagCountAndLocksGyroHeading() {
    assertEquals(0.05, VisionConstants.interpolateXYStdDev(0.2), 1e-9);
    assertEquals(0.05, VisionConstants.interpolateXYStdDev(0.5), 1e-9);
    assertEquals(0.10, VisionConstants.interpolateXYStdDev(1.0), 1e-9);
    assertEquals(0.19, VisionConstants.interpolateXYStdDev(1.5), 1e-9);
    assertEquals(1.50, VisionConstants.interpolateXYStdDev(6.0), 1e-9);

    // 多 Tag 提升置信度且不低于下限 MIN_XY_STD_DEV_METERS
    assertEquals(0.10 / Math.sqrt(2.0), VisionConstants.computeXYStdDev(1.0, 2), 1e-9);
    assertEquals(
        VisionConstants.MIN_XY_STD_DEV_METERS, VisionConstants.computeXYStdDev(0.3, 4), 1e-9);
    assertEquals(99999999.0, VisionConstants.THETA_STD_DEV_RAD, 1e-9);
    assertTrue(VisionConstants.isWithinFieldBounds(14.5, 4.0));
    assertFalse(VisionConstants.isWithinFieldBounds(-2.0, 4.0));
    assertFalse(VisionConstants.isWithinFieldBounds(14.5, 12.0));
  }

  @Test
  void megaTag2GatesAndStationaryMegaTag1SeedFilterWorkReliably() {
    ChassisSpeeds still = new ChassisSpeeds(0.0, 0.0, 0.0);
    ChassisSpeeds slow = new ChassisSpeeds(0.8, 0.0, 0.5);
    ChassisSpeeds fast = new ChassisSpeeds(2.5, 0.0, 0.0);
    ChassisSpeeds spinning = new ChassisSpeeds(0.0, 0.0, 3.0);

    RawFiducial[] cleanTag = {new RawFiducial(7, 0.0, 0.0, 1.5, 1.2, 1.2, 0.18)};
    RawFiducial[] ambiguousTag = {new RawFiducial(7, 0.0, 0.0, 1.5, 1.2, 1.2, 0.42)};

    Pose2d inFrontOfTag7 = new Pose2d(14.5, 4.0, Rotation2d.k180deg);
    PoseEstimate mt2Good =
        new PoseEstimate(inFrontOfTag7, 10.0, 20.0, 1, 0.0, 1.2, 1.5, ambiguousTag, true);
    PoseEstimate mt2TooFar =
        new PoseEstimate(inFrontOfTag7, 10.0, 20.0, 1, 0.0, 4.8, 0.1, cleanTag, true);
    PoseEstimate mt2OutOfField =
        new PoseEstimate(
            new Pose2d(25.0, 4.0, Rotation2d.k180deg), 10.0, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, true);
    PoseEstimate mt2ZeroPose =
        new PoseEstimate(Pose2d.kZero, 10.0, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, true);

    // MegaTag2 已由外部陀螺仪消歧，不受单 Tag 模糊度 0.42 误杀，但仍严格执行速度/距离/场地范围门控
    assertTrue(Vision.shouldAcceptMegaTag2Estimate(mt2Good, slow));
    assertFalse(Vision.shouldAcceptMegaTag2Estimate(mt2Good, fast));
    assertFalse(Vision.shouldAcceptMegaTag2Estimate(mt2Good, spinning));
    assertFalse(Vision.shouldAcceptMegaTag2Estimate(mt2TooFar, slow));
    assertFalse(Vision.shouldAcceptMegaTag2Estimate(mt2OutOfField, slow));
    assertFalse(Vision.shouldAcceptMegaTag2Estimate(mt2ZeroPose, slow));
    assertFalse(Vision.shouldAcceptMegaTag2Estimate(null, slow));

    // 静止 MT1 地图锚定：要求静止、低模糊度（<= 0.30）且连续 3 帧自洽
    Vision vision = new Vision("limelight-test", false);
    assertFalse(vision.isPoseInitialized());

    PoseEstimate mt1Ambiguous =
        new PoseEstimate(inFrontOfTag7, 1.0, 20.0, 1, 0.0, 1.2, 1.5, ambiguousTag, false);
    assertFalse(Vision.shouldAcceptSeedEstimate(mt1Ambiguous, still));
    assertFalse(vision.processSeedEstimate(mt1Ambiguous, Pose2d.kZero, still, true, 1.05));

    // 2 帧一致后插进 1 帧镜像翻转跳变 -> 计数重置，绝不错误 seed
    PoseEstimate mt1Frame1 =
        new PoseEstimate(inFrontOfTag7, 2.0, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false);
    PoseEstimate mt1Frame2 =
        new PoseEstimate(
            new Pose2d(14.52, 4.01, Rotation2d.fromDegrees(179.0)),
            2.05,
            20.0,
            1,
            0.0,
            1.2,
            1.5,
            cleanTag,
            false);
    PoseEstimate mt1Flipped =
        new PoseEstimate(
            new Pose2d(14.50, 4.00, Rotation2d.fromDegrees(140.0)),
            2.10,
            20.0,
            1,
            0.0,
            1.2,
            1.5,
            cleanTag,
            false);
    assertFalse(vision.processSeedEstimate(mt1Frame1, Pose2d.kZero, still, true, 2.02));
    assertFalse(vision.processSeedEstimate(mt1Frame2, Pose2d.kZero, still, true, 2.07));
    assertFalse(vision.processSeedEstimate(mt1Flipped, Pose2d.kZero, still, true, 2.12));
    assertFalse(vision.isPoseInitialized());

    // 连续 3 帧自洽 -> 完成地图初始化并记录初始化时间戳
    PoseEstimate mt1Stable1 =
        new PoseEstimate(inFrontOfTag7, 3.00, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false);
    PoseEstimate mt1Stable2 =
        new PoseEstimate(
            new Pose2d(14.51, 4.00, Rotation2d.fromDegrees(180.5)),
            3.05,
            20.0,
            1,
            0.0,
            1.2,
            1.5,
            cleanTag,
            false);
    PoseEstimate mt1Stable3 =
        new PoseEstimate(
            new Pose2d(14.49, 3.99, Rotation2d.fromDegrees(179.5)),
            3.10,
            20.0,
            1,
            0.0,
            1.2,
            1.5,
            cleanTag,
            false);
    assertFalse(vision.processSeedEstimate(mt1Stable1, Pose2d.kZero, still, true, 3.02));
    assertFalse(vision.processSeedEstimate(mt1Stable2, Pose2d.kZero, still, true, 3.07));
    assertTrue(vision.processSeedEstimate(mt1Stable3, Pose2d.kZero, still, true, 3.12));
    assertTrue(vision.isPoseInitialized());
    assertEquals(3.12, vision.getPoseInitializedAtFpgaSec(), 1e-9);

    // Enabled 后绝不再触发 MT1 硬重置
    Pose2d movedRackPose = new Pose2d(15.5, 4.0, Rotation2d.fromDegrees(120.0));
    for (int i = 0; i < 4; i++) {
      PoseEstimate enabledMt1 =
          new PoseEstimate(movedRackPose, 4.0 + i * 0.05, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false);
      assertFalse(vision.processSeedEstimate(enabledMt1, inFrontOfTag7, still, false, 4.02 + i * 0.05));
    }

    // Disabled 下搬动木架/抱车换向（偏差超过 0.40m 或 12°）且连续 3 帧稳定 -> 自动重锚
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(movedRackPose, 5.00, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            inFrontOfTag7,
            still,
            true,
            5.02));
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(movedRackPose, 5.05, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            inFrontOfTag7,
            still,
            true,
            5.07));
    assertTrue(
        vision.processSeedEstimate(
            new PoseEstimate(movedRackPose, 5.10, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            inFrontOfTag7,
            still,
            true,
            5.12));

    // 心跳断连检测
    assertFalse(vision.updateHeartbeat(0.0, 1_000_000L));
    assertTrue(vision.updateHeartbeat(10.0, 1_000_000L));
    assertTrue(vision.updateHeartbeat(10.0, 1_100_000L));
    assertFalse(vision.updateHeartbeat(10.0, 1_300_000L));
    assertTrue(vision.updateHeartbeat(11.0, 1_320_000L));
  }

  @Test
  void reefTargetResolverMatches2025AndyMarkGeometryAndModes() {
    Pose2d tag7 = ReefTargetResolver.getTagPose2d(7).orElseThrow();
    assertEquals(0.0, tag7.getRotation().getDegrees(), 1e-6);

    // 面对 Tag 7（法线朝 +X 0°）：车停在 Tag 东侧（+X），车头朝 -X（180°）；
    // 车头朝西时左支杆在南侧（-Y），右支杆在北侧（+Y）。
    Pose2d tag7Left =
        ReefTargetResolver.computeTargetPoseForTag(
            tag7,
            AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS,
            BranchSide.LEFT.lateralOffsetMeters);
    assertEquals(
        tag7.getX() + AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS, tag7Left.getX(), 1e-6);
    assertEquals(
        tag7.getY() - AutoScoreCoralCommandConstants.LEFT_BRANCH_LATERAL_OFFSET_METERS,
        tag7Left.getY(),
        1e-6);
    assertEquals(180.0, Math.abs(tag7Left.getRotation().getDegrees()), 1e-6);

    Pose2d tag7Right =
        ReefTargetResolver.computeTargetPoseForTag(
            tag7,
            AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS,
            BranchSide.RIGHT.lateralOffsetMeters);
    assertEquals(
        tag7.getX() + AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS, tag7Right.getX(), 1e-6);
    assertEquals(
        tag7.getY() - AutoScoreCoralCommandConstants.RIGHT_BRANCH_LATERAL_OFFSET_METERS,
        tag7Right.getY(),
        1e-6);

    // 面对 Tag 18（蓝方正面，法线朝 -X 180°）：车停在 Tag 西侧（-X），车头朝 +X（0°），左支杆在北侧（+Y）
    Pose2d tag18 = ReefTargetResolver.getTagPose2d(18).orElseThrow();
    Pose2d tag18Left =
        ReefTargetResolver.computeTargetPoseForTag(
            tag18,
            AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS,
            BranchSide.LEFT.lateralOffsetMeters);
    assertEquals(
        tag18.getX() - AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS,
        tag18Left.getX(),
        1e-6);
    assertEquals(
        tag18.getY() + AutoScoreCoralCommandConstants.LEFT_BRANCH_LATERAL_OFFSET_METERS,
        tag18Left.getY(),
        1e-6);
    assertEquals(0.0, tag18Left.getRotation().getDegrees(), 1e-6);

    // 练习室模式：即使车偏在木架左斜前方（更靠近虚拟地图中的 Tag 8），仍固定锁定真实木架 Tag 7
    Pose2d nearVirtualTag8 = new Pose2d(14.0, 5.2, Rotation2d.kZero);
    ResolvedTarget practiceTarget =
        ReefTargetResolver.resolveTarget(
            nearVirtualTag8,
            BranchSide.LEFT,
            AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS,
            true);
    assertEquals(7, practiceTarget.tagId());

    // 正式赛场模式：自动选取距离最近的 Reef 面（Tag 8 与蓝方 Tag 18）
    ResolvedTarget fullFieldRed =
        ReefTargetResolver.resolveTarget(
            nearVirtualTag8,
            BranchSide.LEFT,
            AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS,
            false);
    assertEquals(8, fullFieldRed.tagId());

    ResolvedTarget fullFieldBlue =
        ReefTargetResolver.resolveTarget(
            new Pose2d(2.5, 4.0, Rotation2d.k180deg),
            BranchSide.RIGHT,
            AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS,
            false);
    assertEquals(18, fullFieldBlue.tagId());
  }

  @Test
  void diagonalApproachMovesInStraightVectorAndRespectsSpeedLimits() {
    CoralTargetController controller = new CoralTargetController();
    Pose2d target = new Pose2d(2.0, 2.0, Rotation2d.kZero);
    controller.resetSession(Pose2d.kZero, new ChassisSpeeds());
    controller.lockTarget(7, target, Pose2d.kZero, new ChassisSpeeds());

    Pose2d p = Pose2d.kZero;
    for (int i = 0; i < 60; i++) {
      ChassisSpeeds s = controller.calculateFieldSpeeds(p);
      assertEquals(s.vxMetersPerSecond, s.vyMetersPerSecond, 1e-6);
      assertTrue(
          Math.hypot(s.vxMetersPerSecond, s.vyMetersPerSecond)
              <= AutoScoreCoralCommandConstants.MAX_LINEAR_SPEED_MPS + 1e-6);
      p =
          new Pose2d(
              p.getX() + s.vxMetersPerSecond * 0.02,
              p.getY() + s.vyMetersPerSecond * 0.02,
              p.getRotation());
    }
  }

  @Test
  void closedLoopFacingAway180DegAndBehindFaceSafelyRotateAndConvergeWithoutIntrusion() {
    // 1) 车正停在木架前停靠点附近，但车头完全背对目标（180° 航向误差）：
    // 必须先平滑外退至 0.42m 安全旋转区（总距木架 0.935m）完成转身，再直推贴靠，全程严守速度/加速度上限且不压入木架。
    Pose2d target = new Pose2d(0.0, 0.0, Rotation2d.kZero);
    Pose2d facingAwayNearTarget = new Pose2d(-0.10, 0.0, Rotation2d.k180deg);

    CoralTargetController controller = new CoralTargetController();
    controller.resetSession(facingAwayNearTarget, new ChassisSpeeds());
    controller.lockTarget(7, target, facingAwayNearTarget, new ChassisSpeeds());

    assertEquals(
        -AutoScoreCoralCommandConstants.APPROACH_STAGING_FULL_EXTRA_FORWARD_METERS,
        controller.computeEffectiveTargetTranslation(facingAwayNearTarget).getX(),
        1e-6);

    double dt = 0.02;
    Pose2d simPose = facingAwayNearTarget;
    double prevVx = 0.0;
    double prevVy = 0.0;
    double minXReached = simPose.getX();
    boolean converged = false;

    for (int i = 0; i < 300; i++) {
      ChassisSpeeds s = controller.calculateFieldSpeeds(simPose);
      double speed = Math.hypot(s.vxMetersPerSecond, s.vyMetersPerSecond);
      double accel = Math.hypot(s.vxMetersPerSecond - prevVx, s.vyMetersPerSecond - prevVy) / dt;
      assertTrue(speed <= AutoScoreCoralCommandConstants.MAX_LINEAR_SPEED_MPS + 1e-6);
      assertTrue(accel <= AutoScoreCoralCommandConstants.MAX_LINEAR_ACCEL_MPS_SQ + 1e-4);
      assertTrue(
          Math.abs(s.omegaRadiansPerSecond)
              <= AutoScoreCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC + 1e-6);
      prevVx = s.vxMetersPerSecond;
      prevVy = s.vyMetersPerSecond;

      simPose =
          new Pose2d(
              simPose.getX() + s.vxMetersPerSecond * dt,
              simPose.getY() + s.vyMetersPerSecond * dt,
              simPose.getRotation().plus(Rotation2d.fromRadians(s.omegaRadiansPerSecond * dt)));
      minXReached = Math.min(minXReached, simPose.getX());

      // 大偏角转身期间不得压向木架方向
      assertTrue(simPose.getX() <= 0.02, "Intruded toward Reef at step " + i + ": x=" + simPose.getX());
      if (controller.updateAtTargetDebounce(simPose, i * dt)) {
        converged = true;
        break;
      }
    }
    assertTrue(minXReached < -0.30, "180° start near Reef must back off before rotating");
    assertTrue(converged, "180° facing-away approach should smoothly converge");
    assertTrue(controller.isWithinTolerance(simPose, 1.0));

    // 2) 车位于木架侧后方禁区（xLocal = +0.25m, yLocal = +0.30m）-> 先进入 SIDE_CLEAR 纯横向撤出，禁止斜穿木架
    Pose2d behindFacePose = new Pose2d(0.25, 0.30, Rotation2d.fromDegrees(90.0));
    var bypassTarget = controller.computeEffectiveTargetTranslation(behindFacePose);
    assertEquals(BypassPhase.SIDE_CLEAR, controller.getBypassPhase());
    assertEquals(0.25, bypassTarget.getX(), 1e-6);
    assertEquals(
        AutoScoreCoralCommandConstants.BYPASS_LATERAL_WAYPOINT_METERS, bypassTarget.getY(), 1e-6);

    // 3) 正面轻微超调（+0.10m <= 0.20m）：直接沿 -X 退离，不触发绕背横移
    CoralTargetController overshootController = new CoralTargetController();
    overshootController.lockTarget(7, target, new Pose2d(0.10, 0.0, Rotation2d.kZero), new ChassisSpeeds());
    assertTrue(
        overshootController.calculateFieldSpeeds(new Pose2d(0.10, 0.0, Rotation2d.kZero)).vxMetersPerSecond
            < 0.0);
  }

  @Test
  void behindRackBypassClosedLoopNeverSweepsTagPlaneOrWoodRack() {
    // 复现评审 P0 案例：右支杆、目标局部坐标 (1.80, 0)、车头对正且静止启动绕行。
    Pose2d target = new Pose2d(0.0, 0.0, Rotation2d.kZero);
    Pose2d simPose = new Pose2d(1.80, 0.0, Rotation2d.kZero);
    CoralTargetController controller = new CoralTargetController();
    controller.lockTarget(7, target, simPose, new ChassisSpeeds());

    double dt = 0.02;
    boolean sawSideClear = false;
    boolean sawPassFace = false;
    boolean converged = false;
    double prevOmega = 0.0;

    // 方形 0.90m x 0.90m 车体四角相对中心的偏移
    double half = AutoScoreCoralCommandConstants.ROBOT_HALF_SIZE_METERS;
    Translation2d[] corners = {
      new Translation2d(half, half),
      new Translation2d(half, -half),
      new Translation2d(-half, half),
      new Translation2d(-half, -half)
    };

    for (int i = 0; i < 450; i++) {
      ChassisSpeeds s = controller.calculateFieldSpeeds(simPose);
      if (controller.getBypassPhase() == BypassPhase.SIDE_CLEAR) {
        sawSideClear = true;
      } else if (controller.getBypassPhase() == BypassPhase.PASS_FACE) {
        sawPassFace = true;
      }

      double angularAccel = Math.abs(s.omegaRadiansPerSecond - prevOmega) / dt;
      assertTrue(
          angularAccel <= AutoScoreCoralCommandConstants.MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ + 1e-4,
          "Angular accel exceeded at step " + i + ": " + angularAccel);
      prevOmega = s.omegaRadiansPerSecond;

      simPose =
          new Pose2d(
              simPose.getX() + s.vxMetersPerSecond * dt,
              simPose.getY() + s.vyMetersPerSecond * dt,
              simPose.getRotation().plus(Rotation2d.fromRadians(s.omegaRadiansPerSecond * dt)));

      // 校验车体四顶点全程不得扫入木架/Tag 实体区域（x in [0.515, 1.34], |y| <= 0.65，车起始后缘位于 x=1.35）
      for (Translation2d cornerOffset : corners) {
        Translation2d corner =
            simPose.getTranslation().plus(cornerOffset.rotateBy(simPose.getRotation()));
        boolean insideRack =
            corner.getX() >= AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS - 1e-3
                && corner.getX() <= 1.34
                && Math.abs(corner.getY()) <= 0.65;
        assertFalse(
            insideRack,
            "Robot corner swept rack at step "
                + i
                + ": corner=("
                + corner.getX()
                + ", "
                + corner.getY()
                + "), phase="
                + controller.getBypassPhase());
      }

      if (controller.updateAtTargetDebounce(simPose, i * dt)) {
        converged = true;
        break;
      }
    }

    assertTrue(sawSideClear, "Must first clear laterally out of behind-rack corridor");
    assertTrue(sawPassFace, "Must travel along outer corridor past Tag face");
    assertEquals(BypassPhase.NONE, controller.getBypassPhase());
    assertTrue(converged, "Behind-rack bypass should smoothly converge to target");
  }

  @Test
  void highSpeedIncomingTakeoverBrakesBeforeHittingTagPlaneAndRespectsAngularAccelLimit() {
    // 复现评审 P0 案例：正对木架、距 Tag 0.565m（xLocal = -0.05m）、向架以 1.0 m/s 驶入时接管。
    Pose2d target = new Pose2d(0.0, 0.0, Rotation2d.kZero);
    Pose2d simPose = new Pose2d(-0.05, 0.0, Rotation2d.kZero);
    ChassisSpeeds measured = new ChassisSpeeds(1.0, 0.0, 0.0);

    CoralTargetController controller = new CoralTargetController();
    controller.lockTarget(7, target, simPose, measured);

    double dt = 0.02;
    double minDistToTag = Double.POSITIVE_INFINITY;
    boolean converged = false;

    for (int i = 0; i < 250; i++) {
      ChassisSpeeds cmd = controller.calculateFieldSpeeds(simPose, measured);
      measured = cmd;
      simPose =
          new Pose2d(
              simPose.getX() + cmd.vxMetersPerSecond * dt,
              simPose.getY() + cmd.vyMetersPerSecond * dt,
              simPose.getRotation().plus(Rotation2d.fromRadians(cmd.omegaRadiansPerSecond * dt)));

      double distToTag = AutoScoreCoralCommandConstants.FORWARD_OFFSET_METERS - simPose.getX();
      minDistToTag = Math.min(minDistToTag, distToTag);
      double halfExtent =
          CoralTargetController.computeNormalHalfExtentMeters(
              target.getRotation().minus(simPose.getRotation()).getRadians());
      assertTrue(
          distToTag > halfExtent,
          "Robot front hit Tag plane at step " + i + ": distToTag=" + distToTag);

      if (controller.updateAtTargetDebounce(simPose, i * dt)) {
        converged = true;
        break;
      }
    }
    assertTrue(minDistToTag > 0.47, "Should leave safety margin beyond 0.45m half-length: " + minDistToTag);
    assertTrue(converged);

    // 复现评审 P1 角加速度案例：静止修正 90° 与带初始角速度接管，逐拍角加速度均不得超 4.5 rad/s^2
    CoralTargetController rotController = new CoralTargetController();
    Pose2d pose90 = new Pose2d(-0.80, 0.0, Rotation2d.fromDegrees(-90.0));
    rotController.lockTarget(7, target, pose90, new ChassisSpeeds(0.0, 0.0, 0.0));
    double prevOmega = 0.0;
    for (int i = 0; i < 80; i++) {
      ChassisSpeeds s = rotController.calculateFieldSpeeds(pose90);
      double alpha = Math.abs(s.omegaRadiansPerSecond - prevOmega) / dt;
      assertTrue(
          alpha <= AutoScoreCoralCommandConstants.MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ + 1e-4,
          "Step " + i + " angular accel exceeded: " + alpha);
      prevOmega = s.omegaRadiansPerSecond;
      pose90 =
          new Pose2d(
              pose90.getX(),
              pose90.getY(),
              pose90.getRotation().plus(Rotation2d.fromRadians(s.omegaRadiansPerSecond * dt)));
    }

    // 带初速 omega = -1.5 rad/s 接管，首拍角速度变化也严格受限
    CoralTargetController spinningTakeover = new CoralTargetController();
    Pose2d startSpin = new Pose2d(-0.80, 0.0, Rotation2d.fromDegrees(-45.0));
    spinningTakeover.lockTarget(7, target, startSpin, new ChassisSpeeds(0.0, 0.0, -1.5));
    double firstOmega = spinningTakeover.calculateFieldSpeeds(startSpin).omegaRadiansPerSecond;
    assertTrue(
        Math.abs(firstOmega - (-1.5)) / dt
            <= AutoScoreCoralCommandConstants.MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ + 1e-4);
  }

  @Test
  void visionHardenedFiltersAlliancePerspectiveAndCanRangeDisconnectWorkReliably() {
    ChassisSpeeds still = new ChassisSpeeds(0.0, 0.0, 0.0);
    ChassisSpeeds fast = new ChassisSpeeds(2.5, 0.0, 0.0);
    RawFiducial[] cleanTag = {new RawFiducial(7, 0.0, 0.0, 1.5, 1.2, 1.2, 0.15)};
    Pose2d tag7Front = new Pose2d(14.5, 4.0, Rotation2d.k180deg);

    // 1) 单 Tag 缺少 rawFiducials 不得按 0.0 模糊度放行
    PoseEstimate missingFiducials =
        new PoseEstimate(tag7Front, 1.0, 20.0, 1, 0.0, 1.2, 1.5, new RawFiducial[0], false);
    assertFalse(Double.isFinite(Vision.extractSingleTagAmbiguity(missingFiducials)));
    assertFalse(Vision.shouldAcceptSeedEstimate(missingFiducials, still, 0.0));

    // 2) 冷启动 2 帧 Disabled + 1 帧 Enabled 绝不可触发首次 MT1 resetPose，且会清空窗口
    Vision vision = new Vision("limelight-hardened", false);
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 1.00, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.0,
            true,
            1.02));
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 1.05, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.0,
            true,
            1.07));
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 1.10, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.0,
            false,
            1.12));
    assertFalse(vision.isPoseInitialized());

    // 3) 抱车换向（轮速 0，但 Pigeon2 角速度 0.8 rad/s）与断档（间隔 1.0s）均被拦截
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 2.00, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.8,
            true,
            2.02));
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 3.00, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.0,
            true,
            3.02));
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 3.05, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.0,
            true,
            3.07));
    // 断档 1.0s 后再给 1 帧，窗口重启而非凑满 3 帧
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 4.10, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.0,
            true,
            4.12));
    assertFalse(vision.isPoseInitialized());

    // 连续补齐后 2 帧完成首次锚定（窗口时间戳 4.10, 4.15, 4.20）
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 4.15, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.0,
            true,
            4.17));
    assertTrue(
        vision.processSeedEstimate(
            new PoseEstimate(tag7Front, 4.20, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            Pose2d.kZero,
            still,
            0.0,
            true,
            4.22));
    assertTrue(vision.isPoseInitialized());

    // 4) MT2 重锚缓冲期内与旧 yaw 帧均拒绝，且高速被拒帧在停车后绝不重复重试
    PoseEstimate mt2TooEarly =
        new PoseEstimate(tag7Front, 4.25, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, true);
    assertFalse(
        vision.processMegaTag2Estimate(mt2TooEarly, still, 0.0, Optional.of(tag7Front), 4.27));

    PoseEstimate mt2OldYaw =
        new PoseEstimate(
            new Pose2d(14.5, 4.0, Rotation2d.fromDegrees(150.0)),
            4.35,
            20.0,
            1,
            0.0,
            1.2,
            1.5,
            cleanTag,
            true);
    assertFalse(vision.processMegaTag2Estimate(mt2OldYaw, still, 0.0, Optional.of(tag7Front), 4.37));

    PoseEstimate mt2FastRejected =
        new PoseEstimate(tag7Front, 4.45, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, true);
    assertFalse(
        vision.processMegaTag2Estimate(mt2FastRejected, fast, 0.0, Optional.of(tag7Front), 4.47));
    // 停车后再次传入同一时间戳的被拒帧 -> 必须忽略，不重试融合
    assertFalse(
        vision.processMegaTag2Estimate(mt2FastRejected, still, 0.0, Optional.of(tag7Front), 4.49));

    // 新曝光合法帧 -> 成功融合
    PoseEstimate mt2Valid =
        new PoseEstimate(tag7Front, 4.55, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, true);
    assertTrue(vision.processMegaTag2Estimate(mt2Valid, still, 0.0, Optional.of(tag7Front), 4.57));
    assertEquals(4.55, vision.getLastFusedEstimateTimestampSec(), 1e-9);

    // 5) Disabled 下发现搬架大偏差但 3 帧未攒满就切 Enabled -> 必须阻止旧位姿自动锁定
    Pose2d movedPose = new Pose2d(15.6, 4.0, Rotation2d.fromDegrees(110.0));
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(movedPose, 6.00, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            tag7Front,
            still,
            0.0,
            true,
            6.02));
    assertTrue(vision.isReseedPending());
    assertFalse(vision.isPoseInitialized());
    // 切 Enabled 后仍被拦住，直到回到 Disabled 完成 3 帧自洽重锚
    assertFalse(
        vision.processSeedEstimate(
            new PoseEstimate(movedPose, 6.05, 20.0, 1, 0.0, 1.2, 1.5, cleanTag, false),
            tag7Front,
            still,
            0.0,
            false,
            6.07));
    assertFalse(vision.isPoseInitialized());

    // 6) 红蓝联盟切换必须覆盖 POV Up 自定义视角
    assertFalse(
        CommandSwerveDrivetrain.shouldApplyAllianceDefaultPerspective(
            Alliance.Blue, Alliance.Blue, true, true, true));
    assertTrue(
        CommandSwerveDrivetrain.shouldApplyAllianceDefaultPerspective(
            Alliance.Red, Alliance.Blue, true, true, false));

    // 7) CANrange 刷新失败当拍必须立即清除缓存阳性，不得误触发 HOLDING
    SensorIOCANRangeConfig cfg =
        new SensorIOCANRangeConfig(60, "rio")
            .withMinDistance(0.01)
            .withMaxDistance(0.035)
            .withMinSignalStrength(10000);
    SensorIOInputs sensorInputs = new SensorIOInputs();
    Debouncer connDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    Debouncer trigDebouncer = new Debouncer(0.0, Debouncer.DebounceType.kBoth);
    SensorIOCANRange.applySample(sensorInputs, true, 0.02, 15000.0, true, cfg, connDebouncer, trigDebouncer);
    assertTrue(sensorInputs.connected);
    assertTrue(sensorInputs.isTriggered);
    SensorIOCANRange.applySample(sensorInputs, false, 0.02, 15000.0, true, cfg, connDebouncer, trigDebouncer);
    assertFalse(sensorInputs.isTriggered);
    assertFalse(sensorInputs.isDetected);
  }
}
