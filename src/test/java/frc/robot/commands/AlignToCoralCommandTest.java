package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.commands.AlignToCoralCommand.AlignToCoralCommand;
import frc.robot.commands.AlignToCoralCommand.AlignToCoralCommand.State;
import frc.robot.commands.AlignToCoralCommand.AlignToCoralCommandConstants;
import frc.robot.commands.AlignToCoralCommand.CoralTargetController;
import frc.robot.lib.LimelightHelpers.PoseEstimate;
import frc.robot.lib.LimelightHelpers.RawFiducial;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.Vision.TargetObservation;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionConstants.TargetPoseAxisConvention;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class AlignToCoralCommandTest {
  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @Test
  void distanceToStdDevArrayInterpolatesAndLocksGyroHeading() {
    assertEquals(0.05, VisionConstants.interpolateXYStdDev(0.2), 1e-9);
    assertEquals(0.05, VisionConstants.interpolateXYStdDev(0.5), 1e-9);
    assertEquals(0.10, VisionConstants.interpolateXYStdDev(1.0), 1e-9);
    // 区间中点线性插值：1.5m 介于 (1.0, 0.10) 和 (2.0, 0.28) 之间 -> 0.19
    assertEquals(0.19, VisionConstants.interpolateXYStdDev(1.5), 1e-9);
    assertEquals(1.50, VisionConstants.interpolateXYStdDev(6.0), 1e-9);
    // 航向锁给 Pigeon2 陀螺仪，防止单 Tag PnP 与 POV Up 冲突；练习室默认关闭 .fmap 融合防止坐标系撕扯
    assertEquals(99999999.0, VisionConstants.THETA_STD_DEV_RAD, 1e-9);
    assertFalse(VisionConstants.ENABLE_MEGATAG1_ODOMETRY_FUSION);
  }

  @Test
  void visionGateAndHeartbeatRejectStaleOrAmbiguousFrames() {
    ChassisSpeeds slow = new ChassisSpeeds(0.5, 0.0, 0.2);
    ChassisSpeeds fast = new ChassisSpeeds(2.5, 0.0, 0.0);
    ChassisSpeeds spinning = new ChassisSpeeds(0.0, 0.0, 3.0);

    RawFiducial[] goodFiducial = {new RawFiducial(7, 0.0, 0.0, 1.5, 1.2, 1.2, 0.30)};
    RawFiducial[] ambiguousFiducial = {new RawFiducial(7, 0.0, 0.0, 1.5, 1.2, 1.2, 0.55)};

    PoseEstimate good =
        new PoseEstimate(
            new Pose2d(2.0, 3.0, Rotation2d.kZero),
            10.0,
            20.0,
            1,
            0.0,
            1.2,
            1.5,
            goodFiducial,
            false);
    PoseEstimate ambiguous =
        new PoseEstimate(
            new Pose2d(2.0, 3.0, Rotation2d.kZero),
            10.0,
            20.0,
            1,
            0.0,
            1.2,
            1.5,
            ambiguousFiducial,
            false);
    PoseEstimate tooFar =
        new PoseEstimate(
            new Pose2d(2.0, 3.0, Rotation2d.kZero),
            10.0,
            20.0,
            1,
            0.0,
            4.8,
            0.1,
            goodFiducial,
            false);
    PoseEstimate zeroPose =
        new PoseEstimate(Pose2d.kZero, 10.0, 20.0, 1, 0.0, 1.2, 1.5, goodFiducial, false);

    assertTrue(Vision.shouldAcceptEstimate(good, slow));
    assertFalse(Vision.shouldAcceptEstimate(good, fast));
    assertFalse(Vision.shouldAcceptEstimate(good, spinning));
    // 单 Tag 模糊度上限为 0.45，0.55 必须丢弃
    assertFalse(Vision.shouldAcceptEstimate(ambiguous, slow));
    assertFalse(Vision.shouldAcceptEstimate(tooFar, slow));
    assertFalse(Vision.shouldAcceptEstimate(zeroPose, slow));
    assertFalse(Vision.shouldAcceptEstimate(null, slow));

    // 使用独立测试实例验证心跳（hb）断连检测，避免污染全局 Vision.mInstance 单例
    Vision vision = new Vision("limelight-test", false);
    assertFalse(vision.updateHeartbeat(0.0, 1_000_000L));
    assertTrue(vision.updateHeartbeat(10.0, 1_000_000L));
    assertTrue(vision.updateHeartbeat(10.0, 1_100_000L));
    assertFalse(vision.updateHeartbeat(10.0, 1_300_000L));
    assertTrue(vision.updateHeartbeat(11.0, 1_320_000L));
  }

  @Test
  void computeTargetPoseSupportsAllAxisConventions() {
    // 1) OPENCV_Z_FORWARD: [tx右正, ty下正, tz前正, pitch, yaw(绕下轴), roll]
    Pose2d target1 =
        Vision.computeTargetPoseFromObservation(
            new Pose2d(1.0, 2.0, Rotation2d.kZero),
            new double[] {0.3, -0.3, 1.5, 0.0, 0.0, 0.0},
            0.52,
            0.0,
            TargetPoseAxisConvention.OPENCV_Z_FORWARD);
    assertEquals(1.98, target1.getX(), 1e-6);
    assertEquals(1.70, target1.getY(), 1e-6);
    assertEquals(0.0, target1.getRotation().getDegrees(), 1e-6);

    Pose2d target2 =
        Vision.computeTargetPoseFromObservation(
            Pose2d.kZero,
            new double[] {0.0, -0.3, 1.5, 0.0, -30.0, 0.0},
            0.52,
            0.0,
            TargetPoseAxisConvention.OPENCV_Z_FORWARD);
    assertEquals(30.0, target2.getRotation().getDegrees(), 1e-6);
    assertEquals(1.5 - 0.52 * Math.cos(Math.toRadians(30.0)), target2.getX(), 1e-6);
    assertEquals(-0.52 * Math.sin(Math.toRadians(30.0)), target2.getY(), 1e-6);

    // 2) ROBOT_X_FORWARD_YAW5: [x前正, y右正, z上正, roll, pitch, yaw(绕上轴)]
    Pose2d targetYaw5 =
        Vision.computeTargetPoseFromObservation(
            new Pose2d(1.0, 2.0, Rotation2d.kZero),
            new double[] {1.5, 0.3, 0.3, 0.0, 0.0, 30.0},
            0.52,
            0.0,
            TargetPoseAxisConvention.ROBOT_X_FORWARD_YAW5);
    assertEquals(30.0, targetYaw5.getRotation().getDegrees(), 1e-6);
    assertEquals(1.0 + 1.5 - 0.52 * Math.cos(Math.toRadians(30.0)), targetYaw5.getX(), 1e-6);
    assertEquals(2.0 - 0.3 - 0.52 * Math.sin(Math.toRadians(30.0)), targetYaw5.getY(), 1e-6);

    // 3) ROBOT_X_FORWARD_YAW4: [x前正, y右正, z上正, pitch, yaw(绕下轴), roll]
    Pose2d targetYaw4 =
        Vision.computeTargetPoseFromObservation(
            new Pose2d(1.0, 2.0, Rotation2d.kZero),
            new double[] {1.5, 0.3, 0.3, 0.0, -30.0, 0.0},
            0.52,
            0.0,
            TargetPoseAxisConvention.ROBOT_X_FORWARD_YAW4);
    assertEquals(30.0, targetYaw4.getRotation().getDegrees(), 1e-6);
    assertEquals(targetYaw5.getX(), targetYaw4.getX(), 1e-6);
    assertEquals(targetYaw5.getY(), targetYaw4.getY(), 1e-6);

    // 4) 左支杆偏移（+0.164m）
    Pose2d targetLeft =
        Vision.computeTargetPoseFromObservation(
            Pose2d.kZero,
            new double[] {0.0, -0.3, 1.5, 0.0, 0.0, 0.0},
            0.52,
            0.164,
            TargetPoseAxisConvention.OPENCV_Z_FORWARD);
    assertEquals(0.98, targetLeft.getX(), 1e-6);
    assertEquals(0.164, targetLeft.getY(), 1e-6);
  }

  @Test
  void diagonalApproachMovesInStraightVectorAndUsesHistoricalPoseSampling() {
    CoralTargetController controller = new CoralTargetController(0.52, 0.0);

    // 模拟运动延迟场景：60ms 前（t=1.00s）机器人在 x=0.90m 看到 Tag 在前方 1.50m（真实 Tag 在 x=2.40m，
    // 停靠点应为 x=1.88m）；当前时刻 t=1.06s 机器人已前冲到 x=1.00m。
    // 若使用历史位姿采样器返回 x=0.90m，则目标点精准落在 1.88m，不会被前冲 10cm 拖偏到 1.98m！
    Pose2d historicalPose = new Pose2d(0.90, 0.0, Rotation2d.kZero);
    Pose2d currentPose = new Pose2d(1.00, 0.0, Rotation2d.kZero);
    TargetObservation delayedObs =
        new TargetObservation(true, 7, 1.00, 1.50, new double[] {0.0, -0.3, 1.50, 0.0, 0.0, 0.0});

    controller.resetSession(currentPose, new ChassisSpeeds(1.5, 0.0, 0.0));
    boolean locked =
        controller.updateTarget(
            delayedObs,
            1.06,
            currentPose,
            new ChassisSpeeds(1.5, 0.0, 0.0),
            ts -> Math.abs(ts - 1.00) < 1e-6 ? Optional.of(historicalPose) : Optional.empty());
    assertTrue(locked);
    assertEquals(1.88, controller.getTargetPose().getX(), 1e-6);
    assertEquals(0.0, controller.getTargetPose().getY(), 1e-6);

    // 验证 45° 斜向逼近（dx = 2.0m, dy = 2.0m）：单轴向量控制器输出 vx == vy（完美直线，无 dog-leg）
    // 且合成线速度严格 <= MAX_LINEAR_SPEED_MPS。
    CoralTargetController diagController = new CoralTargetController(0.52, 0.0);
    TargetObservation diagObs =
        new TargetObservation(true, 8, 2.0, 3.0, new double[] {-2.0, -0.3, 2.52, 0.0, 0.0, 0.0});
    diagController.resetSession(Pose2d.kZero, new ChassisSpeeds());
    assertTrue(
        diagController.updateTarget(
            diagObs, 2.0, Pose2d.kZero, new ChassisSpeeds(), ts -> Optional.of(Pose2d.kZero)));
    assertEquals(2.0, diagController.getTargetPose().getX(), 1e-6);
    assertEquals(2.0, diagController.getTargetPose().getY(), 1e-6);

    Pose2d p = Pose2d.kZero;
    for (int i = 0; i < 60; i++) {
      ChassisSpeeds s = diagController.calculateFieldSpeeds(p);
      assertEquals(s.vxMetersPerSecond, s.vyMetersPerSecond, 1e-6);
      assertTrue(
          Math.hypot(s.vxMetersPerSecond, s.vyMetersPerSecond)
              <= AlignToCoralCommandConstants.MAX_LINEAR_SPEED_MPS + 1e-6);
      p = new Pose2d(p.getX() + s.vxMetersPerSecond * 0.02, p.getY() + s.vyMetersPerSecond * 0.02, p.getRotation());
    }
  }

  @Test
  void stateMachineAlignsViaPidIgnoresDuplicateOrInvalidFramesAndHoldsOnArrival() {
    AtomicReference<Pose2d> simPose =
        new AtomicReference<>(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(-10.0)));
    AtomicReference<TargetObservation> simObs = new AtomicReference<>(TargetObservation.EMPTY);
    double[] simTime = {1.0};
    AtomicReference<ChassisSpeeds> lastSpeeds = new AtomicReference<>(new ChassisSpeeds());
    AtomicBoolean braked = new AtomicBoolean(false);
    AtomicBoolean idled = new AtomicBoolean(false);

    AlignToCoralCommand cmd =
        new AlignToCoralCommand(
            simPose::get,
            simObs::get,
            () -> simTime[0],
            speeds -> {
              lastSpeeds.set(speeds);
              braked.set(false);
              idled.set(false);
            },
            () -> braked.set(true),
            () -> idled.set(true),
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AlignToCoralCommandConstants.CENTER_LATERAL_OFFSET_METERS);

    // 1) 无有效 Tag 时停在 WAIT_FOR_TAG
    cmd.initialize();
    assertEquals(State.WAIT_FOR_TAG, cmd.getState());
    cmd.execute();
    assertEquals(State.WAIT_FOR_TAG, cmd.getState());
    assertTrue(idled.get());

    // 2) 非法前向距离（< 0.15m，如轴序错位）必须拒绝锁定
    simObs.set(
        new TargetObservation(
            true, 7, simTime[0], 0.05, new double[] {0.0, 0.0, 0.05, 0.0, 0.0, 0.0}));
    cmd.execute();
    assertEquals(State.WAIT_FOR_TAG, cmd.getState());

    // 3) 看到有效 Tag 7 -> 锁定目标并进入 ALIGNING
    double lockedObsTime = simTime[0];
    simObs.set(
        new TargetObservation(
            true, 7, lockedObsTime, 1.32, new double[] {0.2, -0.3, 1.3, 0.0, -10.0, 0.0}));
    cmd.execute();
    assertEquals(State.ALIGNING, cmd.getState());
    assertEquals(7, cmd.getLockedTagId());
    Pose2d lockedTarget = cmd.getTargetPose();

    // 4) 模拟车向前移动但观测时间戳未变（重复/断连残留帧）：目标点绝对不能被拖着往前漂移
    double dt = 0.02;
    for (int i = 0; i < 200 && cmd.getState() != State.HOLDING; i++) {
      simTime[0] += dt;
      cmd.execute();
      assertEquals(lockedTarget.getX(), cmd.getTargetPose().getX(), 1e-9);
      assertEquals(lockedTarget.getY(), cmd.getTargetPose().getY(), 1e-9);
      if (cmd.getState() == State.ALIGNING) {
        ChassisSpeeds s = lastSpeeds.get();
        assertTrue(
            Math.hypot(s.vxMetersPerSecond, s.vyMetersPerSecond)
                <= AlignToCoralCommandConstants.MAX_LINEAR_SPEED_MPS + 1e-6);
        assertTrue(
            Math.abs(s.omegaRadiansPerSecond)
                <= AlignToCoralCommandConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC + 1e-6);
        Pose2d p = simPose.get();
        simPose.set(
            new Pose2d(
                p.getX() + s.vxMetersPerSecond * dt,
                p.getY() + s.vyMetersPerSecond * dt,
                p.getRotation().plus(Rotation2d.fromRadians(s.omegaRadiansPerSecond * dt))));
      }
    }

    assertEquals(State.HOLDING, cmd.getState());
    assertTrue(braked.get());
    assertTrue(
        simPose.get().getTranslation().getDistance(lockedTarget.getTranslation())
            <= AlignToCoralCommandConstants.POSITION_TOLERANCE_METERS);
    assertTrue(
        Math.abs(simPose.get().getRotation().minus(lockedTarget.getRotation()).getDegrees())
            <= AlignToCoralCommandConstants.ANGLE_TOLERANCE_DEGREES);

    cmd.end(true);
    assertTrue(idled.get());
  }

  @Test
  void largeHeadingErrorBacksOffBeforeApproachAndFreezesNearTarget() {
    CoralTargetController controller =
        new CoralTargetController(AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0);

    // 1) 车正停在 Tag 前 0.56m 处但车身歪了 20°（Tag 在正前 0.56m、facingYaw = +20° -> target=(0,0,+20°)）
    Pose2d skewedNearWall = new Pose2d(0.0, 0.0, Rotation2d.kZero);
    // 让 Tag 位于 (0.56*cos20°, 0.56*sin20°)，朝向 +20° -> 最终停靠点恰好是 (0, 0, +20°)
    double tagFwd = AlignToCoralCommandConstants.FORWARD_OFFSET_METERS * Math.cos(Math.toRadians(20.0));
    double tagLeft = AlignToCoralCommandConstants.FORWARD_OFFSET_METERS * Math.sin(Math.toRadians(20.0));
    TargetObservation obs =
        new TargetObservation(
            true, 7, 1.0, 0.56, new double[] {-tagLeft, -0.3, tagFwd, 0.0, -20.0, 0.0});
    controller.resetSession(skewedNearWall, new ChassisSpeeds());
    assertTrue(
        controller.updateTarget(
            obs, 1.0, skewedNearWall, new ChassisSpeeds(), ts -> Optional.of(skewedNearWall)));
    assertEquals(0.0, controller.getTargetPose().getX(), 1e-5);
    assertEquals(0.0, controller.getTargetPose().getY(), 1e-5);
    assertEquals(20.0, controller.getTargetPose().getRotation().getDegrees(), 1e-5);

    // 偏角 20° >= 18°：有效平移目标向木箱外退 0.25m，连续逼近输出后退离墙（vx < 0）与逆时针回正（omega > 0）
    assertEquals(
        -AlignToCoralCommandConstants.APPROACH_STAGING_EXTRA_FORWARD_METERS
            * Math.cos(Math.toRadians(20.0)),
        controller.computeEffectiveTargetTranslation(skewedNearWall).getX(),
        1e-5);
    ChassisSpeeds speeds = controller.calculateFieldSpeeds(skewedNearWall);
    for (int i = 0; i < 3; i++) {
      speeds = controller.calculateFieldSpeeds(skewedNearWall);
    }
    assertTrue(speeds.vxMetersPerSecond < -0.1);
    assertTrue(speeds.omegaRadiansPerSecond > 0.2);

    // 2) 已在近距冻结区（距目标 0.0m <= 0.35m）收到跳变帧：不得把已锁定目标点刷偏
    Pose2d frozenBefore = controller.getTargetPose();
    TargetObservation noisyCloseObs =
        new TargetObservation(true, 7, 1.05, 0.70, new double[] {-0.15, -0.3, 0.70, 0.0, -5.0, 0.0});
    controller.updateTarget(
        noisyCloseObs, 1.05, skewedNearWall, new ChassisSpeeds(), ts -> Optional.of(skewedNearWall));
    assertEquals(frozenBefore.getX(), controller.getTargetPose().getX(), 1e-9);
    assertEquals(frozenBefore.getY(), controller.getTargetPose().getY(), 1e-9);
    assertEquals(
        frozenBefore.getRotation().getDegrees(),
        controller.getTargetPose().getRotation().getDegrees(),
        1e-9);
  }

  @Test
  void closedLoopSkewedApproachRespectsAccelLimitAvoidsWallCollisionAndHandlesOvershoot() {
    CoralTargetController controller =
        new CoralTargetController(AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0);

    // 1) 从贴近木箱停靠点但大偏角（-25°）出发，完整 20ms 闭环积分直至收敛：
    // 验证动态退距滑回最终目标时全程严守加速度上限（无阶跃冲刺），且不压入木箱方向（xLocal <= 0.02m）。
    Pose2d startPose = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(-25.0));
    double fwd = AlignToCoralCommandConstants.FORWARD_OFFSET_METERS * Math.cos(Math.toRadians(25.0));
    double left = AlignToCoralCommandConstants.FORWARD_OFFSET_METERS * Math.sin(Math.toRadians(25.0));
    TargetObservation obs =
        new TargetObservation(true, 7, 1.0, 0.56, new double[] {-left, -0.3, fwd, 0.0, -25.0, 0.0});

    controller.resetSession(startPose, new ChassisSpeeds());
    assertTrue(
        controller.updateTarget(
            obs, 1.0, startPose, new ChassisSpeeds(), ts -> Optional.of(startPose)));
    Pose2d target = controller.getTargetPose();
    assertEquals(0.0, target.getX(), 1e-5);
    assertEquals(0.0, target.getY(), 1e-5);
    assertEquals(0.0, target.getRotation().getDegrees(), 1e-5);

    double dt = 0.02;
    Pose2d simPose = startPose;
    double prevVx = 0.0;
    double prevVy = 0.0;
    boolean converged = false;
    for (int i = 0; i < 200; i++) {
      ChassisSpeeds s = controller.calculateFieldSpeeds(simPose);
      double speed = Math.hypot(s.vxMetersPerSecond, s.vyMetersPerSecond);
      double accel = Math.hypot(s.vxMetersPerSecond - prevVx, s.vyMetersPerSecond - prevVy) / dt;
      assertTrue(
          speed <= AlignToCoralCommandConstants.MAX_LINEAR_SPEED_MPS + 1e-6,
          "Speed exceeded limit at step " + i + ": " + speed);
      assertTrue(
          accel <= AlignToCoralCommandConstants.MAX_LINEAR_ACCEL_MPS_SQ + 1e-4,
          "Acceleration spike detected at step " + i + ": " + accel);
      prevVx = s.vxMetersPerSecond;
      prevVy = s.vyMetersPerSecond;

      simPose =
          new Pose2d(
              simPose.getX() + s.vxMetersPerSecond * dt,
              simPose.getY() + s.vyMetersPerSecond * dt,
              simPose.getRotation().plus(Rotation2d.fromRadians(s.omegaRadiansPerSecond * dt)));

      double xLocal =
          simPose
              .getTranslation()
              .minus(target.getTranslation())
              .rotateBy(target.getRotation().unaryMinus())
              .getX();
      assertTrue(xLocal <= 0.02, "Robot intruded toward Reef box at step " + i + ": xLocal=" + xLocal);

      if (controller.isWithinTolerance(simPose, 1.0)) {
        converged = true;
      }
    }
    assertTrue(converged, "Closed-loop skewed approach should converge within tolerance");
    assertTrue(controller.isWithinTolerance(simPose, 1.0));

    // 2) 超调场景：机器人位于目标点前方 +0.10m（太靠近木箱），必须平滑朝 -X 退离，绝无标量符号折叠前推
    Pose2d overshotPose = new Pose2d(0.10, 0.0, Rotation2d.kZero);
    controller.resetMotionControllers(overshotPose, new ChassisSpeeds());
    ChassisSpeeds pullBack = controller.calculateFieldSpeeds(overshotPose);
    assertTrue(pullBack.vxMetersPerSecond < 0.0);
  }

  @Test
  void rawFiducialsAmbiguityGateWorksWithoutFieldMapAndHoldingFreezesTarget() {
    RawFiducial[] singleGood = {new RawFiducial(7, 0.0, 0.0, 1.2, 1.0, 1.0, 0.28)};
    RawFiducial[] singleBad = {new RawFiducial(7, 0.0, 0.0, 1.2, 1.0, 1.0, 0.62)};
    RawFiducial[] multiTags = {
      new RawFiducial(8, 0.0, 0.0, 1.0, 1.5, 1.5, 0.12),
      new RawFiducial(7, 0.0, 0.0, 1.2, 1.0, 1.0, 0.52)
    };
    assertEquals(0.28, Vision.extractPrimaryTagAmbiguity(singleGood, 7), 1e-9);
    assertTrue(Vision.isPrimaryTagAmbiguityAcceptable(singleGood, 7));
    assertFalse(Vision.isPrimaryTagAmbiguityAcceptable(singleBad, 7));
    assertEquals(0.52, Vision.extractPrimaryTagAmbiguity(multiTags, 7), 1e-9);
    assertFalse(Vision.isPrimaryTagAmbiguityAcceptable(multiTags, 7));
    assertTrue(Vision.isPrimaryTagAmbiguityAcceptable(multiTags, 8));

    // 验证 AlignToCoralCommand 在 WAIT_FOR_TAG 透传手控、HOLDING 期间冻结目标点更新
    AtomicReference<Pose2d> simPose = new AtomicReference<>(Pose2d.kZero);
    AtomicReference<TargetObservation> simObs = new AtomicReference<>(TargetObservation.EMPTY);
    double[] simTime = {1.0};
    AtomicBoolean manualCalled = new AtomicBoolean(false);
    AlignToCoralCommand cmd =
        new AlignToCoralCommand(
            simPose::get,
            ChassisSpeeds::new,
            ts -> Optional.of(simPose.get()),
            simObs::get,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> manualCalled.set(true),
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            0.0);
    cmd.initialize();
    cmd.execute();
    assertEquals(State.WAIT_FOR_TAG, cmd.getState());
    assertTrue(manualCalled.get());

    // 锁定正前方 0.56m 的 Tag（已在停靠点）并去抖进入 HOLDING
    simObs.set(
        new TargetObservation(
            true,
            7,
            1.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.0, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            }));
    cmd.execute();
    assertEquals(State.ALIGNING, cmd.getState());
    simTime[0] += AlignToCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.02;
    cmd.execute();
    assertEquals(State.HOLDING, cmd.getState());
    Pose2d holdingTarget = cmd.getTargetPose();

    // HOLDING 期间来一帧大跳变观测，目标点必须保持冻结不变
    simTime[0] += 0.05;
    simObs.set(
        new TargetObservation(true, 7, simTime[0], 1.50, new double[] {0.4, -0.3, 1.5, 0.0, 0.0, 0.0}));
    cmd.execute();
    assertEquals(holdingTarget.getX(), cmd.getTargetPose().getX(), 1e-9);
    assertEquals(holdingTarget.getY(), cmd.getTargetPose().getY(), 1e-9);
  }
}
