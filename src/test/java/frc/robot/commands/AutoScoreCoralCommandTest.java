package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommand;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommand.State;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants.BranchSide;
import frc.robot.commands.AutoScoreCoralCommand.ReefTargetResolver.ResolvedTarget;
import frc.robot.commands.IntakeInCommand.IntakeInCommand;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommand;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants.CoralLevel;
import frc.robot.commands.StowArmCommand.StowArmCommand;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOSim;
import frc.robot.lib.io.SensorIO;
import frc.robot.subsystems.canrange.CanRangeBackMiddle;
import frc.robot.subsystems.extension.Extension;
import frc.robot.subsystems.extension.ExtensionConstants;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.intake.IntakeHorizontal;
import frc.robot.subsystems.intake.IntakeLeft;
import frc.robot.subsystems.intake.IntakeRight;
import frc.robot.subsystems.pivot.Pivot;
import frc.robot.subsystems.pivot.PivotConstants;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristConstants;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class AutoScoreCoralCommandTest {
  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @AfterEach
  void cleanScheduler() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  @Test
  void sanitizeLevelRestrictsToL2AndL3AndBranchSidesMatchOffsets() {
    assertEquals(CoralLevel.L2, AutoScoreCoralCommandConstants.sanitizeLevel(CoralLevel.L2));
    assertEquals(CoralLevel.L3, AutoScoreCoralCommandConstants.sanitizeLevel(CoralLevel.L3));
    assertEquals(CoralLevel.L2, AutoScoreCoralCommandConstants.sanitizeLevel(CoralLevel.L4));
    assertEquals(CoralLevel.L2, AutoScoreCoralCommandConstants.sanitizeLevel(CoralLevel.L2_BACK));
    assertEquals(CoralLevel.L2, AutoScoreCoralCommandConstants.sanitizeLevel(null));

    assertEquals(
        AutoScoreCoralCommandConstants.LEFT_BRANCH_LATERAL_OFFSET_METERS,
        BranchSide.LEFT.lateralOffsetMeters,
        1e-9);
    assertEquals(
        AutoScoreCoralCommandConstants.RIGHT_BRANCH_LATERAL_OFFSET_METERS,
        BranchSide.RIGHT.lateralOffsetMeters,
        1e-9);
    assertEquals(
        ScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
        AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
        1e-9);
  }

  @Test
  void fullAutoScoreSequenceWaitsForLocalizationThenAlignsPreStagesExtendsEjectsAndStows() {
    ArmRig rig = new ArmRig();
    rig.setStowed();

    double rightY = AutoScoreCoralCommandConstants.RIGHT_BRANCH_LATERAL_OFFSET_METERS;
    Pose2d targetPose = new Pose2d(1.78, rightY, Rotation2d.kZero);
    AtomicReference<Pose2d> simPose = new AtomicReference<>(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    AtomicReference<ChassisSpeeds> simSpeeds = new AtomicReference<>(new ChassisSpeeds());
    AtomicBoolean localizationReady = new AtomicBoolean(false);
    double[] simTime = {1.0};
    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    AtomicBoolean braked = new AtomicBoolean(false);
    AtomicInteger manualDriveCalls = new AtomicInteger(0);

    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.RIGHT,
            () -> CoralLevel.L3,
            triggerHeld::get,
            simPose::get,
            simSpeeds::get,
            localizationReady::get,
            targetPose,
            () -> simTime[0],
            speeds -> {
              simSpeeds.set(speeds);
              braked.set(false);
            },
            () -> braked.set(true),
            manualDriveCalls::incrementAndGet);

    cmd.initialize();
    assertEquals(State.WAIT_FOR_LOCALIZATION, cmd.getState());
    assertEquals(CoralLevel.L3, cmd.getActiveLevel());

    // 未完成地图定位锚定前透传手控驾驶
    cmd.execute();
    assertEquals(State.WAIT_FOR_LOCALIZATION, cmd.getState());
    assertEquals(1, manualDriveCalls.get());

    // 1) 完成一次视觉地图锚定 -> 立刻锁定全局目标并进入 APPROACHING
    localizationReady.set(true);
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());
    assertEquals(7, cmd.getLockedTagId());
    assertEquals(1.78, cmd.getTargetPose().getX(), 1e-6);
    assertEquals(rightY, cmd.getTargetPose().getY(), 1e-6);

    // 远距（1.78m > 1.20m）：伸缩臂保持缩回，Wrist 保持 STOW 30°（绝不提前转往 L3 60°）
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(
        ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0,
        rig.wristIo.lastPositionSetpointRot,
        1e-6);

    // 2) 进入预抬窗口（距离 ~0.8m <= 1.20m，偏角 0° <= 45°）：Pivot/Wrist 预抬，Extension 仍缩回
    simPose.set(new Pose2d(1.0, rightY, Rotation2d.kZero));
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isPreStageLatched());
    assertEquals(CoralLevel.L3.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L3.wristDegrees / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);

    // 3) 进入近距伸臂窗口（距离 ~0.3m <= 0.45m，航向误差 0° <= 10°）：并行伸出 Extension 到 L3 0.55m
    simPose.set(new Pose2d(1.48, rightY, Rotation2d.kZero));
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());
    assertEquals(
        CoralLevel.L3.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        rig.extensionIo.lastPositionSetpointRot,
        1e-6);

    // 4) 底盘到位去抖 + 三轴到位 -> 自动锁轮进入 EJECTING 并正向吐球
    simPose.set(targetPose);
    rig.setPose(CoralLevel.L3.extensionMeters, CoralLevel.L3.pivotDegrees, CoralLevel.L3.wristDegrees);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());

    simTime[0] += AutoScoreCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.01;
    cmd.execute();
    assertEquals(State.EJECTING, cmd.getState());
    assertTrue(braked.get());
    assertEquals(IntakeConstants.EJECT_FORWARD_VOLTS, rig.leftIo.lastVolts, 1e-6);
    assertEquals(IntakeConstants.EJECT_FORWARD_VOLTS, rig.rightIo.lastVolts, 1e-6);

    // 5) 吐球满时长 -> 停滚轮、立刻交还手控底盘并进 STOW_EXTENSION（锁存 L3 姿态）
    int manualBeforeStow = manualDriveCalls.get();
    simTime[0] += AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC + 0.01;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());
    assertTrue(rig.leftIo.stopped);
    assertTrue(rig.rightIo.stopped);
    assertEquals(manualBeforeStow + 1, manualDriveCalls.get());
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L3.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L3.wristDegrees / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);

    // 6) Extension 缩回 -> STOW_ARM -> 三轴归位 -> DONE
    rig.setExtensionMeters(0.05);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_ARM, cmd.getState());
    assertEquals(manualBeforeStow + 2, manualDriveCalls.get());

    rig.setStowed();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isFinished());
  }

  @Test
  void facingAway180DegBlocksArmPreStageUntilRotatedWithinHeadingWindow() {
    ArmRig rig = new ArmRig();
    rig.setStowed();

    Pose2d targetPose = new Pose2d(14.40, 3.76, Rotation2d.k180deg);
    // 车离目标只有 0.80m（已小于 1.20m 预抬距离），但车头完全背对目标（朝 0°，与 180° 差 180°）
    AtomicReference<Pose2d> simPose =
        new AtomicReference<>(new Pose2d(15.20, 3.76, Rotation2d.kZero));
    double[] simTime = {2.0};
    AtomicReference<ChassisSpeeds> lastCmdSpeeds = new AtomicReference<>(new ChassisSpeeds());

    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L3,
            () -> true,
            simPose::get,
            ChassisSpeeds::new,
            () -> true,
            targetPose,
            () -> simTime[0],
            lastCmdSpeeds::set,
            () -> {},
            () -> {});

    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());

    // 1) 偏角 180°（> 45°）：即使距离 0.80m <= 1.20m，也必须禁止预抬，机械臂保持收拢不扫掠
    simTime[0] += 0.02;
    cmd.execute();
    assertFalse(cmd.isPreStageLatched());
    assertFalse(cmd.isExtendLatched());
    assertEquals(0, rig.wristIo.positionSetCalls);
    // 单拍按角加速度 4.5 rad/s^2 起步约 0.09 rad/s，连续推进 2 拍后显著加速转向
    assertTrue(Math.abs(lastCmdSpeeds.get().omegaRadiansPerSecond) > 0.05);
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(Math.abs(lastCmdSpeeds.get().omegaRadiansPerSecond) > 0.15);

    // 2) 转到偏角 60°（仍 > 45°）：继续保持低重心收拢
    simPose.set(new Pose2d(15.20, 3.76, Rotation2d.fromDegrees(120.0)));
    simTime[0] += 0.02;
    cmd.execute();
    assertFalse(cmd.isPreStageLatched());
    assertEquals(0, rig.wristIo.positionSetCalls);

    // 3) 转进偏角 35°（<= 45°）且距离 0.80m <= 1.20m：开始预抬 Pivot/Wrist，Extension 仍缩回
    simPose.set(new Pose2d(15.20, 3.76, Rotation2d.fromDegrees(145.0)));
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isPreStageLatched());
    assertFalse(cmd.isExtendLatched());
    assertEquals(CoralLevel.L3.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L3.wristDegrees / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);

    // 4) 滞回保护：偏角轻微抖到 55°（<= 65°）不反复退出 PRE_STAGE
    simPose.set(new Pose2d(15.20, 3.76, Rotation2d.fromDegrees(125.0)));
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isPreStageLatched());

    // 5) 摆正到偏角 5°（<= 10°）且贴近至 0.30m（<= 0.45m）：安全伸臂
    simPose.set(new Pose2d(14.70, 3.76, Rotation2d.fromDegrees(175.0)));
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());
    assertEquals(
        CoralLevel.L3.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        rig.extensionIo.lastPositionSetpointRot,
        1e-6);
  }

  @Test
  void extendedStartRetractsBeforeApproachingAndNeverPivotsExtended() {
    ArmRig rig = new ArmRig();
    rig.setPose(CoralLevel.L4.extensionMeters, CoralLevel.L4.pivotDegrees, CoralLevel.L4.wristDegrees);

    double[] simTime = {3.0};
    AtomicInteger manualDriveCalls = new AtomicInteger(0);
    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            () -> true,
            new Pose2d(0.30, 0.0, Rotation2d.kZero),
            () -> simTime[0],
            speeds -> {},
            () -> {},
            manualDriveCalls::incrementAndGet);

    cmd.initialize();
    assertEquals(State.RETRACT_BEFORE_APPROACH, cmd.getState());
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.wristDegrees / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);

    rig.setExtensionMeters(0.50);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.RETRACT_BEFORE_APPROACH, cmd.getState());
    assertEquals(CoralLevel.L4.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(1, manualDriveCalls.get());
    assertFalse(RobotContainer.isIntakeAllowed(cmd, false));

    rig.setExtensionMeters(0.08);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());

    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(CoralLevel.L2.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
  }

  @Test
  void extendWindowHysteresisPreventsChatteringAtBoundary() {
    ArmRig rig = new ArmRig();
    rig.setPose(0.0, 60.0, 30.0);

    double leftY = AutoScoreCoralCommandConstants.LEFT_BRANCH_LATERAL_OFFSET_METERS;
    Pose2d targetPose = new Pose2d(1.00, leftY, Rotation2d.kZero);
    AtomicReference<Pose2d> simPose =
        new AtomicReference<>(new Pose2d(0.58, leftY, Rotation2d.kZero));
    double[] simTime = {4.0};

    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L3,
            () -> true,
            simPose::get,
            ChassisSpeeds::new,
            () -> true,
            targetPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});

    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());

    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());

    // 边界抖动至 0.55m / 14°：滞回保持不缩回
    simPose.set(new Pose2d(0.45, leftY, Rotation2d.fromDegrees(14.0)));
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());

    // 退远至 0.65m（> 0.62m 退出阈值）：解除锁存并缩回
    simPose.set(new Pose2d(0.35, leftY, Rotation2d.kZero));
    simTime[0] += 0.02;
    cmd.execute();
    assertFalse(cmd.isExtendLatched());
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);
  }

  @Test
  void releasingTriggerMidExtendAbortsDriveAndSafeStowsStepByStep() {
    ArmRig rig = new ArmRig();
    rig.setStowed();

    AtomicReference<CoralLevel> selectedLevel = new AtomicReference<>(CoralLevel.L2);
    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    AtomicInteger manualDriveCalls = new AtomicInteger(0);
    double[] simTime = {5.0};
    Pose2d targetPose =
        new Pose2d(0.21, AutoScoreCoralCommandConstants.LEFT_BRANCH_LATERAL_OFFSET_METERS, Rotation2d.kZero);

    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            selectedLevel::get,
            triggerHeld::get,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            () -> true,
            targetPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            manualDriveCalls::incrementAndGet);

    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());

    // 中途改外部档位不得篡改本次锁存的 L2
    selectedLevel.set(CoralLevel.L3);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(CoralLevel.L2, cmd.getActiveLevel());

    rig.setExtensionMeters(CoralLevel.L2.extensionMeters);
    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());
    assertEquals(1, manualDriveCalls.get());
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);

    rig.setExtensionMeters(0.0);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_ARM, cmd.getState());

    rig.setStowed();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isFinished());
  }

  @Test
  void guardsLowPivotAndAllowsQuickExitAndIntakeInterlock() {
    ArmRig rig = new ArmRig();
    rig.setStowed();

    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    AtomicBoolean locReady = new AtomicBoolean(false);
    double[] simTime = {10.0};

    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            locReady::get,
            new Pose2d(0.20, 0.0, Rotation2d.kZero),
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});

    cmd.initialize();
    assertEquals(State.WAIT_FOR_LOCALIZATION, cmd.getState());
    assertTrue(RobotContainer.isIntakeAllowed(cmd, true));

    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());

    // 低位贴地（Pivot = 5°）进入近距窗口：先抬 Pivot，不抢先动 Wrist 或伸 Extension
    triggerHeld.set(true);
    locReady.set(true);
    rig.setPose(0.0, 5.0, 120.0);
    rig.wristIo.positionSetCalls = 0;

    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());
    assertFalse(RobotContainer.isIntakeAllowed(cmd, true));

    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(CoralLevel.L2.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(0, rig.wristIo.positionSetCalls);
    assertTrue(rig.extensionIo.stopped);

    rig.setPivotDeg(22.0);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(CoralLevel.L2.wristDegrees / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);

    rig.setPivotDeg(30.0);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(
        CoralLevel.L2.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        rig.extensionIo.lastPositionSetpointRot,
        1e-6);
  }

  @Test
  void stowArmCommandGuardsGroundAndExtendedStatesForTeleopInit() {
    ArmRig rig = new ArmRig();
    double[] simTime = {1.0};

    rig.setPose(0.0, 0.0, 122.4);
    rig.wristIo.positionSetCalls = 0;
    StowArmCommand fromGround =
        new StowArmCommand(
            rig.extension,
            rig.pivot,
            rig.wrist,
            rig.horizontal,
            rig.left,
            rig.right,
            () -> simTime[0],
            2.5,
            2.8);
    fromGround.initialize();
    assertEquals(StowArmCommand.State.STOW_ARM, fromGround.getState());
    assertTrue(rig.horizontalIo.stopped);
    assertEquals(0, rig.wristIo.positionSetCalls);

    rig.setPivotDeg(25.0);
    simTime[0] += 0.02;
    fromGround.execute();
    assertEquals(
        ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0,
        rig.wristIo.lastPositionSetpointRot,
        1e-6);
    assertTrue(RobotContainer.isIntakeAllowed(fromGround, true));

    rig.setPose(0.0, ScoreCoralCommandConstants.STOW_PIVOT_DEGREES, 15.0);
    simTime[0] += 0.02;
    fromGround.execute();
    assertEquals(StowArmCommand.State.DONE, fromGround.getState());

    rig.setPose(0.80, 75.0, 90.0);
    StowArmCommand jammed =
        new StowArmCommand(
            rig.extension,
            rig.pivot,
            rig.wrist,
            rig.horizontal,
            rig.left,
            rig.right,
            () -> simTime[0],
            2.5,
            2.8);
    jammed.initialize();
    simTime[0] += 2.6;
    jammed.execute();
    assertEquals(StowArmCommand.State.DONE, jammed.getState());
    assertTrue(jammed.isExtensionRetractAborted());
    assertTrue(rig.extensionIo.stopped);
    assertEquals(75.0 / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
  }

  @Test
  void wristSteadyStateDroopAndFallbackTimerStillTriggerEject() {
    ArmRig rig = new ArmRig();
    Pose2d alignedPose = new Pose2d(14.40, 3.76, Rotation2d.k180deg);
    double[] simTime = {1.0};

    // 场景 A：实测 Wrist 下垂 13°、Extension 稳态偏差 4.5cm -> 正常自动吐球
    rig.setPose(0.0, CoralLevel.L2.pivotDegrees - 3.5, CoralLevel.L2.wristDegrees - 13.0);
    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> alignedPose,
            ChassisSpeeds::new,
            () -> true,
            alignedPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});

    cmd.initialize();
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());

    rig.setExtensionMeters(CoralLevel.L2.extensionMeters - 0.045);
    simTime[0] += AutoScoreCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.01;
    cmd.execute();
    assertEquals(State.EJECTING, cmd.getState());

    // 场景 B：Wrist 下垂 20° -> 等 0.8s 稳定兜底后自动吐球
    rig.setPose(0.0, CoralLevel.L2.pivotDegrees - 6.0, CoralLevel.L2.wristDegrees - 20.0);
    simTime[0] = 5.0;
    AutoScoreCoralCommand cmdFallback =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> alignedPose,
            ChassisSpeeds::new,
            () -> true,
            alignedPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});

    cmdFallback.initialize();
    simTime[0] += 0.02;
    cmdFallback.execute();
    rig.setExtensionMeters(CoralLevel.L2.extensionMeters - 0.07);
    simTime[0] += AutoScoreCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.01;
    cmdFallback.execute();
    assertEquals(State.APPROACHING, cmdFallback.getState());

    simTime[0] += AutoScoreCoralCommandConstants.ARM_SETTLE_FALLBACK_TIMEOUT_SEC + 0.02;
    cmdFallback.execute();
    assertEquals(State.EJECTING, cmdFallback.getState());
  }

  @Test
  void pivotStallAbortsAndStopsMotorAndExtensionGuardsLowAngle() {
    ArmRig rig = new ArmRig();
    CanRangeBackMiddle sensor = new CanRangeBackMiddle(new FakeSensorIO());

    rig.setExtensionMeters(0.0);
    rig.extension.holdRetracted(5.0);
    assertTrue(rig.extensionIo.stopped);
    rig.extension.holdRetracted(17.0);
    assertTrue(rig.extensionIo.stopped);
    rig.extension.holdRetracted(20.0);
    assertFalse(rig.extensionIo.stopped);
    rig.extension.holdRetracted(17.0);
    assertFalse(rig.extensionIo.stopped);

    rig.extension.in();
    assertTrue(rig.extensionIo.stopped);
    rig.setExtensionMeters(0.05);
    rig.extensionIo.statorCurrentAmps = 2.0;
    rig.extension.periodic();
    rig.extension.in();
    assertFalse(rig.extensionIo.stopped);
    rig.extensionIo.statorCurrentAmps = 4.5;
    rig.extension.periodic();
    rig.extension.in();
    assertTrue(rig.extensionIo.stopped);

    double[] simTime = {10.0};
    rig.setExtensionMeters(0.0);
    rig.pivotIo.positionRot = 3.9 / 360.0;
    rig.pivotIo.statorCurrentAmps = 60.0;
    rig.pivotIo.velocityRotPerSec = 0.0;
    rig.pivot.periodic();

    StowArmCommand stow =
        new StowArmCommand(
            rig.extension,
            rig.pivot,
            rig.wrist,
            rig.horizontal,
            rig.left,
            rig.right,
            () -> simTime[0],
            2.5,
            2.8);
    stow.initialize();
    simTime[0] += 0.02;
    stow.execute();
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    stow.execute();
    assertEquals(StowArmCommand.State.DONE, stow.getState());
    assertTrue(stow.isPivotStallAborted());
    assertTrue(rig.pivotIo.stopped);

    AtomicBoolean held = new AtomicBoolean(true);
    simTime[0] = 20.0;
    rig.pivotIo.stopped = false;
    IntakeInCommand intake =
        new IntakeInCommand(
            held::get,
            () -> simTime[0],
            2.0,
            false,
            rig.extension,
            rig.pivot,
            rig.wrist,
            rig.horizontal,
            rig.left,
            rig.right,
            sensor);
    intake.initialize();
    held.set(false);
    simTime[0] += 0.02;
    intake.execute();
    simTime[0] += 0.02;
    intake.execute();
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    intake.execute();
    assertEquals(IntakeInCommand.State.DONE, intake.getState());
    assertTrue(intake.isPivotStallAborted());
    assertTrue(rig.pivotIo.stopped);
  }

  @Test
  void retriggerDuringStowRestartsAutoScoreAndHeadingResetIsBlockedDuringAuto() {
    ArmRig rig = new ArmRig();
    rig.setStowed();

    Pose2d alignedPose = new Pose2d(14.40, 3.76, Rotation2d.k180deg);
    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    AtomicReference<CoralLevel> level = new AtomicReference<>(CoralLevel.L2);
    double[] simTime = {1.0};

    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            level::get,
            triggerHeld::get,
            () -> alignedPose,
            ChassisSpeeds::new,
            () -> true,
            alignedPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});

    assertFalse(RobotContainer.isHeadingResetAllowed(cmd));
    assertTrue(RobotContainer.isHeadingResetAllowed(null));

    cmd.initialize();
    simTime[0] += 0.02;
    cmd.execute();
    rig.setExtensionMeters(0.25);
    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());

    level.set(CoralLevel.L3);
    triggerHeld.set(true);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.RETRACT_BEFORE_APPROACH, cmd.getState());
    assertEquals(CoralLevel.L3, cmd.getActiveLevel());

    rig.setExtensionMeters(0.0);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());

    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_ARM, cmd.getState());

    triggerHeld.set(true);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());
  }

  @Test
  void fallbackRequiresExtendLatchedStartAndBlocksUnsafeWristAndGuardsStallOrExtendedTimeout() {
    ArmRig rig = new ArmRig();
    Pose2d alignedPose = new Pose2d(14.40, 3.76, Rotation2d.k180deg);
    double[] simTime = {1.0};
    AtomicBoolean triggerHeld = new AtomicBoolean(true);

    rig.setPose(0.0, 10.0, 122.0);
    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            () -> alignedPose,
            ChassisSpeeds::new,
            () -> true,
            alignedPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});

    cmd.initialize();
    simTime[0] += 0.02;
    cmd.execute();
    simTime[0] += AutoScoreCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.02;
    cmd.execute();
    assertFalse(cmd.isExtendLatched());

    simTime[0] += 1.0;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());

    rig.setPivotDeg(42.0);
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());
    assertEquals(State.APPROACHING, cmd.getState());

    rig.setExtensionMeters(0.20);
    simTime[0] += AutoScoreCoralCommandConstants.ARM_SETTLE_FALLBACK_TIMEOUT_SEC + 0.05;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState()); // Wrist 122° 严格拦截

    rig.setWristDeg(40.0);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.EJECTING, cmd.getState());

    // STOW_EXTENSION 真实伸出 0.80m 超时 -> 停止伸缩臂直接 DONE，绝不带长臂转 Pivot
    rig.setExtensionMeters(0.80);
    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    simTime[0] += AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC + 0.1;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isExtensionRetractAborted());
    assertTrue(rig.extensionIo.stopped);
    assertEquals(42.0 / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);

    // APPROACHING 遇 Pivot 堵转 0.6s -> 立刻停三轴并退出
    rig.setPose(0.0, 3.9, 30.0);
    rig.pivotIo.statorCurrentAmps = 60.0;
    rig.pivotIo.velocityRotPerSec = 0.0;
    rig.pivot.periodic();
    triggerHeld.set(true);
    simTime[0] = 20.0;
    AutoScoreCoralCommand stallCmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            () -> alignedPose,
            ChassisSpeeds::new,
            () -> true,
            alignedPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});
    stallCmd.initialize();
    simTime[0] += 0.02;
    stallCmd.execute();
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    stallCmd.execute();
    assertEquals(State.DONE, stallCmd.getState());
    assertTrue(stallCmd.isPivotStallAborted());
    assertTrue(rig.pivotIo.stopped);
    assertTrue(rig.extensionIo.stopped);
    assertTrue(rig.wristIo.stopped);
  }

  @Test
  void schedulerPreemptingManualL4HoldsPivotAndWristSafelyUntilExtensionRetracts() {
    MotorIOSim extensionSim = new MotorIOSim(ExtensionConstants.EXTENSION_SIM_CONFIG);
    MotorIOSim pivotSim = new MotorIOSim(PivotConstants.PIVOT_SIM_CONFIG);
    MotorIOSim wristSim = new MotorIOSim(WristConstants.WRIST_SIM_CONFIG);
    MotorIOSim leftSim = new MotorIOSim(IntakeConstants.INTAKE_SIM_CONFIG);
    MotorIOSim rightSim = new MotorIOSim(IntakeConstants.INTAKE_SIM_CONFIG);

    Extension extension = new Extension(extensionSim);
    Pivot pivot = new Pivot(pivotSim);
    Wrist wrist = new Wrist(wristSim);
    IntakeLeft left = new IntakeLeft(leftSim);
    IntakeRight right = new IntakeRight(rightSim);

    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    extensionSim.setEncoderPositionRot(0.0);
    pivotSim.setEncoderPositionRot(ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0);
    wristSim.setEncoderPositionRot(ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0);
    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.run();

    ScoreCoralCommand manualL4 =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            () -> false,
            false,
            0.35,
            2.5,
            2.8,
            extension,
            pivot,
            wrist,
            left,
            right);
    scheduler.schedule(manualL4);
    for (int i = 0; i < 60 && extension.getMeters() < 0.35; i++) {
      scheduler.run();
    }
    assertFalse(extension.isSafeToPivot());
    double pivotAtPreempt = pivot.getAngleDegrees();
    double wristAtPreempt = wrist.getAngleDegrees();

    double[] simTime = {5.0};
    Pose2d target = new Pose2d(0.30, 0.0, Rotation2d.kZero);
    AutoScoreCoralCommand autoL2 =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            () -> true,
            p -> new ResolvedTarget(7, target, target),
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    scheduler.schedule(autoL2);
    assertEquals(State.RETRACT_BEFORE_APPROACH, autoL2.getState());

    double maxPivotDuringRetract = pivotAtPreempt;
    double maxWristDuringRetract = wristAtPreempt;
    for (int i = 0; i < 60 && autoL2.getState() == State.RETRACT_BEFORE_APPROACH; i++) {
      simTime[0] += 0.02;
      scheduler.run();
      maxPivotDuringRetract = Math.max(maxPivotDuringRetract, pivot.getAngleDegrees());
      maxWristDuringRetract = Math.max(maxWristDuringRetract, wrist.getAngleDegrees());
    }
    assertTrue(maxPivotDuringRetract < CoralLevel.L4.pivotDegrees - 2.0);
    assertTrue(maxWristDuringRetract < CoralLevel.L4.wristDegrees - 5.0);
    assertTrue(extension.isSafeToPivot());
    assertEquals(State.APPROACHING, autoL2.getState());
  }

  @Test
  void disconnectedExtensionAndStuckWristTimeoutSafelyProtectHardware() {
    ArmRig rig = new ArmRig();
    rig.setStowed();
    rig.extensionIo.connected = false;
    rig.extension.periodic();

    assertFalse(rig.extension.isSafeToPivot());
    assertFalse(rig.extension.isNearZeroForTimeoutPivot());

    double[] simTime = {1.0};
    Pose2d alignedPose = new Pose2d(14.40, 3.76, Rotation2d.k180deg);
    AutoScoreCoralCommand discCmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> alignedPose,
            ChassisSpeeds::new,
            () -> true,
            alignedPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});
    discCmd.initialize();
    assertEquals(State.RETRACT_BEFORE_APPROACH, discCmd.getState());
    simTime[0] += AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC + 0.1;
    discCmd.execute();
    assertEquals(State.DONE, discCmd.getState());
    assertTrue(discCmd.isExtensionRetractAborted());
    assertTrue(rig.extensionIo.stopped);

    // Wrist 机械卡死 122° 时底盘锁轮后满 2.5s 独立超时必须退回手控并安全收臂，绝不吐球
    rig.extensionIo.connected = true;
    rig.setPose(0.0, CoralLevel.L2.pivotDegrees, 122.0);
    AtomicInteger manualCalls = new AtomicInteger(0);
    simTime[0] = 10.0;
    AutoScoreCoralCommand stuckWristCmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> alignedPose,
            ChassisSpeeds::new,
            () -> true,
            alignedPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            manualCalls::incrementAndGet);
    stuckWristCmd.initialize();
    simTime[0] += 0.02;
    stuckWristCmd.execute();
    rig.setExtensionMeters(CoralLevel.L2.extensionMeters);
    simTime[0] += AutoScoreCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.02;
    stuckWristCmd.execute();

    boolean everEjected = false;
    for (int i = 0; i < 150 && stuckWristCmd.getState() == State.APPROACHING; i++) {
      simTime[0] += 0.02;
      stuckWristCmd.execute();
      if (stuckWristCmd.getState() == State.EJECTING || rig.leftIo.lastVolts != 0.0) {
        everEjected = true;
      }
    }
    assertFalse(everEjected);
    assertEquals(State.STOW_EXTENSION, stuckWristCmd.getState());
    assertTrue(stuckWristCmd.isArmReadyTimedOut());
    assertEquals("WRIST_ERROR", stuckWristCmd.getArmReadyTimeoutReason());
    assertTrue(manualCalls.get() > 0);
  }

  @Test
  void retractAndStowTimeoutsKeepClosedLoopHoldUnlessStallingOrDisconnected() {
    ArmRig rig = new ArmRig();
    CanRangeBackMiddle sensor = new CanRangeBackMiddle(new FakeSensorIO());
    double[] simTime = {10.0};
    AtomicBoolean intakeHeld = new AtomicBoolean(true);

    rig.setPose(0.0, 3.0, 120.0);
    rig.pivotIo.statorCurrentAmps = 8.0;
    rig.pivot.periodic();

    IntakeInCommand intakeCmd =
        new IntakeInCommand(
            intakeHeld::get,
            () -> simTime[0],
            2.0,
            false,
            rig.extension,
            rig.pivot,
            rig.wrist,
            rig.horizontal,
            rig.left,
            rig.right,
            sensor);
    intakeCmd.initialize();
    intakeCmd.execute();
    intakeHeld.set(false);
    simTime[0] += 0.02;
    intakeCmd.execute();

    rig.pivotIo.positionRot = 40.0 / 360.0;
    rig.pivotIo.velocityRotPerSec = 0.125;
    rig.pivotIo.statorCurrentAmps = 19.6;
    rig.pivot.periodic();
    simTime[0] += 2.05;
    intakeCmd.execute();
    assertEquals(IntakeInCommand.State.DONE, intakeCmd.getState());
    assertFalse(rig.pivotIo.stopped);
    assertEquals(60.0 / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);

    rig.pivotIo.connected = false;
    rig.pivot.periodic();
    StowArmCommand disconnectedStow =
        new StowArmCommand(
            rig.extension,
            rig.pivot,
            rig.wrist,
            rig.horizontal,
            rig.left,
            rig.right,
            () -> simTime[0],
            2.5,
            2.0);
    disconnectedStow.initialize();
    simTime[0] += 2.05;
    disconnectedStow.execute();
    assertEquals(StowArmCommand.State.DONE, disconnectedStow.getState());
    assertTrue(rig.pivotIo.stopped);
  }

  @Test
  void pivotPeriodicBackgroundWatchdogStopsLatchedStallAfterCommandExit() {
    FakeMotorIO pivotIo = new FakeMotorIO();
    double[] simTime = {100.0};
    AtomicBoolean enabled = new AtomicBoolean(false);
    Pivot pivot = new Pivot(pivotIo, () -> simTime[0], enabled::get);

    pivot.setAngle(60.0);
    pivotIo.positionRot = 45.0 / 360.0;
    pivotIo.velocityRotPerSec = 0.0;
    pivotIo.statorCurrentAmps = PivotConstants.STALL_CURRENT_THRESHOLD_AMPS + 10.0;

    pivot.periodic();
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.5;
    pivot.periodic();
    assertFalse(pivot.isStallTripped());
    assertFalse(pivotIo.stopped);

    enabled.set(true);
    pivot.periodic();
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    pivot.periodic();
    assertTrue(pivot.isStallTripped());
    assertTrue(pivotIo.stopped);
  }

  @Test
  void extendedExitFreezesSteeringUntilRetractedAndEjectLossOfAlignAbortsImmediately() {
    ArmRig rig = new ArmRig();
    rig.setPose(0.0, 60.0, 30.0);

    Pose2d targetPose = new Pose2d(14.40, 3.76, Rotation2d.k180deg);
    AtomicReference<Pose2d> simPose = new AtomicReference<>(targetPose);
    double[] simTime = {1.0};
    AtomicBoolean braked = new AtomicBoolean(false);
    AtomicInteger driveSpeedCalls = new AtomicInteger(0);
    AtomicInteger manualCalls = new AtomicInteger(0);

    AutoScoreCoralCommand cmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L3,
            () -> true,
            simPose::get,
            ChassisSpeeds::new,
            () -> true,
            targetPose,
            () -> simTime[0],
            speeds -> {
              driveSpeedCalls.incrementAndGet();
              braked.set(false);
            },
            () -> braked.set(true),
            manualCalls::incrementAndGet);

    cmd.initialize();
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());

    // L3 伸出 0.55m 后底盘突然被撞偏 25°（> 18° 退出阈值）：
    // 当拍必须先退窗锁存主臂缩伸缩臂，同时冻结底盘（braked=true），绝不带长臂先转向。
    rig.setPose(0.55, CoralLevel.L3.pivotDegrees, CoralLevel.L3.wristDegrees);
    simPose.set(new Pose2d(14.40, 3.76, Rotation2d.fromDegrees(155.0)));
    driveSpeedCalls.set(0);
    simTime[0] += 0.02;
    cmd.execute();
    assertFalse(cmd.isExtendLatched());
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);
    assertTrue(braked.get(), "Chassis must brake while retracting extended arm");
    assertEquals(0, driveSpeedCalls.get(), "Must not command steering before arm retracts");

    // 缩回至安全阈值（0.08m）后，底盘才恢复自动转向对准
    rig.setExtensionMeters(0.08);
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(driveSpeedCalls.get() > 0, "Should resume steering once extension is safe");

    // 回到正对先重新进入伸臂锁存，再伸到 L3 并完成锁轮进入 EJECTING；吐球中途被撞偏超过 2x 容差 -> 当拍立即停滚轮、交还手控并切入 STOW_EXTENSION
    simPose.set(targetPose);
    rig.setPose(0.08, CoralLevel.L3.pivotDegrees, CoralLevel.L3.wristDegrees);
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());
    rig.setExtensionMeters(CoralLevel.L3.extensionMeters);
    simTime[0] += AutoScoreCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.02;
    cmd.execute();
    assertEquals(State.EJECTING, cmd.getState());
    assertEquals(IntakeConstants.EJECT_FORWARD_VOLTS, rig.leftIo.lastVolts, 1e-6);

    simPose.set(new Pose2d(14.55, 3.76, Rotation2d.fromDegrees(165.0)));
    int manualBeforeBump = manualCalls.get();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());
    assertTrue(rig.leftIo.stopped);
    assertTrue(rig.rightIo.stopped);
    assertEquals(manualBeforeBump + 1, manualCalls.get());
  }

  @Test
  void preemptingManualL4BeforeExtensionMovesClearsLatchedTargetsInWaitAndDone() {
    ArmRig rig = new ArmRig();
    rig.setPose(0.05, 60.0, 30.0);

    // 1) 手动 L4 刚下发 0.95m / 75° / 90° 目标，实测仍停在 0.05m（<= 0.12m）
    ScoreCoralCommand manualL4 =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            () -> false,
            false,
            0.35,
            2.5,
            3.5,
            rig.extension,
            rig.pivot,
            rig.wrist,
            rig.left,
            rig.right);
    manualL4.initialize();
    manualL4.execute();
    assertEquals(
        CoralLevel.L4.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        rig.extensionIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(CoralLevel.L4.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.wristDegrees / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);

    // 2) 被抢占中断：ScoreCoralCommand.end(true) 撤销伸出目标并把 Pivot/Wrist 锁回当前 60°/30°
    manualL4.end(true);
    assertTrue(rig.extensionIo.stopped);
    assertEquals(60.0 / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(30.0 / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);

    // 3) 自动扳机进入未定位 WAIT_FOR_LOCALIZATION，即使立刻松手进 DONE 也不得残留 L4 旧目标
    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    double[] simTime = {5.0};
    AutoScoreCoralCommand autoCmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            () -> false,
            new Pose2d(1.0, 0.0, Rotation2d.kZero),
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});

    autoCmd.initialize();
    assertEquals(State.WAIT_FOR_LOCALIZATION, autoCmd.getState());
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(60.0 / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(30.0 / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);

    triggerHeld.set(false);
    simTime[0] += 0.02;
    autoCmd.execute();
    assertEquals(State.DONE, autoCmd.getState());
    assertEquals(0.0, rig.extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(60.0 / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(30.0 / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);
  }

  @Test
  void staleFeedbackBlocksMotionPreStageExitRevokesAnglesLowStowBrakesAndWristTimeoutStops() {
    ArmRig rig = new ArmRig();
    Pose2d targetPose = new Pose2d(14.40, 3.76, Rotation2d.k180deg);
    AtomicReference<Pose2d> simPose = new AtomicReference<>(new Pose2d(15.20, 3.76, Rotation2d.k180deg));
    double[] simTime = {1.0};
    AtomicBoolean triggerHeld = new AtomicBoolean(true);

    // 1) PRE_STAGE 退出沿撤销放置角，回到紧凑安全 STOW 60°/30°
    rig.setPose(0.0, 60.0, 30.0);
    AutoScoreCoralCommand preStageCmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            simPose::get,
            ChassisSpeeds::new,
            () -> true,
            targetPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});
    preStageCmd.initialize();
    simTime[0] += 0.02;
    preStageCmd.execute();
    assertTrue(preStageCmd.isPreStageLatched());
    assertEquals(CoralLevel.L2.pivotDegrees / 360.0, rig.pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L2.wristDegrees / 360.0, rig.wristIo.lastPositionSetpointRot, 1e-6);

    // 退远超过 1.45m -> 退出 PRE_STAGE 并主动把放置角撤回 STOW 60°/30°
    simPose.set(new Pose2d(16.10, 3.76, Rotation2d.k180deg));
    simTime[0] += 0.02;
    preStageCmd.execute();
    assertFalse(preStageCmd.isPreStageLatched());
    assertEquals(
        ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0,
        rig.pivotIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(
        ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0,
        rig.wristIo.lastPositionSetpointRot,
        1e-6);

    // 2) 低位（Pivot = 5° < 15°）且已缩回时松手进 STOW_EXTENSION：走 holdRetracted Brake 防 +7.8A 顶出
    rig.setPose(0.0, 5.0, 120.0);
    triggerHeld.set(false);
    simTime[0] += 0.02;
    preStageCmd.execute();
    assertEquals(State.STOW_EXTENSION, preStageCmd.getState());
    assertTrue(rig.extensionIo.stopped, "Low-angle STOW_EXTENSION must brake instead of retracting with +7.8A kG");

    // 3) 模拟 0.5s 去抖窗口内位置反馈失效（connected=true, positionValid=false）：
    //    Pivot 旧角 45° 不得放行伸臂，APPROACHING 当拍立即安全中止并停失联轴
    rig.setPose(0.0, CoralLevel.L2.pivotDegrees, CoralLevel.L2.wristDegrees);
    rig.pivotIo.connected = true;
    rig.pivotIo.positionValid = false;
    rig.pivot.periodic();
    assertTrue(rig.pivot.isConnected());
    assertFalse(rig.pivot.hasValidPositionFeedback());

    triggerHeld.set(true);
    simPose.set(targetPose);
    simTime[0] = 10.0;
    AutoScoreCoralCommand stalePivotCmd =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            simPose::get,
            ChassisSpeeds::new,
            () -> true,
            targetPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});
    stalePivotCmd.initialize();
    simTime[0] += 0.02;
    stalePivotCmd.execute();
    assertEquals(State.DONE, stalePivotCmd.getState());
    assertTrue(stalePivotCmd.isArmFeedbackAborted());
    assertTrue(rig.pivotIo.stopped);
    assertFalse(stalePivotCmd.isExtendLatched());

    // 4) Wrist 卡死在 122° + 底盘反复脱锁 -> 伸臂满 3.5s 有界退出；STOW_ARM 超时高流卡阻时 Wrist 必须停机撤销目标
    rig.pivotIo.positionValid = true;
    rig.setPose(0.0, CoralLevel.L2.pivotDegrees, 122.0);
    simTime[0] = 20.0;
    AutoScoreCoralCommand unalignedWristStuck =
        rig.createAutoScore(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            simPose::get,
            ChassisSpeeds::new,
            () -> true,
            targetPose,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {});
    unalignedWristStuck.initialize();
    simPose.set(new Pose2d(14.70, 3.76, Rotation2d.k180deg)); // 0.30m 在伸臂窗内但未到位锁轮
    simTime[0] += 0.02;
    unalignedWristStuck.execute();
    assertTrue(unalignedWristStuck.isExtendLatched());

    simTime[0] += AutoScoreCoralCommandConstants.EXTEND_UNREADY_TIMEOUT_SEC + 0.05;
    unalignedWristStuck.execute();
    assertEquals(State.STOW_EXTENSION, unalignedWristStuck.getState());
    assertTrue(unalignedWristStuck.isArmReadyTimedOut());

    // 进 STOW_ARM 后 Wrist 高电流卡死在 122° 超时 -> 必须 stop() 撤销未达目标
    rig.setPose(0.0, ScoreCoralCommandConstants.STOW_PIVOT_DEGREES, 122.0);
    rig.wristIo.statorCurrentAmps = WristConstants.STALL_CURRENT_THRESHOLD_AMPS + 5.0;
    rig.wristIo.velocityRotPerSec = 0.0;
    rig.wrist.periodic();
    simTime[0] += 0.02;
    unalignedWristStuck.execute();
    assertEquals(State.STOW_ARM, unalignedWristStuck.getState());

    simTime[0] += AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC + 0.05;
    unalignedWristStuck.execute();
    assertEquals(State.DONE, unalignedWristStuck.getState());
    assertTrue(rig.wristIo.stopped, "Stalled Wrist on STOW_ARM timeout must stop and revoke target");
  }

  // ---------- 轻量测试脚手架 ----------

  private static final class ArmRig {
    final FakeMotorIO extensionIo = new FakeMotorIO();
    final FakeMotorIO pivotIo = new FakeMotorIO();
    final FakeMotorIO wristIo = new FakeMotorIO();
    final FakeMotorIO horizontalIo = new FakeMotorIO();
    final FakeMotorIO leftIo = new FakeMotorIO();
    final FakeMotorIO rightIo = new FakeMotorIO();

    final Extension extension = new Extension(extensionIo);
    final Pivot pivot = new Pivot(pivotIo);
    final Wrist wrist = new Wrist(wristIo);
    final IntakeHorizontal horizontal = new IntakeHorizontal(horizontalIo);
    final IntakeLeft left = new IntakeLeft(leftIo);
    final IntakeRight right = new IntakeRight(rightIo);

    ArmRig() {
      periodicAll();
    }

    void setStowed() {
      setPose(0.0, ScoreCoralCommandConstants.STOW_PIVOT_DEGREES, ScoreCoralCommandConstants.STOW_WRIST_DEGREES);
    }

    void setPose(double extMeters, double pivotDeg, double wristDeg) {
      extensionIo.positionRot = extMeters * ExtensionConstants.ROTATIONS_PER_METER;
      pivotIo.positionRot = pivotDeg / 360.0;
      wristIo.positionRot = wristDeg / 360.0;
      periodicAll();
    }

    void setExtensionMeters(double meters) {
      extensionIo.positionRot = meters * ExtensionConstants.ROTATIONS_PER_METER;
      extension.periodic();
    }

    void setPivotDeg(double deg) {
      pivotIo.positionRot = deg / 360.0;
      pivot.periodic();
    }

    void setWristDeg(double deg) {
      wristIo.positionRot = deg / 360.0;
      wrist.periodic();
    }

    void periodicAll() {
      extension.periodic();
      pivot.periodic();
      wrist.periodic();
    }

    AutoScoreCoralCommand createAutoScore(
        BranchSide side,
        Supplier<CoralLevel> levelSupplier,
        BooleanSupplier triggerHeld,
        Supplier<Pose2d> poseSupplier,
        Supplier<ChassisSpeeds> speedSupplier,
        BooleanSupplier localizationReady,
        Pose2d fixedTargetPose,
        DoubleSupplier timeSupplier,
        Consumer<ChassisSpeeds> fieldSpeedConsumer,
        Runnable brakeAction,
        Runnable manualDriveAction) {
      return new AutoScoreCoralCommand(
          side,
          levelSupplier,
          triggerHeld,
          () -> false,
          poseSupplier,
          speedSupplier,
          localizationReady,
          pose -> new ResolvedTarget(7, fixedTargetPose, fixedTargetPose),
          timeSupplier,
          fieldSpeedConsumer,
          brakeAction,
          () -> {},
          manualDriveAction,
          AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
          AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
          AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
          extension,
          pivot,
          wrist,
          left,
          right);
    }
  }

  private static class FakeSensorIO implements SensorIO {
    @Override
    public void updateInputs(SensorIOInputs inputs) {
      inputs.connected = true;
      inputs.isTriggered = false;
    }
  }

  private static class FakeMotorIO implements MotorIO {
    boolean connected = true;
    boolean positionValid = true;
    double positionRot = 0.0;
    double velocityRotPerSec = 0.0;
    double statorCurrentAmps = 0.0;
    double lastPositionSetpointRot = Double.NaN;
    double lastVolts = 0.0;
    boolean stopped = false;
    MotorIO.ControlMode controlMode = MotorIO.ControlMode.DISABLED;
    int positionSetCalls = 0;

    @Override
    public void updateInputs(MotorIOInputs inputs) {
      inputs.connected = connected;
      inputs.positionValid = connected && positionValid;
      inputs.positionRad = Units.rotationsToRadians(positionRot);
      inputs.velocityRadPerSec = Units.rotationsToRadians(velocityRotPerSec);
      inputs.statorCurrentAmps = statorCurrentAmps;
      inputs.controlMode = controlMode;
    }

    @Override
    public void setVoltage(double volts) {
      stopped = false;
      controlMode = MotorIO.ControlMode.VOLTAGE;
      lastVolts = volts;
    }

    @Override
    public void setPositionRot(double positionRot) {
      stopped = false;
      controlMode = MotorIO.ControlMode.POSITION;
      positionSetCalls++;
      lastPositionSetpointRot = positionRot;
    }

    @Override
    public void stop() {
      stopped = true;
      controlMode = MotorIO.ControlMode.DISABLED;
      lastVolts = 0.0;
    }

    @Override
    public double getPositionRot() {
      return positionRot;
    }
  }
}
