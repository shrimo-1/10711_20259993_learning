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
import frc.robot.commands.AlignToCoralCommand.AlignToCoralCommandConstants;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommand;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommand.State;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants.BranchSide;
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
import frc.robot.subsystems.vision.Vision.TargetObservation;
import frc.robot.subsystems.wrist.Wrist;
import frc.robot.subsystems.wrist.WristConstants;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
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
        AlignToCoralCommandConstants.LEFT_BRANCH_LATERAL_OFFSET_METERS,
        BranchSide.LEFT.lateralOffsetMeters,
        1e-9);
    assertEquals(
        AlignToCoralCommandConstants.RIGHT_BRANCH_LATERAL_OFFSET_METERS,
        BranchSide.RIGHT.lateralOffsetMeters,
        1e-9);
    assertEquals(
        ScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
        AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
        1e-9);
  }

  @Test
  void fullAutoScoreSequenceAlignsPreStagesExtendsEjectsAndStowsWithManualDrivePassThrough() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0;
    extensionIo.positionRot = 0.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    AtomicReference<Pose2d> simPose = new AtomicReference<>(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    AtomicReference<ChassisSpeeds> simSpeeds = new AtomicReference<>(new ChassisSpeeds());
    AtomicReference<TargetObservation> simObs = new AtomicReference<>(TargetObservation.EMPTY);
    double[] simTime = {1.0};
    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    AtomicBoolean braked = new AtomicBoolean(false);
    AtomicInteger manualDriveCalls = new AtomicInteger(0);

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.RIGHT,
            () -> CoralLevel.L3,
            triggerHeld::get,
            () -> false,
            simPose::get,
            simSpeeds::get,
            ts -> Optional.of(simPose.get()),
            simObs::get,
            () -> simTime[0],
            speeds -> {
              simSpeeds.set(speeds);
              braked.set(false);
            },
            () -> braked.set(true),
            () -> {},
            manualDriveCalls::incrementAndGet,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    assertEquals(State.WAIT_FOR_TAG, cmd.getState());
    assertEquals(CoralLevel.L3, cmd.getActiveLevel());

    // WAIT_FOR_TAG 期间底盘透传手控驾驶，不锁死车体
    cmd.execute();
    assertEquals(State.WAIT_FOR_TAG, cmd.getState());
    assertEquals(1, manualDriveCalls.get());

    // 1) 看到 2.34m 外的 Tag 7 -> 锁定右支杆目标（2.34 - 0.56 = 1.78m）并进入 APPROACHING
    simObs.set(
        new TargetObservation(
            true, 7, simTime[0], 2.34, new double[] {0.0, -0.3, 2.34, 0.0, 0.0, 0.0}));
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());
    assertEquals(1.78, cmd.getTargetPose().getX(), 1e-6);
    assertEquals(-0.164, cmd.getTargetPose().getY(), 1e-6);

    // 远距（1.78m > 1.20m）：伸缩臂保持缩回，尚未动 Wrist
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(0, wristIo.positionSetCalls);

    // 2) 进入预抬窗口（距离目标 ~0.8m，仍在 0.45m 伸臂窗口外）：Pivot/Wrist 提前预抬，Extension 仍缩回
    simPose.set(new Pose2d(1.0, -0.164, Rotation2d.kZero));
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());
    assertEquals(CoralLevel.L3.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L3.wristDegrees / 360.0, wristIo.lastPositionSetpointRot, 1e-6);
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);

    // 3) 进入近距伸臂窗口（距离目标 ~0.3m <= 0.45m，航向误差 0°）：并行伸出 Extension 到 L3 0.55m
    simPose.set(new Pose2d(1.48, -0.164, Rotation2d.kZero));
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());
    assertTrue(cmd.isExtendLatched());
    assertEquals(
        CoralLevel.L3.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        extensionIo.lastPositionSetpointRot,
        1e-6);

    // 4) 底盘到位并通过去抖 + 三轴到位 -> 自动锁轮进入 EJECTING 并正向吐球
    simPose.set(new Pose2d(1.78, -0.164, Rotation2d.kZero));
    extensionIo.positionRot = CoralLevel.L3.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = CoralLevel.L3.pivotDegrees / 360.0;
    wristIo.positionRot = CoralLevel.L3.wristDegrees / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    simTime[0] += 0.02;
    cmd.execute(); // 启动去抖计时
    assertEquals(State.APPROACHING, cmd.getState());

    simTime[0] += AlignToCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.01;
    cmd.execute(); // 通过去抖 -> 进 EJECTING
    assertEquals(State.EJECTING, cmd.getState());
    assertTrue(braked.get());
    assertEquals(IntakeConstants.EJECT_FORWARD_VOLTS, leftIo.lastVolts, 1e-6);
    assertEquals(IntakeConstants.EJECT_FORWARD_VOLTS, rightIo.lastVolts, 1e-6);

    // 5) 吐球满时长 -> 自动停滚轮、立刻交还手控底盘并进 STOW_EXTENSION（锁存当前 L3 姿态不提前翻腕）
    int manualBeforeStow = manualDriveCalls.get();
    simTime[0] += AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC + 0.01;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());
    assertTrue(leftIo.stopped);
    assertTrue(rightIo.stopped);
    assertEquals(manualBeforeStow + 1, manualDriveCalls.get());
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L3.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L3.wristDegrees / 360.0, wristIo.lastPositionSetpointRot, 1e-6);

    // 6) Extension 缩回安全阈值 -> 进 STOW_ARM（继续透传手控）-> 三轴归位 -> DONE
    extensionIo.positionRot = 0.05 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_ARM, cmd.getState());
    assertEquals(manualBeforeStow + 2, manualDriveCalls.get());

    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isFinished());
  }

  @Test
  void extendedStartRetractsBeforeApproachingAndNeverPivotsExtended() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    // 模拟操作手刚停在 L4（0.95m, 75°）直接按下 LT 切全自动 L2（45°）
    extensionIo.positionRot = CoralLevel.L4.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = CoralLevel.L4.pivotDegrees / 360.0;
    wristIo.positionRot = CoralLevel.L4.wristDegrees / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    double[] simTime = {3.0};
    AtomicInteger manualDriveCalls = new AtomicInteger(0);
    TargetObservation closeObs =
        new TargetObservation(true, 7, 3.0, 0.80, new double[] {0.0, -0.3, 0.80, 0.0, 0.0, 0.0});

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            ts -> Optional.of(Pose2d.kZero),
            () -> closeObs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            manualDriveCalls::incrementAndGet,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    assertEquals(State.RETRACT_BEFORE_APPROACH, cmd.getState());
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    // 缩臂阶段必须接管两轴锁存当前姿态（75°/90°），绝不提前切向 L2 新目标（45°/60°）
    assertEquals(CoralLevel.L4.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.wristDegrees / 360.0, wristIo.lastPositionSetpointRot, 1e-6);

    // 仍处于伸臂态（0.50m > 0.12m）：即使视野里有近距 Tag，也绝不允许转往 L2 角度
    extensionIo.positionRot = 0.50 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.RETRACT_BEFORE_APPROACH, cmd.getState());
    assertEquals(CoralLevel.L4.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.wristDegrees / 360.0, wristIo.lastPositionSetpointRot, 1e-6);
    assertEquals(1, manualDriveCalls.get());
    assertFalse(RobotContainer.isIntakeAllowed(cmd, false));

    // 伸缩臂安全缩回 <= 0.12m 后，才自动锁 Tag 转入 APPROACHING 并开始调整 Pivot
    extensionIo.positionRot = 0.08 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());

    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(CoralLevel.L2.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
  }

  @Test
  void extendWindowHysteresisPreventsChatteringAtBoundary() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    pivotIo.positionRot = 60.0 / 360.0;
    extensionIo.positionRot = 0.0;
    pivot.periodic();
    extension.periodic();

    // 机器人在 (0.58, 0.0) 看到正前方 0.98m 的 Tag -> 左支杆目标停靠点为 (1.00, 0.164, 0°)
    AtomicReference<Pose2d> simPose =
        new AtomicReference<>(new Pose2d(0.58, 0.0, Rotation2d.kZero));
    double[] simTime = {4.0};
    TargetObservation obs =
        new TargetObservation(true, 10, 4.0, 0.98, new double[] {0.0, -0.3, 0.98, 0.0, 0.0, 0.0});

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L3,
            () -> true,
            () -> false,
            simPose::get,
            ChassisSpeeds::new,
            ts -> Optional.of(simPose.get()),
            () -> obs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());
    assertEquals(1.00, cmd.getTargetPose().getX(), 1e-6);
    assertEquals(0.164, cmd.getTargetPose().getY(), 1e-6);

    // 1) 机器人横向对齐至 (0.58, 0.164)，距目标 0.42m <= 0.45m 且偏角 0° <= 10° -> 进入伸臂锁存
    simPose.set(new Pose2d(0.58, 0.164, Rotation2d.kZero));
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());
    assertEquals(
        CoralLevel.L3.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        extensionIo.lastPositionSetpointRot,
        1e-6);

    // 2) 边界抖动到距离 0.55m（> 0.45m 但 <= 0.62m）且偏角 14°（> 10° 但 <= 18°）：滞回保持不抽搐缩回
    simPose.set(new Pose2d(0.45, 0.164, Rotation2d.fromDegrees(14.0)));
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());
    assertEquals(
        CoralLevel.L3.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        extensionIo.lastPositionSetpointRot,
        1e-6);

    // 3) 真正退远到 0.65m（> 0.62m 退出阈值）-> 解除锁存并缩回
    simPose.set(new Pose2d(0.35, 0.164, Rotation2d.kZero));
    simTime[0] += 0.02;
    cmd.execute();
    assertFalse(cmd.isExtendLatched());
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
  }

  @Test
  void releasingTriggerMidExtendAbortsDriveAndSafeStowsStepByStep() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0;
    extensionIo.positionRot = 0.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    AtomicReference<CoralLevel> selectedLevel = new AtomicReference<>(CoralLevel.L2);
    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    AtomicInteger manualDriveCalls = new AtomicInteger(0);
    double[] simTime = {5.0};

    TargetObservation closeObs =
        new TargetObservation(true, 9, 5.0, 0.77, new double[] {0.0, -0.3, 0.77, 0.0, 0.0, 0.0});

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            selectedLevel::get,
            triggerHeld::get,
            () -> false,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            ts -> Optional.of(Pose2d.kZero),
            () -> closeObs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            manualDriveCalls::incrementAndGet,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());
    assertEquals(CoralLevel.L2, cmd.getActiveLevel());
    assertEquals(0.164, cmd.getTargetPose().getY(), 1e-6);

    // 运行中途切外部档位为 L3，不得篡改本次已锁存的 L2
    selectedLevel.set(CoralLevel.L3);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(CoralLevel.L2, cmd.getActiveLevel());
    assertEquals(
        CoralLevel.L2.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        extensionIo.lastPositionSetpointRot,
        1e-6);

    // 伸臂途中松开 LT -> 立刻交还手控底盘并进 STOW_EXTENSION（接管保持当前姿态 60°/30°，不再追 L2 45°/60°）
    extensionIo.positionRot = CoralLevel.L2.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    triggerHeld.set(false);

    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());
    assertEquals(1, manualDriveCalls.get());
    assertTrue(leftIo.stopped);
    assertTrue(rightIo.stopped);
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(
        ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(
        ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0,
        wristIo.lastPositionSetpointRot,
        1e-6);

    extensionIo.positionRot = 0.0;
    extension.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_ARM, cmd.getState());

    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0;
    pivot.periodic();
    wrist.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isFinished());
  }

  @Test
  void guardsLowPivotAndAllowsQuickExitAndIntakeInterlock() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    AtomicReference<TargetObservation> simObs = new AtomicReference<>(TargetObservation.EMPTY);
    double[] simTime = {10.0};

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            () -> false,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            ts -> Optional.of(Pose2d.kZero),
            simObs::get,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    assertEquals(State.WAIT_FOR_TAG, cmd.getState());
    assertTrue(RobotContainer.isIntakeAllowed(cmd, true));

    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isFinished());

    // 低位贴地（Pivot = 5°）进入近距窗口：先抬 Pivot，不抢先动 Wrist 或伸 Extension（低位 Extension 保持 Brake 停机防顶出）
    triggerHeld.set(true);
    pivotIo.positionRot = 5.0 / 360.0;
    extensionIo.positionRot = 0.0;
    pivot.periodic();
    extension.periodic();
    wristIo.positionSetCalls = 0;

    simObs.set(
        new TargetObservation(
            true, 11, simTime[0], 0.76, new double[] {0.0, -0.3, 0.76, 0.0, 0.0, 0.0}));
    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());
    assertFalse(RobotContainer.isIntakeAllowed(cmd, true));

    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(CoralLevel.L2.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(0, wristIo.positionSetCalls);
    assertTrue(extensionIo.stopped);

    pivotIo.positionRot = 22.0 / 360.0;
    pivot.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(CoralLevel.L2.wristDegrees / 360.0, wristIo.lastPositionSetpointRot, 1e-6);
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);

    pivotIo.positionRot = 30.0 / 360.0;
    pivot.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(
        CoralLevel.L2.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        extensionIo.lastPositionSetpointRot,
        1e-6);
  }

  @Test
  void stowArmCommandGuardsGroundAndExtendedStatesForTeleopInit() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO horizontalIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeHorizontal horizontal = new IntakeHorizontal(horizontalIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    double[] simTime = {1.0};

    // 场景 A：贴地吸球状态（Pivot = 0°, Wrist = 122.4°, Extension = 0m）切 Teleop
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 0.0;
    wristIo.positionRot = 122.4 / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();
    wristIo.positionSetCalls = 0;

    StowArmCommand fromGround =
        new StowArmCommand(
            extension, pivot, wrist, horizontal, left, right, () -> simTime[0], 2.5, 2.8);
    fromGround.initialize();
    assertEquals(StowArmCommand.State.STOW_ARM, fromGround.getState());
    assertTrue(horizontalIo.stopped);
    assertEquals(
        ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(0, wristIo.positionSetCalls); // Pivot 未离地（< 20°），绝不抢先回翻 Wrist

    pivotIo.positionRot = 25.0 / 360.0;
    pivot.periodic();
    simTime[0] += 0.02;
    fromGround.execute();
    assertEquals(
        ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0,
        wristIo.lastPositionSetpointRot,
        1e-6);
    assertTrue(RobotContainer.isIntakeAllowed(fromGround, true));

    // Wrist 受重力下垂停在 15°（满足 [8°, 40°] 实用收回窗）也能正常到位退出，无需硬等 2.8s 超时
    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = 15.0 / 360.0;
    pivot.periodic();
    wrist.periodic();
    simTime[0] += 0.02;
    fromGround.execute();
    assertEquals(StowArmCommand.State.DONE, fromGround.getState());
    assertTrue(fromGround.isFinished());

    // 场景 B：伸臂举高状态（Extension = 0.95m, Pivot = 75°, Wrist = 90°）切 Teleop -> 先原地保姿缩臂再转 STOW
    extensionIo.positionRot = 0.95 * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = 75.0 / 360.0;
    wristIo.positionRot = 90.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    StowArmCommand fromExtended =
        new StowArmCommand(
            extension, pivot, wrist, horizontal, left, right, () -> simTime[0], 2.5, 2.8);
    fromExtended.initialize();
    assertEquals(StowArmCommand.State.STOW_EXTENSION, fromExtended.getState());
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(75.0 / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(90.0 / 360.0, wristIo.lastPositionSetpointRot, 1e-6);
    assertFalse(RobotContainer.isIntakeAllowed(fromExtended, false));

    extensionIo.positionRot = 0.05 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += 0.02;
    fromExtended.execute();
    assertEquals(StowArmCommand.State.STOW_ARM, fromExtended.getState());
    assertEquals(
        ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);

    // 场景 C：STOW_EXTENSION 真实伸出（0.80m > 0.20m）超时 -> 必须停伸缩臂直接 DONE，绝不带长臂切向 STOW 60°
    extensionIo.positionRot = 0.80 * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = 75.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    StowArmCommand jammedExtended =
        new StowArmCommand(
            extension, pivot, wrist, horizontal, left, right, () -> simTime[0], 2.5, 2.8);
    jammedExtended.initialize();
    simTime[0] += 2.6;
    jammedExtended.execute();
    assertEquals(StowArmCommand.State.DONE, jammedExtended.getState());
    assertTrue(jammedExtended.isExtensionRetractAborted());
    assertTrue(extensionIo.stopped);
    assertEquals(75.0 / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
  }

  @Test
  void wristSteadyStateDroopAndFallbackTimerStillTriggerEject() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    // 场景 A：复现实测 Wrist 下垂 13°（目标 60° 实测 47°）、Extension 稳态偏差 4.5cm -> 仍能自动吐球
    Pose2d alignedPose = new Pose2d(0.0, 0.164, Rotation2d.kZero);
    TargetObservation obs =
        new TargetObservation(
            true,
            7,
            1.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.164, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            });
    double[] simTime = {1.0};

    extensionIo.positionRot =
        (CoralLevel.L2.extensionMeters - 0.045) * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = (CoralLevel.L2.pivotDegrees - 3.5) / 360.0;
    wristIo.positionRot = (CoralLevel.L2.wristDegrees - 13.0) / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            () -> alignedPose,
            ChassisSpeeds::new,
            ts -> Optional.of(alignedPose),
            () -> obs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    // 先在缩回位进入 APPROACHING 并触发伸臂锁存，再模拟机械臂伸展到带稳态误差的停靠位
    extensionIo.positionRot = 0.0;
    extension.periodic();
    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());

    simTime[0] += 0.02;
    cmd.execute(); // 启动去抖并触发伸臂锁存（extendLatched = true）
    assertTrue(cmd.isExtendLatched());

    extensionIo.positionRot =
        (CoralLevel.L2.extensionMeters - 0.045) * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += AlignToCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.01;
    cmd.execute();
    assertEquals(State.EJECTING, cmd.getState());

    // 场景 B：更大幅度的 Wrist 下垂（差 20°）-> 不会立刻吐球，等待 0.8s 稳定兜底后自动吐球
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = (CoralLevel.L2.pivotDegrees - 6.0) / 360.0;
    wristIo.positionRot = (CoralLevel.L2.wristDegrees - 20.0) / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    simTime[0] = 5.0;
    TargetObservation obs2 =
        new TargetObservation(
            true,
            7,
            5.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.164, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            });
    AutoScoreCoralCommand cmdFallback =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            () -> alignedPose,
            ChassisSpeeds::new,
            ts -> Optional.of(alignedPose),
            () -> obs2,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmdFallback.initialize();
    simTime[0] += 0.02;
    cmdFallback.execute(); // 启动去抖并触发伸臂锁存
    assertTrue(cmdFallback.isExtendLatched());

    extensionIo.positionRot =
        (CoralLevel.L2.extensionMeters - 0.07) * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += AlignToCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.01;
    cmdFallback.execute();
    assertEquals(State.APPROACHING, cmdFallback.getState()); // 尚未过兜底时间

    simTime[0] += AutoScoreCoralCommandConstants.ARM_SETTLE_FALLBACK_TIMEOUT_SEC + 0.02;
    cmdFallback.execute();
    assertEquals(State.EJECTING, cmdFallback.getState());
  }

  @Test
  void pivotStallAbortsAndStopsMotorAndExtensionGuardsLowAngle() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO horizontalIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeHorizontal horizontal = new IntakeHorizontal(horizontalIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    CanRangeBackMiddle sensor = new CanRangeBackMiddle(new FakeSensorIO());

    // 1) Extension 低位 holdRetracted（含 15°~20° 滞回）与 in() 触底/低电流阈值停机验证
    extensionIo.positionRot = 0.0;
    extensionIo.statorCurrentAmps = 0.0;
    extension.periodic();
    extension.holdRetracted(5.0);
    assertTrue(extensionIo.stopped); // < 15° 进入 Brake 锁刹，避免 kG 往外顶出
    extension.holdRetracted(17.0);
    assertTrue(extensionIo.stopped); // 滞回区间内（15°~20°）保持 Brake 不抖动
    extension.holdRetracted(20.0);
    assertFalse(extensionIo.stopped); // >= 20° 退出 Brake 切回闭环锁零
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    extension.holdRetracted(17.0);
    assertFalse(extensionIo.stopped); // 滞回区间内保持闭环锁零不抖动

    extension.in();
    assertTrue(extensionIo.stopped); // 已在 <= 0m 时不持续施加电压堵转
    extensionIo.positionRot = 0.05 * ExtensionConstants.ROTATIONS_PER_METER;
    extensionIo.statorCurrentAmps = 2.0;
    extension.periodic();
    extension.in();
    assertFalse(extensionIo.stopped);
    assertEquals(ExtensionConstants.INTAKE_HOLD_IN_VOLTS, extensionIo.lastVolts, 1e-6);
    extensionIo.statorCurrentAmps = 4.5;
    extension.periodic();
    extension.in();
    assertTrue(extensionIo.stopped); // 电流超过 4.0A 阈值立刻停机

    // 2) StowArmCommand 遇 Pivot 3.9° 60A 堵转超过 0.6s -> 立刻停机并退出
    double[] simTime = {10.0};
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 3.9 / 360.0;
    pivotIo.statorCurrentAmps = 60.0;
    pivotIo.velocityRotPerSec = 0.0;
    extension.periodic();
    pivot.periodic();

    StowArmCommand stow =
        new StowArmCommand(
            extension, pivot, wrist, horizontal, left, right, () -> simTime[0], 2.5, 2.8);
    stow.initialize();
    assertEquals(StowArmCommand.State.STOW_ARM, stow.getState());
    assertTrue(extensionIo.stopped); // 低位起抬时 Extension 保持 Brake 不顶出

    simTime[0] += 0.02;
    stow.execute();
    assertEquals(StowArmCommand.State.STOW_ARM, stow.getState());
    assertFalse(stow.isPivotStallAborted());

    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    stow.execute();
    assertEquals(StowArmCommand.State.DONE, stow.getState());
    assertTrue(stow.isPivotStallAborted());
    assertTrue(pivotIo.stopped);

    // 3) IntakeInCommand 松开 LB 进入 RETRACTING 时遇 Pivot 堵转 -> 同样 0.6s 内停机退出
    AtomicBoolean held = new AtomicBoolean(true);
    simTime[0] = 20.0;
    pivotIo.stopped = false;
    IntakeInCommand intake =
        new IntakeInCommand(
            held::get,
            () -> simTime[0],
            2.0,
            false,
            extension,
            pivot,
            wrist,
            horizontal,
            left,
            right,
            sensor);
    intake.initialize();
    held.set(false);
    simTime[0] += 0.02;
    intake.execute(); // 切入 RETRACTING
    assertEquals(IntakeInCommand.State.RETRACTING, intake.getState());
    simTime[0] += 0.02;
    intake.execute(); // 开始记录堵转起始时间
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    intake.execute();
    assertEquals(IntakeInCommand.State.DONE, intake.getState());
    assertTrue(intake.isPivotStallAborted());
    assertTrue(pivotIo.stopped);
  }

  @Test
  void retriggerDuringStowRestartsAutoScoreAndHeadingResetIsBlockedDuringAuto() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    Pose2d alignedPose = new Pose2d(0.0, 0.164, Rotation2d.kZero);
    TargetObservation obs =
        new TargetObservation(
            true,
            7,
            1.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.164, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            });
    AtomicBoolean triggerHeld = new AtomicBoolean(true);
    AtomicReference<CoralLevel> level = new AtomicReference<>(CoralLevel.L2);
    double[] simTime = {1.0};

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            level::get,
            triggerHeld::get,
            () -> false,
            () -> alignedPose,
            ChassisSpeeds::new,
            ts -> Optional.of(alignedPose),
            () -> obs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    assertFalse(RobotContainer.isHeadingResetAllowed(cmd));
    assertTrue(RobotContainer.isHeadingResetAllowed(null));

    // 启动 -> 伸臂途中松开触发键进入 STOW_EXTENSION（此时伸缩臂仍在 0.25m）
    cmd.initialize();
    simTime[0] += 0.02;
    cmd.execute();
    extensionIo.positionRot = 0.25 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());

    // 在 STOW_EXTENSION 途中切档为 L3 并再次按住同侧触发键 -> 上升沿重触发先缩臂（绝不带长臂直接 APPROACH）
    level.set(CoralLevel.L3);
    triggerHeld.set(true);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.RETRACT_BEFORE_APPROACH, cmd.getState());
    assertEquals(CoralLevel.L3, cmd.getActiveLevel());

    // 缩回进入 APPROACHING 后再次松手并缩回到 STOW_ARM，随后在 STOW_ARM 中途重触发 -> 立即重回 APPROACHING
    extensionIo.positionRot = 0.0;
    extension.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());

    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());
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
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    Pose2d alignedPose = new Pose2d(0.0, 0.164, Rotation2d.kZero);
    double[] simTime = {1.0};
    TargetObservation obs =
        new TargetObservation(
            true,
            7,
            1.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.164, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            });
    AtomicBoolean triggerHeld = new AtomicBoolean(true);

    // 1) 底盘很快锁轮，但 Pivot 处于低位 10°（extendLatched = false）长达 1.2s：
    // 刚抬到安全角进入 extendLatched 时，fallback 计时必须从此刻重新起算，不得立刻吐球。
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 10.0 / 360.0;
    wristIo.positionRot = 122.0 / 360.0; // Wrist 仍停在贴地 122°
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            () -> false,
            () -> alignedPose,
            ChassisSpeeds::new,
            ts -> Optional.of(alignedPose),
            () -> obs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    simTime[0] += 0.02;
    cmd.execute(); // 启动到位去抖
    simTime[0] += AlignToCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.02;
    cmd.execute(); // 底盘已锁轮，但 Pivot=10° 未伸臂
    assertFalse(cmd.isExtendLatched());

    simTime[0] += 1.0; // 即使底盘已锁轮超过 0.8s，仍未伸臂（且在 2.5s 独立超时内）
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());

    // 现在 Pivot 抬到 42° 触发伸臂锁存，Extension 到 0.20m，但 Wrist 仍卡在 122°（超 ±24° 保护上限）
    pivotIo.positionRot = 42.0 / 360.0;
    pivot.periodic();
    simTime[0] += 0.02;
    cmd.execute(); // 本拍刚置位 extendLatched 并开始计时
    assertTrue(cmd.isExtendLatched());
    assertEquals(State.APPROACHING, cmd.getState());

    extensionIo.positionRot = 0.20 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += AutoScoreCoralCommandConstants.ARM_SETTLE_FALLBACK_TIMEOUT_SEC + 0.05;
    cmd.execute(); // Wrist 卡在 122°（距目标 60° 差 62° > 24°），fallback 必须严格拦截！
    assertEquals(State.APPROACHING, cmd.getState());

    // Wrist 回到 40°（差 20° <= 24°）后，超过 0.8s 的 fallback 才允许吐球
    wristIo.positionRot = 40.0 / 360.0;
    wrist.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.EJECTING, cmd.getState());

    // 2) STOW_EXTENSION 真实伸出 0.80m 超时 -> 停止伸缩臂直接 DONE，绝不带长臂切向 STOW 60°
    extensionIo.positionRot = 0.80 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    triggerHeld.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());

    simTime[0] += AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC + 0.1;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isExtensionRetractAborted());
    assertTrue(extensionIo.stopped);
    assertEquals(42.0 / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);

    // 3) AutoScoreCoralCommand 在 APPROACHING 遇 Pivot 堵转 0.6s -> 立刻停 Pivot 并退出
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 3.9 / 360.0;
    pivotIo.statorCurrentAmps = 60.0;
    pivotIo.velocityRotPerSec = 0.0;
    extension.periodic();
    pivot.periodic();
    triggerHeld.set(true);
    simTime[0] = 20.0;
    TargetObservation freshObs =
        new TargetObservation(
            true,
            7,
            20.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.164, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            });
    AutoScoreCoralCommand stallCmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            () -> false,
            () -> alignedPose,
            ChassisSpeeds::new,
            ts -> Optional.of(alignedPose),
            () -> freshObs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);
    stallCmd.initialize();
    simTime[0] += 0.02;
    stallCmd.execute();
    assertFalse(stallCmd.isPivotStallAborted());
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    stallCmd.execute();
    assertEquals(State.DONE, stallCmd.getState());
    assertTrue(stallCmd.isPivotStallAborted());
    assertTrue(pivotIo.stopped);

    // 4) STOW_ARM 超时且 Pivot 未到位 -> 必须 pivot.stop() 避免锁存电流继续烤电机
    pivotIo.statorCurrentAmps = 10.0;
    pivotIo.positionRot = 30.0 / 360.0;
    pivotIo.stopped = false;
    pivot.periodic();
    simTime[0] = 30.0;
    TargetObservation freshObs2 =
        new TargetObservation(
            true,
            7,
            30.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.164, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            });
    AutoScoreCoralCommand stowTimeoutCmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            triggerHeld::get,
            () -> false,
            () -> alignedPose,
            ChassisSpeeds::new,
            ts -> Optional.of(alignedPose),
            () -> freshObs2,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);
    stowTimeoutCmd.initialize();
    triggerHeld.set(false);
    simTime[0] += 0.02;
    stowTimeoutCmd.execute(); // 进 STOW_EXTENSION
    simTime[0] += 0.02;
    stowTimeoutCmd.execute(); // 进 STOW_ARM
    assertEquals(State.STOW_ARM, stowTimeoutCmd.getState());
    simTime[0] += AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC + 0.05;
    stowTimeoutCmd.execute();
    assertEquals(State.DONE, stowTimeoutCmd.getState());
    assertTrue(pivotIo.stopped);
  }

  @Test
  void distantTagLossAbortsApproachHandsBackManualDriveAndPreservesCloseFreeze() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    // 1) 远处（距目标约 1.44m，Tag 在 2.00m）锁定后立刻清空视觉：1s 内必须退出接近、交还手控、收臂且禁止吐球
    AtomicReference<Pose2d> simPose = new AtomicReference<>(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    AtomicReference<ChassisSpeeds> lastCmdSpeeds = new AtomicReference<>(new ChassisSpeeds());
    AtomicReference<TargetObservation> simObs =
        new AtomicReference<>(
            new TargetObservation(true, 7, 1.0, 2.00, new double[] {0.0, -0.3, 2.00, 0.0, 0.0, 0.0}));
    double[] simTime = {1.0};
    AtomicInteger manualCalls = new AtomicInteger(0);
    AtomicBoolean ejectCommanded = new AtomicBoolean(false);

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.RIGHT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            simPose::get,
            ChassisSpeeds::new,
            ts -> Optional.of(simPose.get()),
            simObs::get,
            () -> simTime[0],
            lastCmdSpeeds::set,
            () -> {},
            () -> {},
            manualCalls::incrementAndGet,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    assertEquals(State.APPROACHING, cmd.getState());
    assertEquals(1.44, cmd.getTargetPose().getX(), 1e-6);

    // 清空视觉，推进 1.0s
    simObs.set(TargetObservation.EMPTY);
    for (int i = 0; i < 50; i++) {
      simTime[0] += 0.02;
      cmd.execute();
      if (leftIo.lastVolts != 0.0 || rightIo.lastVolts != 0.0) {
        ejectCommanded.set(true);
      }
    }
    assertFalse(cmd.getState() == State.APPROACHING, "Distant tag loss must exit APPROACHING");
    assertFalse(cmd.getState() == State.EJECTING, "Distant tag loss must never eject");
    assertFalse(ejectCommanded.get(), "Rollers must never run after distant tag loss");
    assertTrue(cmd.isTagLostAborted(), "Tag-loss abort flag must be recorded");
    assertTrue(manualCalls.get() > 0, "Manual drive must be handed back on distant tag loss");
    assertTrue(
        cmd.getState() == State.STOW_EXTENSION
            || cmd.getState() == State.STOW_ARM
            || cmd.getState() == State.DONE);

    // 2) 进入 0.35m 近距离冻结区后丢 Tag：应继续完成最后一段接近并正常出料，保留近距冻结能力
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = CoralLevel.L2.pivotDegrees / 360.0;
    wristIo.positionRot = CoralLevel.L2.wristDegrees / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();
    simPose.set(new Pose2d(0.0, 0.0, Rotation2d.kZero));
    simTime[0] = 10.0;
    // Tag 在 0.76m -> 目标 x = 0.20m（距目标 0.20m <= 0.35m，处于近距冻结区）
    simObs.set(
        new TargetObservation(true, 7, 10.0, 0.76, new double[] {0.164, -0.3, 0.76, 0.0, 0.0, 0.0}));
    AutoScoreCoralCommand closeFreezeCmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            simPose::get,
            ChassisSpeeds::new,
            ts -> Optional.of(simPose.get()),
            simObs::get,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);
    closeFreezeCmd.initialize();
    assertEquals(State.APPROACHING, closeFreezeCmd.getState());
    simObs.set(TargetObservation.EMPTY); // 冻结区内丢 Tag
    simTime[0] += 0.02;
    closeFreezeCmd.execute();
    assertTrue(closeFreezeCmd.isExtendLatched());

    // 经过 0.8s 即使一直无视觉，在冻结区内仍可依靠里程计到达并吐球
    simTime[0] += 0.80;
    simPose.set(closeFreezeCmd.getTargetPose());
    extensionIo.positionRot = CoralLevel.L2.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    closeFreezeCmd.execute();
    assertEquals(State.APPROACHING, closeFreezeCmd.getState());
    simTime[0] += AlignToCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.02;
    closeFreezeCmd.execute();
    assertEquals(State.EJECTING, closeFreezeCmd.getState());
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

    // 启用仿真遥控使 CommandScheduler 真正执行命令，初始停在 STOW 位（0m, 60°, 30°），展开手动 L4 到半途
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
    // 推进到 Extension 明确伸出（> 0.35m）且 Pivot/Wrist 仍在追向 75°/90° 半途的瞬间
    for (int i = 0; i < 60 && extension.getMeters() < 0.35; i++) {
      scheduler.run();
    }
    assertFalse(extension.isSafeToPivot(), "Extension should be mid-extend before preemption");
    double pivotAtPreempt = pivot.getAngleDegrees();
    double wristAtPreempt = wrist.getAngleDegrees();
    assertTrue(pivotAtPreempt < CoralLevel.L4.pivotDegrees - 2.0);
    assertTrue(wristAtPreempt < CoralLevel.L4.wristDegrees - 5.0);

    // 用调度器直接抢占手动 L4 切入 AutoScoreCoralCommand(L2)
    double[] simTime = {5.0};
    TargetObservation obs =
        new TargetObservation(true, 7, 5.0, 0.80, new double[] {0.0, -0.3, 0.80, 0.0, 0.0, 0.0});
    AutoScoreCoralCommand autoL2 =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            ts -> Optional.of(Pose2d.kZero),
            () -> obs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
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

    // 缩臂期间 Pivot 和 Wrist 不得继续追旧 L4 目标（75° / 90°），也不得抢先转向 L2（45° / 60°）
    double maxPivotDuringRetract = pivotAtPreempt;
    double maxWristDuringRetract = wristAtPreempt;
    for (int i = 0; i < 60 && autoL2.getState() == State.RETRACT_BEFORE_APPROACH; i++) {
      simTime[0] += 0.02;
      scheduler.run();
      maxPivotDuringRetract = Math.max(maxPivotDuringRetract, pivot.getAngleDegrees());
      maxWristDuringRetract = Math.max(maxWristDuringRetract, wrist.getAngleDegrees());
    }
    assertTrue(
        maxPivotDuringRetract < CoralLevel.L4.pivotDegrees - 2.0,
        "Pivot kept chasing old L4 target during retract: " + maxPivotDuringRetract);
    assertTrue(
        maxWristDuringRetract < CoralLevel.L4.wristDegrees - 5.0,
        "Wrist kept chasing old L4 target during retract: " + maxWristDuringRetract);
    assertTrue(extension.isSafeToPivot(), "Extension should safely retract before approach");
    assertEquals(State.APPROACHING, autoL2.getState());
  }

  @Test
  void disconnectedExtensionBlocksPivotBothNormallyAndOnTimeout() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    // 模拟 Extension 断连且位置读数默认 0.0m
    extensionIo.connected = false;
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    assertFalse(extension.isSafeToPivot(), "Disconnected extension must never report safe to pivot");
    assertFalse(
        extension.isNearZeroForTimeoutPivot(),
        "Disconnected extension must never pass timeout near-zero pivot check");

    double[] simTime = {1.0};
    TargetObservation obs =
        new TargetObservation(true, 7, 1.0, 0.80, new double[] {0.0, -0.3, 0.80, 0.0, 0.0, 0.0});
    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            () -> Pose2d.kZero,
            ChassisSpeeds::new,
            ts -> Optional.of(Pose2d.kZero),
            () -> obs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    assertEquals(State.RETRACT_BEFORE_APPROACH, cmd.getState());
    simTime[0] += 0.02;
    cmd.execute();
    assertFalse(
        Math.abs(pivotIo.lastPositionSetpointRot - CoralLevel.L2.pivotDegrees / 360.0) < 1e-6,
        "Disconnected extension must not allow Pivot to target L2 45°");

    // 满超时后依然禁止转 Pivot，直接停 Extension 并退出
    simTime[0] += AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC + 0.1;
    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isExtensionRetractAborted());
    assertTrue(extensionIo.stopped);
    assertFalse(
        Math.abs(pivotIo.lastPositionSetpointRot - CoralLevel.L2.pivotDegrees / 360.0) < 1e-6);
  }

  @Test
  void pivotStallAfterExtendStopsAllThreeAxesSafely() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    Pose2d alignedPose = new Pose2d(0.0, 0.164, Rotation2d.kZero);
    double[] simTime = {1.0};
    TargetObservation obs =
        new TargetObservation(
            true,
            7,
            1.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.164, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            });

    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 45.0 / 360.0;
    wristIo.positionRot = 30.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            () -> alignedPose,
            ChassisSpeeds::new,
            ts -> Optional.of(alignedPose),
            () -> obs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            () -> {},
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    simTime[0] += 0.02;
    cmd.execute();
    assertTrue(cmd.isExtendLatched());
    assertEquals(
        CoralLevel.L2.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        extensionIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(CoralLevel.L2.wristDegrees / 360.0, wristIo.lastPositionSetpointRot, 1e-6);

    // 发出 L2 伸臂指令后触发 Pivot 堵转 -> 三轴必须全部退出旧闭环目标进入安全停机
    pivotIo.statorCurrentAmps = 60.0;
    pivotIo.velocityRotPerSec = 0.0;
    pivot.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    cmd.execute();

    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isPivotStallAborted());
    assertTrue(pivotIo.stopped, "Pivot must stop on stall abort");
    assertTrue(extensionIo.stopped, "Extension must cancel 0.25m setpoint and stop on stall abort");
    assertTrue(wristIo.stopped, "Wrist must cancel old closed-loop target and stop on stall abort");
  }

  @Test
  void stuckWristAfterDriveAlignedTimesOutHandsBackManualAndStowsWithoutEject() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    Pose2d alignedPose = new Pose2d(0.0, 0.164, Rotation2d.kZero);
    double[] simTime = {1.0};
    TargetObservation obs =
        new TargetObservation(
            true,
            7,
            1.0,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            new double[] {
              0.164, -0.3, AlignToCoralCommandConstants.FORWARD_OFFSET_METERS, 0.0, 0.0, 0.0
            });
    AtomicInteger manualCalls = new AtomicInteger(0);

    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = CoralLevel.L2.pivotDegrees / 360.0;
    wristIo.positionRot = 122.0 / 360.0; // Wrist 机械卡死在 122°
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    AutoScoreCoralCommand cmd =
        new AutoScoreCoralCommand(
            BranchSide.LEFT,
            () -> CoralLevel.L2,
            () -> true,
            () -> false,
            () -> alignedPose,
            ChassisSpeeds::new,
            ts -> Optional.of(alignedPose),
            () -> obs,
            () -> simTime[0],
            speeds -> {},
            () -> {},
            () -> {},
            manualCalls::incrementAndGet,
            AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
            AutoScoreCoralCommandConstants.AUTO_EJECT_DURATION_SEC,
            AutoScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC,
            AutoScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    simTime[0] += 0.02;
    cmd.execute(); // 启动去抖并触发伸臂锁存
    assertTrue(cmd.isExtendLatched());

    extensionIo.positionRot = CoralLevel.L2.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += AlignToCoralCommandConstants.AT_TARGET_DEBOUNCE_SECS + 0.02;
    cmd.execute(); // 底盘已锁轮

    // 持续按住扳机超过 0.8s 仍在 APPROACHING（fallback 拦截坏 Wrist），但满独立超时（<= 3s）必须退出锁轮收臂
    simTime[0] += AutoScoreCoralCommandConstants.ARM_SETTLE_FALLBACK_TIMEOUT_SEC + 0.1;
    cmd.execute();
    assertEquals(State.APPROACHING, cmd.getState());
    assertTrue(leftIo.stopped);

    boolean everEjected = false;
    for (int i = 0; i < 150 && cmd.getState() == State.APPROACHING; i++) {
      simTime[0] += 0.02;
      cmd.execute();
      if (cmd.getState() == State.EJECTING || leftIo.lastVolts != 0.0) {
        everEjected = true;
      }
    }
    assertFalse(everEjected, "Stuck wrist must never trigger eject");
    assertEquals(
        State.STOW_EXTENSION,
        cmd.getState(),
        "Stuck wrist after drive aligned must time out into safe stow");
    assertTrue(cmd.isArmReadyTimedOut(), "Arm-ready timeout flag must be recorded");
    assertEquals("WRIST_ERROR", cmd.getArmReadyTimeoutReason());
    assertTrue(manualCalls.get() > 0, "Manual drive must be restored on arm-ready timeout");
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
    double positionRot = 0.0;
    double velocityRotPerSec = 0.0;
    double statorCurrentAmps = 0.0;
    double lastPositionSetpointRot = Double.NaN;
    double lastVolts = 0.0;
    boolean stopped = false;
    int positionSetCalls = 0;

    @Override
    public void updateInputs(MotorIOInputs inputs) {
      inputs.connected = connected;
      inputs.positionRad = Units.rotationsToRadians(positionRot);
      inputs.velocityRadPerSec = Units.rotationsToRadians(velocityRotPerSec);
      inputs.statorCurrentAmps = statorCurrentAmps;
    }

    @Override
    public void setVoltage(double volts) {
      stopped = false;
      lastVolts = volts;
    }

    @Override
    public void setPositionRot(double positionRot) {
      stopped = false;
      positionSetCalls++;
      lastPositionSetpointRot = positionRot;
    }

    @Override
    public void stop() {
      stopped = true;
      lastVolts = 0.0;
    }

    @Override
    public double getPositionRot() {
      return positionRot;
    }
  }
}
