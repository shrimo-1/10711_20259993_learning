package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.commands.IntakeInCommand.IntakeInCommand;
import frc.robot.commands.IntakeInCommand.IntakeInCommandConstants;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommand;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommand.State;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants.CoralLevel;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOSim;
import frc.robot.lib.io.SensorIO;
import frc.robot.subsystems.canrange.CanRangeBackMiddle;
import frc.robot.subsystems.canrange.CanRangeConstants;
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
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class ScoreCoralCommandTest {
  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @AfterEach
  void cleanScheduler() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  @Test
  void hardwareIdsAndGearRatiosMatchReferenceRobot() {
    assertEquals(20, PivotConstants.PIVOT1_ID);
    assertEquals(21, PivotConstants.PIVOT2_ID);
    assertEquals(22, PivotConstants.PIVOT3_ID);
    assertEquals(120.83, PivotConstants.ROTOR_TO_MECHANISM_RATIO, 1e-9);
    assertEquals(2, PivotConstants.PIVOT_CONFIG.followers.size());
    assertEquals(330.0, PivotConstants.PIVOT_CONFIG.kP, 1e-9);
    assertEquals(78.0, PivotConstants.PIVOT_CONFIG.kD, 1e-9);
    assertEquals(11.0, PivotConstants.PIVOT_CONFIG.kG, 1e-9);

    assertEquals(23, ExtensionConstants.EXTENSION1_ID);
    assertEquals(24, ExtensionConstants.EXTENSION2_ID);
    assertEquals(25, ExtensionConstants.EXTENSION3_ID);
    assertEquals(
        (32.0 / 16.0) * (40.0 / 26.0) * (50.0 / 20.0) * (62.0 / 76.0),
        ExtensionConstants.ROTOR_TO_MECHANISM_RATIO,
        1e-9);
    assertEquals(
        1.0 / 2.0 / (Math.PI * 0.032549), ExtensionConstants.ROTATIONS_PER_METER, 1e-9);
    assertEquals(2, ExtensionConstants.EXTENSION_CONFIG.followers.size());
    assertEquals(9.0, ExtensionConstants.EXTENSION_CONFIG.kP, 1e-9);
    assertEquals(7.8, ExtensionConstants.EXTENSION_CONFIG.kG, 1e-9);

    assertEquals(51, WristConstants.WRIST_ID);
    assertEquals(
        (50.0 / 9.0) * (38.0 / 12.0) * (38.0 / 12.0),
        WristConstants.ROTOR_TO_MECHANISM_RATIO,
        1e-9);

    assertEquals(53, IntakeConstants.INTAKE_LEFT_ID);
    assertEquals(52, IntakeConstants.INTAKE_RIGHT_ID);
    assertEquals(54, IntakeConstants.INTAKE_HORIZONTAL_ID);
    // 开环滚轮关闭 50Hz 位置/速度状态帧，节省 roboRIO CAN 2.0 带宽
    assertEquals(0.0, IntakeConstants.INTAKE_LEFT_CONFIG.positionVelocityUpdateFreqHz, 1e-9);
    assertEquals(0.0, IntakeConstants.INTAKE_RIGHT_CONFIG.positionVelocityUpdateFreqHz, 1e-9);
    assertEquals(0.0, IntakeConstants.INTAKE_HORIZONTAL_CONFIG.positionVelocityUpdateFreqHz, 1e-9);

    assertEquals(61, CanRangeConstants.FRONT_MIDDLE_ID);
    assertEquals(60, CanRangeConstants.BACK_MIDDLE_ID);
    assertEquals(59, CanRangeConstants.RIGHT_ID);
    assertEquals(62, CanRangeConstants.LEFT_ID);
    assertEquals(2.5, ScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC, 1e-9);
    assertEquals(3.5, ScoreCoralCommandConstants.STOW_ARM_TIMEOUT_SEC, 1e-9);
  }

  @Test
  void tapModeHoldsAtReadyEjectsOnRbAndSafeStowsOnRbRelease() {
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

    AtomicBoolean retriggerPressed = new AtomicBoolean(true);
    AtomicBoolean ejectPressed = new AtomicBoolean(false);
    AtomicBoolean cancelPressed = new AtomicBoolean(false);

    ScoreCoralCommand cmd =
        new ScoreCoralCommand(
            CoralLevel.L4,
            retriggerPressed::get,
            ejectPressed::get,
            cancelPressed::get,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);

    // 模拟从正常待机位（Pivot = 60°）展开到 L4
    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    cmd.initialize();
    assertEquals(State.AIM, cmd.getState());

    // 松开档位键后仍停在 AIM 展开，滚轮停止
    retriggerPressed.set(false);
    cmd.execute();
    assertEquals(State.AIM, cmd.getState());
    assertTrue(leftIo.stopped);
    assertTrue(rightIo.stopped);

    // 到位进入 READY 并持续保持
    extensionIo.positionRot = CoralLevel.L4.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = CoralLevel.L4.pivotDegrees / 360.0;
    wristIo.positionRot = CoralLevel.L4.wristDegrees / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    cmd.execute();
    assertEquals(State.READY, cmd.getState());
    cmd.execute();
    assertEquals(State.READY, cmd.getState());
    assertFalse(cmd.isFinished());

    // 按住 RB -> 当帧立刻进入 EJECT 并正向吐球
    ejectPressed.set(true);
    cmd.execute();
    assertEquals(State.EJECT, cmd.getState());
    assertEquals(IntakeConstants.EJECT_FORWARD_VOLTS, leftIo.lastVolts, 1e-6);
    assertEquals(IntakeConstants.EJECT_FORWARD_VOLTS, rightIo.lastVolts, 1e-6);

    // 松开 RB -> 当帧立刻停滚轮并切 STOW_EXTENSION（此时仍在 0.95m，锁存当前 L4 姿态 75°/90°，不提前转往 STOW）
    ejectPressed.set(false);
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());
    assertTrue(leftIo.stopped);
    assertTrue(rightIo.stopped);
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.wristDegrees / 360.0, wristIo.lastPositionSetpointRot, 1e-6);

    // 缩回安全阈值 -> 进入 STOW_ARM，全部回到 STOW -> DONE
    extensionIo.positionRot = 0.04 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    cmd.execute();
    assertEquals(State.STOW_ARM, cmd.getState());

    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    cmd.execute();
    assertEquals(State.DONE, cmd.getState());
    assertTrue(cmd.isFinished());
  }

  @Test
  void tapModeAllowsEjectDuringAimAndSupportsCancelToStow() {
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

    AtomicBoolean ejectPressed = new AtomicBoolean(false);
    AtomicBoolean cancelPressed = new AtomicBoolean(false);

    ScoreCoralCommand cmd =
        new ScoreCoralCommand(
            CoralLevel.L3,
            () -> false,
            ejectPressed::get,
            cancelPressed::get,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);

    // 模拟从正常待机位（Pivot = 60°）展开到 L3
    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    cmd.initialize();
    ejectPressed.set(true);
    cmd.execute();
    assertEquals(State.EJECT, cmd.getState());
    assertEquals(IntakeConstants.EJECT_FORWARD_VOLTS, leftIo.lastVolts, 1e-6);

    cancelPressed.set(true);
    cmd.execute();
    assertEquals(State.STOW_EXTENSION, cmd.getState());
    assertTrue(leftIo.stopped);
    assertTrue(rightIo.stopped);
  }

  @Test
  void stowArmTimeoutPreventsLockupAndAllowsRetriggerOrIntake() {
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

    AtomicBoolean retriggerPressed = new AtomicBoolean(false);
    AtomicBoolean cancelPressed = new AtomicBoolean(false);

    // 1) 验证 STOW 途中再次点按同键立即重新展开回 AIM
    ScoreCoralCommand retriggerCmd =
        new ScoreCoralCommand(
            CoralLevel.L4,
            retriggerPressed::get,
            () -> false,
            cancelPressed::get,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);

    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 40.0 / 360.0; // 故意留一个未到 STOW 60° 的误差
    wristIo.positionRot = 30.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    retriggerCmd.initialize();
    cancelPressed.set(true);
    retriggerCmd.execute();
    assertEquals(State.STOW_EXTENSION, retriggerCmd.getState());

    cancelPressed.set(false);
    retriggerCmd.execute();
    assertEquals(State.STOW_ARM, retriggerCmd.getState());
    // STOW_ARM 阶段（伸缩臂已缩回）应允许 LB 介入吸球
    assertTrue(RobotContainer.isIntakeAllowed(retriggerCmd, true));

    // 在 STOW_ARM 途中再次点按同一档位键 -> 上升沿触发重新展开回 AIM
    retriggerPressed.set(true);
    retriggerCmd.execute();
    assertEquals(State.AIM, retriggerCmd.getState());

    // 2) 验证 STOW_ARM 超时兜底（stowArmTimeoutSec = 0.0）：即使存在稳态误差也不会永久卡死
    ScoreCoralCommand timeoutCmd =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            cancelPressed::get,
            false,
            0.4,
            0.0,
            extension,
            pivot,
            wrist,
            left,
            right);
    timeoutCmd.initialize();
    cancelPressed.set(true);
    timeoutCmd.execute();
    assertEquals(State.STOW_EXTENSION, timeoutCmd.getState());
    cancelPressed.set(false);
    timeoutCmd.execute();
    assertEquals(State.STOW_ARM, timeoutCmd.getState());
    timeoutCmd.execute();
    assertEquals(State.DONE, timeoutCmd.getState());
    assertTrue(timeoutCmd.isFinished());

    // 3) 验证 STOW_EXTENSION 超时兜底（stowExtensionTimeoutSec = 0.0）：零点微偏停在 0.15m 也能退入 STOW_ARM
    extensionIo.positionRot = 0.15 * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = 60.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    ScoreCoralCommand extTimeoutCmd =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            cancelPressed::get,
            false,
            0.4,
            0.0,
            0.0,
            extension,
            pivot,
            wrist,
            left,
            right);
    extTimeoutCmd.initialize();
    cancelPressed.set(true);
    extTimeoutCmd.execute();
    assertEquals(State.STOW_EXTENSION, extTimeoutCmd.getState());
    cancelPressed.set(false);
    extTimeoutCmd.execute();
    assertEquals(State.STOW_ARM, extTimeoutCmd.getState());
    extTimeoutCmd.execute();
    assertEquals(State.DONE, extTimeoutCmd.getState());

    // 4) 验证低位（Pivot < 20°）取消进入 STOW_ARM 时不会抢先发 Wrist 30° 顶地
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 5.0 / 360.0;
    wristIo.positionRot = IntakeInCommandConstants.INTAKE_WRIST_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    ScoreCoralCommand lowCancelCmd =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            cancelPressed::get,
            false,
            0.4,
            2.5,
            2.8,
            extension,
            pivot,
            wrist,
            left,
            right);
    lowCancelCmd.initialize();
    assertEquals(State.PIVOT_BEFORE_EXTEND, lowCancelCmd.getState());

    cancelPressed.set(true);
    lowCancelCmd.execute();
    assertEquals(State.STOW_EXTENSION, lowCancelCmd.getState());
    cancelPressed.set(false);
    lowCancelCmd.execute();
    assertEquals(State.STOW_ARM, lowCancelCmd.getState());
    assertEquals(ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(
        IntakeInCommandConstants.INTAKE_WRIST_DEGREES / 360.0,
        wristIo.lastPositionSetpointRot,
        1e-6);

    // Pivot 抬过 20° 后才下发 STOW_WRIST_DEGREES
    pivotIo.positionRot = 25.0 / 360.0;
    pivot.periodic();
    lowCancelCmd.execute();
    assertEquals(
        ScoreCoralCommandConstants.STOW_WRIST_DEGREES / 360.0,
        wristIo.lastPositionSetpointRot,
        1e-6);
  }

  @Test
  void switchingFromL2BackToL4PivotsToFrontBeforeExtending() {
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

    // 模拟当前停在 L2_BACK（后仰 135°、伸缩臂缩回）
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = CoralLevel.L2_BACK.pivotDegrees / 360.0;
    wristIo.positionRot = CoralLevel.L2_BACK.wristDegrees / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();

    ScoreCoralCommand l4FromBack =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            () -> false,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);

    l4FromBack.initialize();
    assertEquals(State.PIVOT_BEFORE_EXTEND, l4FromBack.getState());

    // Pivot 仍在 135°：Extension 必须保持 0m 缩回，同时 Pivot/Wrist 向 L4 角度转动
    l4FromBack.execute();
    assertEquals(State.PIVOT_BEFORE_EXTEND, l4FromBack.getState());
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);

    // Pivot 转回 90°（<= 95° 安全前侧）-> 切入 AIM，下一周期开始伸出 Extension 到 0.95m
    pivotIo.positionRot = 90.0 / 360.0;
    pivot.periodic();
    l4FromBack.execute();
    assertEquals(State.AIM, l4FromBack.getState());

    l4FromBack.execute();
    assertEquals(
        CoralLevel.L4.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        extensionIo.lastPositionSetpointRot,
        1e-6);

    // 反向场景：从低位吸球姿态（Pivot = 3° < 25°）直接切 L4，须先抬臂离地再动 Wrist 与伸臂
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = IntakeInCommandConstants.INTAKE_PIVOT_DEGREES / 360.0;
    extension.periodic();
    pivot.periodic();
    wristIo.positionSetCalls = 0;

    ScoreCoralCommand l4FromGround =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            () -> false,
            false,
            0.4,
            2.8,
            extension,
            pivot,
            wrist,
            left,
            right);
    l4FromGround.initialize();
    assertEquals(State.PIVOT_BEFORE_EXTEND, l4FromGround.getState());

    l4FromGround.execute();
    assertEquals(State.PIVOT_BEFORE_EXTEND, l4FromGround.getState());
    assertTrue(extensionIo.stopped); // 低位（Pivot = 0° < 15°）走 holdRetracted Brake 锁刹防顶出
    assertEquals(0, wristIo.positionSetCalls);

    // 抬过 20° 先允许动 Wrist 且恢复闭环锁零，但未到 25° 仍不伸 Extension
    pivotIo.positionRot = 22.0 / 360.0;
    pivot.periodic();
    l4FromGround.execute();
    assertEquals(State.PIVOT_BEFORE_EXTEND, l4FromGround.getState());
    assertFalse(extensionIo.stopped);
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(CoralLevel.L4.wristDegrees / 360.0, wristIo.lastPositionSetpointRot, 1e-6);

    // 抬过 25° 进入安全区间 -> 切入 AIM，下一周期开始伸出 Extension
    pivotIo.positionRot = 30.0 / 360.0;
    pivot.periodic();
    l4FromGround.execute();
    assertEquals(State.AIM, l4FromGround.getState());
    l4FromGround.execute();
    assertEquals(
        CoralLevel.L4.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER,
        extensionIo.lastPositionSetpointRot,
        1e-6);
  }

  @Test
  void l2BackRetractsExtensionBeforePivotAndEjectsInReverse() {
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

    extensionIo.positionRot = 0.95 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();

    AtomicBoolean ejectPressed = new AtomicBoolean(false);

    ScoreCoralCommand cmd =
        new ScoreCoralCommand(
            CoralLevel.L2_BACK,
            () -> false,
            ejectPressed::get,
            () -> false,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);

    cmd.initialize();
    assertEquals(State.RETRACT_FOR_PIVOT, cmd.getState());

    cmd.execute();
    assertEquals(State.RETRACT_FOR_PIVOT, cmd.getState());
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(0, pivotIo.positionSetCalls);
    assertEquals(0, wristIo.positionSetCalls);

    extensionIo.positionRot = 0.02 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    cmd.execute();
    assertEquals(State.AIM, cmd.getState());

    ejectPressed.set(true);
    cmd.execute();
    assertEquals(State.EJECT, cmd.getState());
    assertEquals(IntakeConstants.EJECT_REVERSE_VOLTS, leftIo.lastVolts, 1e-6);
    assertEquals(IntakeConstants.EJECT_REVERSE_VOLTS, rightIo.lastVolts, 1e-6);
  }

  @Test
  void simAutoModeCompletesAllLevelsEndToEndWithoutSequenceGroup() {
    Extension extension = new Extension(new MotorIOSim(ExtensionConstants.EXTENSION_SIM_CONFIG));
    Pivot pivot = new Pivot(new MotorIOSim(PivotConstants.PIVOT_SIM_CONFIG));
    Wrist wrist = new Wrist(new MotorIOSim(WristConstants.WRIST_SIM_CONFIG));
    IntakeLeft left = new IntakeLeft(new MotorIOSim(IntakeConstants.INTAKE_SIM_CONFIG));
    IntakeRight right = new IntakeRight(new MotorIOSim(IntakeConstants.INTAKE_SIM_CONFIG));

    for (CoralLevel level : CoralLevel.values()) {
      ScoreCoralCommand cmd =
          new ScoreCoralCommand(
              level,
              () -> false,
              () -> true,
              () -> false,
              true,
              0.0,
              1.5,
              extension,
              pivot,
              wrist,
              left,
              right);
      cmd.initialize();
      for (int i = 0; i < 600 && !cmd.isFinished(); i++) {
        extension.periodic();
        pivot.periodic();
        wrist.periodic();
        left.periodic();
        right.periodic();
        cmd.execute();
      }
      cmd.end(!cmd.isFinished());

      assertTrue(cmd.isFinished(), "Auto ScoreCoralCommand for " + level + " should finish");
      assertEquals(State.DONE, cmd.getState());
      assertTrue(extension.atMeters(ScoreCoralCommandConstants.STOW_EXTENSION_METERS));
      assertTrue(pivot.atAngle(ScoreCoralCommandConstants.STOW_PIVOT_DEGREES));
      assertTrue(wrist.atAngle(ScoreCoralCommandConstants.STOW_WRIST_DEGREES));
    }
  }

  @Test
  void intakeInCommandLatchesHoldingStateAgainstSensorDrop() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO horizontalIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();
    FakeSensorIO sensorIo = new FakeSensorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeHorizontal horizontal = new IntakeHorizontal(horizontalIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    CanRangeBackMiddle sensor = new CanRangeBackMiddle(sensorIo);

    AtomicBoolean intakeHeld = new AtomicBoolean(true);
    IntakeInCommand intakeCmd =
        new IntakeInCommand(
            intakeHeld::get,
            IntakeInCommandConstants.RETRACT_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            horizontal,
            left,
            right,
            sensor);

    sensorIo.triggered = false;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();
    sensor.periodic();
    intakeCmd.initialize();
    assertEquals(IntakeInCommand.State.INTAKING, intakeCmd.getState());

    intakeCmd.execute();
    assertTrue(extensionIo.stopped); // 缩到底（<= 0m）时 Brake 锁刹，避免持续吃 65A 堵转电流
    assertEquals(
        IntakeInCommandConstants.INTAKE_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(IntakeConstants.INTAKE_HORIZONTAL_VOLTS, horizontalIo.lastVolts, 1e-6);

    // 未吸到球且 Pivot 仍在 0° 时松开 LB -> 进 RETRACTING，先抬主臂，不抢先回翻 Wrist
    intakeHeld.set(false);
    wristIo.positionSetCalls = 0;
    intakeCmd.execute();
    assertEquals(IntakeInCommand.State.RETRACTING, intakeCmd.getState());
    assertTrue(horizontalIo.stopped);
    assertEquals(
        IntakeInCommandConstants.END_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(0, wristIo.positionSetCalls);

    // 收回途中再次按住 LB -> 无缝切回 INTAKING
    intakeHeld.set(true);
    intakeCmd.execute();
    assertEquals(IntakeInCommand.State.INTAKING, intakeCmd.getState());

    sensorIo.triggered = true;
    sensor.periodic();
    wristIo.positionSetCalls = 0;
    intakeCmd.execute();
    assertEquals(IntakeInCommand.State.HOLDING, intakeCmd.getState());
    assertTrue(horizontalIo.stopped);
    assertTrue(leftIo.stopped);
    assertTrue(rightIo.stopped);
    assertEquals(
        IntakeInCommandConstants.HOLD_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);
    // Pivot 仍在 0°（未离地 < 20°），暂不急收 Wrist 避免带着 Coral 顶地面/Bumper
    assertEquals(0, wristIo.positionSetCalls);

    // Pivot 抬过 20° 离地后再收 Wrist 到 30°
    pivotIo.positionRot = 25.0 / 360.0;
    pivot.periodic();
    sensorIo.triggered = false;
    sensor.periodic();
    intakeCmd.execute();
    assertEquals(IntakeInCommand.State.HOLDING, intakeCmd.getState());
    assertFalse(horizontalIo.lastVolts > 0.0);
    assertEquals(
        IntakeInCommandConstants.HOLD_WRIST_DEGREES / 360.0,
        wristIo.lastPositionSetpointRot,
        1e-6);

    // 松开 LB -> RETRACTING 到位 60°/30° 后自动 DONE 结束
    intakeHeld.set(false);
    intakeCmd.execute();
    assertEquals(IntakeInCommand.State.RETRACTING, intakeCmd.getState());
    assertEquals(
        IntakeInCommandConstants.END_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(
        IntakeInCommandConstants.END_WRIST_DEGREES / 360.0,
        wristIo.lastPositionSetpointRot,
        1e-6);

    pivotIo.positionRot = IntakeInCommandConstants.END_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = IntakeInCommandConstants.END_WRIST_DEGREES / 360.0;
    pivot.periodic();
    wrist.periodic();
    intakeCmd.execute();
    assertEquals(IntakeInCommand.State.DONE, intakeCmd.getState());
    assertTrue(intakeCmd.isFinished());

    // 自动模式（liftArmOnInterrupt = true）超时中断：低位仅抬 Pivot 不抢动 Wrist；离地后抬 Pivot + 收 Wrist
    pivotIo.positionRot = 0.0;
    pivot.periodic();
    pivotIo.positionSetCalls = 0;
    wristIo.positionSetCalls = 0;
    IntakeInCommand autoIntake =
        new IntakeInCommand(
            () -> true,
            IntakeInCommandConstants.RETRACT_TIMEOUT_SEC,
            true,
            extension,
            pivot,
            wrist,
            horizontal,
            left,
            right,
            sensor);
    autoIntake.initialize();
    autoIntake.end(true);
    assertEquals(
        IntakeInCommandConstants.END_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);
    assertEquals(0, wristIo.positionSetCalls);

    pivotIo.positionRot = 30.0 / 360.0;
    pivot.periodic();
    autoIntake.end(true);
    assertEquals(
        IntakeInCommandConstants.END_WRIST_DEGREES / 360.0,
        wristIo.lastPositionSetpointRot,
        1e-6);

    // 手控模式（liftArmOnInterrupt = false）被其他命令抢占时不覆写 Pivot/Wrist 目标
    pivotIo.positionSetCalls = 0;
    wristIo.positionSetCalls = 0;
    intakeCmd.end(true);
    assertEquals(0, pivotIo.positionSetCalls);
    assertEquals(0, wristIo.positionSetCalls);
  }

  @Test
  void intakeOnlyAllowedInIdleOrL2BackAndRetractsIfExtended() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO horizontalIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();
    FakeSensorIO sensorIo = new FakeSensorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeHorizontal horizontal = new IntakeHorizontal(horizontalIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    CanRangeBackMiddle sensor = new CanRangeBackMiddle(sensorIo);

    ScoreCoralCommand l2 =
        new ScoreCoralCommand(
            CoralLevel.L2,
            () -> false,
            () -> false,
            () -> false,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);
    ScoreCoralCommand l3 =
        new ScoreCoralCommand(
            CoralLevel.L3,
            () -> false,
            () -> false,
            () -> false,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);
    ScoreCoralCommand l4 =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            () -> false,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);
    ScoreCoralCommand l2Back =
        new ScoreCoralCommand(
            CoralLevel.L2_BACK,
            () -> false,
            () -> false,
            () -> false,
            false,
            0.4,
            1.5,
            extension,
            pivot,
            wrist,
            left,
            right);
    IntakeInCommand intakeCmd =
        new IntakeInCommand(
            () -> true,
            IntakeInCommandConstants.RETRACT_TIMEOUT_SEC,
            extension,
            pivot,
            wrist,
            horizontal,
            left,
            right,
            sensor);

    assertTrue(RobotContainer.isIntakeAllowed(null, true));
    assertTrue(RobotContainer.isIntakeAllowed(intakeCmd, true));
    assertTrue(RobotContainer.isIntakeAllowed(l2Back, true));

    assertFalse(RobotContainer.isIntakeAllowed(l2, true));
    assertFalse(RobotContainer.isIntakeAllowed(l3, true));
    assertFalse(RobotContainer.isIntakeAllowed(l4, true));
    assertFalse(RobotContainer.isIntakeAllowed(l2Back, false));
    assertFalse(RobotContainer.isIntakeAllowed(null, false));

    extensionIo.positionRot = 0.5 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    intakeCmd.initialize();
    assertEquals(IntakeInCommand.State.RETRACT_FOR_INTAKE, intakeCmd.getState());
    intakeCmd.execute();
    assertEquals(0.0, extensionIo.lastPositionSetpointRot, 1e-6);
    assertEquals(0, pivotIo.positionSetCalls);
    assertEquals(0, wristIo.positionSetCalls);

    extensionIo.positionRot = 0.02 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    intakeCmd.execute();
    assertEquals(IntakeInCommand.State.INTAKING, intakeCmd.getState());
  }

  @Test
  void intakeInRetractForIntakeReleaseNeverPivotsExtendedAndAbortsOnRealJam() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO horizontalIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();
    FakeSensorIO sensorIo = new FakeSensorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeHorizontal horizontal = new IntakeHorizontal(horizontalIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    CanRangeBackMiddle sensor = new CanRangeBackMiddle(sensorIo);

    double[] simTime = {1.0};
    AtomicBoolean held = new AtomicBoolean(true);

    // 1) 伸臂态（0.60m）启动吸球进入 RETRACT_FOR_INTAKE 后立刻松手 -> 必须先缩回并保持当前角，绝不带长臂转往 END 60°
    extensionIo.positionRot = 0.60 * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = 45.0 / 360.0;
    wristIo.positionRot = 60.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();
    IntakeInCommand cmd =
        new IntakeInCommand(
            held::get,
            () -> simTime[0],
            IntakeInCommandConstants.RETRACT_TIMEOUT_SEC,
            false,
            extension,
            pivot,
            wrist,
            horizontal,
            left,
            right,
            sensor);
    cmd.initialize();
    assertEquals(IntakeInCommand.State.RETRACT_FOR_INTAKE, cmd.getState());

    held.set(false);
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(IntakeInCommand.State.RETRACT_FOR_INTAKE, cmd.getState());
    assertEquals(45.0 / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
    assertEquals(60.0 / 360.0, wristIo.lastPositionSetpointRot, 1e-6);

    // 缩回至安全阈值以内后，才切入 RETRACTING 抬起 Pivot 到 END 60°
    extensionIo.positionRot = 0.08 * ExtensionConstants.ROTATIONS_PER_METER;
    extension.periodic();
    simTime[0] += 0.02;
    cmd.execute();
    assertEquals(IntakeInCommand.State.RETRACTING, cmd.getState());
    assertEquals(
        IntakeInCommandConstants.END_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);

    // 2) 伸缩臂卡死在 0.80m 超时 -> 停止伸缩臂报故障直接 DONE，保持当前 45° 绝不翻向 END 60°
    extensionIo.positionRot = 0.80 * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = 45.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    held.set(false);
    simTime[0] = 10.0;
    IntakeInCommand jammed =
        new IntakeInCommand(
            held::get,
            () -> simTime[0],
            IntakeInCommandConstants.RETRACT_TIMEOUT_SEC,
            false,
            extension,
            pivot,
            wrist,
            horizontal,
            left,
            right,
            sensor);
    jammed.initialize();
    simTime[0] += ScoreCoralCommandConstants.STOW_EXTENSION_TIMEOUT_SEC + 0.1;
    jammed.execute();
    assertEquals(IntakeInCommand.State.DONE, jammed.getState());
    assertTrue(jammed.isExtensionRetractAborted());
    assertTrue(extensionIo.stopped);
    assertEquals(45.0 / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);
  }

  @Test
  void scoreCoralGuardsLowPivotL2BackStallTimeoutsEjectEdgeAndWristDroopAutoMode() {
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
    double[] simTime = {1.0};

    // 1) 从贴地低位（Pivot = 5°）按 L2_BACK（extensionMeters = 0.0）进入 AIM -> 低位必须 Brake 防顶出
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 5.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    ScoreCoralCommand lowL2Back =
        new ScoreCoralCommand(
            CoralLevel.L2_BACK,
            () -> false,
            () -> false,
            () -> false,
            () -> simTime[0],
            false,
            0.35,
            2.5,
            2.8,
            extension,
            pivot,
            wrist,
            left,
            right);
    lowL2Back.initialize();
    assertEquals(State.AIM, lowL2Back.getState());
    lowL2Back.execute();
    assertTrue(extensionIo.stopped);

    // 2) Pivot 堵转 0.6s -> ScoreCoralCommand 在 PIVOT_BEFORE_EXTEND 立即停 Pivot 并 DONE
    pivotIo.statorCurrentAmps = 60.0;
    pivotIo.velocityRotPerSec = 0.0;
    pivot.periodic();
    ScoreCoralCommand stallScore =
        new ScoreCoralCommand(
            CoralLevel.L3,
            () -> false,
            () -> false,
            () -> false,
            () -> simTime[0],
            false,
            0.35,
            2.5,
            2.8,
            extension,
            pivot,
            wrist,
            left,
            right);
    stallScore.initialize();
    assertEquals(State.PIVOT_BEFORE_EXTEND, stallScore.getState());
    simTime[0] += 0.02;
    stallScore.execute();
    simTime[0] += PivotConstants.STALL_DURATION_SEC + 0.02;
    stallScore.execute();
    assertEquals(State.DONE, stallScore.getState());
    assertTrue(stallScore.isPivotStallAborted());
    assertTrue(pivotIo.stopped);

    // 3) STOW_EXTENSION 真实伸出 0.80m 超时 -> 停止伸缩臂直接 DONE，绝不带长臂切向 STOW 60°
    pivotIo.statorCurrentAmps = 0.0;
    pivotIo.positionRot = CoralLevel.L4.pivotDegrees / 360.0;
    extensionIo.positionRot = 0.80 * ExtensionConstants.ROTATIONS_PER_METER;
    pivot.periodic();
    extension.periodic();
    AtomicBoolean cancel = new AtomicBoolean(false);
    ScoreCoralCommand extJam =
        new ScoreCoralCommand(
            CoralLevel.L4,
            () -> false,
            () -> false,
            cancel::get,
            () -> simTime[0],
            false,
            0.35,
            2.5,
            2.8,
            extension,
            pivot,
            wrist,
            left,
            right);
    extJam.initialize();
    cancel.set(true);
    simTime[0] += 0.02;
    extJam.execute();
    assertEquals(State.STOW_EXTENSION, extJam.getState());
    cancel.set(false);
    simTime[0] += 2.6;
    extJam.execute();
    assertEquals(State.DONE, extJam.getState());
    assertTrue(extJam.isExtensionRetractAborted());
    assertTrue(extensionIo.stopped);
    assertEquals(CoralLevel.L4.pivotDegrees / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);

    // 4) 自动模式在 Wrist 稳态下垂 13° 时仍可顺利 AIM -> READY -> EJECT，且 EJECT 超时当帧不多发吐球脉冲，
    // 收回态 Wrist 下垂到 15° 也能直接到位退出
    extensionIo.positionRot = CoralLevel.L2.extensionMeters * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = CoralLevel.L2.pivotDegrees / 360.0;
    wristIo.positionRot = (CoralLevel.L2.wristDegrees - 13.0) / 360.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();
    simTime[0] = 20.0;
    ScoreCoralCommand autoDroop =
        new ScoreCoralCommand(
            CoralLevel.L2,
            () -> false,
            () -> true,
            () -> false,
            () -> simTime[0],
            true,
            0.35,
            2.5,
            2.8,
            extension,
            pivot,
            wrist,
            left,
            right);
    autoDroop.initialize();
    autoDroop.execute();
    assertEquals(State.READY, autoDroop.getState());
    simTime[0] += 0.02;
    autoDroop.execute();
    assertEquals(State.EJECT, autoDroop.getState());
    int callsAtEnterEject = leftIo.voltageSetCalls;
    simTime[0] += 0.36;
    autoDroop.execute(); // 超时当帧直接停滚轮进 STOW_EXTENSION，不得再多发一次吐球电压
    assertEquals(State.STOW_EXTENSION, autoDroop.getState());
    assertTrue(leftIo.stopped);
    assertEquals(callsAtEnterEject, leftIo.voltageSetCalls);

    extensionIo.positionRot = 0.0;
    extension.periodic();
    simTime[0] += 0.02;
    autoDroop.execute();
    assertEquals(State.STOW_ARM, autoDroop.getState());

    pivotIo.positionRot = ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0;
    wristIo.positionRot = 15.0 / 360.0; // 模拟实车 Wrist 重力下垂 15°
    pivot.periodic();
    wrist.periodic();
    simTime[0] += 0.02;
    autoDroop.execute();
    assertEquals(State.DONE, autoDroop.getState());

    // 5) 前置阶段超时与 STOW_ARM 未到位超时保护：绝不强切 AIM 跳过安全联锁，且超时停掉对应电机
    extensionIo.positionRot = 0.80 * ExtensionConstants.ROTATIONS_PER_METER;
    pivotIo.positionRot = 60.0 / 360.0;
    extension.periodic();
    pivot.periodic();
    simTime[0] = 30.0;
    ScoreCoralCommand retractForPivotTimeout =
        new ScoreCoralCommand(
            CoralLevel.L2_BACK,
            () -> false,
            () -> false,
            () -> false,
            () -> simTime[0],
            false,
            0.35,
            2.5,
            2.8,
            extension,
            pivot,
            wrist,
            left,
            right);
    retractForPivotTimeout.initialize();
    assertEquals(State.RETRACT_FOR_PIVOT, retractForPivotTimeout.getState());
    simTime[0] += ScoreCoralCommandConstants.RETRACT_FOR_PIVOT_TIMEOUT_SEC + 0.1;
    retractForPivotTimeout.execute();
    assertEquals(State.DONE, retractForPivotTimeout.getState());
    assertTrue(extensionIo.stopped);

    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 10.0 / 360.0;
    pivotIo.velocityRotPerSec = 0.05;
    pivotIo.statorCurrentAmps = 18.0;
    extension.periodic();
    pivot.periodic();
    simTime[0] = 40.0;
    ScoreCoralCommand pivotBeforeExtendTimeout =
        new ScoreCoralCommand(
            CoralLevel.L3,
            () -> false,
            () -> false,
            () -> false,
            () -> simTime[0],
            false,
            0.35,
            2.5,
            3.5,
            extension,
            pivot,
            wrist,
            left,
            right);
    pivotBeforeExtendTimeout.initialize();
    assertEquals(State.PIVOT_BEFORE_EXTEND, pivotBeforeExtendTimeout.getState());
    simTime[0] += ScoreCoralCommandConstants.PIVOT_BEFORE_EXTEND_TIMEOUT_SEC + 0.1;
    pivotBeforeExtendTimeout.execute();
    assertEquals(State.DONE, pivotBeforeExtendTimeout.getState());
    // 非堵转超时锁在当前角维持闭环不泄力，不再强追目标角
    assertFalse(pivotIo.stopped);
    assertEquals(10.0 / 360.0, pivotIo.lastPositionSetpointRot, 1e-6);

    // 非堵转 STOW_ARM 超时必须维持 60° 闭环重力前馈，绝不半空断力砸地
    pivotIo.positionRot = 35.0 / 360.0;
    pivotIo.velocityRotPerSec = 0.08;
    pivotIo.statorCurrentAmps = 16.0;
    pivotIo.stopped = false;
    pivot.periodic();
    simTime[0] = 50.0;
    ScoreCoralCommand stowArmTimeout =
        new ScoreCoralCommand(
            CoralLevel.L2,
            () -> false,
            () -> false,
            cancel::get,
            () -> simTime[0],
            false,
            0.35,
            2.5,
            1.0,
            extension,
            pivot,
            wrist,
            left,
            right);
    stowArmTimeout.initialize();
    cancel.set(true);
    simTime[0] += 0.02;
    stowArmTimeout.execute();
    cancel.set(false);
    simTime[0] += 0.02;
    stowArmTimeout.execute();
    assertEquals(State.STOW_ARM, stowArmTimeout.getState());
    simTime[0] += 1.05;
    stowArmTimeout.execute();
    assertEquals(State.DONE, stowArmTimeout.getState());
    assertFalse(pivotIo.stopped);
    assertEquals(
        ScoreCoralCommandConstants.STOW_PIVOT_DEGREES / 360.0,
        pivotIo.lastPositionSetpointRot,
        1e-6);

    // 堵转态触发 STOW_ARM 超时（即时电流已顶满且速度归零）则立即停机保护电机
    pivotIo.positionRot = 12.0 / 360.0;
    pivotIo.velocityRotPerSec = 0.0;
    pivotIo.statorCurrentAmps = PivotConstants.STALL_CURRENT_THRESHOLD_AMPS + 10.0;
    pivot.periodic();
    simTime[0] = 60.0;
    ScoreCoralCommand stalledStowTimeout =
        new ScoreCoralCommand(
            CoralLevel.L2,
            () -> false,
            () -> false,
            cancel::get,
            () -> simTime[0],
            false,
            0.35,
            2.5,
            0.3,
            extension,
            pivot,
            wrist,
            left,
            right);
    stalledStowTimeout.initialize();
    cancel.set(true);
    simTime[0] += 0.02;
    stalledStowTimeout.execute();
    cancel.set(false);
    simTime[0] += 0.02;
    stalledStowTimeout.execute();
    assertEquals(State.STOW_ARM, stalledStowTimeout.getState());
    simTime[0] += 0.35;
    stalledStowTimeout.execute();
    assertEquals(State.DONE, stalledStowTimeout.getState());
    assertTrue(pivotIo.stopped);
  }

  @Test
  void intakeInIntakingPhaseTripsPivotStallProtectionAfterContinuousStall() {
    FakeMotorIO extensionIo = new FakeMotorIO();
    FakeMotorIO pivotIo = new FakeMotorIO();
    FakeMotorIO wristIo = new FakeMotorIO();
    FakeMotorIO horizontalIo = new FakeMotorIO();
    FakeMotorIO leftIo = new FakeMotorIO();
    FakeMotorIO rightIo = new FakeMotorIO();
    FakeSensorIO sensorIo = new FakeSensorIO();

    Extension extension = new Extension(extensionIo);
    Pivot pivot = new Pivot(pivotIo);
    Wrist wrist = new Wrist(wristIo);
    IntakeHorizontal horizontal = new IntakeHorizontal(horizontalIo);
    IntakeLeft left = new IntakeLeft(leftIo);
    IntakeRight right = new IntakeRight(rightIo);
    CanRangeBackMiddle sensor = new CanRangeBackMiddle(sensorIo);

    double[] simTime = {10.0};
    extensionIo.positionRot = 0.0;
    pivotIo.positionRot = 2.0 / 360.0;
    pivotIo.statorCurrentAmps = PivotConstants.STALL_CURRENT_THRESHOLD_AMPS + 15.0;
    pivotIo.velocityRotPerSec = 0.0;
    extension.periodic();
    pivot.periodic();
    wrist.periodic();
    sensor.periodic();

    IntakeInCommand cmd =
        new IntakeInCommand(
            () -> true,
            () -> simTime[0],
            IntakeInCommandConstants.RETRACT_TIMEOUT_SEC,
            false,
            extension,
            pivot,
            wrist,
            horizontal,
            left,
            right,
            sensor);
    cmd.initialize();
    assertEquals(IntakeInCommand.State.INTAKING, cmd.getState());

    // 持续按住 LB 在 INTAKING 阶段连续堵转满 0.6s：计时器不得被每拍清零，须立刻停机保护
    for (int i = 0; i < 40 && !cmd.isFinished(); i++) {
      simTime[0] += 0.02;
      cmd.execute();
    }
    assertEquals(IntakeInCommand.State.DONE, cmd.getState());
    assertTrue(cmd.isPivotStallAborted());
    assertTrue(pivotIo.stopped);
    assertTrue(extensionIo.stopped);
    assertTrue(wristIo.stopped);
    assertTrue(horizontalIo.stopped);
    assertTrue(leftIo.stopped);
    assertTrue(rightIo.stopped);
  }

  private static final class FakeMotorIO implements MotorIO {
    boolean positionValid = true;
    double positionRot = 0.0;
    double velocityRotPerSec = 0.0;
    double statorCurrentAmps = 0.0;
    double lastPositionSetpointRot = Double.NaN;
    int positionSetCalls = 0;
    int voltageSetCalls = 0;
    double lastVolts = 0.0;
    boolean stopped = false;

    @Override
    public void updateInputs(MotorIOInputs inputs) {
      inputs.connected = true;
      inputs.positionValid = positionValid;
      inputs.positionRad = Units.rotationsToRadians(positionRot);
      inputs.velocityRadPerSec = Units.rotationsToRadians(velocityRotPerSec);
      inputs.statorCurrentAmps = statorCurrentAmps;
    }

    @Override
    public void setPositionRot(double positionRot) {
      this.lastPositionSetpointRot = positionRot;
      this.positionSetCalls++;
      this.stopped = false;
    }

    @Override
    public void setVoltage(double volts) {
      this.lastVolts = volts;
      this.voltageSetCalls++;
      this.stopped = false;
    }

    @Override
    public void stop() {
      this.lastVolts = 0.0;
      this.stopped = true;
    }
  }

  private static final class FakeSensorIO implements SensorIO {
    boolean triggered = false;

    @Override
    public void updateInputs(SensorIOInputs inputs) {
      inputs.connected = true;
      inputs.isDetected = triggered;
      inputs.isTriggered = triggered;
    }
  }
}
