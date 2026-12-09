// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommand;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants;
import frc.robot.commands.AutoScoreCoralCommand.AutoScoreCoralCommandConstants.BranchSide;
import frc.robot.commands.AutoScoreCoralCommand.ReefTargetResolver;
import frc.robot.commands.IntakeInCommand.IntakeInCommand;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommand;
import frc.robot.commands.ScoreCoralCommand.ScoreCoralCommandConstants.CoralLevel;
import frc.robot.commands.StowArmCommand.StowArmCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.canrange.CanRangeBackMiddle;
import frc.robot.subsystems.canrange.CanRangeFrontMiddle;
import frc.robot.subsystems.canrange.CanRangeLeft;
import frc.robot.subsystems.canrange.CanRangeRight;
import frc.robot.subsystems.extension.Extension;
import frc.robot.subsystems.intake.IntakeHorizontal;
import frc.robot.subsystems.intake.IntakeLeft;
import frc.robot.subsystems.intake.IntakeRight;
import frc.robot.subsystems.pivot.Pivot;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.wrist.Wrist;
import java.util.Objects;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * 机器人子系统装配与手柄按键绑定中心。
 *
 * 手柄按键总览（Xbox Controller 0）：
 * - 左摇杆 / 右摇杆 X：场坐标底盘平移 / 旋转
 * - POV Up：将当前车头方向设为操作手摇杆正前方（只改摇杆视角，不篡改 MegaTag2 地图坐标系，全自动期间屏蔽）
 * - Back（仅 Disabled 生效）：车头正对练习室 Tag 7 物理摆正后，一键按地图精确法线校准底盘航向并由 MegaTag2 自动拉准 XY
 * - POV Left / POV Right：切换全自动放球预设档位为 L2 / L3（默认 L2，Disabled 下也可切换）
 * - Left Trigger / Right Trigger（按住）：360° 全局位姿全自动放序列（左/右支杆对准 + 并行抬臂 + 自动吐球 + 自动收回）
 * - Left Bumper（按住）：地面吸取 Coral，松开自动安全抬臂收回
 * - A / X / B / Y（点按）：手动展开至 L2 / L2_BACK / L3 / L4 档位并保持（便于单轴调参或应急手控）
 * - Right Bumper（按住并松开）：手动展开状态下吐球并在松开后安全分步收回
 * - POV Down：中途取消放置并安全分步收回
 */
public class RobotContainer {
  // ---------- 核心硬件与控制输入 ----------

  public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  public final CommandXboxController controller = new CommandXboxController(0);

  // ---------- 底盘限速与摇杆死区（初测安全限速，原比赛满速为 1.0） ----------

  private static final double DRIVE_SPEED_SCALE = 0.35;
  private static final double ROTATION_SPEED_SCALE = 0.40;

  private static final double MAX_SPEED =
      TunerConstants.kSpeedAt12Volts.in(MetersPerSecond) * DRIVE_SPEED_SCALE;
  private static final double MAX_ANGULAR_RATE =
      RotationsPerSecond.of(0.75).in(RadiansPerSecond) * ROTATION_SPEED_SCALE;

  private static final double TRANSLATION_DEADBAND = 0.1;
  private static final double ROTATION_DEADBAND = 0.1;

  private final SwerveRequest.FieldCentric drive =
      new SwerveRequest.FieldCentric().withDriveRequestType(DriveRequestType.Velocity);

  public final LoggedDashboardChooser<Command> autoChooser;
  private CoralLevel selectedAutoScoreLevel = AutoScoreCoralCommandConstants.DEFAULT_LEVEL;

  public RobotContainer() {
    initSubsystems();
    selectAutoScoreLevel(AutoScoreCoralCommandConstants.DEFAULT_LEVEL);
    configureBindings();
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
  }

  /** 触发各子系统单例初始化（SubsystemBase 构造器会自动注册到 CommandScheduler，避免重复注册警告）。 */
  private static void initSubsystems() {
    Objects.requireNonNull(Extension.mInstance);
    Objects.requireNonNull(Pivot.mInstance);
    Objects.requireNonNull(Wrist.mInstance);
    Objects.requireNonNull(IntakeHorizontal.mInstance);
    Objects.requireNonNull(IntakeLeft.mInstance);
    Objects.requireNonNull(IntakeRight.mInstance);
    Objects.requireNonNull(CanRangeBackMiddle.mInstance);
    Objects.requireNonNull(CanRangeFrontMiddle.mInstance);
    Objects.requireNonNull(CanRangeLeft.mInstance);
    Objects.requireNonNull(CanRangeRight.mInstance);
    Objects.requireNonNull(Vision.mInstance);
    // 开机阶段提前加载 2025 AndyMark AprilTag 地图 JSON，避免首次按 LT/RT 时在主循环卡顿 4~5 秒。
    ReefTargetResolver.preload();
  }

  private void configureBindings() {
    // 1. 默认场坐标底盘驾驶
    drivetrain.setDefaultCommand(drivetrain.applyRequest(this::computeManualDriveRequest));
    Runnable manualDriveAction = () -> drivetrain.setControl(computeManualDriveRequest());

    // 2. POV Up：将当前车头方向设为操作手摇杆正前方（不篡改 BlueAlliance 全局 Pose2d，避免破坏 MegaTag2 坐标系）
    controller
        .povUp()
        .onTrue(
            Commands.runOnce(
                    () -> {
                      if (isHeadingResetAllowed(
                          CommandScheduler.getInstance().requiring(drivetrain))) {
                        drivetrain.setCurrentHeadingAsOperatorForward();
                      }
                    })
                .ignoringDisable(true));

    // 2.5 Back（仅 Disabled 生效）：车头物理正对练习室 Tag 7 后一键写入精确地图航向（180°），
    // 绕过单 Tag MegaTag1 PnP 航向误差；随后 0.08s 由 MegaTag2 自动收敛 XY 位置。
    controller
        .back()
        .onTrue(
            Commands.runOnce(
                    () -> {
                      if (DriverStation.isDisabled()) {
                        ReefTargetResolver.getTagPose2d(
                                AutoScoreCoralCommandConstants.PRACTICE_REEF_TAG_ID)
                            .ifPresent(
                                tagPose -> {
                                  Pose2d referencePose =
                                      ReefTargetResolver.computeTargetPoseForTag(tagPose, 1.0, 0.0);
                                  Vision.mInstance.calibrateHeading(
                                      drivetrain,
                                      referencePose.getRotation(),
                                      referencePose.getTranslation());
                                });
                      }
                    })
                .ignoringDisable(true));

    // 3. Left Bumper：仅在按键按下瞬间检查安全联锁后再调度吸球，避免举高期间提前按住 LB 在收回瞬间突然下砸
    Command intakeCommand = new IntakeInCommand(controller.leftBumper());
    controller
        .leftBumper()
        .onTrue(
            Commands.runOnce(
                () -> {
                  if (isIntakeAllowed(
                      CommandScheduler.getInstance().requiring(Pivot.mInstance),
                      Extension.mInstance.isSafeToPivot())) {
                    CommandScheduler.getInstance().schedule(intakeCommand);
                  }
                }));

    // 4. POV Left / POV Right：切换全自动放序列目标档位（L2 / L3），Disabled 下也可提前选档
    controller
        .povLeft()
        .onTrue(Commands.runOnce(() -> selectAutoScoreLevel(CoralLevel.L2)).ignoringDisable(true));
    controller
        .povRight()
        .onTrue(Commands.runOnce(() -> selectAutoScoreLevel(CoralLevel.L3)).ignoringDisable(true));

    // 5. Left Trigger / Right Trigger：按住执行左/右支杆全自动放序列（视觉对准 + 并行抬臂 + 自动吐球 + 自动收回）
    // 采用 onTrue + 内部 triggerHeldSupplier：未锁 Tag、先缩臂、吐完收回或松手取消阶段均透传手控驾驶，可随时微调或边撤边收。
    controller
        .leftTrigger(0.25)
        .onTrue(
            new AutoScoreCoralCommand(
                drivetrain,
                Vision.mInstance,
                BranchSide.LEFT,
                () -> selectedAutoScoreLevel,
                controller.leftTrigger(0.25),
                controller.povDown(),
                manualDriveAction));
    controller
        .rightTrigger(0.25)
        .onTrue(
            new AutoScoreCoralCommand(
                drivetrain,
                Vision.mInstance,
                BranchSide.RIGHT,
                () -> selectedAutoScoreLevel,
                controller.rightTrigger(0.25),
                controller.povDown(),
                manualDriveAction));

    // 6. A / X / B / Y：手动点按 Coral 放置状态机（便于原地单测三轴梯形曲线或应急手控）
    // 点按展开并保持，RB 吐球，松开 RB 或 POV Down 安全分步收回；收回途中再次点按同一档位键可立即重新展开。
    controller
        .a()
        .onTrue(
            new ScoreCoralCommand(
                CoralLevel.L2, controller.a(), controller.rightBumper(), controller.povDown()));
    controller
        .x()
        .onTrue(
            new ScoreCoralCommand(
                CoralLevel.L2_BACK,
                controller.x(),
                controller.rightBumper(),
                controller.povDown()));
    controller
        .b()
        .onTrue(
            new ScoreCoralCommand(
                CoralLevel.L3, controller.b(), controller.rightBumper(), controller.povDown()));
    controller
        .y()
        .onTrue(
            new ScoreCoralCommand(
                CoralLevel.L4, controller.y(), controller.rightBumper(), controller.povDown()));
  }

  /**
   * 判断当前底盘状态是否允许执行 POV Up 航向校零：
   * 全自动放球运行期间屏蔽航向重置，防止中途篡改参考系或打断机构收回。
   */
  public static boolean isHeadingResetAllowed(Command currentDriveCommand) {
    return !(currentDriveCommand instanceof AutoScoreCoralCommand);
  }

  /**
   * 判断当前机构状态是否允许启动吸球：
   * 要求伸缩臂已安全收回，且 Pivot 处于空闲、吸球中、L2_BACK 后仰保持或 STOW_ARM 收臂阶段；
   * 处于 L2/L3/L4 举高放球时返回 false。
   */
  public static boolean isIntakeAllowed(Command currentPivotCommand, boolean extensionSafe) {
    if (!extensionSafe) {
      return false;
    }
    if (currentPivotCommand == null || currentPivotCommand instanceof IntakeInCommand) {
      return true;
    }
    if (currentPivotCommand instanceof ScoreCoralCommand scoreCommand) {
      return scoreCommand.getTargetLevel() == CoralLevel.L2_BACK
          || scoreCommand.getState() == ScoreCoralCommand.State.STOW_ARM;
    }
    if (currentPivotCommand instanceof AutoScoreCoralCommand autoScoreCommand) {
      return autoScoreCommand.getState() == AutoScoreCoralCommand.State.WAIT_FOR_LOCALIZATION
          || autoScoreCommand.getState() == AutoScoreCoralCommand.State.STOW_ARM;
    }
    if (currentPivotCommand instanceof StowArmCommand stowArmCommand) {
      return stowArmCommand.getState() == StowArmCommand.State.STOW_ARM;
    }
    return false;
  }

  /** 根据当前摇杆输入生成场坐标底盘请求（供默认驾驶命令与全自动放序列非自动阶段共享）。 */
  private SwerveRequest.FieldCentric computeManualDriveRequest() {
    double[] left =
        applyCircularDeadband(controller.getLeftX(), controller.getLeftY(), TRANSLATION_DEADBAND);
    double rot = applyDeadbandWithRescale(controller.getRightX(), ROTATION_DEADBAND);
    return drive
        .withVelocityX(-left[1] * MAX_SPEED)
        .withVelocityY(-left[0] * MAX_SPEED)
        .withRotationalRate(-rot * MAX_ANGULAR_RATE);
  }

  /** 更新全自动放序列的目标档位（仅允许 L2 / L3），并同步到 SmartDashboard 与 AdvantageKit 日志。 */
  private void selectAutoScoreLevel(CoralLevel level) {
    selectedAutoScoreLevel = AutoScoreCoralCommandConstants.sanitizeLevel(level);
    SmartDashboard.putString("AutoScore/SelectedLevel", selectedAutoScoreLevel.name());
    Logger.recordOutput("AutoScore/SelectedLevel", selectedAutoScoreLevel.name());
  }

  /** 对二维摇杆输入施加圆形死区，并在死区外线性重映射至 [0, 1]，保持斜向手感均匀。 */
  private static double[] applyCircularDeadband(double x, double y, double radius) {
    double magnitude = Math.sqrt(x * x + y * y);
    if (magnitude < radius) {
      return new double[] {0.0, 0.0};
    }
    double scaled = (magnitude - radius) / (1.0 - radius);
    double scale = scaled / magnitude;
    return new double[] {x * scale, y * scale};
  }

  /** 对单轴摇杆输入施加死区，并在死区外线性重映射至 [0, 1]（保留正负号）。 */
  private static double applyDeadbandWithRescale(double value, double deadband) {
    double magnitude = Math.abs(value);
    if (magnitude < deadband) {
      return 0.0;
    }
    double scaled = (magnitude - deadband) / (1.0 - deadband);
    return Math.signum(value) * scaled;
  }

  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
