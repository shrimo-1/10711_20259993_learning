package frc.robot.commands.AlignToCoralCommand;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.Vision.TargetObservation;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * 纯底盘视觉定位与对准状态机（共享 CoralTargetController，便于独立单测视觉对准）：
 * WAIT_FOR_TAG -> ALIGNING <-> HOLDING
 */
public class AlignToCoralCommand extends Command {
  public enum State {
    /** 尚未锁定合法 AprilTag，等待有效视觉帧。 */
    WAIT_FOR_TAG,
    /** 已锁定目标位姿，单轴向量梯形控制器正在驱动底盘直线逼近。 */
    ALIGNING,
    /** 已连续到位并通过去抖，切入 X-Brake 锁轮保持；若被撞偏超限则自动切回 ALIGNING。 */
    HOLDING
  }

  private final Supplier<Pose2d> poseSupplier;
  private final Supplier<ChassisSpeeds> fieldSpeedSupplier;
  private final DoubleFunction<Optional<Pose2d>> poseAtTimestampSampler;
  private final Supplier<TargetObservation> observationSupplier;
  private final DoubleSupplier timeSupplier;
  private final Consumer<ChassisSpeeds> fieldSpeedConsumer;
  private final Runnable brakeAction;
  private final Runnable idleAction;
  private final Runnable manualDriveAction;
  private final CoralTargetController targetController;

  private State state = State.WAIT_FOR_TAG;

  public AlignToCoralCommand(CommandSwerveDrivetrain drivetrain, Vision vision) {
    this(
        drivetrain,
        vision,
        AlignToCoralCommandConstants.FORWARD_OFFSET_METERS,
        AlignToCoralCommandConstants.CENTER_LATERAL_OFFSET_METERS,
        null);
  }

  public AlignToCoralCommand(
      CommandSwerveDrivetrain drivetrain,
      Vision vision,
      double forwardOffsetMeters,
      double lateralOffsetMeters) {
    this(drivetrain, vision, forwardOffsetMeters, lateralOffsetMeters, null);
  }

  public AlignToCoralCommand(
      CommandSwerveDrivetrain drivetrain,
      Vision vision,
      double forwardOffsetMeters,
      double lateralOffsetMeters,
      Runnable manualDriveAction) {
    SwerveRequest.FieldCentric fieldDrive =
        new SwerveRequest.FieldCentric()
            .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
            .withDriveRequestType(DriveRequestType.Velocity);
    SwerveRequest.SwerveDriveBrake brakeRequest = new SwerveRequest.SwerveDriveBrake();
    SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();

    this.poseSupplier = drivetrain::getPose;
    this.fieldSpeedSupplier = drivetrain::getFieldRelativeSpeeds;
    this.poseAtTimestampSampler = drivetrain::samplePoseAtFpgaTimestamp;
    this.observationSupplier = vision::getLatestObservation;
    this.timeSupplier = Timer::getFPGATimestamp;
    this.fieldSpeedConsumer =
        speeds ->
            drivetrain.setControl(
                fieldDrive
                    .withVelocityX(speeds.vxMetersPerSecond)
                    .withVelocityY(speeds.vyMetersPerSecond)
                    .withRotationalRate(speeds.omegaRadiansPerSecond));
    this.brakeAction = () -> drivetrain.setControl(brakeRequest);
    this.idleAction = () -> drivetrain.setControl(idleRequest);
    this.manualDriveAction = manualDriveAction != null ? manualDriveAction : this.idleAction;
    this.targetController = new CoralTargetController(forwardOffsetMeters, lateralOffsetMeters);

    addRequirements(drivetrain);
  }

  /** 便于离线单元测试注入模拟位姿、视觉观测与底盘速度回调的构造器。 */
  public AlignToCoralCommand(
      Supplier<Pose2d> poseSupplier,
      Supplier<TargetObservation> observationSupplier,
      DoubleSupplier timeSupplier,
      Consumer<ChassisSpeeds> fieldSpeedConsumer,
      Runnable brakeAction,
      Runnable idleAction,
      double forwardOffsetMeters,
      double lateralOffsetMeters) {
    this(
        poseSupplier,
        ChassisSpeeds::new,
        ts -> Optional.empty(),
        observationSupplier,
        timeSupplier,
        fieldSpeedConsumer,
        brakeAction,
        idleAction,
        idleAction,
        forwardOffsetMeters,
        lateralOffsetMeters);
  }

  public AlignToCoralCommand(
      Supplier<Pose2d> poseSupplier,
      Supplier<ChassisSpeeds> fieldSpeedSupplier,
      DoubleFunction<Optional<Pose2d>> poseAtTimestampSampler,
      Supplier<TargetObservation> observationSupplier,
      DoubleSupplier timeSupplier,
      Consumer<ChassisSpeeds> fieldSpeedConsumer,
      Runnable brakeAction,
      Runnable idleAction,
      Runnable manualDriveAction,
      double forwardOffsetMeters,
      double lateralOffsetMeters) {
    this.poseSupplier = poseSupplier;
    this.fieldSpeedSupplier = fieldSpeedSupplier;
    this.poseAtTimestampSampler = poseAtTimestampSampler;
    this.observationSupplier = observationSupplier;
    this.timeSupplier = timeSupplier;
    this.fieldSpeedConsumer = fieldSpeedConsumer;
    this.brakeAction = brakeAction;
    this.idleAction = idleAction;
    this.manualDriveAction = manualDriveAction != null ? manualDriveAction : idleAction;
    this.targetController = new CoralTargetController(forwardOffsetMeters, lateralOffsetMeters);
  }

  @Override
  public void initialize() {
    state = State.WAIT_FOR_TAG;
    Pose2d pose = poseSupplier.get();
    ChassisSpeeds fieldSpeeds = fieldSpeedSupplier.get();
    double now = timeSupplier.getAsDouble();
    targetController.resetSession(pose, fieldSpeeds);
    if (targetController.updateTarget(
        observationSupplier.get(), now, pose, fieldSpeeds, poseAtTimestampSampler)) {
      state = State.ALIGNING;
    }
    logOutputs(pose, 0.0, 0.0, 0.0);
  }

  @Override
  public void execute() {
    Pose2d pose = poseSupplier.get();
    ChassisSpeeds fieldSpeeds = fieldSpeedSupplier.get();
    double now = timeSupplier.getAsDouble();
    // HOLDING 锁轮期间冻结目标点更新，避免近距离单 Tag 噪声将目标拉偏踢出容差。
    if (state != State.HOLDING
        && targetController.updateTarget(
            observationSupplier.get(), now, pose, fieldSpeeds, poseAtTimestampSampler)
        && state == State.WAIT_FOR_TAG) {
      state = State.ALIGNING;
    }

    double vx = 0.0;
    double vy = 0.0;
    double omega = 0.0;

    switch (state) {
      case WAIT_FOR_TAG -> manualDriveAction.run();

      case ALIGNING -> {
        if (targetController.updateAtTargetDebounce(pose, now)) {
          state = State.HOLDING;
          brakeAction.run();
        } else {
          ChassisSpeeds speeds = targetController.calculateFieldSpeeds(pose);
          vx = speeds.vxMetersPerSecond;
          vy = speeds.vyMetersPerSecond;
          omega = speeds.omegaRadiansPerSecond;
          fieldSpeedConsumer.accept(speeds);
        }
      }

      case HOLDING -> {
        if (!targetController.isWithinTolerance(
            pose, AlignToCoralCommandConstants.REENGAGE_TOLERANCE_MULTIPLIER)) {
          targetController.resetMotionControllers(pose, fieldSpeeds);
          targetController.resetAtTargetDebounce();
          state = State.ALIGNING;
        } else {
          brakeAction.run();
        }
      }
    }

    logOutputs(pose, vx, vy, omega);
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    idleAction.run();
    Logger.recordOutput("AlignToCoral/EndReason", interrupted ? "interrupted" : "finished");
  }

  public State getState() {
    return state;
  }

  public Pose2d getTargetPose() {
    return targetController.getTargetPose();
  }

  public int getLockedTagId() {
    return targetController.getLockedTagId();
  }

  private void logOutputs(Pose2d currentPose, double vx, double vy, double omega) {
    Logger.recordOutput("AlignToCoral/State", state.name());
    Logger.recordOutput("AlignToCoral/BlockReason", targetController.getBlockReason());
    Logger.recordOutput("AlignToCoral/LockedTagId", targetController.getLockedTagId());
    Logger.recordOutput("AlignToCoral/TargetPose", targetController.getTargetPose());
    Logger.recordOutput(
        "AlignToCoral/PositionErrorMeters", targetController.getPositionErrorMeters(currentPose));
    Logger.recordOutput(
        "AlignToCoral/AngleErrorDeg", targetController.getAngleErrorDegrees(currentPose));
    Logger.recordOutput("AlignToCoral/VxMps", vx);
    Logger.recordOutput("AlignToCoral/VyMps", vy);
    Logger.recordOutput("AlignToCoral/OmegaRadPerSec", omega);
  }
}
