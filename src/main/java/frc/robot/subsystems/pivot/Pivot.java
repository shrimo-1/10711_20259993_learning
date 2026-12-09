package frc.robot.subsystems.pivot;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.lib.bases.MotorSubsystem;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOPhoenix6;
import frc.robot.lib.io.MotorIOSim;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/** 主臂俯仰（Pivot）子系统：3 电机主从并联驱动，单位对外统一为角度（度）。 */
public class Pivot extends MotorSubsystem {
  public static final Pivot mInstance = new Pivot();

  private final Alert stallAlert =
      new Alert("Pivot stall protection triggered; motor stopped.", AlertType.kWarning);
  private final DoubleSupplier timeSupplier;
  private final BooleanSupplier enabledSupplier;
  private double stallSinceSec = Double.NaN;
  private boolean stallTripped = false;

  private Pivot() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new MotorIOPhoenix6(PivotConstants.PIVOT_CONFIG);
          case SIM -> new MotorIOSim(PivotConstants.PIVOT_SIM_CONFIG);
          case REPLAY -> new MotorIO() {};
        },
        Timer::getFPGATimestamp,
        DriverStation::isEnabled);
  }

  public Pivot(MotorIO io) {
    this(io, Timer::getFPGATimestamp, DriverStation::isEnabled);
  }

  public Pivot(MotorIO io, DoubleSupplier timeSupplier, BooleanSupplier enabledSupplier) {
    super(io, "pivot", "Disconnected pivot motor.");
    this.timeSupplier = timeSupplier;
    this.enabledSupplier = enabledSupplier;
  }

  @Override
  public void periodic() {
    super.periodic();
    // 后台全天候堵转守卫：
    // - Disabled 时重置计时，防止失能期间误累计；
    // - 命令已退出但硬件仍锁存位置闭环保持（如 STOW 60°）时持续监控，若真实卡死 0.6s 自动停机保护电机。
    if (!enabledSupplier.getAsBoolean()) {
      stallSinceSec = Double.NaN;
    } else if (getCurrentCommand() == null && isPositionClosedLoop()) {
      if (checkStallTimeout(timeSupplier.getAsDouble())) {
        stopForStall();
      }
    }
    Logger.recordOutput("pivot/Stalling", isStalling());
    Logger.recordOutput("pivot/StallTripped", stallTripped);
  }

  public void setAngle(double degrees) {
    if (stallTripped && !isStalling()) {
      stallTripped = false;
      stallAlert.set(false);
    }
    setPositionRot(degrees / 360.0);
  }

  public double getAngleDegrees() {
    return getPositionRot() * 360.0;
  }

  public boolean atAngle(double targetDegrees) {
    return atAngle(targetDegrees, PivotConstants.ANGLE_TOLERANCE_DEG);
  }

  public boolean atAngle(double targetDegrees, double toleranceDegrees) {
    return hasValidPositionFeedback() && Math.abs(getAngleDegrees() - targetDegrees) <= toleranceDegrees;
  }

  /** 撤销旧目标并安全保持当前位置：反馈有效时锁存当前实测角度，反馈失效时立即停机。 */
  public void holdCurrentAngleOrStop() {
    if (hasValidPositionFeedback()) {
      setAngle(getAngleDegrees());
    } else {
      stop();
    }
  }

  /** 判断主臂是否处于高电流低速堵转状态（供全部抬臂/收臂状态机触发保护停机）。 */
  public boolean isStalling() {
    return Math.abs(getStatorCurrentAmps()) >= PivotConstants.STALL_CURRENT_THRESHOLD_AMPS
        && Math.abs(getVelocityRotPerSec()) <= PivotConstants.STALL_MAX_VELOCITY_ROT_PER_SEC;
  }

  /** 重置连续堵转计时器（命令启动或阶段切换时调用）。 */
  public void resetStallTimer() {
    stallSinceSec = Double.NaN;
  }

  /** 监测主臂是否已连续高流低速堵转达到保护时长（各命令共享同一堵转判据）。 */
  public boolean checkStallTimeout(double nowSec) {
    if (isStalling()) {
      if (Double.isNaN(stallSinceSec)) {
        stallSinceSec = nowSec;
      }
      return (nowSec - stallSinceSec) >= PivotConstants.STALL_DURATION_SEC;
    }
    stallSinceSec = Double.NaN;
    return false;
  }

  /**
   * 抬臂/收臂阶段超时退出时的共用安全收尾：
   * - 若主电机失联或正处于高流低速堵转，立即停机保护电机；
   * - 若电机在线且未堵转（例如受通信闪断、起步滞后或稳态误差影响），严禁调用 stop() 撤掉重力前馈导致机械臂半空坠落，
   *   改为保持闭环目标，并由 periodic() 后台全天候堵转守卫继续防烧电机。
   */
  public void handleMotionTimeout(double holdTargetDegrees) {
    if (!hasValidPositionFeedback() || !isConnected() || isStalling()) {
      stopForStall();
    } else {
      setAngle(holdTargetDegrees);
    }
  }

  /** 触发堵转保护停机：立即切断主从电机输出并激活告警，防止硬件锁存请求持续顶满 180A。 */
  public void stopForStall() {
    stop();
    stallSinceSec = Double.NaN;
    stallTripped = true;
    stallAlert.set(true);
    Logger.recordOutput("pivot/StallTripped", true);
  }

  public boolean isStallTripped() {
    return stallTripped;
  }
}
