package frc.robot.subsystems.pivot;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.Constants;
import frc.robot.lib.bases.MotorSubsystem;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOPhoenix6;
import frc.robot.lib.io.MotorIOSim;
import org.littletonrobotics.junction.Logger;

/** 主臂俯仰（Pivot）子系统：3 电机主从并联驱动，单位对外统一为角度（度）。 */
public class Pivot extends MotorSubsystem {
  public static final Pivot mInstance = new Pivot();

  private final Alert stallAlert =
      new Alert("Pivot stall protection triggered; motor stopped.", AlertType.kWarning);
  private double stallSinceSec = Double.NaN;
  private boolean stallTripped = false;

  private Pivot() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new MotorIOPhoenix6(PivotConstants.PIVOT_CONFIG);
          case SIM -> new MotorIOSim(PivotConstants.PIVOT_SIM_CONFIG);
          case REPLAY -> new MotorIO() {};
        });
  }

  public Pivot(MotorIO io) {
    super(io, "pivot", "Disconnected pivot motor.");
  }

  @Override
  public void periodic() {
    super.periodic();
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
    return Math.abs(getAngleDegrees() - targetDegrees) <= toleranceDegrees;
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
