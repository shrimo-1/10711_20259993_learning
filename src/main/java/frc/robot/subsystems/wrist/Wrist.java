package frc.robot.subsystems.wrist;

import frc.robot.Constants;
import frc.robot.lib.bases.MotorSubsystem;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOPhoenix6;
import frc.robot.lib.io.MotorIOSim;

/** 末端手腕（Wrist）子系统：单电机驱动，单位对外统一为角度（度）。 */
public class Wrist extends MotorSubsystem {
  public static final Wrist mInstance = new Wrist();

  private Wrist() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new MotorIOPhoenix6(WristConstants.WRIST_CONFIG);
          case SIM -> new MotorIOSim(WristConstants.WRIST_SIM_CONFIG);
          case REPLAY -> new MotorIO() {};
        });
  }

  public Wrist(MotorIO io) {
    super(io, "wrist", "Disconnected wrist motor.");
  }

  public void setAngle(double degrees) {
    setPositionRot(degrees / 360.0);
  }

  public double getAngleDegrees() {
    return getPositionRot() * 360.0;
  }

  public boolean atAngle(double targetDegrees) {
    return atAngle(targetDegrees, WristConstants.ANGLE_TOLERANCE_DEG);
  }

  public boolean atAngle(double targetDegrees, double toleranceDegrees) {
    return hasValidPositionFeedback() && Math.abs(getAngleDegrees() - targetDegrees) <= toleranceDegrees;
  }

  /** 支持重力下垂方向非对称容差的到位判定（收回态可容纳向下稳态偏差，同时要求位置反馈实时有效）。 */
  public boolean isWithinAngleBand(double minDegrees, double maxDegrees) {
    if (!hasValidPositionFeedback()) {
      return false;
    }
    double angle = getAngleDegrees();
    return angle >= minDegrees && angle <= maxDegrees;
  }

  /** 判断手腕是否处于高流低速卡阻状态。 */
  public boolean isStalling() {
    return Math.abs(getStatorCurrentAmps()) >= WristConstants.STALL_CURRENT_THRESHOLD_AMPS
        && Math.abs(getVelocityRotPerSec()) <= WristConstants.STALL_MAX_VELOCITY_ROT_PER_SEC;
  }

  /** 撤销旧目标并安全保持当前位置：反馈有效时锁存当前实测角度，反馈失效时立即停机。 */
  public void holdCurrentAngleOrStop() {
    if (hasValidPositionFeedback()) {
      setAngle(getAngleDegrees());
    } else {
      stop();
    }
  }

  /**
   * 收臂超时且手腕未到位时的安全收尾：
   * 反馈失联或高流卡阻时直接停机切断输出；在线且未卡阻时撤销远方目标并改锁当前实测安全角，
   * 避免命令退出后硬件继续以未达成目标持续顶死手腕。
   */
  public void handleMotionTimeout() {
    if (!hasValidPositionFeedback() || !isConnected() || isStalling()) {
      stop();
    } else {
      setAngle(getAngleDegrees());
    }
  }
}
