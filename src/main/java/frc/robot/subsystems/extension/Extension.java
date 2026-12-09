package frc.robot.subsystems.extension;

import frc.robot.Constants;
import frc.robot.lib.bases.MotorSubsystem;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOPhoenix6;
import frc.robot.lib.io.MotorIOSim;

/** 伸缩臂（Extension）子系统：3 电机主从并联驱动，单位对外统一为伸出长度（米）。 */
public class Extension extends MotorSubsystem {
  public static final Extension mInstance = new Extension();

  private boolean lowPivotHoldStopped = false;

  private Extension() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new MotorIOPhoenix6(ExtensionConstants.EXTENSION_CONFIG);
          case SIM -> new MotorIOSim(ExtensionConstants.EXTENSION_SIM_CONFIG);
          case REPLAY -> new MotorIO() {};
        });
  }

  public Extension(MotorIO io) {
    super(io, "extension", "Disconnected extension motor.");
  }

  /**
   * 地面吸球阶段轻压回拉防松弛：仅当伸缩臂尚未完全缩回且电流低于阈值时施加小电压，
   * 触底或电流抬升立即切换 Brake 锁刹，避免 3 电机在底限位持续吃堵转电流。
   */
  public void in() {
    lowPivotHoldStopped = false;
    if (getMeters() <= 0.0
        || Math.abs(getStatorCurrentAmps()) >= ExtensionConstants.INTAKE_HOLD_STALL_CURRENT_AMPS) {
      stop();
    } else {
      setV(ExtensionConstants.INTAKE_HOLD_IN_VOLTS);
    }
  }

  /**
   * 结合主臂角度带滞回地安全保持缩回：
   * 伸缩臂未缩回安全区时立即闭环回拉；已缩回安全区且主臂低于进入角（15°）时切换 Brake 锁刹，
   * 防止固定 ELEVATOR_STATIC 重力前馈把水平伸缩臂顶出；主臂抬过退出角（20°）后恢复闭环锁零。
   */
  public void holdRetracted(double pivotAngleDegrees) {
    if (!isSafeToPivot()) {
      lowPivotHoldStopped = false;
      retract();
      return;
    }
    if (pivotAngleDegrees < ExtensionConstants.LOW_PIVOT_HOLD_STOP_ENTER_DEG) {
      lowPivotHoldStopped = true;
    } else if (pivotAngleDegrees >= ExtensionConstants.LOW_PIVOT_HOLD_STOP_EXIT_DEG) {
      lowPivotHoldStopped = false;
    }

    if (lowPivotHoldStopped) {
      stop();
    } else {
      retract();
    }
  }

  public void setMeters(double meters) {
    lowPivotHoldStopped = false;
    setPositionRot(meters * ExtensionConstants.ROTATIONS_PER_METER);
  }

  public double getMeters() {
    return getPositionRot() / ExtensionConstants.ROTATIONS_PER_METER;
  }

  public boolean atMeters(double targetMeters) {
    return atMeters(targetMeters, ExtensionConstants.POSITION_TOLERANCE_METERS);
  }

  public boolean atMeters(double targetMeters, double toleranceMeters) {
    return Math.abs(getMeters() - targetMeters) <= toleranceMeters;
  }

  public boolean isSafeToPivot() {
    return getMeters() <= ExtensionConstants.SAFE_RETRACTED_THRESHOLD_METERS;
  }

  /** 缩臂超时后允许翻转 Pivot 的零点微偏上限判断，真实长臂伸出时返回 false 禁止强掰主臂。 */
  public boolean isNearZeroForTimeoutPivot() {
    return getMeters() <= ExtensionConstants.TIMEOUT_SAFE_PIVOT_MAX_METERS;
  }

  public void retract() {
    setMeters(0.0);
  }

  public void setZero() {
    lowPivotHoldStopped = false;
    setPositionRot(0.0);
  }
}
