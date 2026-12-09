// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.lib.io;

import org.littletonrobotics.junction.AutoLog;

public interface MotorIO {
  public static enum ControlMode {
    DISABLED,
    VOLTAGE,
    VELOCITY,
    POSITION
  }

  @AutoLog
  public static class MotorIOInputs {
    public boolean connected = false;
    /** 本周期位置状态帧是否真实有效刷新（不经 0.5s 下降沿去抖，专供运动安全联锁使用）。 */
    public boolean positionValid = false;
    public double positionRad = 0.0;
    public double velocityRadPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double statorCurrentAmps = 0.0;
    public double tempCelsius = 0.0;

    public ControlMode controlMode = ControlMode.DISABLED;
    public double voltageSetpoint = 0.0;
    public double velocitySetpointRadPerSec = 0.0;
    public double positionSetpointRad = 0.0;

    // 闭环内部瞬时曲线参考与误差（Motion Magic 位置模式下单位为弧度 / 弧度每秒，便于在 AdvantageScope 直接叠图调参）
    public double closedLoopReferenceRad = 0.0;
    public double closedLoopReferenceSlopeRadPerSec = 0.0;
    public double closedLoopErrorRad = 0.0;

    // 并联从电机健康状态（用于监控 Pivot 21/22 与 Extension 24/25 断连、掉电或过热）
    public boolean allFollowersConnected = true;
    public double[] followerTempCelsius = new double[0];
    public double[] followerStatorCurrentAmps = new double[0];
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(MotorIOInputs inputs) {}

  /** Runs the motor at the specified voltage. */
  public default void setVoltage(double volts) {}

  /** Runs the motor at the specified velocity in radians per second. */
  public default void setVelocity(double velocityRadPerSec) {}

  /** Runs the motor to the specified position in radians. */
  public default void setPosition(double positionRad) {}

  /** Sets the neutral mode. */
  public default void setNeutralMode(boolean brake) {}

  /** Resets the encoder position in radians. */
  public default void setEncoderPosition(double positionRad) {}

  /** Disables output to the motor. */
  public default void stop() {}

  public default double getPositionRot() {
    return 0.0;
  }

  public default double getVelocityRotPerSec() {
    return 0.0;
  }

  public default void setVelocityRotPerSec(double velocityRotPerSec) {}

  public default void setPositionRot(double positionRot) {}

  public default void setEncoderPositionRot(double positionRot) {}

  /** Updates the Dynamic Motion Magic cruise velocity, acceleration, and jerk for future moves. */
  public default void setMotionMagicConstraints(
      double cruiseVelocityRotPerSec, double accelerationRotPerSecSq, double jerkRotPerSecCubed) {}
}
