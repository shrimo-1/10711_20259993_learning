// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.lib.bases;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;

public class MotorSubsystem extends SubsystemBase {
  protected final MotorIO io;
  protected final MotorIOInputsAutoLogged inputs = new MotorIOInputsAutoLogged();

  private final String logKey;
  private final Alert disconnectedAlert;
  private final Alert followerDisconnectedAlert;

  public MotorSubsystem(MotorIO io, String logKey, String disconnectedAlertText) {
    this(io, logKey, disconnectedAlertText, false);
  }

  public MotorSubsystem(
      MotorIO io, String logKey, String disconnectedAlertText, boolean zeroOnInit) {
    this.io = io;
    this.logKey = logKey;
    disconnectedAlert = new Alert(disconnectedAlertText, AlertType.kError);
    followerDisconnectedAlert = new Alert(disconnectedAlertText + " (follower)", AlertType.kError);
    if (zeroOnInit) io.setEncoderPositionRot(0.0);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(logKey, inputs);
    disconnectedAlert.set(!inputs.connected);
    followerDisconnectedAlert.set(!inputs.allFollowersConnected);
  }

  public boolean isConnected() {
    return inputs.connected;
  }

  /** 本周期是否收到有效且有限的位置反馈（不含告警去抖延迟，供安全联锁每拍判定）。 */
  public boolean hasValidPositionFeedback() {
    return inputs.positionValid && Double.isFinite(inputs.positionRad);
  }

  public boolean areAllFollowersConnected() {
    return inputs.allFollowersConnected;
  }

  public boolean isPositionClosedLoop() {
    return inputs.controlMode == MotorIO.ControlMode.POSITION;
  }

  public double getPositionRot() {
    return inputs.positionRad / (2.0 * Math.PI);
  }

  public double getVelocityRotPerSec() {
    return inputs.velocityRadPerSec / (2.0 * Math.PI);
  }

  public double getStatorCurrentAmps() {
    return inputs.statorCurrentAmps;
  }

  public void setV(double volts) {
    io.setVoltage(volts);
  }

  public void setVelocityRotPerSec(double velocityRotPerSec) {
    io.setVelocityRotPerSec(velocityRotPerSec);
  }

  public void setPositionRot(double positionRot) {
    io.setPositionRot(positionRot);
  }

  public void setMotionMagicConstraints(
      double cruiseVelocityRotPerSec, double accelerationRotPerSecSq, double jerkRotPerSecCubed) {
    io.setMotionMagicConstraints(
        cruiseVelocityRotPerSec, accelerationRotPerSecSq, jerkRotPerSecCubed);
  }

  public void setEncoderPositionRot(double positionRot) {
    io.setEncoderPositionRot(positionRot);
  }

  public void stop() {
    io.stop();
  }

  public void zeroPosition() {
    io.setEncoderPositionRot(0.0);
  }
}
