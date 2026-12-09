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
    return Math.abs(getAngleDegrees() - targetDegrees) <= toleranceDegrees;
  }

  /** 支持重力下垂方向非对称容差的到位判定（收回态可容纳向下稳态偏差，同时防止高位误判）。 */
  public boolean isWithinAngleBand(double minDegrees, double maxDegrees) {
    double angle = getAngleDegrees();
    return angle >= minDegrees && angle <= maxDegrees;
  }
}
