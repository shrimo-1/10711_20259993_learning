package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

public final class Constants {
  public enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  /** Set to Mode.REPLAY here if you want to replay a log instead of running a live sim. */
  private static final Mode simMode = Mode.SIM;

  /**
   * Real robots always run Mode.REAL; anything launched through the simulator automatically gets
   * simMode.
   */
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  private Constants() {}
}
