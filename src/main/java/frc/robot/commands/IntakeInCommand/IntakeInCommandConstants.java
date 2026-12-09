package frc.robot.commands.IntakeInCommand;

/** IntakeInCommand 的姿态角度与安全收回计时常量。 */
public final class IntakeInCommandConstants {
  // ---------- 地面吸取姿态 ----------

  /** 贴地吸球时的主臂角度（度），确保滚轮充分接触地面 Coral。 */
  public static final double INTAKE_PIVOT_DEGREES = 0.0;

  /** 贴地吸球时的手腕角度（度，0.34 圈 = 122.4°）。 */
  public static final double INTAKE_WRIST_DEGREES = 0.34 * 360.0;

  // ---------- 吸到球后的保持姿态 ----------

  public static final double HOLD_PIVOT_DEGREES = 45.0;
  public static final double HOLD_WRIST_DEGREES = 30.0;

  // ---------- 安全抬臂护栏与结束收起姿态 ----------

  /** Pivot 抬过该角度离地后才收回 Wrist，防止手腕带着 Coral 顶死地面或前 Bumper。 */
  public static final double SAFE_WRIST_RETRACT_MIN_PIVOT_DEGREES = 20.0;

  public static final double END_PIVOT_DEGREES = 60.0;
  public static final double END_WRIST_DEGREES = 30.0;

  /** 松开 LB 后安全抬臂收回的最长等待时长（秒），留足 1/2 速 S-curve 抬升与通信抖动余裕。 */
  public static final double RETRACT_TIMEOUT_SEC = 3.5;

  private IntakeInCommandConstants() {}
}
