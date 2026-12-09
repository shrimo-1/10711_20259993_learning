package frc.robot.subsystems.canrange;

/** CANrange 测距传感器 CAN ID 与去抖时长常量（当前吸球检测使用 BackMiddle）。 */
public final class CanRangeConstants {
  private CanRangeConstants() {}

  public static final String CAN_BUS = "rio";
  public static final int FRONT_MIDDLE_ID = 61;
  public static final int BACK_MIDDLE_ID = 60;
  public static final int RIGHT_ID = 59;
  public static final int LEFT_ID = 62;

  public static final double DEBOUNCE_SECS = 0.03;
}
