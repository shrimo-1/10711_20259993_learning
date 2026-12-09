package frc.robot.subsystems.canrange;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.lib.io.SensorIO;
import frc.robot.lib.io.SensorIOCANRange;
import frc.robot.lib.io.SensorIOCANRange.SensorIOCANRangeConfig;
import frc.robot.lib.io.SensorIOInputsAutoLogged;
import frc.robot.lib.io.SensorIOSim;
import org.littletonrobotics.junction.Logger;

public class CanRangeBackMiddle extends SubsystemBase {
  public static final CanRangeBackMiddle mInstance = new CanRangeBackMiddle();

  private final SensorIO io;
  private final SensorIOInputsAutoLogged inputs = new SensorIOInputsAutoLogged();
  private final Alert disconnectedAlert;

  private CanRangeBackMiddle() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new SensorIOCANRange(
              // 实测吸到 Coral 时 dist=0.047~0.058m、sig=23000~65535；空载对地面 dist>=0.147m、收起反光 sig<=4100。
              new SensorIOCANRangeConfig(CanRangeConstants.BACK_MIDDLE_ID, CanRangeConstants.CAN_BUS)
                  .withMinDistance(0.01)
                  .withMaxDistance(0.085)
                  .withTriggerHysteresis(0.01)
                  .withMinSignalStrength(10000)
                  .withProximityThreshold(0.085, 0.01)
                  .withFov(0.0, 0.0, 15.0, 15.0),
              CanRangeConstants.DEBOUNCE_SECS);
          case SIM -> new SensorIOSim(() -> false, CanRangeConstants.DEBOUNCE_SECS);
          case REPLAY -> new SensorIO() {};
        });
  }

  public CanRangeBackMiddle(SensorIO io) {
    this.io = io;
    this.disconnectedAlert = new Alert("CanrangeBackMiddle disconnected!", AlertType.kError);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Canrange/BackMiddle", inputs);
    disconnectedAlert.set(!inputs.connected);
  }

  public boolean hasGamePiece() {
    return inputs.connected && inputs.isTriggered;
  }
}
