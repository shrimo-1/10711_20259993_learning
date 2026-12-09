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

public class CanRangeFrontMiddle extends SubsystemBase {
  public static final CanRangeFrontMiddle mInstance = new CanRangeFrontMiddle();

  private final SensorIO io;
  private final SensorIOInputsAutoLogged inputs = new SensorIOInputsAutoLogged();
  private final Alert disconnectedAlert;

  private CanRangeFrontMiddle() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new SensorIOCANRange(
              new SensorIOCANRangeConfig(
                      CanRangeConstants.FRONT_MIDDLE_ID, CanRangeConstants.CAN_BUS)
                  .withUpdateFrequency(5.0),
              CanRangeConstants.DEBOUNCE_SECS);
          case SIM -> new SensorIOSim(() -> false, CanRangeConstants.DEBOUNCE_SECS);
          case REPLAY -> new SensorIO() {};
        });
  }

  public CanRangeFrontMiddle(SensorIO io) {
    this.io = io;
    this.disconnectedAlert = new Alert("CanrangeFrontMiddle disconnected!", AlertType.kError);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Canrange/FrontMiddle", inputs);
    disconnectedAlert.set(!inputs.connected);
  }

  public boolean hasGamePiece() {
    return inputs.isTriggered;
  }
}
