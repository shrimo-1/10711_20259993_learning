package frc.robot.subsystems.intake;

import frc.robot.Constants;
import frc.robot.lib.bases.MotorSubsystem;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOPhoenix6;
import frc.robot.lib.io.MotorIOSim;

public class IntakeHorizontal extends MotorSubsystem {
  public static final IntakeHorizontal mInstance = new IntakeHorizontal();

  private IntakeHorizontal() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new MotorIOPhoenix6(IntakeConstants.INTAKE_HORIZONTAL_CONFIG);
          case SIM -> new MotorIOSim(IntakeConstants.INTAKE_SIM_CONFIG);
          case REPLAY -> new MotorIO() {};
        });
  }

  public IntakeHorizontal(MotorIO io) {
    super(io, "intakeHorizontal", "Disconnected intake horizontal motor.");
  }

  public void in() {
    setV(IntakeConstants.INTAKE_HORIZONTAL_VOLTS);
  }

  public void out() {
    setV(-IntakeConstants.INTAKE_HORIZONTAL_VOLTS);
  }
}
