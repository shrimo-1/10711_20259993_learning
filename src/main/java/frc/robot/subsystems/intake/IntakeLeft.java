package frc.robot.subsystems.intake;

import frc.robot.Constants;
import frc.robot.lib.bases.MotorSubsystem;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOPhoenix6;
import frc.robot.lib.io.MotorIOSim;

public class IntakeLeft extends MotorSubsystem {
  public static final IntakeLeft mInstance = new IntakeLeft();

  private IntakeLeft() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new MotorIOPhoenix6(IntakeConstants.INTAKE_LEFT_CONFIG);
          case SIM -> new MotorIOSim(IntakeConstants.INTAKE_SIM_CONFIG);
          case REPLAY -> new MotorIO() {};
        });
  }

  public IntakeLeft(MotorIO io) {
    super(io, "intakeLeft", "Disconnected intake left motor.");
  }

  public void set(double volts) {
    setV(volts);
  }
}
