package frc.robot.subsystems.intake;

import frc.robot.Constants;
import frc.robot.lib.bases.MotorSubsystem;
import frc.robot.lib.io.MotorIO;
import frc.robot.lib.io.MotorIOPhoenix6;
import frc.robot.lib.io.MotorIOSim;

public class IntakeRight extends MotorSubsystem {
  public static final IntakeRight mInstance = new IntakeRight();

  private IntakeRight() {
    this(
        switch (Constants.currentMode) {
          case REAL -> new MotorIOPhoenix6(IntakeConstants.INTAKE_RIGHT_CONFIG);
          case SIM -> new MotorIOSim(IntakeConstants.INTAKE_SIM_CONFIG);
          case REPLAY -> new MotorIO() {};
        });
  }

  public IntakeRight(MotorIO io) {
    super(io, "intakeRight", "Disconnected intake right motor.");
  }

  public void set(double volts) {
    setV(volts);
  }
}
