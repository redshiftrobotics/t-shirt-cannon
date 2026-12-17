package frc.robot.subsystems.pneumatics.reservoir;

import frc.robot.subsystems.pneumatics.hardwareWrappers.Transducer;

public class ReservoirIOCompressorless implements ReservoirIO {
  // haha no constants file for this one
  private static final double EMPTY_VOLTAGE = 0;
  private static final double FULL_VOLTAGE = 0;
  private static final double MAX_PSI = 0;

  private final Transducer pressureSensor;

  public ReservoirIOCompressorless() {
    pressureSensor = new Transducer(0);
  }

  @Override
  public void updateInputs(ReservoirIOInputs inputs) {
    inputs.tankPSI = pressureSensor.getTankPSI( EMPTY_VOLTAGE, FULL_VOLTAGE, MAX_PSI );
    inputs.compressorRunning = false;
  }

  @Override
  public void startCompressor() {}

  @Override
  public void stopCompressor() {}
}
