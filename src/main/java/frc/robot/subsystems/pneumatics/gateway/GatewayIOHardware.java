package frc.robot.subsystems.pneumatics.gateway;

import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.Solenoid;
import frc.robot.subsystems.pneumatics.hardwareWrappers.Transducer;

public class GatewayIOHardware implements GatewayIO {

  private final Solenoid solenoid;
  private final Transducer pressureSensor;

  public GatewayIOHardware(int channel) {
    solenoid = new Solenoid(PneumaticsModuleType.REVPH, channel);
    pressureSensor = new Transducer(3);
  }

  @Override
  public void updateInputs(GatewayIOInputs inputs) {
    inputs.isFilling = solenoid.get();
    inputs.tankPSI = pressureSensor.getTankPSI();
  }

  @Override
  public void beganFilling() {
    // SmartDashboard.putBoolean("Gateway", true);
    solenoid.set(true);
  }

  @Override
  public void stopFilling() {
    // SmartDashboard.putBoolean("Gateway", false);
    solenoid.set(false);
  }
}
