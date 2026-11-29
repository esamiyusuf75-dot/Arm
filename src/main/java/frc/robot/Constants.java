package frc.robot;

import edu.wpi.first.math.util.Units;

public final class Constants {
  public static class driverConstants {
    public static final int kleftMotorCanId = 0;
    public static final int krightMotorCanId = 1;
    
    public static final int kcontrollerCanId = 2;

    public static final int kgyroCanId = 3;

    public static final double kgearRatio = 10.71;
    public static final double kWheelDiameterMeters = Units.inchesToMeters(6.0);
  }

  public static class ArmConstants{
    public static final int karmMotorCanId = 4;
    public static final double kminAngleDeg = 0.0;
    public static final double kmaxAngleDeg = 90.0;
  }
}
