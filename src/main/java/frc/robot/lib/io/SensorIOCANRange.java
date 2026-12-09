package frc.robot.lib.io;

import static frc.robot.lib.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.FovParamsConfigs;
import com.ctre.phoenix6.configs.ProximityParamsConfigs;
import com.ctre.phoenix6.configs.ToFParamsConfigs;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.signals.UpdateModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

public class SensorIOCANRange implements SensorIO {

  public static class SensorIOCANRangeConfig {
    public final int canId;
    public final String canBus;
    public double maxDistanceMeters = 0.12;
    public double minDistanceMeters = 0.01;
    public double triggerHysteresisMeters = 0.02;
    public double minSignalStrength = 2500;
    public double proximityThreshold = 0.08;
    public double proximityHysteresis = 0.01;
    public double fovCenterXDeg = 0.0;
    public double fovCenterYDeg = 0.0;
    public double fovRangeXDeg = 27.0;
    public double fovRangeYDeg = 27.0;
    public double updateFrequencyHz = 50.0;

    public SensorIOCANRangeConfig(int canId, String canBus) {
      this.canId = canId;
      this.canBus = canBus;
    }

    public SensorIOCANRangeConfig withMaxDistance(double maxDistanceMeters) {
      this.maxDistanceMeters = maxDistanceMeters;
      return this;
    }

    public SensorIOCANRangeConfig withMinDistance(double minDistanceMeters) {
      this.minDistanceMeters = minDistanceMeters;
      return this;
    }

    public SensorIOCANRangeConfig withTriggerHysteresis(double hysteresisMeters) {
      this.triggerHysteresisMeters = hysteresisMeters;
      return this;
    }

    public SensorIOCANRangeConfig withMinSignalStrength(double minSignalStrength) {
      this.minSignalStrength = minSignalStrength;
      return this;
    }

    public SensorIOCANRangeConfig withProximityThreshold(double threshold, double hysteresis) {
      this.proximityThreshold = threshold;
      this.proximityHysteresis = hysteresis;
      return this;
    }

    public SensorIOCANRangeConfig withFov(
        double centerXDeg, double centerYDeg, double rangeXDeg, double rangeYDeg) {
      this.fovCenterXDeg = centerXDeg;
      this.fovCenterYDeg = centerYDeg;
      this.fovRangeXDeg = rangeXDeg;
      this.fovRangeYDeg = rangeYDeg;
      return this;
    }

    public SensorIOCANRangeConfig withUpdateFrequency(double updateFrequencyHz) {
      this.updateFrequencyHz = updateFrequencyHz;
      return this;
    }
  }

  private final CANrange canrange;
  private final SensorIOCANRangeConfig config;
  private final Debouncer triggerDebouncer;
  private final Debouncer connectedDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  private final StatusSignal<Distance> distance;
  private final StatusSignal<Double> signalStrength;
  private final StatusSignal<Boolean> isDetected;

  public SensorIOCANRange(SensorIOCANRangeConfig config, double debounceSecs) {
    this.config = config;
    CANBus canBus = config.canBus.isBlank() ? CANBus.roboRIO() : new CANBus(config.canBus);
    this.canrange = new CANrange(config.canId, canBus);
    this.triggerDebouncer = new Debouncer(debounceSecs, Debouncer.DebounceType.kBoth);

    var canrangeConfig =
        new CANrangeConfiguration()
            .withProximityParams(
                new ProximityParamsConfigs()
                    .withMinSignalStrengthForValidMeasurement(config.minSignalStrength)
                    .withProximityHysteresis(config.proximityHysteresis)
                    .withProximityThreshold(config.proximityThreshold))
            .withToFParams(
                new ToFParamsConfigs()
                    .withUpdateFrequency(config.updateFrequencyHz)
                    .withUpdateMode(UpdateModeValue.ShortRangeUserFreq))
            .withFovParams(
                new FovParamsConfigs()
                    .withFOVCenterX(Units.Degrees.of(config.fovCenterXDeg))
                    .withFOVCenterY(Units.Degrees.of(config.fovCenterYDeg))
                    .withFOVRangeX(Units.Degrees.of(config.fovRangeXDeg))
                    .withFOVRangeY(Units.Degrees.of(config.fovRangeYDeg)));

    tryUntilOk(5, () -> canrange.getConfigurator().apply(canrangeConfig, 0.25));

    distance = canrange.getDistance();
    signalStrength = canrange.getSignalStrength();
    isDetected = canrange.getIsDetected();

    BaseStatusSignal.setUpdateFrequencyForAll(
        config.updateFrequencyHz, distance, signalStrength, isDetected);
    canrange.optimizeBusUtilization(0.0);
  }

  @Override
  public void updateInputs(SensorIOInputs inputs) {
    // reportError=false 关闭同步 JNI 报错刷屏，断连由 connectedDebouncer + Alert 统一上报。
    var status = BaseStatusSignal.refreshAll(false, distance, signalStrength, isDetected);
    applySample(
        inputs,
        status.isOK(),
        distance.getValueAsDouble(),
        signalStrength.getValueAsDouble(),
        Boolean.TRUE.equals(isDetected.getValue()),
        config,
        connectedDebouncer,
        triggerDebouncer);
  }

  /** 将单帧 CANrange 采样写入 inputs：刷新失败当拍立即清除阳性触发，避免缓存旧值误触发 HOLDING。 */
  public static void applySample(
      SensorIOInputs inputs,
      boolean sampleOk,
      double distanceMeters,
      double signalStrength,
      boolean rawDetected,
      SensorIOCANRangeConfig config,
      Debouncer connectedDebouncer,
      Debouncer triggerDebouncer) {
    inputs.connected = connectedDebouncer.calculate(sampleOk);
    if (!sampleOk) {
      inputs.isDetected = false;
      triggerDebouncer.calculate(false);
      inputs.isTriggered = false;
      return;
    }

    inputs.distanceMeters = distanceMeters;
    inputs.signalStrength = signalStrength;
    inputs.isDetected = rawDetected;

    boolean readingValid =
        distanceMeters > config.minDistanceMeters && signalStrength >= config.minSignalStrength;
    double triggerDistance =
        config.maxDistanceMeters + (inputs.isTriggered ? config.triggerHysteresisMeters : 0.0);
    boolean withinRange = readingValid && distanceMeters <= triggerDistance;
    inputs.isTriggered = triggerDebouncer.calculate(withinRange);
  }
}
