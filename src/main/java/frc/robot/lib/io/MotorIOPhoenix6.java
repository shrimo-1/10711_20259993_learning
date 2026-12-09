// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.lib.io;

import static frc.robot.lib.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DynamicMotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import java.util.ArrayList;
import java.util.List;

public class MotorIOPhoenix6 implements MotorIO {
  public static class MotorIOPhoenix6Config {
    public final int canId;
    public final String canBus;
    public double rotorToMechanismRatio = 1.0;
    public boolean inverted = false;
    public NeutralMode neutralMode = NeutralMode.BRAKE;
    public double supplyCurrentLimitAmps = 40.0;
    public boolean supplyCurrentLimitEnabled = true;
    public double statorCurrentLimitAmps = 80.0;
    public boolean statorCurrentLimitEnabled = true;
    public double kP = 0.0;
    public double kI = 0.0;
    public double kD = 0.0;
    public double kS = 0.0;
    public double kV = 0.0;
    public double kA = 0.0;
    public double kG = 0.0;
    public ClosedLoopOutput closedLoopOutput = ClosedLoopOutput.VOLTAGE;
    public GravityMode gravityMode = GravityMode.NONE;
    public boolean useMotionMagic = false;
    // When true, position moves use Dynamic Motion Magic: the cruise/accel/jerk ride in the control
    // request and can be changed per call via setMotionMagicConstraints(). Requires a CAN FD bus
    // (CANivore); not supported on the roboRIO CAN bus.
    public boolean useDynamicMotionMagic = false;
    public double motionMagicCruiseVelocityRotPerSec = 0.0;
    public double motionMagicAccelerationRotPerSecSq = 0.0;
    public double motionMagicJerkRotPerSecCubed = 0.0;
    public double peakReverseTorqueCurrent = -800;
    public double peakForwardTorqueCurrent = 800;
    /** 位置/速度状态帧订阅频率（Hz）；开环滚轮设为 0.0 可关闭无用 50Hz 帧，释放 CAN 2.0 带宽。 */
    public double positionVelocityUpdateFreqHz = 50.0;
    public List<FollowerConfig> followers = new ArrayList<>();

    public MotorIOPhoenix6Config(int canId, String canBus) {
      this.canId = canId;
      this.canBus = canBus;
    }

    public MotorIOPhoenix6Config withPeakTorqueLimit(
        double forwardTorqueCurrent, double reverseTorqueCurrent) {
      this.peakForwardTorqueCurrent = forwardTorqueCurrent;
      this.peakReverseTorqueCurrent = reverseTorqueCurrent;
      return this;
    }

    public MotorIOPhoenix6Config withRotorToMechanismRatio(double rotorToMechanismRatio) {
      this.rotorToMechanismRatio = rotorToMechanismRatio;
      return this;
    }

    public MotorIOPhoenix6Config withInverted(boolean inverted) {
      this.inverted = inverted;
      return this;
    }

    public MotorIOPhoenix6Config withNeutralMode(NeutralMode neutralMode) {
      this.neutralMode = neutralMode;
      return this;
    }

    public MotorIOPhoenix6Config withCurrentLimits(
        double supplyCurrentLimitAmps, double statorCurrentLimitAmps) {
      this.supplyCurrentLimitAmps = supplyCurrentLimitAmps;
      this.statorCurrentLimitAmps = statorCurrentLimitAmps;
      return this;
    }

    public MotorIOPhoenix6Config withSlot0(
        double kP, double kI, double kD, double kS, double kV, double kA, double kG) {
      this.kP = kP;
      this.kI = kI;
      this.kD = kD;
      this.kS = kS;
      this.kV = kV;
      this.kA = kA;
      this.kG = kG;
      return this;
    }

    public MotorIOPhoenix6Config withClosedLoopOutput(ClosedLoopOutput closedLoopOutput) {
      this.closedLoopOutput = closedLoopOutput;
      return this;
    }

    public MotorIOPhoenix6Config withGravityMode(GravityMode gravityMode) {
      this.gravityMode = gravityMode;
      return this;
    }

    public MotorIOPhoenix6Config withMotionMagic(
        double cruiseVelocityRotPerSec, double accelerationRotPerSecSq, double jerkRotPerSecCubed) {
      useMotionMagic = true;
      motionMagicCruiseVelocityRotPerSec = cruiseVelocityRotPerSec;
      motionMagicAccelerationRotPerSecSq = accelerationRotPerSecSq;
      motionMagicJerkRotPerSecCubed = jerkRotPerSecCubed;
      return this;
    }

    /**
     * Enables Dynamic Motion Magic. The given values are the initial cruise velocity, acceleration,
     * and jerk; they can be changed at runtime with setMotionMagicConstraints. Requires a CAN FD
     * bus (CANivore).
     */
    public MotorIOPhoenix6Config withDynamicMotionMagic(
        double cruiseVelocityRotPerSec, double accelerationRotPerSecSq, double jerkRotPerSecCubed) {
      useMotionMagic = true;
      useDynamicMotionMagic = true;
      motionMagicCruiseVelocityRotPerSec = cruiseVelocityRotPerSec;
      motionMagicAccelerationRotPerSecSq = accelerationRotPerSecSq;
      motionMagicJerkRotPerSecCubed = jerkRotPerSecCubed;
      return this;
    }

    public MotorIOPhoenix6Config withFollower(int id, boolean opposeMasterDirection) {
      followers.add(new FollowerConfig(id, opposeMasterDirection));
      return this;
    }

    /** 声明该电机仅做开环电压控制，不订阅 50Hz 位置/速度帧以节省 roboRIO CAN 2.0 带宽。 */
    public MotorIOPhoenix6Config withOpenLoopOnly() {
      this.positionVelocityUpdateFreqHz = 0.0;
      return this;
    }

    /**
     * Enables Motion Magic with no jerk limit (jerk = 0 leaves profile jerk unconstrained).
     */
    public MotorIOPhoenix6Config withMotionMagic(
        double cruiseVelocityRotPerSec, double accelerationRotPerSecSq) {
      return withMotionMagic(cruiseVelocityRotPerSec, accelerationRotPerSecSq, 0.0);
    }
  }

  public static record FollowerConfig(int id, boolean opposeMasterDirection) {}

  public static enum NeutralMode {
    COAST,
    BRAKE
  }

  public static enum ClosedLoopOutput {
    VOLTAGE,
    TORQUE_CURRENT_FOC
  }

  public static enum GravityMode {
    NONE,
    ELEVATOR_STATIC,
    ARM_COSINE
  }

  private final MotorIOPhoenix6Config config;
  private final TalonFX talon;
  private final List<TalonFX> followers = new ArrayList<>();
  private final List<StatusSignal<Temperature>> followerTemps = new ArrayList<>();
  private final List<StatusSignal<Current>> followerStatorCurrents = new ArrayList<>();
  private final List<Debouncer> followerConnectedDebouncers = new ArrayList<>();
  private final BaseStatusSignal[] masterRefreshSignals;
  private final BaseStatusSignal[] followerRefreshSignals;

  /** 机构主控请求下行更新率（Hz）：匹配 50Hz 主循环，避免默认 100Hz 占用额外 CAN 2.0 下行带宽。 */
  private static final double CONTROL_REQUEST_UPDATE_FREQ_HZ = 50.0;

  private final VoltageOut voltageRequest =
      new VoltageOut(0.0).withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);
  private final VelocityVoltage velocityVoltageRequest =
      new VelocityVoltage(0.0).withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);
  private final VelocityTorqueCurrentFOC velocityTorqueCurrentRequest =
      new VelocityTorqueCurrentFOC(0.0).withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);
  private final PositionVoltage positionVoltageRequest =
      new PositionVoltage(0.0).withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);
  private final PositionTorqueCurrentFOC positionTorqueCurrentRequest =
      new PositionTorqueCurrentFOC(0.0).withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);
  private final MotionMagicVoltage motionMagicVoltageRequest =
      new MotionMagicVoltage(0.0).withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);
  private final MotionMagicTorqueCurrentFOC motionMagicTorqueCurrentRequest =
      new MotionMagicTorqueCurrentFOC(0.0).withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);
  private final DynamicMotionMagicVoltage dynamicMotionMagicVoltageRequest =
      new DynamicMotionMagicVoltage(0.0, 0.0, 0.0).withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);
  private final DynamicMotionMagicTorqueCurrentFOC dynamicMotionMagicTorqueCurrentRequest =
      new DynamicMotionMagicTorqueCurrentFOC(0.0, 0.0, 0.0)
          .withUpdateFreqHz(CONTROL_REQUEST_UPDATE_FREQ_HZ);

  private final StatusSignal<Angle> position;
  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Temperature> tempCelsius;
  private final StatusSignal<Double> closedLoopReference;
  private final StatusSignal<Double> closedLoopReferenceSlope;
  private final StatusSignal<Double> closedLoopError;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  private ControlMode controlMode = ControlMode.DISABLED;
  private double voltageSetpoint = 0.0;
  private double velocitySetpointRadPerSec = 0.0;
  private double positionSetpointRad = 0.0;

  // Live constraints used by Dynamic Motion Magic; changeable at runtime.
  private double dynamicCruiseVelocityRotPerSec;
  private double dynamicAccelerationRotPerSecSq;
  private double dynamicJerkRotPerSecCubed;

  public MotorIOPhoenix6(MotorIOPhoenix6Config config) {
    this.config = config;
    dynamicCruiseVelocityRotPerSec = config.motionMagicCruiseVelocityRotPerSec;
    dynamicAccelerationRotPerSecSq = config.motionMagicAccelerationRotPerSecSq;
    dynamicJerkRotPerSecCubed = config.motionMagicJerkRotPerSecCubed;
    var canBus = createCANBus(config.canBus);
    talon = new TalonFX(config.canId, canBus);

    var talonConfig = new TalonFXConfiguration();
    talonConfig.MotorOutput.NeutralMode = toPhoenixNeutralMode(config.neutralMode);
    talonConfig.MotorOutput.Inverted =
        config.inverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    talonConfig.Feedback.SensorToMechanismRatio = config.rotorToMechanismRatio;
    talonConfig.CurrentLimits.SupplyCurrentLimit = config.supplyCurrentLimitAmps;
    talonConfig.CurrentLimits.SupplyCurrentLimitEnable = config.supplyCurrentLimitEnabled;
    talonConfig.CurrentLimits.StatorCurrentLimit = config.statorCurrentLimitAmps;
    talonConfig.CurrentLimits.StatorCurrentLimitEnable = config.statorCurrentLimitEnabled;
    talonConfig.TorqueCurrent.PeakForwardTorqueCurrent = config.peakForwardTorqueCurrent;
    talonConfig.TorqueCurrent.PeakReverseTorqueCurrent = config.peakReverseTorqueCurrent;
    talonConfig.Slot0.kP = config.kP;
    talonConfig.Slot0.kI = config.kI;
    talonConfig.Slot0.kD = config.kD;
    talonConfig.Slot0.kS = config.kS;
    talonConfig.Slot0.kV = config.kV;
    talonConfig.Slot0.kA = config.kA;
    talonConfig.Slot0.kG = config.kG;
    talonConfig.Slot0.GravityType = toPhoenixGravityMode(config.gravityMode);
    talonConfig.MotionMagic.MotionMagicCruiseVelocity = config.motionMagicCruiseVelocityRotPerSec;
    talonConfig.MotionMagic.MotionMagicAcceleration = config.motionMagicAccelerationRotPerSecSq;
    talonConfig.MotionMagic.MotionMagicJerk = config.motionMagicJerkRotPerSecCubed;
    tryUntilOk(5, () -> talon.getConfigurator().apply(talonConfig, 0.25));

    for (FollowerConfig followerConfig : config.followers) {
      var follower = new TalonFX(followerConfig.id(), canBus);
      tryUntilOk(5, () -> follower.getConfigurator().apply(talonConfig, 0.25));
      var followerRequest =
          new Follower(
              config.canId,
              followerConfig.opposeMasterDirection()
                  ? MotorAlignmentValue.Opposed
                  : MotorAlignmentValue.Aligned);
      tryUntilOk(5, () -> follower.setControl(followerRequest));
      followers.add(follower);

      var followerTemp = follower.getDeviceTemp();
      var followerCurrent = follower.getStatorCurrent();
      // 5Hz 低带宽监控从电机断连、电流与温度，留出略高于 4Hz 最低频的周期余量减少 stale 误判。
      BaseStatusSignal.setUpdateFrequencyForAll(5.0, followerTemp, followerCurrent);
      followerTemps.add(followerTemp);
      followerStatorCurrents.add(followerCurrent);
      followerConnectedDebouncers.add(new Debouncer(0.5, Debouncer.DebounceType.kFalling));
    }

    appliedVolts = talon.getMotorVoltage();
    supplyCurrent = talon.getSupplyCurrent();
    statorCurrent = talon.getStatorCurrent();
    tempCelsius = talon.getDeviceTemp();
    BaseStatusSignal.setUpdateFrequencyForAll(
        10.0, appliedVolts, supplyCurrent, statorCurrent, tempCelsius);

    if (config.positionVelocityUpdateFreqHz > 0.0) {
      position = talon.getPosition();
      velocity = talon.getVelocity();
      BaseStatusSignal.setUpdateFrequencyForAll(
          config.positionVelocityUpdateFreqHz, position, velocity);
      masterRefreshSignals =
          new BaseStatusSignal[] {
            position, velocity, appliedVolts, supplyCurrent, statorCurrent, tempCelsius
          };
    } else {
      position = null;
      velocity = null;
      masterRefreshSignals =
          new BaseStatusSignal[] {appliedVolts, supplyCurrent, statorCurrent, tempCelsius};
    }

    var followerSignalsList = new ArrayList<BaseStatusSignal>();
    followerSignalsList.addAll(followerTemps);
    followerSignalsList.addAll(followerStatorCurrents);
    followerRefreshSignals = followerSignalsList.toArray(BaseStatusSignal[]::new);

    // 仅对开启 Motion Magic 的闭环机构订阅闭环诊断帧，且限频为 10Hz：
    // 兼顾离线 AdvantageScope 曲线排查与 CAN 2.0 负载（避免 50Hz 挤爆总线导致底盘丢帧）。
    if (config.useMotionMagic) {
      closedLoopReference = talon.getClosedLoopReference();
      closedLoopReferenceSlope = talon.getClosedLoopReferenceSlope();
      closedLoopError = talon.getClosedLoopError();
      BaseStatusSignal.setUpdateFrequencyForAll(
          10.0, closedLoopReference, closedLoopReferenceSlope, closedLoopError);
    } else {
      closedLoopReference = null;
      closedLoopReferenceSlope = null;
      closedLoopError = null;
    }
    if (!followers.isEmpty()) {
      // Follower 依赖主电机广播的 DutyCycle / MotorVoltage / TorqueCurrent 状态帧，
      // Phoenix 6 要求不低于 20Hz，这里保持 50Hz 兼顾同步与 CAN 2.0 负载。
      BaseStatusSignal.setUpdateFrequencyForAll(
          50.0, talon.getDutyCycle(), appliedVolts, talon.getTorqueCurrent());
    }

    var devices = new ArrayList<ParentDevice>();
    devices.add(talon);
    devices.addAll(followers);
    // 显式传入 0.0 Hz 关闭未订阅状态帧，彻底消除默认 4Hz 底噪对 CAN 2.0 总线的占用。
    ParentDevice.optimizeBusUtilizationForAll(0.0, devices.toArray(ParentDevice[]::new));
  }

  @Override
  public void updateInputs(MotorIOInputs inputs) {
    // 仅用基础必发状态信号判定主电机在线状态，不让闭环诊断帧状态拉低 inputs.connected。
    // reportError=false 关闭同步 ErrorReportingJNI 刷屏（避免单次 CAN 抖动拖慢主循环 >100ms），
    // 断连统一由 Debouncer + Alert 准确上报。
    var status = BaseStatusSignal.refreshAll(false, masterRefreshSignals);

    inputs.connected = connectedDebounce.calculate(status.isOK());
    boolean posOk =
        position != null
            && position.getStatus().isOK()
            && Double.isFinite(position.getValueAsDouble());
    inputs.positionValid = posOk;
    inputs.positionRad =
        position != null ? Units.rotationsToRadians(position.getValueAsDouble()) : 0.0;
    inputs.velocityRadPerSec =
        velocity != null ? Units.rotationsToRadians(velocity.getValueAsDouble()) : 0.0;
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.tempCelsius = tempCelsius.getValueAsDouble();
    inputs.controlMode = controlMode;
    inputs.voltageSetpoint = voltageSetpoint;
    inputs.velocitySetpointRadPerSec = velocitySetpointRadPerSec;
    inputs.positionSetpointRad = positionSetpointRad;

    if (!followers.isEmpty()) {
      BaseStatusSignal.refreshAll(false, followerRefreshSignals);
      if (inputs.followerTempCelsius.length != followers.size()) {
        inputs.followerTempCelsius = new double[followers.size()];
      }
      if (inputs.followerStatorCurrentAmps.length != followers.size()) {
        inputs.followerStatorCurrentAmps = new double[followers.size()];
      }
      boolean allConnected = true;
      for (int i = 0; i < followers.size(); i++) {
        boolean followerOk =
            followers.get(i).isConnected()
                && followerTemps.get(i).getStatus().isOK()
                && followerStatorCurrents.get(i).getStatus().isOK();
        if (!followerConnectedDebouncers.get(i).calculate(followerOk)) {
          allConnected = false;
        }
        inputs.followerTempCelsius[i] = followerTemps.get(i).getValueAsDouble();
        inputs.followerStatorCurrentAmps[i] = followerStatorCurrents.get(i).getValueAsDouble();
      }
      inputs.allFollowersConnected = allConnected;
    } else {
      inputs.allFollowersConnected = true;
    }

    if (closedLoopReference != null
        && closedLoopReferenceSlope != null
        && closedLoopError != null) {
      var diagStatus =
          BaseStatusSignal.refreshAll(
              false, closedLoopReference, closedLoopReferenceSlope, closedLoopError);
      if (diagStatus.isOK()) {
        inputs.closedLoopReferenceRad =
            Units.rotationsToRadians(closedLoopReference.getValueAsDouble());
        inputs.closedLoopReferenceSlopeRadPerSec =
            Units.rotationsToRadians(closedLoopReferenceSlope.getValueAsDouble());
        inputs.closedLoopErrorRad = Units.rotationsToRadians(closedLoopError.getValueAsDouble());
      }
    } else {
      inputs.closedLoopReferenceRad = 0.0;
      inputs.closedLoopReferenceSlopeRadPerSec = 0.0;
      inputs.closedLoopErrorRad = 0.0;
    }
  }

  @Override
  public void setVoltage(double volts) {
    controlMode = ControlMode.VOLTAGE;
    voltageSetpoint = volts;
    velocitySetpointRadPerSec = 0.0;
    positionSetpointRad = 0.0;
    talon.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void setVelocity(double velocityRadPerSec) {
    controlMode = ControlMode.VELOCITY;
    voltageSetpoint = 0.0;
    velocitySetpointRadPerSec = velocityRadPerSec;
    positionSetpointRad = 0.0;
    double velocityRotPerSec = Units.radiansToRotations(velocityRadPerSec);
    talon.setControl(
        switch (config.closedLoopOutput) {
          case VOLTAGE -> velocityVoltageRequest.withVelocity(velocityRotPerSec);
          case TORQUE_CURRENT_FOC -> velocityTorqueCurrentRequest.withVelocity(velocityRotPerSec);
        });
  }

  @Override
  public void setPosition(double positionRad) {
    controlMode = ControlMode.POSITION;
    voltageSetpoint = 0.0;
    velocitySetpointRadPerSec = 0.0;
    positionSetpointRad = positionRad;
    double positionRotations = Units.radiansToRotations(positionRad);
    if (config.useDynamicMotionMagic) {
      talon.setControl(dynamicPositionRequest(positionRotations));
    } else if (config.useMotionMagic) {
      talon.setControl(
          switch (config.closedLoopOutput) {
            case VOLTAGE -> motionMagicVoltageRequest.withPosition(positionRotations);
            case TORQUE_CURRENT_FOC -> motionMagicTorqueCurrentRequest.withPosition(
                positionRotations);
          });
    } else {
      talon.setControl(
          switch (config.closedLoopOutput) {
            case VOLTAGE -> positionVoltageRequest.withPosition(positionRotations);
            case TORQUE_CURRENT_FOC -> positionTorqueCurrentRequest.withPosition(positionRotations);
          });
    }
  }

  @Override
  public void setNeutralMode(boolean brake) {
    talon.setNeutralMode(brake ? NeutralModeValue.Brake : NeutralModeValue.Coast);
    for (TalonFX follower : followers) {
      follower.setNeutralMode(brake ? NeutralModeValue.Brake : NeutralModeValue.Coast);
    }
  }

  @Override
  public void setEncoderPosition(double positionRad) {
    tryUntilOk(5, () -> talon.setPosition(Units.radiansToRotations(positionRad), 0.25));
  }

  @Override
  public void stop() {
    controlMode = ControlMode.DISABLED;
    voltageSetpoint = 0.0;
    velocitySetpointRadPerSec = 0.0;
    positionSetpointRad = 0.0;
    talon.setControl(voltageRequest.withOutput(0.0));
  }

  @Override
  public double getPositionRot() {
    return position != null ? position.getValueAsDouble() : 0.0;
  }

  @Override
  public double getVelocityRotPerSec() {
    return velocity != null ? velocity.getValueAsDouble() : 0.0;
  }

  @Override
  public void setVelocityRotPerSec(double velocityRotPerSec) {
    controlMode = ControlMode.VELOCITY;
    voltageSetpoint = 0.0;
    velocitySetpointRadPerSec = Units.rotationsToRadians(velocityRotPerSec);
    positionSetpointRad = 0.0;
    talon.setControl(
        switch (config.closedLoopOutput) {
          case VOLTAGE -> velocityVoltageRequest.withVelocity(velocityRotPerSec);
          case TORQUE_CURRENT_FOC -> velocityTorqueCurrentRequest.withVelocity(velocityRotPerSec);
        });
  }

  @Override
  public void setPositionRot(double positionRot) {
    controlMode = ControlMode.POSITION;
    voltageSetpoint = 0.0;
    velocitySetpointRadPerSec = 0.0;
    positionSetpointRad = Units.rotationsToRadians(positionRot);
    if (config.useDynamicMotionMagic) {
      talon.setControl(dynamicPositionRequest(positionRot));
    } else if (config.useMotionMagic) {
      talon.setControl(
          switch (config.closedLoopOutput) {
            case VOLTAGE -> motionMagicVoltageRequest.withPosition(positionRot);
            case TORQUE_CURRENT_FOC -> motionMagicTorqueCurrentRequest.withPosition(positionRot);
          });
    } else {
      talon.setControl(
          switch (config.closedLoopOutput) {
            case VOLTAGE -> positionVoltageRequest.withPosition(positionRot);
            case TORQUE_CURRENT_FOC -> positionTorqueCurrentRequest.withPosition(positionRot);
          });
    }
  }

  /** Builds a Dynamic Motion Magic request to the given position using the live constraints. */
  private ControlRequest dynamicPositionRequest(double positionRot) {
    return switch (config.closedLoopOutput) {
      case VOLTAGE -> dynamicMotionMagicVoltageRequest
          .withPosition(positionRot)
          .withVelocity(dynamicCruiseVelocityRotPerSec)
          .withAcceleration(dynamicAccelerationRotPerSecSq)
          .withJerk(dynamicJerkRotPerSecCubed);
      case TORQUE_CURRENT_FOC -> dynamicMotionMagicTorqueCurrentRequest
          .withPosition(positionRot)
          .withVelocity(dynamicCruiseVelocityRotPerSec)
          .withAcceleration(dynamicAccelerationRotPerSecSq)
          .withJerk(dynamicJerkRotPerSecCubed);
    };
  }

  @Override
  public void setMotionMagicConstraints(
      double cruiseVelocityRotPerSec, double accelerationRotPerSecSq, double jerkRotPerSecCubed) {
    dynamicCruiseVelocityRotPerSec = cruiseVelocityRotPerSec;
    dynamicAccelerationRotPerSecSq = accelerationRotPerSecSq;
    dynamicJerkRotPerSecCubed = jerkRotPerSecCubed;
  }

  @Override
  public void setEncoderPositionRot(double positionRot) {
    tryUntilOk(5, () -> talon.setPosition(positionRot, 0.25));
  }

  private static NeutralModeValue toPhoenixNeutralMode(NeutralMode neutralMode) {
    return switch (neutralMode) {
      case COAST -> NeutralModeValue.Coast;
      case BRAKE -> NeutralModeValue.Brake;
    };
  }

  private static GravityTypeValue toPhoenixGravityMode(GravityMode gravityMode) {
    return switch (gravityMode) {
      case NONE -> GravityTypeValue.Elevator_Static;
      case ELEVATOR_STATIC -> GravityTypeValue.Elevator_Static;
      case ARM_COSINE -> GravityTypeValue.Arm_Cosine;
    };
  }

  private static CANBus createCANBus(String canBus) {
    return canBus.isBlank() ? CANBus.roboRIO() : new CANBus(canBus);
  }
}
