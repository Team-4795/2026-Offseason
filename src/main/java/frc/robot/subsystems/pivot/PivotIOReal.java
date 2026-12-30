package frc.robot.subsystems.pivot;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.PhoenixUtil;

public class PivotIOReal implements PivotIO {
  /* general comments:
   * careful with your capitalization and naming
   *
   * TODO:
   * add logged tunables
   * add configure method (for tuning)
   */

  private final TalonFX motor = new TalonFX(PivotConstants.MOTOR_CAN_ID);
  private final CANcoder encoder = new CANcoder(PivotConstants.ENCODER_CAN_ID);
  private TalonFXConfiguration configs = new TalonFXConfiguration();

  private final PositionTorqueCurrentFOC m_request =
      new PositionTorqueCurrentFOC(0).withSlot(0); // we have pro so we can do this
  private double goal = 0.0;

  private final StatusSignal<Angle> position = motor.getPosition(); // rotations
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity(); // rps
  private final StatusSignal<Voltage> voltage = motor.getMotorVoltage();
  private final StatusSignal<Current> current = motor.getTorqueCurrent();

  // i don't even know if these are the right ones
  private final StatusSignal<Double> setpointPos = motor.getClosedLoopReference();
  private final StatusSignal<Double> setpointVel = motor.getClosedLoopReferenceSlope();

  private final LoggedTunableNumber KP = new LoggedTunableNumber("Pivot/kP", PivotConstants.kP);
  private final LoggedTunableNumber KI = new LoggedTunableNumber("Pivot/kI", PivotConstants.kI);
  private final LoggedTunableNumber KD = new LoggedTunableNumber("Pivot/kD", PivotConstants.kD);
  private final LoggedTunableNumber KG = new LoggedTunableNumber("Pivot/kG", PivotConstants.kG);
  private final LoggedTunableNumber KA = new LoggedTunableNumber("Pivot/kA", PivotConstants.kA);
  private final LoggedTunableNumber KS = new LoggedTunableNumber("Pivot/kS", PivotConstants.kS);
  private final LoggedTunableNumber KV = new LoggedTunableNumber("Pivot/kV", PivotConstants.kV);

  public PivotIOReal() {
    BaseStatusSignal.setUpdateFrequencyForAll(
        50, position, velocity, voltage, current, setpointPos, setpointVel);

    configure(); // configure motor

    // configure cancoder
    CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    encoderConfig.MagnetSensor.MagnetOffset = PivotConstants.ENCODER_OFFSET;
    encoder.getConfigurator().apply(encoderConfig);
  }

  @Override
  public void setVoltage(double voltage) {
    motor.setControl(new VoltageOut(voltage));
  }

  @Override
  public void setGoal(double goal) {
    this.goal = goal;
    motor.setControl(m_request.withPosition(goal));
  }

  @Override
  public double getPosition() {
    return position.getValueAsDouble();
  }

  @Override
  public double getVelocity() {
    return velocity.getValueAsDouble();
  }

  @Override
  public void updateInputs(PivotIOInputs inputs) {
    BaseStatusSignal.refreshAll(position, velocity, voltage, current, setpointPos, setpointVel);
    inputs.velocity = velocity.getValueAsDouble();
    inputs.current = current.getValueAsDouble();
    inputs.goal = goal;
    inputs.position = position.getValueAsDouble();
    inputs.voltage = voltage.getValueAsDouble();
    inputs.setpointPos = setpointPos.getValueAsDouble();
    inputs.setpointVel = setpointVel.getValueAsDouble();
  }

  @Override
  public void configure() {
    configs.Audio.BeepOnBoot = true;
    configs.Audio.BeepOnConfig = true;

    // THESE ARE VERY IMPORTANT
    configs.CurrentLimits.StatorCurrentLimit = PivotConstants.STATOR_CURRENT_LIMIT;
    configs.CurrentLimits.SupplyCurrentLimit = PivotConstants.SUPPLY_CURRENT_LIMIT;
    configs.Feedback.SensorToMechanismRatio = PivotConstants.GEARING;

    configs.Slot0.kP = KP.getAsDouble();
    configs.Slot0.kI = KI.getAsDouble();
    configs.Slot0.kD = KD.getAsDouble();
    configs.Slot0.kA = KA.getAsDouble();
    configs.Slot0.kG = KG.getAsDouble();
    configs.Slot0.kS = KS.getAsDouble();
    configs.Slot0.kV = KV.getAsDouble();

    configs.MotorOutput.NeutralMode = NeutralModeValue.Brake;

    PhoenixUtil.tryUntilOk(5, () -> motor.getConfigurator().apply(configs));
  }
}
