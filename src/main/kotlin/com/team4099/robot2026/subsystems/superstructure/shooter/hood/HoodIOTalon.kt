package com.team4099.robot2026.subsystems.superstructure.shooter.hood

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.StatusSignal
import com.ctre.phoenix6.configs.Slot0Configs
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import com.team4099.lib.math.clamp
import com.team4099.robot2026.config.constants.AimConstants
import com.team4099.robot2026.config.constants.Constants
import com.team4099.robot2026.config.constants.HoodConstants
import edu.wpi.first.units.measure.AngularAcceleration as WPILibAngularAcceleration
import edu.wpi.first.units.measure.AngularVelocity as WPILibAngularVelocity
import edu.wpi.first.units.measure.Current as WPILibCurrent
import edu.wpi.first.units.measure.Temperature as WPILibTemperature
import edu.wpi.first.units.measure.Voltage as WPILibVoltage
import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.celsius
import org.team4099.lib.units.base.inAmperes
import org.team4099.lib.units.ctreAngularMechanismSensor
import org.team4099.lib.units.derived.AccelerationFeedforward
import org.team4099.lib.units.derived.Angle
import org.team4099.lib.units.derived.DerivativeGain
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.IntegralGain
import org.team4099.lib.units.derived.ProportionalGain
import org.team4099.lib.units.derived.Radian
import org.team4099.lib.units.derived.StaticFeedforward
import org.team4099.lib.units.derived.VelocityFeedforward
import org.team4099.lib.units.derived.Volt
import org.team4099.lib.units.derived.inRotations
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.inVoltsPerRadian
import org.team4099.lib.units.derived.inVoltsPerRadianPerSecond
import org.team4099.lib.units.derived.inVoltsPerRadianPerSecondPerSecond
import org.team4099.lib.units.derived.inVoltsPerRadianSeconds
import org.team4099.lib.units.derived.rotations
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.inDegreesPerSecond
import org.team4099.lib.units.inDegreesPerSecondPerSecond
import org.team4099.lib.units.perSecond

object HoodIOTalon : HoodIO {
  private val Talon = TalonFX(Constants.Hood.MOTOR_ID)
  private val motionMagicControl: MotionMagicVoltage = MotionMagicVoltage(-1000.0)
  private val voltReq = VoltageOut(0.0).withEnableFOC(true)
  private val configs: TalonFXConfiguration = TalonFXConfiguration()
  private val slot0Configs: Slot0Configs = configs.Slot0
  private val Sensor =
      ctreAngularMechanismSensor(Talon, AimConstants.GEAR_RATIO, AimConstants.VOLTAGE_COMPENSATION)

  private var StatorCurrentSignal: StatusSignal<WPILibCurrent>
  private var SupplyCurrentSignal: StatusSignal<WPILibCurrent>
  private var TempSignal: StatusSignal<WPILibTemperature>
  private var VoltageSignal: StatusSignal<WPILibVoltage>
  private var AccelSignal: StatusSignal<WPILibAngularAcceleration>
  private var VelocitySignal: StatusSignal<WPILibAngularVelocity>

  init {
    Talon.clearStickyFaults()

    configs.CurrentLimits.SupplyCurrentLimit = HoodConstants.SUPPLY_CURRENT_LIMIT.inAmperes
    configs.CurrentLimits.StatorCurrentLimit = HoodConstants.STATOR_CURRENT_LIMIT.inAmperes
    configs.CurrentLimits.SupplyCurrentLimitEnable = true
    configs.CurrentLimits.StatorCurrentLimitEnable = true
    configs.MotorOutput.NeutralMode = NeutralModeValue.Coast
    configs.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive

    configs.MotionMagic.MotionMagicCruiseVelocity = HoodConstants.MAX_VELOCITY.inDegreesPerSecond
    configs.MotionMagic.MotionMagicAcceleration =
        HoodConstants.MAX_ACCELERATION.inDegreesPerSecondPerSecond

    Talon.configurator.apply(configs)

    SupplyCurrentSignal = Talon.supplyCurrent
    StatorCurrentSignal = Talon.statorCurrent
    VelocitySignal = Talon.velocity
    TempSignal = Talon.deviceTemp
    VoltageSignal = Talon.motorVoltage
    AccelSignal = Talon.acceleration
  }

  private fun updateSignals() {
    BaseStatusSignal.refreshAll(
        SupplyCurrentSignal,
        StatorCurrentSignal,
        VelocitySignal,
        TempSignal,
        VoltageSignal,
        AccelSignal)
  }

  override fun updateInputs(inputs: HoodIO.HoodInputs) {
    updateSignals()

    inputs.hoodVelocity = Sensor.velocity
    inputs.hoodAcceleration =
        (AccelSignal.valueAsDouble / AimConstants.GEAR_RATIO).rotations.perSecond.perSecond
    inputs.hoodTemperature = TempSignal.valueAsDouble.celsius
    inputs.hoodStatorCurrent = StatorCurrentSignal.valueAsDouble.amps
    inputs.hoodSupplyCurrent = SupplyCurrentSignal.valueAsDouble.amps
    inputs.hoodVoltage = VoltageSignal.valueAsDouble.volts
  }

  override fun configurePID(
      kP: ProportionalGain<Radian, Volt>,
      kI: IntegralGain<Radian, Volt>,
      kD: DerivativeGain<Radian, Volt>
  ) {
    slot0Configs.kP = kP.inVoltsPerRadian
    slot0Configs.kI = kI.inVoltsPerRadianSeconds
    slot0Configs.kD = kD.inVoltsPerRadianPerSecond
    Talon.configurator.apply(slot0Configs)
  }

  override fun configureFF(
      kS: StaticFeedforward<Volt>,
      kV: VelocityFeedforward<Radian, Volt>,
      kA: AccelerationFeedforward<Radian, Volt>
  ) {
    slot0Configs.kS = kS.inVolts
    slot0Configs.kV = kV.inVoltsPerRadianPerSecond
    slot0Configs.kA = kA.inVoltsPerRadianPerSecondPerSecond
    Talon.configurator.apply(slot0Configs)
  }

  override fun setVoltage(voltage: ElectricalPotential) {
    val clampedVoltage =
        clamp(voltage, -AimConstants.VOLTAGE_COMPENSATION, AimConstants.VOLTAGE_COMPENSATION)
    Talon.setControl(voltReq.withOutput(clampedVoltage.inVolts))
  }

  override fun setPosition(position: Angle) {
    Talon.setControl(motionMagicControl.withPosition(Sensor.positionToRawUnits(position)))
  }

  override fun setBrakeMode(brake: Boolean) {
    Talon.setNeutralMode(if (brake) NeutralModeValue.Brake else NeutralModeValue.Coast)
  }

  override fun zeroPivot(zeroPosition: Angle) {
    Talon.setPosition(zeroPosition.inRotations)
  }
}
