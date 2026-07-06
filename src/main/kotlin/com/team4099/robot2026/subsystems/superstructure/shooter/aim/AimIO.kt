package com.team4099.robot2026.subsystems.superstructure.shooter.aim

import org.littletonrobotics.junction.LogTable
import org.littletonrobotics.junction.inputs.LoggableInputs
import org.team4099.lib.units.base.Temperature
import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.celsius
import org.team4099.lib.units.base.inAmperes
import org.team4099.lib.units.base.inCelsius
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
import org.team4099.lib.units.derived.degrees
import org.team4099.lib.units.derived.inDegrees
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.radians
import org.team4099.lib.units.derived.rotations
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.inDegreesPerSecond
import org.team4099.lib.units.inDegreesPerSecondPerSecond
import org.team4099.lib.units.perMinute
import org.team4099.lib.units.perSecond

interface AimIO {
  class AimInputs : LoggableInputs {
    var aimVelocity = 0.0.rotations.perMinute
    var aimAcceleration = 0.0.rotations.perMinute.perMinute
    var aimAngle = 0.0.radians
    var aimVoltage = 0.0.volts
    var aimStatorCurrent = 0.0.amps
    var aimSupplyCurrent = 0.0.amps
    var aimTemperature: Temperature = 0.0.celsius

    override fun fromLog(table: LogTable) {
      table.get("AimVoltage", aimVoltage.inVolts).let { aimVoltage = it.volts }
      table.get("AimStatorCurrent", aimStatorCurrent.inAmperes).let { aimStatorCurrent = it.amps }
      table.get("AimSupplyCurrent", aimSupplyCurrent.inAmperes).let { aimSupplyCurrent = it.amps }
      table.get("AimTemperatureCelsius", aimTemperature.inCelsius).let {
        aimTemperature = it.celsius
      }
      table.get("AimVelocityDPS", aimVelocity.inDegreesPerSecond).let {
        aimVelocity = it.degrees.perSecond
      }
      table.get("AimAccelerationDPSPS", aimAcceleration.inDegreesPerSecondPerSecond).let {
        aimAcceleration = it.degrees.perSecond.perSecond
      }
      table.get("AimAngleDegrees", aimAngle.inDegrees).let { aimAngle = it.radians }
    }

    override fun toLog(table: LogTable) {
      table.put("AimVoltage", aimVoltage.inVolts)
      table.put("AimStatorCurrent", aimStatorCurrent.inAmperes)
      table.put("AimSupplyCurrent", aimSupplyCurrent.inAmperes)
      table.put("AimTemperature", aimTemperature.inCelsius)
      table.put("AimVelocityDPS", aimVelocity.inDegreesPerSecond)
      table.put("AimAccelerationDPSPS", aimAcceleration.inDegreesPerSecondPerSecond)
      table.put("AimAngleDegrees", aimAngle.inDegrees)
    }
  }

  fun updateInputs(inputs: AimInputs) {}

  fun setPosition(position: Angle) {}

  fun zeroPivot(zeroPosition: Angle) {}

  fun setBrakeMode(brake: Boolean) {}

  fun setVoltage(voltage: ElectricalPotential) {}

  fun configurePID(
      kP: ProportionalGain<Radian, Volt>,
      kI: IntegralGain<Radian, Volt>,
      kD: DerivativeGain<Radian, Volt>
  ) {}

  fun configureFF(
      kS: StaticFeedforward<Volt>,
      kV: VelocityFeedforward<Radian, Volt>,
      kA: AccelerationFeedforward<Radian, Volt>,
  ) {}
}
