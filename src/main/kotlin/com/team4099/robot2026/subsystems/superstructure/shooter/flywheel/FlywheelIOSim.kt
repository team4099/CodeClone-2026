package com.team4099.robot2026.subsystems.superstructure.shooter.flywheel

import com.team4099.lib.math.clamp
import com.team4099.robot2026.config.constants.Constants
import com.team4099.robot2026.config.constants.FlywheelConstants
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.system.plant.LinearSystemId
import edu.wpi.first.wpilibj.simulation.FlywheelSim
import org.team4099.lib.controller.PIDController
import org.team4099.lib.controller.SimpleMotorFeedforward
import org.team4099.lib.units.AngularVelocity
import org.team4099.lib.units.Fraction
import org.team4099.lib.units.base.Second
import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.celsius
import org.team4099.lib.units.base.inSeconds
import org.team4099.lib.units.derived.AccelerationFeedforward
import org.team4099.lib.units.derived.DerivativeGain
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.IntegralGain
import org.team4099.lib.units.derived.ProportionalGain
import org.team4099.lib.units.derived.Radian
import org.team4099.lib.units.derived.StaticFeedforward
import org.team4099.lib.units.derived.VelocityFeedforward
import org.team4099.lib.units.derived.Volt
import org.team4099.lib.units.derived.inKilogramsMeterSquared
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.radians
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.perSecond

object FlywheelIOSim : FlywheelIO {
  private val flywheelSim: FlywheelSim =
      FlywheelSim(
          LinearSystemId.createFlywheelSystem(
              DCMotor.getKrakenX60(2),
              FlywheelConstants.MOMENT_OF_INERTIA.inKilogramsMeterSquared,
              1.0 / FlywheelConstants.GEAR_RATIO,
          ),
          DCMotor.getKrakenX60(2))

  private val flywheelPIDController =
      PIDController(
          FlywheelConstants.PID.SIM_KP, FlywheelConstants.PID.SIM_KI, FlywheelConstants.PID.SIM_KD)

  private var flywheelFFController =
      SimpleMotorFeedforward(
          FlywheelConstants.PID.SIM_KS, FlywheelConstants.PID.SIM_KV, FlywheelConstants.PID.SIM_KA)

  override fun updateInputs(inputs: FlywheelIO.FlywheelInputs) {
    flywheelSim.update(Constants.Universal.LOOP_PERIOD_TIME.inSeconds)
    inputs.flywheelLeaderVelocity = flywheelSim.angularVelocityRadPerSec.radians.perSecond
    inputs.flywheelLeaderAcceleration =
        flywheelSim.angularAccelerationRadPerSecSq.radians.perSecond.perSecond
    inputs.flywheelLeaderVoltage = flywheelSim.inputVoltage.volts
    inputs.flywheelLeaderSupplyCurrent = 0.0.amps
    inputs.flywheelLeaderStatorCurrent = flywheelSim.currentDrawAmps.amps
    inputs.flywheelLeaderTemperature = 0.0.celsius

    inputs.flywheelFollowerVelocity = flywheelSim.angularVelocityRadPerSec.radians.perSecond
    inputs.flywheelFollowerAcceleration =
        flywheelSim.angularAccelerationRadPerSecSq.radians.perSecond.perSecond
    inputs.flywheelFollowerVoltage = flywheelSim.inputVoltage.volts
    inputs.flywheelFollowerSupplyCurrent = 0.0.amps
    inputs.flywheelFollowerStatorCurrent = flywheelSim.currentDrawAmps.amps
    inputs.flywheelFollowerTorqueCurrent = flywheelSim.currentDrawAmps.amps.absoluteValue
    inputs.flywheelFollowerTemperature = 0.0.celsius
  }

  override fun setVoltage(voltage: ElectricalPotential) {
    val clampedVoltage =
        clamp(
            voltage,
            -FlywheelConstants.VOLTAGE_COMPENSATION,
            FlywheelConstants.VOLTAGE_COMPENSATION)
    flywheelSim.setInputVoltage(clampedVoltage.inVolts)
  }

  override fun setVelocity(velocity: AngularVelocity) {
    val pidOutput =
        flywheelPIDController.calculate(
            flywheelSim.angularVelocityRadPerSec.radians.perSecond, velocity)
    val ffOutput =
        flywheelFFController.calculateWithVelocities(
            flywheelSim.angularVelocityRadPerSec.radians.perSecond, velocity)
    setVoltage(pidOutput + ffOutput)
  }

  override fun configurePID(
      kP: ProportionalGain<Fraction<Radian, Second>, Volt>,
      kI: IntegralGain<Fraction<Radian, Second>, Volt>,
      kD: DerivativeGain<Fraction<Radian, Second>, Volt>
  ) {
    flywheelPIDController.setPID(kP, kI, kD)
  }

  override fun configureFF(
      kS: StaticFeedforward<Volt>,
      kV: VelocityFeedforward<Radian, Volt>,
      kA: AccelerationFeedforward<Radian, Volt>
  ) {
    flywheelFFController = SimpleMotorFeedforward(kS, kV, kA)
  }
}
