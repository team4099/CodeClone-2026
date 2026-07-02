package com.team4099.robot2026.subsystems.superstructure.shooter.hood

import com.team4099.lib.math.clamp
import com.team4099.robot2026.config.constants.HoodConstants
import com.team4099.robot2026.config.constants.Constants
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.system.plant.LinearSystemId
import edu.wpi.first.wpilibj.simulation.FlywheelSim
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim
import org.team4099.lib.controller.PIDController
import org.team4099.lib.controller.ProfiledPIDController
import org.team4099.lib.controller.SimpleMotorFeedforward
import org.team4099.lib.controller.TrapezoidProfile
import org.team4099.lib.units.Fraction
import org.team4099.lib.units.base.Second
import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.inMeters
import org.team4099.lib.units.base.inSeconds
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
import org.team4099.lib.units.derived.inKilogramsMeterSquared
import org.team4099.lib.units.derived.inRadians
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.radians
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.perSecond

object HoodIOSim : HoodIO {
  private val hoodSim: SingleJointedArmSim =
    SingleJointedArmSim(DCMotor.getKrakenX44(1), 1.0/ HoodConstants.GEAR_RATIO, HoodConstants.PIVOT_INERTIA.inKilogramsMeterSquared,
      HoodConstants.PIVOT_LENGTH.inMeters, HoodConstants.PIVOT_MIN_ANGLE.inRadians, HoodConstants.PIVOT_MAX_ANGLE.inRadians, false, 0.0)

  private val armPIDController = ProfiledPIDController(HoodConstants.PID.SIM_KP, HoodConstants.PID.SIM_KI,
    HoodConstants.PID.SIM_KD, TrapezoidProfile.Constraints(HoodConstants.SIM_VELOCITY, HoodConstants.SIM_ACCELERATION))

  private var pivotAppliedVoltage = 0.0.volts

  override fun updateInputs(inputs: HoodIO.HoodInputs) {
    hoodSim.update(Constants.Universal.LOOP_PERIOD_TIME.inSeconds)

    inputs.hoodPosition = hoodSim.angleRads.radians
    inputs.hoodVelocity = hoodSim.velocityRadPerSec.radians.perSecond
    inputs.hoodPosition = 0.0.radians
    inputs.hoodSupplyCurrent = 0.0.amps
    inputs.hoodStatorCurrent = hoodSim.currentDrawAmps.amps
    inputs.hoodTorqueCurrent = hoodSim.currentDrawAmps.amps.absoluteValue
    inputs.hoodVoltage = pivotAppliedVoltage
  }

  override fun setVoltage(voltage: ElectricalPotential) {
    val clampedVoltage =
        clamp(voltage, -HoodConstants.VOLTAGE_COMPENSATION, HoodConstants.VOLTAGE_COMPENSATION)
    hoodSim.setInputVoltage(clampedVoltage.inVolts)
  }

  override fun setPosition(position: Angle) {
    val feedback = armPIDController.calculate(hoodSim.angleRads.radians, position)
      setVoltage(feedback)
  }

  override fun configurePID(
      kP: ProportionalGain<Radian, Volt>,
      kI: IntegralGain<Radian, Volt>,
      kD: DerivativeGain<Radian, Volt>
  ) {
    armPIDController.setPID(kP, kI, kD)
  }
  override fun zeroPivot(zeroPosition: Angle) {}


}
