package com.team4099.robot2026.subsystems.superstructure.shooter.aim

import com.team4099.lib.math.clamp
import com.team4099.robot2026.config.constants.AimConstants
import com.team4099.robot2026.config.constants.Constants
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim
import org.team4099.lib.controller.ProfiledPIDController
import org.team4099.lib.controller.TrapezoidProfile
import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.inMeters
import org.team4099.lib.units.base.inSeconds
import org.team4099.lib.units.derived.Angle
import org.team4099.lib.units.derived.DerivativeGain
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.IntegralGain
import org.team4099.lib.units.derived.ProportionalGain
import org.team4099.lib.units.derived.Radian
import org.team4099.lib.units.derived.Volt
import org.team4099.lib.units.derived.inKilogramsMeterSquared
import org.team4099.lib.units.derived.inRadians
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.radians
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.perSecond

object AimIOSim : AimIO {

  private val aimSim: SingleJointedArmSim =
      SingleJointedArmSim(
          DCMotor.getKrakenX44(1),
          1.0 / AimConstants.GEAR_RATIO,
          AimConstants.PIVOT_INERTIA.inKilogramsMeterSquared,
          AimConstants.PIVOT_LENGTH.inMeters,
          AimConstants.PIVOT_MIN_ANGLE.inRadians,
          AimConstants.PIVOT_MAX_ANGLE.inRadians,
          false,
          0.0)

  private val aimPIDController =
      ProfiledPIDController(
          AimConstants.PID.SIM_KP,
          AimConstants.PID.SIM_KI,
          AimConstants.PID.SIM_KD,
          TrapezoidProfile.Constraints(AimConstants.SIM_VELOCITY, AimConstants.SIM_ACCELERATION))

  private var pivotAppliedVoltage = 0.0.volts

  override fun updateInputs(inputs: AimIO.AimInputs) {
    aimSim.update(Constants.Universal.LOOP_PERIOD_TIME.inSeconds)

    inputs.aimAcceleration = 0.radians.perSecond.perSecond
    inputs.aimVelocity = aimSim.velocityRadPerSec.radians.perSecond
    inputs.aimAngle = aimSim.angleRads.radians
    inputs.aimSupplyCurrent = 0.0.amps
    inputs.aimStatorCurrent = aimSim.currentDrawAmps.amps
    inputs.aimVoltage = pivotAppliedVoltage
  }

  override fun setVoltage(voltage: ElectricalPotential) {
    val clampedVoltage =
        clamp(voltage, -AimConstants.VOLTAGE_COMPENSATION, AimConstants.VOLTAGE_COMPENSATION)
    aimSim.setInputVoltage(clampedVoltage.inVolts)
  }

  override fun setPosition(position: Angle) {
    val feedback = aimPIDController.calculate(aimSim.angleRads.radians, position)
    setVoltage(feedback)
  }

  override fun zeroPivot(zeroPosition: Angle) {}

  override fun configurePID(
      kP: ProportionalGain<Radian, Volt>,
      kI: IntegralGain<Radian, Volt>,
      kD: DerivativeGain<Radian, Volt>
  ) {
    aimPIDController.setPID(kP, kI, kD)
  }
}
