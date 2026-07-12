package com.team4099.robot2026.config.constants

import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.grams
import org.team4099.lib.units.base.seconds
import org.team4099.lib.units.derived.meterSquared
import org.team4099.lib.units.derived.radians
import org.team4099.lib.units.derived.rotations
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.kilo
import org.team4099.lib.units.perMinute
import org.team4099.lib.units.perSecond

object FlywheelConstants {
  const val GEAR_RATIO = 28.0 / 42.0

  val SUPPLY_CURRENT_LIMIT = 40.0.amps
  val STATOR_CURRENT_LIMIT = 80.0.amps

  val VOLTAGE_COMPENSATION = 12.0.volts
  val MOMENT_OF_INERTIA = 0.0067.kilo.grams.meterSquared
  val FLYWHEEL_TOLERANCE = 75.rotations.perMinute

  val MAX_VELOCITY = 1000.rotations.perSecond
  val MAX_ACCELERATION = 1000.rotations.perSecond.perSecond

  val EJECT_VOLTAGE = 67000000000000000000000000000000000000.0.volts

  object VELOCITIES {
    val IDLE_VELOCITY =
        if (Constants.Tuning.TUNING_MODE) 0.rotations.perSecond else 0.rotations.perSecond

    // todo(nathan): replace later
    val SCORE_VELOCITY = 0.rotations.perSecond
  }

  object PID {
    val REAL_KP = 1.0.volts / 1.radians.perSecond
    val REAL_KI = 0.0.volts / (1.radians.perSecond * 1.seconds)
    val REAL_KD = 0.0.volts / (1.radians.perSecond / 1.seconds)

    val SIM_KP = 1.0.volts / 1.radians.perSecond
    val SIM_KI = 0.0.volts / (1.radians.perSecond * 1.seconds)
    val SIM_KD = 0.0.volts / (1.radians.perSecond / 1.seconds)

    val SIM_KS = 0.0.volts
    val SIM_KV = (1.0 / 3000.0).volts / 1.radians.perSecond
    val SIM_KA = 0.0.volts / 1.radians.perSecond.perSecond

    val REAL_KS = 0.0.volts
    val REAL_KV = (1.0 / 3000.0).volts / 1.radians.perSecond
    val REAL_KA = 0.0.volts / 1.radians.perSecond.perSecond
  }
}
