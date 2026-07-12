package com.team4099.robot2026.config.constants

import org.team4099.lib.units.AngularAcceleration
import org.team4099.lib.units.AngularVelocity
import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.grams
import org.team4099.lib.units.base.inches
import org.team4099.lib.units.base.seconds
import org.team4099.lib.units.derived.degrees
import org.team4099.lib.units.derived.meterSquared
import org.team4099.lib.units.derived.radians
import org.team4099.lib.units.derived.rotations
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.perSecond

object AimConstants {
  val MOTOR_TO_ENCODER_RATIO = (12.0 / 60.0) * (18.0 / 24.0)
  val SENSOR_TO_MECHANISM_RATIO = (12.0 / 90.0)
  val GEAR_RATIO = MOTOR_TO_ENCODER_RATIO * SENSOR_TO_MECHANISM_RATIO

  val SUPPLY_CURRENT_LIMIT = 40.0.amps
  val STATOR_CURRENT_LIMIT = 80.0.amps

  val IDLE_VOLTAGE = 0.0.volts
  val VOLTAGE_COMPENSATION = 12.0.volts

  val MAX_VELOCITY: AngularVelocity = 1000.rotations.perSecond
  val MAX_ACCELERATION: AngularAcceleration = 1000.rotations.perSecond.perSecond
  val AIM_POSITION = 90.degrees
  val AIM_TOLERANCE = 0.25.degrees

  val PIVOT_INERTIA = 0.0.grams.meterSquared
  val PIVOT_LENGTH = 0.0.inches
  val PIVOT_MAX_ANGLE = 270.degrees
  val PIVOT_MIN_ANGLE = -(270.degrees)
  val SIM_VELOCITY = 400.degrees.perSecond
  val SIM_ACCELERATION = 400.degrees.perSecond.perSecond

  object PID {
    val REAL_KP = 1.0.volts / 1.radians
    val REAL_KI = 0.0.volts / (1.radians * 1.seconds)
    val REAL_KD = 0.0.volts / (1.radians / 1.seconds)

    val REAL_KS = 0.0.volts
    val REAL_KV = (1.0 / 3000.0).volts / 1.radians.perSecond
    val REAL_KA = 0.0.volts / 1.radians.perSecond.perSecond

    val SIM_KP = 1.0.volts / 1.radians
    val SIM_KI = 0.0.volts / (1.radians * 1.seconds)
    val SIM_KD = 0.0.volts / (1.radians / 1.seconds)

    val SIM_KS = 0.0.volts
    val SIM_KV = (1.0 / 3000.0).volts / 1.radians.perSecond
    val SIM_KA = 0.0.volts / 1.radians.perSecond.perSecond
  }
}
