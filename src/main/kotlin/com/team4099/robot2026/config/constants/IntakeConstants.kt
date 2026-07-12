package com.team4099.robot2026.config.constants

import org.team4099.lib.units.base.amps
import org.team4099.lib.units.base.grams
import org.team4099.lib.units.base.inches
import org.team4099.lib.units.base.meters
import org.team4099.lib.units.base.seconds
import org.team4099.lib.units.derived.meterSquared
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.kilo
import org.team4099.lib.units.milli
import org.team4099.lib.units.perSecond

object IntakeConstants {
  object LintakePID {
    val SIM_KP = 0.0.volts / 1.inches
    val SIM_KI = 0.0.volts / (1.inches * 1.seconds)
    val SIM_KD = 0.0.volts / (1.inches.perSecond)

    val REAL_KP = 0.0.volts / 1.inches
    val REAL_KI = 0.0.volts / (1.inches * 1.seconds)
    val REAL_KD = 0.0.volts / (1.inches.perSecond)

    val SIM_KS = 0.0.volts

    val REAL_KS = 0.0.volts
  }

  object LinearIntakeConstants {
    val STATOR_CURRENT_LIMIT = 40.0.amps
    val SUPPLY_CURRENT_LIMIT = 40.0.amps
    val IDLE_VOLTAGE = 0.0.volts
    val GEAR_RATIO: Double = (1.0 / 4.0) * (18.0 / 30.0) * (10.0 / 27.0)
    val VOLTAGE_COMPENSATION = 12.0.volts
    val DIAMETER = (38.89375 * 2.0).milli.meters
    val MAX_ACCELERATION = 0.0.inches.perSecond.perSecond
    val MAX_VELOCITY = 0.0.inches.perSecond
    val LINTAKE_MASS = 6803.89.grams
    val INTAKE_POSITION = 6.7.inches
    val EJECT_POSITION = 4.1.inches
    val OPEN_LOOP_VOLTAGE = 3.0.volts
  }

  object LintakePosConstants {

    val FORWARD_EXTENSION_LIM = 14.5.inches
    val BACKMOST_EXTENSION_LIM = 0.0.inches
    val POSITION_TOLERANCE = 0.25.inches
    val START_POSITION = 0.0.inches
  }

  object RollerIntakeConstants {
    val IDLE_VOLTAGE = 0.0.volts
    val INTAKING_VOLTAGE = 12.0.volts
    val STATOR_CURRENT_LIMIT = 40.0.amps
    val SUPPLY_CURRENT_LIMIT = 40.0.amps
    val GEAR_RATIO = (16.0 / 58.0) * (58.0 / 34.0) * (34.0 / 48.0)
    val VOLTAGE_COMPENSATION = 12.0.volts
    val MOMENT_OF_INERTIA = 0.0001.kilo.grams.meterSquared
    val EJECT_VOLTAGE = 271.0.volts
  }
}
