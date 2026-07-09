package com.team4099.robot2026.subsystems.superstructure

import com.team4099.robot2026.config.constants.AimConstants
import com.team4099.robot2026.config.constants.HoodConstants
import org.team4099.lib.units.AngularVelocity
import org.team4099.lib.units.base.Length
import org.team4099.lib.units.derived.Angle
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.degrees
import org.team4099.lib.units.perSecond
import org.team4099.lib.units.derived.ElectricalPotential

sealed interface Request {
  sealed interface SuperstructureRequest : Request {}

  sealed interface AimRequest : Request {
    class Idle : AimRequest

    class OpenLoop(val pivotVoltage: ElectricalPotential) : AimRequest

    class TargetingPosition(val pivotPosition: Angle) : AimRequest

    class ZeroPivot(val zeroPosition: Angle = AimConstants.PIVOT_MIN_ANGLE) : AimRequest
  }

  sealed interface HoodRequest : Request {
    class Idle : HoodRequest

    class OpenLoop(val pivotVoltage: ElectricalPotential) : HoodRequest

    class TargetingPosition(val pivotPosition: Angle) : HoodRequest

    class ZeroPivot(val zeroPosition: Angle = HoodConstants.PIVOT_MIN_ANGLE) : HoodRequest
  }

  sealed interface FlywheelRequest : Request {
    class OpenLoop(val shooterVoltage: ElectricalPotential) : FlywheelRequest

    class TargetVelocity(val targetVelocity: AngularVelocity = 0.0.degrees.perSecond) :
        FlywheelRequest

    class Idle : FlywheelRequest
  }

    sealed interface IndexerRequest : Request {
    class Idle() : IndexerRequest

    class OpenLoop(val voltage: ElectricalPotential) : IndexerRequest
  }

  sealed interface FeederRequest : Request {
    class Idle() : FeederRequest

    class OpenLoop(val voltage: ElectricalPotential) : FeederRequest
  }

  sealed interface IntakeRollerRequest : Request {
    class Idle() : IntakeRollerRequest

    class OpenLoop(val voltage: ElectricalPotential) : IntakeRollerRequest
  }

  sealed interface LintakeRequest : Request {
    class Idle() : LintakeRequest

    class OpenLoop(val voltage: ElectricalPotential) : LintakeRequest

    class ClosedLoop(val position: Length) : LintakeRequest
  }
}
