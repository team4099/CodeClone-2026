package com.team4099.robot2026.subsystems.superstructure

import com.team4099.robot2026.config.constants.AimConstants
import com.team4099.robot2026.config.constants.HoodConstants
import edu.wpi.first.units.measure.AngularVelocity
import org.team4099.lib.units.derived.Angle
import org.team4099.lib.units.derived.ElectricalPotential

sealed interface Request {
  sealed interface SuperstructureRequest : Request {}

  sealed interface AimRequest : Request {
    class OpenLoop(val pivotVoltage: ElectricalPotential) : AimRequest

    class TargetingPosition(val pivotPosition: Angle) : AimRequest

    class ZeroPivot(val zeroPosition: Angle = AimConstants.PIVOT_MIN_ANGLE) : AimRequest
  }
  sealed interface HoodRequest : Request {
    class OpenLoop(val pivotVoltage: ElectricalPotential) : HoodRequest

    class TargetingPosition(val pivotPosition: Angle) : HoodRequest

    class ZeroPivot(val zeroPosition: Angle = HoodConstants.PIVOT_MIN_ANGLE) : HoodRequest
  }
  sealed interface FlywheelRequest : Request {
    class OpenLoop(val shooterVoltage: ElectricalPotential) : FlywheelRequest

    class TargetVelocity(val targetVelocity: AngularVelocity) : FlywheelRequest

    class Idle : FlywheelRequest
  }
}


