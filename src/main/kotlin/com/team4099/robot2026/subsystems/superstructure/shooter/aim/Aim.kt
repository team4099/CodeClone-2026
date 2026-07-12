package com.team4099.robot2026.subsystems.superstructure.shooter.aim

import com.team4099.robot2026.config.constants.AimConstants
import com.team4099.robot2026.subsystems.superstructure.Request
import com.team4099.robot2026.util.ControlledByStateMachine
import com.team4099.robot2026.util.CustomLogger
import edu.wpi.first.wpilibj.RobotBase
import org.team4099.lib.units.derived.Angle
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.inDegrees
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.volts

class Aim(private val io: AimIO) : ControlledByStateMachine() {
  val inputs = AimIO.AimInputs()

  var turretPositionTarget: Angle = AimConstants.PIVOT_MIN_ANGLE
    private set

  var turretVoltageTarget: ElectricalPotential = 0.0.volts
    private set

  var turretZero: Angle = AimConstants.PIVOT_MIN_ANGLE
    private set

  var currentState: AimState = AimState.UNINITIALIZED

  var currentRequest: Request.AimRequest = Request.AimRequest.ZeroPivot()
    set(value) {
      when (value) {
        is Request.AimRequest.Idle -> {
          turretVoltageTarget = AimConstants.IDLE_VOLTAGE
        }
        is Request.AimRequest.OpenLoop -> {
          turretVoltageTarget = value.pivotVoltage
        }
        is Request.AimRequest.TargetingPosition -> {
          turretPositionTarget = value.pivotPosition
        }
        is Request.AimRequest.ZeroPivot -> {
          turretZero = value.zeroPosition
        }
      }
      field = value
    }

  val isAtTargetPosition: Boolean
    get() =
        currentRequest is Request.AimRequest.TargetingPosition &&
            (inputs.aimAngle - turretPositionTarget).absoluteValue <= AimConstants.AIM_TOLERANCE

  init {
    if (RobotBase.isReal()) {
      io.configurePID(AimConstants.PID.REAL_KP, AimConstants.PID.REAL_KI, AimConstants.PID.REAL_KD)
      io.configureFF(AimConstants.PID.REAL_KS, AimConstants.PID.REAL_KV, AimConstants.PID.REAL_KA)
    } else {
      io.configurePID(AimConstants.PID.SIM_KP, AimConstants.PID.SIM_KI, AimConstants.PID.SIM_KD)
      io.configureFF(AimConstants.PID.SIM_KS, AimConstants.PID.SIM_KV, AimConstants.PID.SIM_KA)
    }
  }

  override fun onLoop() {
    io.updateInputs(inputs)
    CustomLogger.processInputs("aim", inputs)

    CustomLogger.recordOutput("aim/currentState", currentState.toString())
    CustomLogger.recordOutput("aim/currentRequest", currentRequest.javaClass.simpleName)

    CustomLogger.recordOutput("aim/pivotTargetPositionDegrees", turretPositionTarget.inDegrees)
    CustomLogger.recordOutput("aim/pivotTargetVoltage", turretVoltageTarget.inVolts)

    CustomLogger.recordOutput("aim/isAtTargetPosition", isAtTargetPosition)

    var nextState: AimState
    when (currentState) {
      AimState.UNINITIALIZED -> {
        nextState = fromRequestToState(currentRequest)
      }
      AimState.ZEROING_PIVOT -> {
        io.zeroPivot(turretZero)
        nextState = fromRequestToState(currentRequest)
      }
      AimState.IDLE -> {
        io.setVoltage(AimConstants.IDLE_VOLTAGE)
        nextState = fromRequestToState(currentRequest)
      }
      AimState.OPEN_LOOP -> {
        io.setVoltage(turretVoltageTarget)
        nextState = fromRequestToState(currentRequest)
      }
      AimState.TARGETING_POSITION -> {
        io.setPosition(turretPositionTarget)
        nextState = fromRequestToState(currentRequest)
      }
    }

    currentState = nextState
  }

  companion object {
    enum class AimState {
      UNINITIALIZED,
      ZEROING_PIVOT,
      IDLE,
      OPEN_LOOP,
      TARGETING_POSITION
    }

    inline fun fromRequestToState(request: Request.AimRequest): AimState {
      return when (request) {
        is Request.AimRequest.ZeroPivot -> AimState.ZEROING_PIVOT
        is Request.AimRequest.Idle -> AimState.IDLE
        is Request.AimRequest.OpenLoop -> AimState.OPEN_LOOP
        is Request.AimRequest.TargetingPosition -> AimState.TARGETING_POSITION
      }
    }
  }
}
