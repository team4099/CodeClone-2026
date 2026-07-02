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
import org.team4099.lib.units.derived.radians
import org.team4099.lib.units.derived.volts

class Aim (private val io: AimIO): ControlledByStateMachine() {
  val inputs = AimIO.AimInputs()

  var pivotPositionTarget: Angle = AimConstants.PIVOT_MIN_ANGLE
    private set

  var pivotVoltageTarget: ElectricalPotential = 0.0.volts
    private set

  var pivotZero: Angle = AimConstants.PIVOT_MIN_ANGLE
    private set

  var currentState: AimState = AimState.UNINITIALIZED

  var currentRequest: Request.AimRequest = Request.AimRequest.ZeroPivot()
    set(value) {
      when (value) {
        is Request.AimRequest.OpenLoop -> {
          pivotVoltageTarget = value.pivotVoltage
        }
        is Request.AimRequest.TargetingPosition -> {
          pivotPositionTarget = value.pivotPosition
        }
        is Request.AimRequest.ZeroPivot -> {
          pivotZero = value.zeroPosition
        }
      }
      field = value
    }

  val isAtTargetPosition: Boolean get() = currentRequest is Request.AimRequest.TargetingPosition && (inputs.aimAngle - pivotPositionTarget).absoluteValue <= 0.radians

  init {
    if (RobotBase.isReal()) {
      io.configurePID(
        AimConstants.PID.REAL_KP,
        AimConstants.PID.REAL_KI,
        AimConstants.PID.REAL_KD
      )
      io.configureFF(
        AimConstants.PID.REAL_KS,
        AimConstants.PID.REAL_KV,
        AimConstants.PID.REAL_KA
      )
    }
  }


    override fun onLoop() {
      io.updateInputs(inputs)
      CustomLogger.processInputs("aim", inputs)

      CustomLogger.recordOutput("aim/currentState", currentState.toString())
      CustomLogger.recordOutput("aim/currentRequest", currentRequest.javaClass.simpleName)

      var nextState: AimState
      CustomLogger.recordOutput("aim/pivotTargetPosition", pivotPositionTarget.inDegrees)
      CustomLogger.recordOutput("aim/pivotTargetVoltage", pivotVoltageTarget.inVolts)

      CustomLogger.recordOutput("aim/isAtTargetPosition", isAtTargetPosition)

      when (currentState) {
        AimState.UNINITIALIZED -> {
          nextState = fromRequestToState(currentRequest)
        }

        AimState.ZEROING_PIVOT -> {
          io.zeroPivot(pivotZero)
          currentRequest = Request.AimRequest.OpenLoop(0.volts)
          nextState = fromRequestToState(currentRequest)
        }

        AimState.OPEN_LOOP -> {
          io.setVoltage(pivotVoltageTarget)
          nextState = fromRequestToState(currentRequest)
        }

        AimState.TARGETING_POSITION -> {
          io.setPosition(pivotPositionTarget)
          nextState = fromRequestToState(currentRequest)
        }
      }

      currentState = nextState
    }
    fun setBrakeMode(brake: Boolean) {
     io.setBrakeMode(brake)
    }


    companion object {
      enum class AimState {
        UNINITIALIZED,
        ZEROING_PIVOT,
        TARGETING_POSITION,
        OPEN_LOOP
      }

      inline fun fromRequestToState(request: Request.AimRequest): AimState {
        return when (request) {
          is Request.AimRequest.ZeroPivot -> AimState.ZEROING_PIVOT
          is Request.AimRequest.OpenLoop -> AimState.OPEN_LOOP
          is Request.AimRequest.TargetingPosition -> AimState.TARGETING_POSITION
        }
      }
    }
  }


