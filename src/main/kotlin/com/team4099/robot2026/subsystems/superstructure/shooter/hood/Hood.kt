package com.team4099.robot2026.subsystems.superstructure.shooter.hood

import com.team4099.robot2026.config.constants.HoodConstants
import com.team4099.robot2026.subsystems.superstructure.Request
import com.team4099.robot2026.util.ControlledByStateMachine
import com.team4099.robot2026.util.CustomLogger
import edu.wpi.first.wpilibj.RobotBase
import org.team4099.lib.units.derived.Angle
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.inDegrees
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.volts

class Hood(private val io: HoodIO) : ControlledByStateMachine() {
  val inputs = HoodIO.HoodInputs()

  var pivotPositionTarget: Angle = HoodConstants.PIVOT_MIN_ANGLE
    private set

  var pivotVoltageTarget: ElectricalPotential = 0.0.volts
    private set

  var pivotZero: Angle = HoodConstants.PIVOT_MIN_ANGLE
    private set

  var currentState: HoodState = HoodState.UNINITIALIZED

  var currentRequest: Request.HoodRequest = Request.HoodRequest.ZeroPivot()
    set(value) {
      when (value) {
        is Request.HoodRequest.Idle -> {
          pivotVoltageTarget = HoodConstants.IDLE_VOLTAGE
        }
        is Request.HoodRequest.ZeroPivot -> {
          pivotZero = value.zeroPosition
        }
        is Request.HoodRequest.OpenLoop -> {
          pivotVoltageTarget = value.pivotVoltage
        }
        is Request.HoodRequest.TargetingPosition -> {
          pivotPositionTarget = value.pivotPosition
        }
      }
      field = value
    }

  val isAtTargetPosition: Boolean
    get() =
        currentRequest is Request.HoodRequest.TargetingPosition &&
            (inputs.hoodPosition - pivotPositionTarget).absoluteValue <=
                HoodConstants.HOOD_TOLERANCE

  init {
    if (RobotBase.isReal()) {
      io.configurePID(
          HoodConstants.PID.REAL_KP, HoodConstants.PID.REAL_KI, HoodConstants.PID.REAL_KD)
      io.configureFF(
          HoodConstants.PID.REAL_KS, HoodConstants.PID.REAL_KV, HoodConstants.PID.REAL_KA)
    } else {
      io.configurePID(HoodConstants.PID.SIM_KP, HoodConstants.PID.SIM_KI, HoodConstants.PID.SIM_KD)
      io.configureFF(HoodConstants.PID.SIM_KS, HoodConstants.PID.SIM_KV, HoodConstants.PID.SIM_KA)
    }
  }

  override fun onLoop() {
    io.updateInputs(inputs)
    CustomLogger.processInputs("hood", inputs)

    CustomLogger.recordOutput("hood/currentState", currentState.toString())
    CustomLogger.recordOutput("hood/currentRequest", currentRequest.javaClass.simpleName)

    CustomLogger.recordOutput("hood/pivotTargetPositionDegrees", pivotPositionTarget.inDegrees)
    CustomLogger.recordOutput("hood/pivotTargetVoltage", pivotVoltageTarget.inVolts)

    CustomLogger.recordOutput("hood/isAtTargetPosition", isAtTargetPosition)

    var nextState: HoodState
    when (currentState) {
      HoodState.UNINITIALIZED -> {
        nextState = fromRequestToState(currentRequest)
      }
      HoodState.ZEROING_PIVOT -> {
        io.zeroPivot(pivotZero)
        nextState = fromRequestToState(currentRequest)
      }
      HoodState.IDLE -> {
        io.setVoltage(HoodConstants.IDLE_VOLTAGE)
        nextState = fromRequestToState(currentRequest)
      }
      HoodState.OPEN_LOOP -> {
        io.setVoltage(pivotVoltageTarget)
        nextState = fromRequestToState(currentRequest)
      }
      HoodState.TARGETING_POSITION -> {
        io.setPosition(pivotPositionTarget)
        nextState = fromRequestToState(currentRequest)
      }
    }

    currentState = nextState
  }

  companion object {
    enum class HoodState {
      UNINITIALIZED,
      ZEROING_PIVOT,
      IDLE,
      TARGETING_POSITION,
      OPEN_LOOP
    }

    inline fun fromRequestToState(request: Request.HoodRequest): HoodState {
      return when (request) {
        is Request.HoodRequest.ZeroPivot -> HoodState.ZEROING_PIVOT
        is Request.HoodRequest.Idle -> HoodState.IDLE
        is Request.HoodRequest.OpenLoop -> HoodState.OPEN_LOOP
        is Request.HoodRequest.TargetingPosition -> HoodState.TARGETING_POSITION
      }
    }
  }
}
