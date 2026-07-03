package com.team4099.robot2026.subsystems.superstructure.shooter.flywheel

import com.ctre.phoenix6.SignalLogger
import com.team4099.lib.logging.LoggedTunableValue
import com.team4099.robot2026.config.constants.FlywheelConstants
import com.team4099.robot2026.subsystems.superstructure.Request
import com.team4099.robot2026.util.ControlledByStateMachine
import com.team4099.robot2026.util.CustomLogger
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Voltage as WPILibVoltage
import edu.wpi.first.wpilibj.RobotBase
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Mechanism
import java.util.function.Consumer
import org.team4099.lib.units.AngularVelocity
import org.team4099.lib.units.LinearVelocity
import org.team4099.lib.units.base.Length
import org.team4099.lib.units.base.Time
import org.team4099.lib.units.derived.Angle
import org.team4099.lib.units.derived.ElectricalPotential
import org.team4099.lib.units.derived.degrees
import org.team4099.lib.units.derived.inVolts
import org.team4099.lib.units.derived.rotations
import org.team4099.lib.units.derived.volts
import org.team4099.lib.units.inRotationsPerMinute
import org.team4099.lib.units.inRotationsPerSecond
import org.team4099.lib.units.perSecond

class Flywheel(private val io: FlywheelIO) : ControlledByStateMachine() {
    val inputs = FlywheelIO.FlywheelInputs()
    var flywheelVoltageTarget: ElectricalPotential = 0.0.volts
        private set

    var flywheelVelocityTarget: AngularVelocity = 0.0.degrees.perSecond
        private set

    val isAtTargetedVelocity: Boolean
        get() =
            (currentRequest is Request.FlywheelRequest.TargetVelocity &&
                    (inputs.flywheelLeaderVelocity - flywheelVelocityTarget).absoluteValue <
                    FlywheelConstants.FLYWHEEL_TOLERANCE)

    var currentState: FlywheelState = FlywheelState.UNINITIALIZED
    var currentRequest: Request.FlywheelRequest = Request.FlywheelRequest.Idle()
        set(value) {
            when (value) {
                is Request.FlywheelRequest.OpenLoop -> {
                    flywheelVoltageTarget = value.shooterVoltage
                }

                is Request.FlywheelRequest.TargetVelocity -> {
                    flywheelVelocityTarget = value.targetVelocity
                }

                else -> {}
            }
            field = value
        }

    val flywheelTestVel =
        LoggedTunableValue(
            "Flywheel/testLaunchSpeedRotPerSec",
            FlywheelConstants.VELOCITIES.MIN_LAUNCH_VELOCITY,
            Pair({ it.inRotationsPerSecond }, { it.rotations.perSecond })
        )

    private val m_sysIdRoutine =
        SysIdRoutine(
            SysIdRoutine.Config(
                null, // Use default ramp rate (1 V/s)
                Volts.of(4.0), // Reduce dynamic step voltage to 4 to prevent brownout
                null, // Use default timeout (10 s)
                // Log state with Phoenix SignalLogger class
                Consumer { state: SysIdRoutineLog.State? ->
                    run {
                        SignalLogger.writeString("state", state.toString())
                        CustomLogger.recordOutput("Flywheel/sysIdState", state.toString())
                    }
                }),
            Mechanism(
                { volts: WPILibVoltage ->
                    currentRequest = Request.FlywheelRequest.OpenLoop(volts.`in`(Volts).volts)
                },
                null,
                object : SubsystemBase("Flywheel") {})
        )

    init {
        if (RobotBase.isReal()) {
            io.configurePID(
                FlywheelConstants.PID.REAL_KP,
                FlywheelConstants.PID.REAL_KI,
                FlywheelConstants.PID.REAL_KD
            )
            io.configureFF(
                FlywheelConstants.PID.REAL_KS,
                FlywheelConstants.PID.REAL_KV,
                FlywheelConstants.PID.REAL_KA
            )
        } else {
            io.configurePID(
                FlywheelConstants.PID.SIM_KP, FlywheelConstants.PID.SIM_KI, FlywheelConstants.PID.SIM_KD
            )
            io.configureFF(
                FlywheelConstants.PID.SIM_KS, FlywheelConstants.PID.SIM_KV, FlywheelConstants.PID.SIM_KA
            )
        }
    }

    override fun onLoop() {
        io.updateInputs(inputs)
        CustomLogger.processInputs("Flywheel", inputs)
        CustomLogger.recordOutput(
            "Flywheel/targetAngularVelocityRPM", flywheelVelocityTarget.inRotationsPerMinute
        )
        CustomLogger.recordOutput("Flywheel/targetVoltage", flywheelVoltageTarget.inVolts)
        CustomLogger.recordOutput("Flywheel/currentState", currentState)
        CustomLogger.recordOutput("Flywheel/currentRequest", currentRequest.javaClass.simpleName)
        CustomLogger.recordOutput("Flywheel/isAtTargetedVelocity", isAtTargetedVelocity)

        var nextState = currentState

        when (currentState) {
            FlywheelState.UNINITIALIZED -> {
                nextState = fromFlywheelRequestToState(currentRequest)
            }

            FlywheelState.OPEN_LOOP -> {
                io.setVoltage(flywheelVoltageTarget)
                nextState = fromFlywheelRequestToState(currentRequest)
            }

            FlywheelState.TARGET_VELOCITY -> {
                io.setVelocity(flywheelVelocityTarget)
                nextState = fromFlywheelRequestToState(currentRequest)
            }

            FlywheelState.IDLE -> {
                flywheelVelocityTarget = FlywheelConstants.VELOCITIES.IDLE_VELOCITY
                io.setVelocity(FlywheelConstants.VELOCITIES.IDLE_VELOCITY)
                nextState = fromFlywheelRequestToState(currentRequest)
            }
        }
        currentState = nextState
    }

    fun sysIdQuasistatic(direction: SysIdRoutine.Direction): Command {
        return m_sysIdRoutine.quasistatic(direction)
    }

    fun sysIdDynamic(direction: SysIdRoutine.Direction): Command {
        return m_sysIdRoutine.dynamic(direction)
    }

    companion object {
        enum class FlywheelState {
            UNINITIALIZED,
            IDLE,
            OPEN_LOOP,
            TARGET_VELOCITY
        }

        inline fun fromFlywheelRequestToState(request: Request.FlywheelRequest): FlywheelState {
            return when (request) {
                is Request.FlywheelRequest.TargetVelocity -> FlywheelState.TARGET_VELOCITY
                is Request.FlywheelRequest.OpenLoop -> FlywheelState.OPEN_LOOP
                is Request.FlywheelRequest.Idle -> FlywheelState.IDLE
            }
        }

        data class CalculatedLaunchData(
            val distanceToTarget: Length,
            val launchVelocity: LinearVelocity,
            val timeOfFlight: Time,
            val wantedRotation: Angle
        )
    }
}