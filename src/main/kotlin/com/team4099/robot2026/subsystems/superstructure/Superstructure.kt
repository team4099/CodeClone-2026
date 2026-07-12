package com.team4099.robot2026.subsystems.superstructure

import com.team4099.lib.hal.Clock
import com.team4099.robot2026.config.constants.AimConstants
import com.team4099.robot2026.config.constants.FeederConstants
import com.team4099.robot2026.config.constants.FlywheelConstants
import com.team4099.robot2026.config.constants.HoodConstants
import com.team4099.robot2026.config.constants.IndexerConstants
import com.team4099.robot2026.config.constants.IntakeConstants
import com.team4099.robot2026.subsystems.drivetrain.Drive
import com.team4099.robot2026.subsystems.superstructure.Request.IntakeRollerRequest
import com.team4099.robot2026.subsystems.superstructure.Request.SuperstructureRequest
import com.team4099.robot2026.subsystems.superstructure.feeder.Feeder
import com.team4099.robot2026.subsystems.superstructure.indexer.Indexer
import com.team4099.robot2026.subsystems.superstructure.intake.LinearIntake
import com.team4099.robot2026.subsystems.superstructure.intake.rollers.IntakeRollers
import com.team4099.robot2026.subsystems.superstructure.shooter.aim.Aim
import com.team4099.robot2026.subsystems.superstructure.shooter.flywheel.Flywheel
import com.team4099.robot2026.subsystems.superstructure.shooter.hood.Hood
import com.team4099.robot2026.subsystems.vision.Vision
import com.team4099.robot2026.util.CustomLogger
import edu.wpi.first.wpilibj.smartdashboard.Field2d
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.team4099.lib.units.base.inMilliseconds

class Superstructure(
    private val drivetrain: Drive,
    private val vision: Vision,
    private val aim: Aim,
    private val feeder: Feeder,
    private val flywheel: Flywheel,
    private val hood: Hood,
    private val indexer: Indexer,
    private val intakeRollers: IntakeRollers,
    private val lintake: LinearIntake
) : SubsystemBase() {
  var currentState: SuperstructureStates = SuperstructureStates.UNINITIALIZED
    private set

  var currentRequest: SuperstructureRequest = SuperstructureRequest.Idle()

  val field = Field2d()

  init {
    SmartDashboard.putData("Field", field)
  }

  override fun periodic() {
    val startTime = Clock.epochTime

    field.robotPose = drivetrain.pose.pose2d

    val aimStartTime = Clock.epochTime
    aim.onLoop()
    CustomLogger.recordOutput(
        "LoggedRobot/Subsystems/AimLoopTimeMS", (Clock.epochTime - aimStartTime).inMilliseconds)

    val feederStartTime = Clock.epochTime
    feeder.onLoop()
    CustomLogger.recordOutput(
        "LoggedRobot/Subsystems/FeederLoopTimeMS",
        (Clock.epochTime - feederStartTime).inMilliseconds)

    val flywheelStartTime = Clock.epochTime
    flywheel.onLoop()
    CustomLogger.recordOutput(
        "LoggedRobot/Subsystems/FlywheelLoopTimeMS",
        (Clock.epochTime - flywheelStartTime).inMilliseconds)

    val hoodStartTime = Clock.epochTime
    hood.onLoop()
    CustomLogger.recordOutput(
        "LoggedRobot/Subsystems/HoodLoopTimeMS", (Clock.epochTime - hoodStartTime).inMilliseconds)

    val indexerStartTime = Clock.epochTime
    indexer.onLoop()
    CustomLogger.recordOutput(
        "LoggedRobot/Subsystems/IndexerLoopTimeMS",
        (Clock.epochTime - indexerStartTime).inMilliseconds)

    val intakeRollersStartTime = Clock.epochTime
    intakeRollers.onLoop()
    CustomLogger.recordOutput(
        "LoggedRobot/Subsystems/IntakeRollersLoopTimeMS",
        (Clock.epochTime - intakeRollersStartTime).inMilliseconds)

    val lintakeStartTime = Clock.epochTime
    lintake.onLoop()
    CustomLogger.recordOutput(
        "LoggedRobot/Subsystems/LintakeLoopTimeMS",
        (Clock.epochTime - lintakeStartTime).inMilliseconds)

    var nextState = currentState

    when (currentState) {
      SuperstructureStates.UNINITIALIZED -> {
        nextState = SuperstructureStates.IDLE
      }
      SuperstructureStates.IDLE -> {
        aim.currentRequest = Request.AimRequest.Idle()
        feeder.currentRequest = Request.FeederRequest.Idle()
        flywheel.currentRequest = Request.FlywheelRequest.Idle()
        hood.currentRequest = Request.HoodRequest.Idle()
        indexer.currentRequest = Request.IndexerRequest.Idle()
        intakeRollers.currentRequest = IntakeRollerRequest.Idle()
        lintake.currentRequest = Request.LintakeRequest.Idle()

        nextState =
            when (currentRequest) {
              is SuperstructureRequest.Intake -> SuperstructureStates.INTAKING
              is SuperstructureRequest.Eject -> SuperstructureStates.EJECT
              is SuperstructureRequest.Score -> SuperstructureStates.SCORING
              is SuperstructureRequest.ScoreAndIntake -> SuperstructureStates.SCORING_AND_INTAKING
              else -> currentState
            }
      }
      SuperstructureStates.INTAKING -> {
        intakeRollers.currentRequest =
            IntakeRollerRequest.OpenLoop(IntakeConstants.RollerIntakeConstants.INTAKING_VOLTAGE)
        lintake.currentRequest =
            Request.LintakeRequest.ClosedLoop(IntakeConstants.LinearIntakeConstants.INTAKE_POSITION)

        aim.currentRequest = Request.AimRequest.Idle()
        indexer.currentRequest = Request.IndexerRequest.Idle()
        hood.currentRequest = Request.HoodRequest.Idle()
        feeder.currentRequest = Request.FeederRequest.Idle()
        flywheel.currentRequest = Request.FlywheelRequest.Idle()

        if (currentRequest is SuperstructureRequest.Idle) nextState = SuperstructureStates.IDLE
        if (currentRequest is SuperstructureRequest.Eject) nextState = SuperstructureStates.EJECT
        if (currentRequest is SuperstructureRequest.ScoreAndIntake)
            nextState = SuperstructureStates.SCORING_AND_INTAKING
      }
      SuperstructureStates.SCORING -> {
        aim.currentRequest = Request.AimRequest.TargetingPosition(AimConstants.AIM_POSITION)
        hood.currentRequest = Request.HoodRequest.TargetingPosition(HoodConstants.AIM_POSITION)
        flywheel.currentRequest =
            Request.FlywheelRequest.TargetVelocity(FlywheelConstants.VELOCITIES.SCORE_VELOCITY)

        intakeRollers.currentRequest = IntakeRollerRequest.Idle()
        lintake.currentRequest = Request.LintakeRequest.Idle()

        if (flywheel.isAtTargetedVelocity) {
          indexer.currentRequest = Request.IndexerRequest.OpenLoop(IndexerConstants.SCORING_VOLTAGE)
          feeder.currentRequest = Request.FeederRequest.OpenLoop(FeederConstants.OPEN_LOOP_VOLTAGE)
        }

        if (currentRequest is SuperstructureRequest.Idle) nextState = SuperstructureStates.IDLE
        if (currentRequest is SuperstructureRequest.Eject) nextState = SuperstructureStates.EJECT
        if (currentRequest is SuperstructureRequest.Intake)
            nextState = SuperstructureStates.INTAKING
        if (currentRequest is SuperstructureRequest.ScoreAndIntake)
            nextState = SuperstructureStates.SCORING_AND_INTAKING
      }
      SuperstructureStates.SCORING_AND_INTAKING -> {
        aim.currentRequest = Request.AimRequest.TargetingPosition(AimConstants.AIM_POSITION)
        hood.currentRequest = Request.HoodRequest.TargetingPosition(HoodConstants.AIM_POSITION)
        flywheel.currentRequest =
            Request.FlywheelRequest.TargetVelocity(FlywheelConstants.VELOCITIES.SCORE_VELOCITY)
        if (flywheel.isAtTargetedVelocity) {
          indexer.currentRequest = Request.IndexerRequest.OpenLoop(IndexerConstants.SCORING_VOLTAGE)
          feeder.currentRequest = Request.FeederRequest.OpenLoop(FeederConstants.OPEN_LOOP_VOLTAGE)
        }
        intakeRollers.currentRequest =
            IntakeRollerRequest.OpenLoop(IntakeConstants.RollerIntakeConstants.INTAKING_VOLTAGE)
        lintake.currentRequest =
            Request.LintakeRequest.ClosedLoop(IntakeConstants.LinearIntakeConstants.INTAKE_POSITION)

        if (currentRequest is SuperstructureRequest.Idle) nextState = SuperstructureStates.IDLE
        if (currentRequest is SuperstructureRequest.Eject) nextState = SuperstructureStates.EJECT
        if (currentRequest is SuperstructureRequest.Intake)
            nextState = SuperstructureStates.INTAKING
        if (currentRequest is SuperstructureRequest.Score) nextState = SuperstructureStates.SCORING
      }
      SuperstructureStates.EJECT -> {
        lintake.currentRequest =
            Request.LintakeRequest.ClosedLoop(IntakeConstants.LinearIntakeConstants.EJECT_POSITION)
        intakeRollers.currentRequest =
            Request.IntakeRollerRequest.OpenLoop(
                IntakeConstants.RollerIntakeConstants.EJECT_VOLTAGE)
        indexer.currentRequest =
            Request.IndexerRequest.OpenLoop(IndexerConstants.SideRollerConstants.EJECT_VOLTAGE)
        feeder.currentRequest = Request.FeederRequest.OpenLoop(FeederConstants.EJECT_VOLTAGE)
        flywheel.currentRequest = Request.FlywheelRequest.OpenLoop(FlywheelConstants.EJECT_VOLTAGE)
        when (currentRequest) {
          is SuperstructureRequest.Idle -> nextState = SuperstructureStates.IDLE
          is SuperstructureRequest.Intake -> nextState = SuperstructureStates.INTAKING
          is SuperstructureRequest.Score -> nextState = SuperstructureStates.SCORING
          is SuperstructureRequest.ScoreAndIntake ->
              nextState = SuperstructureStates.SCORING_AND_INTAKING
          else -> {}
        }
      }
    }

    currentState = nextState

    CustomLogger.recordOutput(
        "LoggedRobot/Subsystems/SuperstructureLoopTimeMS",
        (Clock.epochTime - startTime).inMilliseconds)
  }

  fun requestIdleCommand(): Command {
    val returnCommand = runOnce { currentRequest = SuperstructureRequest.Idle() }
    returnCommand.name = "RequestIdleCommand"
    return returnCommand
  }

  fun requestIntakeCommand(): Command {
    val returnCommand = runOnce { currentRequest = SuperstructureRequest.Intake() }
    returnCommand.name = "RequestIntakingCommand"
    return returnCommand
  }

  fun requestScoreCommand(): Command {
    val returnCommand = runOnce { currentRequest = SuperstructureRequest.Score() }
    returnCommand.name = "RequestShootingCommand"
    return returnCommand
  }

  fun requestScoreAndIntakeCommand(): Command {
    val returnCommand = runOnce { currentRequest = SuperstructureRequest.ScoreAndIntake() }
    returnCommand.name = "RequestScoringAndIntakingCommand"
    return returnCommand
  }

  fun requestEjectCommand(): Command {
    val returnCommand = runOnce { currentRequest = SuperstructureRequest.Eject() }
    returnCommand.name = "RequestEjectCommand"
    return returnCommand
  }

  companion object {
    enum class SuperstructureStates {
      UNINITIALIZED,
      IDLE,
      INTAKING,
      SCORING,
      SCORING_AND_INTAKING,
      EJECT,
    }
  }
}
