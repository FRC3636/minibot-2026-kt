package com.frcteam3636.bunnybots26.subsystems.drivetrain

import com.frcteam3636.bunnybots26.robot.Robot
import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import com.revrobotics.spark.config.SparkMaxConfig
import com.revrobotics.spark.SparkBase.PersistMode
import com.revrobotics.spark.SparkBase.ResetMode
import com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless
import com.revrobotics.spark.config.SparkBaseConfig
import edu.wpi.first.wpilibj2.command.Subsystem
import com.frcteam3636.bunnybots26.Constants
import com.frcteam3636.bunnybots26.subsystems.intake.LoggedIntakeInputs
import com.frcteam3636.bunnybots26.utils.math.millimeters
import com.frcteam3636.bunnybots26.utils.math.rotations
import com.frcteam3636.bunnybots26.utils.math.rotationsPerSecond
import com.frcteam3636.bunnybots26.utils.math.toLinear
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.MecanumDriveKinematics
import edu.wpi.first.math.kinematics.MecanumDriveOdometry
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions
import edu.wpi.first.units.Units.Amps
import edu.wpi.first.wpilibj.XboxController
import edu.wpi.first.wpilibj.drive.MecanumDrive
import edu.wpi.first.wpilibj2.command.Command
import org.team9432.annotation.Logged
import java.util.*
import java.util.logging.Logger
import kotlin.math.*

val WHEEL_RADIUS = 75.millimeters

@Logged
open class IntakeInputs {
    var topLeftMotorVelocity = 0.rotationsPerSecond
    var topLeftMotorPosition = 0.rotations
    var bottomLeftMotorVelocity = 0.rotationsPerSecond
    var bottomLeftMotorPosition = 0.rotations

    var topRightMotorVelocity = 0.rotationsPerSecond
    var topRightMotorPosition = 0.rotations
    var bottomRightMotorVelocity = 0.rotationsPerSecond
    var bottomRightMotorPosition = 0.rotations

    var fieldPose = Pose2d()
}


object Drivetrain : Subsystem {
    var inputs = LoggedIntakeInputs()

    val leftConfig = SparkMaxConfig().apply {
        SparkMaxConfig().apply {
            idleMode(SparkBaseConfig.IdleMode.kBrake)
        }
        inverted(true)
    }
    val rightConfig = SparkMaxConfig().apply{
        SparkMaxConfig().apply {
            idleMode(SparkBaseConfig.IdleMode.kBrake)
        }
        inverted(false)
    }


    private var topLeftMotor = SparkMax(Constants.Drivetrain.MOTOR_LEFT_1, SparkLowLevel.MotorType.kBrushless).apply{
        configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
    }
    private var bottomLeftMotor = SparkMax(Constants.Drivetrain.MOTOR_LEFT_2, SparkLowLevel.MotorType.kBrushless).apply{
        configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
    }

    private var topRightMotor = SparkMax(Constants.Drivetrain.MOTOR_RIGHT_1, SparkLowLevel.MotorType.kBrushless).apply{
        configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
    }
    private var bottomRightMotor = SparkMax(Constants.Drivetrain.MOTOR_RIGHT_2, SparkLowLevel.MotorType.kBrushless).apply{
        configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
    }

    private var drivetrain = MecanumDrive(
        topLeftMotor,
        bottomLeftMotor,
        topRightMotor,
        bottomRightMotor,
    )

    private var kinematics = MecanumDriveKinematics(
        Translation2d(),
        Translation2d(),
        Translation2d(),
        Translation2d()
    )
    private var odometry = MecanumDriveOdometry(
        kinematics,
        Rotation2d(),
        MecanumDriveWheelPositions()
    )

    fun driveWithController(controller: XboxController): Command =
        run {
            drivetrain.driveCartesian(controller.leftX, controller.leftY, controller.rightX)
        }

    override fun periodic() {
        inputs.topLeftMotorVelocity = topLeftMotor.encoder.velocity.rotationsPerSecond
        inputs.topLeftMotorPosition = topLeftMotor.encoder.position.rotations
        inputs.bottomLeftMotorVelocity = bottomLeftMotor.encoder.velocity.rotationsPerSecond
        inputs.bottomLeftMotorPosition = bottomLeftMotor.encoder.position.rotations
        inputs.topRightMotorVelocity = topRightMotor.encoder.velocity.rotationsPerSecond
        inputs.topRightMotorPosition = topRightMotor.encoder.position.rotations
        inputs.bottomRightMotorVelocity = bottomRightMotor.encoder.velocity.rotationsPerSecond
        inputs.bottomRightMotorPosition = bottomRightMotor.encoder.position.rotations

        odometry.update(TODO(), MecanumDriveWheelPositions(
            inputs.topLeftMotorPosition.toLinear(WHEEL_RADIUS),
            inputs.topRightMotorPosition.toLinear(WHEEL_RADIUS),
            inputs.bottomLeftMotorPosition.toLinear(WHEEL_RADIUS),
            inputs.bottomRightMotorPosition.toLinear(WHEEL_RADIUS),
        ))
        inputs.fieldPose = odometry.poseMeters

        org.littletonrobotics.junction.Logger.recordOutput("DrivetrainInputs", inputs)
    }
}