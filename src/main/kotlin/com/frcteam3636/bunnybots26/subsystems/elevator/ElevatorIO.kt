package com.frcteam3636.bunnybots26.subsystems.elevator
import com.frcteam3636.bunnybots26.REVMotorController
import com.frcteam3636.bunnybots26.utils.math.meters
import com.frcteam3636.bunnybots26.utils.math.metersPerSecond
import com.frcteam3636.bunnybots26.utils.math.amps
import com.revrobotics.spark.SparkBase.PersistMode
import com.revrobotics.spark.SparkBase.ResetMode
import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import com.revrobotics.spark.config.SparkMaxConfig
import org.team9432.annotation.Logged


@Logged
open class ElevatorInputs {
    var height = 0.meters
    var current = 0.amps
    var velocity = 0.metersPerSecond
}

class ElevatorIO {
    val config = SparkMaxConfig().apply {
        inverted(true) //is it supposed to be true or false
    }

    private val elevatorMotor = SparkMax(REVMotorController.ElevatorMotor.num, SparkLowLevel.MotorType.kBrushless)

    init {
            elevatorMotor.configure(config, ResetMode.kResetSafeParameters,PersistMode.kPersistParameters)
    }
    // forgot to push aaaaaa
}
