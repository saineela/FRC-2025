package frc.robot.subsystems;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.hardware.core.CoreCANrange;
import com.ctre.phoenix6.hardware.ParentDevice;

import frc.robot.constants.ElevatorConstants;
import frc.robot.generated.TunerConstants;


public class Roller2 extends SubsystemBase { // Extend SubsystemBase

    public final TalonFX rollerMotor; // Master motor
    public final CANrange CANrange; // Master motor

    public Roller2(){
        rollerMotor = new TalonFX(ElevatorConstants.ROLLER_MOTOR_ID, TunerConstants.kCANBus.getName()); //Pull motor IDs from elevator constants
        TalonFXConfiguration rollerMotorConfig = new TalonFXConfiguration();
        MotorOutputConfigs rollerOutputConfigsMaster = new MotorOutputConfigs();
        rollerOutputConfigsMaster.Inverted = InvertedValue.Clockwise_Positive;
        rollerMotorConfig.withMotorOutput(rollerOutputConfigsMaster);
        rollerMotor.getConfigurator().apply(rollerMotorConfig);
        rollerMotor.setPosition(0);
        CANrange = new CANrange(ElevatorConstants.SENSOR_ID, TunerConstants.kCANBus.getName());
        CANrangeConfiguration configs = new CANrangeConfiguration();
         CANrange.getConfigurator().apply(configs);

    }

}