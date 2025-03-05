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
import frc.robot.subsystems.Blinkin;


public class Roller extends SubsystemBase { // Extend SubsystemBase

    public final TalonFX rollerMotor; // Master motor

    private boolean isRunningForward = false;
    private boolean isRunningBackward = false;
    private boolean isMovingBackward = false;
    private boolean isAlgae = false;
    // private boolean isRunningig = false;
    // private Timer watchdogTimer = new Timer();
    private final CANrange CANrange; // Master motor

    public static final Blinkin blinkin = new Blinkin();




    public Roller(){
        rollerMotor = new TalonFX(ElevatorConstants.ROLLER_MOTOR_ID, TunerConstants.kCANBus.getName()); //Pull motor IDs from elevator constants
        TalonFXConfiguration rollerMotorConfig = new TalonFXConfiguration();
        MotorOutputConfigs rollerOutputConfigsMaster = new MotorOutputConfigs();
        rollerOutputConfigsMaster.Inverted = InvertedValue.Clockwise_Positive;
        rollerMotorConfig.withMotorOutput(rollerOutputConfigsMaster);
        rollerMotor.getConfigurator().apply(rollerMotorConfig);
        rollerMotor.setPosition(0);
        CANrange = new CANrange(ElevatorConstants.SENSOR_ID, TunerConstants.kCANBus.getName());
         // Configure the CANrange for basic use
        CANrangeConfiguration configs = new CANrangeConfiguration();
 
 // Write these configs to the CANrange
        CANrange.getConfigurator().apply(configs);

    }
    // public void outputBlah(){
    //     SmartDashboard.putNumber("Output", watchdogTimer.get());
    //     watchdogTimer.reset();
    //     watchdogTimer.start();

    // }


    public void rollerForward(){
        if (isRunningForward) {
            // If already running forward, stop
            isRunningForward = false;
        } else {
            // If not running, start running forward
            isRunningForward = true;
            isRunningBackward = false; //Important: make sure backward is off
        }
        isAlgae = false;
        updateMotor();
    }
    public void rollerAlgae(){
        if (isRunningForward) {
            // If already running forward, stop
            isRunningForward = false;
        } else {
            // If not running, start running forward
            isRunningForward = true;
            isRunningBackward = false; //Important: make sure backward is off
        }
        isAlgae = true;
        updateMotor();
    }

    public void rollerOuttake(){
        if (isRunningBackward) {
            // If already running backward, stop
            isRunningBackward = false;
        } else {
            // If not running, start running backward
            isRunningBackward = true;
            isRunningForward = false;  //Important: make sure forward is off
        }
        isAlgae = false;
        updateMotor();
    }

    public void rollerOuttakeAlgae(){
        if (isRunningBackward) {
            // If already running backward, stop
            isRunningBackward = false;
        } else {
            // If not running, start running backward
            isRunningBackward = true;
            isRunningForward = false;  //Important: make sure forward is off
        }
        isAlgae = true;
        updateMotor();
    }

    public void stopRoller() {
        isRunningForward = false;
        isRunningBackward = false;
        updateMotor();
    }
    public void moveRoller(){
        isMovingBackward = false;
        isRunningForward = false;
        isRunningBackward = false;
        updateMotor();
    }


    private void updateMotor() {
        double motorSpeed = 0.0;
        String rollerStatus = "Stopped";
        if(!isAlgae){
            if (isRunningForward) {
                motorSpeed = ElevatorConstants.FORWARD_ROLLER_SPEED;
                rollerStatus = "Intake";
            } else if (isRunningBackward) {
                motorSpeed = ElevatorConstants.BACKWARD_ROLLER_SPEED;
                rollerStatus = "Outtake";
            }else if (isMovingBackward){
                motorSpeed = -1/4;

            }

        }else{
            if (isRunningForward) {
                motorSpeed = -ElevatorConstants.FORWARD_ROLLER_SPEED_ALGAE;
                rollerStatus = "Intake Algae";
            } else if (isRunningBackward) {
                motorSpeed = ElevatorConstants.BACKWARD_ROLLER_SPEED_ALGAE;
                rollerStatus = "Outtake Algae";
            }else if (isMovingBackward){
                motorSpeed = -1/4;

            }
        }
        rollerMotor.set(motorSpeed);
        SmartDashboard.putString("Roller", rollerStatus);
    }
    public void rollerMotorAutonStartOuttake(){
        rollerMotor.set(ElevatorConstants.BACKWARD_ROLLER_SPEED);
    }
    public void stopRollerMotor(){
        rollerMotor.set(0);
    }
    public void Debug(String value){
        SmartDashboard.putString("Roller value", value);
    }

    @Override
    public void periodic(){
        // Replace with actual sensor value

        // Refresh and print values
        var distance = CANrange.getDistance();

        SmartDashboard.putNumber("Distance", distance.getValueAsDouble());
        SmartDashboard.putNumber("Roller Amps", rollerMotor.getStatorCurrent().getValueAsDouble());


        if ((distance.getValueAsDouble() <= 0.04) && (distance.getValueAsDouble() >= 0.028) && (distance.getValueAsDouble() != 0) && (!isRunningBackward) && (!isAlgae)) {
            stopRoller(); // sensor has detected object
            blinkin.setColor("green");
        }else if ((distance.getValueAsDouble() <= 0.05) && (distance.getValueAsDouble() != 0) && (isRunningBackward) && (!isAlgae)){
            blinkin.setColor("red");
        }

        updateMotor(); // make sure motor state always matches
    }
}



// package frc.robot.subsystems;
// import com.ctre.phoenix6.hardware.TalonFX;
// import com.ctre.phoenix6.configs.TalonFXConfiguration;
// import com.ctre.phoenix6.configs.MotorOutputConfigs;
// import com.ctre.phoenix6.signals.InvertedValue;

// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj2.command.SubsystemBase;

// import frc.robot.constants.ElevatorConstants;
// import frc.robot.generated.TunerConstants;

// public class Roller extends SubsystemBase { // Extend SubsystemBase

//     public final TalonFX rollerMotor; // Master motor

//     public boolean hasPressedForward;
//     public boolean hasPressedBackward;
//     public Roller(){
//         rollerMotor = new TalonFX(ElevatorConstants.ROLLER_MOTOR_ID, TunerConstants.kCANBus.getName()); //Pull motor IDs from elevator constants
//         TalonFXConfiguration rollerMotorConfig = new TalonFXConfiguration();
//         MotorOutputConfigs rollerOutputConfigsMaster = new MotorOutputConfigs();
//         rollerOutputConfigsMaster.Inverted = InvertedValue.Clockwise_Positive; 
//         rollerMotorConfig.withMotorOutput(rollerOutputConfigsMaster);
//         rollerMotor.getConfigurator().apply(rollerMotorConfig);
//         rollerMotor.setPosition(0);

//     }

//     // public void sensorStopMotor(){
//     //     if(sensorValue == 1){
//     //         rollerMotor.set(0);
//     //         hasPressedForward = false;
//     //         hasPressedBackward = false;
//     //     }
//     // }

//     public void rollerForward(){
//         if(!hasPressedForward){
//             //run motor
//             rollerMotor.set(ElevatorConstants.ROLLER_SPEED);
//             SmartDashboard.putString("Roller", "Forward");
//             hasPressedForward = true;
//             hasPressedBackward = false;


//         }else if (hasPressedForward){
//             //stop motor
//             rollerMotor.set(0);
//             SmartDashboard.putString("Roller", "Stopped");
//             hasPressedForward = false;
//             hasPressedBackward = false;

//         }

//     }
//     // public void rollerBackward(){
//     //     if(!hasPressedBackward){
//     //         //run motor
//     //         rollerMotor.set(-ElevatorConstants.ROLLER_SPEED);
//     //         SmartDashboard.putString("Roller", "Backward");
//     //         hasPressedBackward = true;
//     //         hasPressedForward = false;


//     //     }else{
//     //         //stop motor
//     //         rollerMotor.set(0);
//     //         SmartDashboard.putString("Roller", "Stopped");
//     //         hasPressedBackward = false;
//     //         hasPressedForward = false;

//     //     }

//     // }
// }