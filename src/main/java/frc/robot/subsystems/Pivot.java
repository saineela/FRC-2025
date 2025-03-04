package frc.robot.subsystems;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.constants.ElevatorConstants;
import frc.robot.generated.TunerConstants;

public class Pivot extends SubsystemBase { // Extend SubsystemBase

    public final TalonFX pivotMotor; // Master motor
    // public final DutyCycleEncoder pivotEncoder; // Master motor
    private double desiredRotations;
    private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0);

    private final double encoderTicksPerInch = ElevatorConstants.PIVOT_ENCODER_TICKS_PER_INCH; // Example value, calibrate this! (includes gear ratio)

    private final double kCruiseVelocity = ElevatorConstants.PIVOT_K_CRUISE_VELOCITY; // TUNE! inches per second (SLOWED DOWN for your request)
    private final double kAcceleration = ElevatorConstants.PIVOT_K_ACCELERATION;   // TUNE! inches per second squared (SLOWED DOWN)

    private final double kP = ElevatorConstants.pivot_kP;         // TUNE!
    private final double kI = ElevatorConstants.pivot_kI;         // TUNE!
    private final double kD = ElevatorConstants.pivot_kD;         // TUNE!


    public Pivot(){
        // pivotEncoder = new DutyCycleEncoder(3, 20.0, ElevatorConstants.PIVOT_ENCODER_ZERO_VALUE);
        pivotMotor = new TalonFX(ElevatorConstants.PIVOT_MOTOR_ID, TunerConstants.kCANBus.getName()); //Pull motor IDs from elevator constants
        TalonFXConfiguration pivotMotorConfig = new TalonFXConfiguration();

        pivotMotorConfig.MotionMagic.MotionMagicCruiseVelocity = kCruiseVelocity * encoderTicksPerInch;
        pivotMotorConfig.MotionMagic.MotionMagicAcceleration = kAcceleration * encoderTicksPerInch;

        pivotMotorConfig.Slot0.kP = kP;
        pivotMotorConfig.Slot0.kI = kI;
        pivotMotorConfig.Slot0.kD = kD;
        pivotMotorConfig.Slot0.kV = 0.15;

        MotorOutputConfigs pivotOutputConfigsMaster = new MotorOutputConfigs();


        pivotOutputConfigsMaster.Inverted = InvertedValue.CounterClockwise_Positive;
        pivotMotorConfig.withMotorOutput(pivotOutputConfigsMaster);
        pivotMotor.getConfigurator().apply(pivotMotorConfig);
                // Configure Motor Neutral Mode to Brake (hold position when stopped)
        pivotMotor.setNeutralMode(NeutralModeValue.Brake);
        pivotMotor.setPosition(0);
    }


    //--------------------------------------------------------------
    // public void moveup(){ //Dpad-up
    //     if (testingmotor < 20){
    //         testingmotor++;
    //         pivotMotor.setControl(motionMagicRequest.withPosition(testingmotor));
    //     }
    //     else {
    //         System.out.println("Reached maximum motor value 20");
    //     }
    // }
    
    // public void movedown(){ //Dpad-down
    //     if (testingmotor > 2){
    //         testingmotor--;
    //         pivotMotor.setControl(motionMagicRequest.withPosition(testingmotor)); //11.302001953125
    //     }
    //     else {
    //         System.out.println("Reached minimum motor value 2");
    //     }
    // }
    //--------------------------------------------------------------
    public void rotationTop(){ //Dpad-right
        SmartDashboard.putString("Pivot Stage", "Rotating to Top");
        pivotMotor.setControl(motionMagicRequest.withPosition(8)); //11.302001953125
        //SmartDashboard.putString("actualval","11.302001953125");
        //pivotMotor.setControl(motionMagicRequest.withPosition((ElevatorConstants.DEGREES_TOP_CORAL/360 * 50))); //11.302001953125
        desiredRotations = ElevatorConstants.DEGREES_TOP_CORAL/360;
    }

    public void rotationMiddle(){ //Dpad-left
        SmartDashboard.putString("Pivot Stage", "Rotating to Middle");
        pivotMotor.setControl(motionMagicRequest.withPosition(0)); //1.419921875
        //SmartDashboard.putString("actualval","1.419921875");
        //pivotMotor.setControl(motionMagicRequest.withPosition(ElevatorConstants.DEGREES_MIDDLE_CORAL/360 * 500)); //1.419921875
        desiredRotations = ElevatorConstants.DEGREES_MIDDLE_CORAL/360;
    }

    public void rotationAlgaeIntake(){ //Dpad-down
        SmartDashboard.putString("Pivot Stage", "Rotating to Algae Intake");
        pivotMotor.setControl(motionMagicRequest.withPosition(20)); //17.885498046875
        //pivotMotor.setControl(motionMagicRequest.withPosition(ElevatorConstants.DEGREES_ALGAE/360 * 50)); //
        desiredRotations = ElevatorConstants.DEGREES_ALGAE/360;
    }
    public void rotationAlgaeOuttake(){ //Dpad-Up
        SmartDashboard.putString("Pivot Stage", "Rotating to Algae Outtake");
        pivotMotor.setControl(motionMagicRequest.withPosition(4)); //17.885498046875
        //SmartDashboard.putString("actualval","17.885498046875");

        //pivotMotor.setControl(motionMagicRequest.withPosition(ElevatorConstants.DEGREES_ALGAE_SCORING/360 * 50)); //17.885498046875
        desiredRotations = ElevatorConstants.DEGREES_ALGAE_SCORING/360;
    }

    

    private void updateMotor() {
        // double motorSpeed = 0.0;
        // String pivotStatus = "Stopped";

        // if (isRunningForward) {
        //     motorSpeed = ElevatorConstants.FORWARD_PIVOT_SPEED;
        //     pivotStatus = "Forward";
        // } else if (isRunningBackward) {
        //     motorSpeed = ElevatorConstants.BACKWARD_pivot_SPEED;
        //     pivotStatus = "Backward";
        // }

        // pivotMotor.set(motorSpeed);
        // SmartDashboard.putString("pivot", pivotStatus);
    }

    @Override
    public void periodic(){
        // if(Math.abs(pivotEncoder.get() - desiredRotations) > ElevatorConstants.errorInDegrees/360){
        //     pivotMotor.setPosition(pivotMotor.getPosition().getValueAsDouble() + (desiredRotations - pivotEncoder.get()) * ElevatorConstants.limitSpeed);
        // }
        SmartDashboard.putNumber("PivotEncoder in degrees", pivotMotor.getPosition().getValueAsDouble()/17.4*120);
        SmartDashboard.putNumber("PivotEncoder", pivotMotor.getPosition().getValueAsDouble());

        SmartDashboard.putNumber("PivotAmps", pivotMotor.getStatorCurrent().getValueAsDouble());

        //SmartDashboard.putNumber("motionmagicconversion", (motionMagicRequest.getPositionMeasure()).toDegrees()); //this is the line

    }

    public void initialize(){
        // if(Math.abs(pivotEncoder.get()) > ElevatorConstants.errorInDegrees/360)
        //     pivotMotor.setControl(motionMagicRequest.withPosition(pivotMotor.getPosition().getValueAsDouble() - pivotEncoder.get()));{
        //     // pivotMotor.setPosition(pivotMotor.getPosition().getValueAsDouble() + (desiredRotations - pivotEncoder.get()) * ElevatorConstants.limitSpeed);
        // }
        pivotMotor.setPosition(0);

    }
    

    
}