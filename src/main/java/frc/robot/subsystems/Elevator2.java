package frc.robot.subsystems;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;


import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.ElevatorConstants;
import frc.robot.generated.TunerConstants;



public class Elevator2 extends SubsystemBase { // Extend SubsystemBase

    public final TalonFX elevatorMotor1;
    public final TalonFX elevatorMotor2;

    // ********** CONFIGURATION **********
    private final double encoderTicksPerInch = ElevatorConstants.ENCODER_TICKS_PER_INCH; // Example value, calibrate this! (includes gear ratio)
    private final double groundHeightInches = ElevatorConstants.GROUND_HEIGHT_INCHES;
    private final double stage1HeightInches = ElevatorConstants.STAGE_1_HEIGHT_INCHES;
    private final double stage2HeightInches = ElevatorConstants.STAGE_2_HEIGHT_INCHES;
    private final double stage3HeightInches = ElevatorConstants.STAGE_3_HEIGHT_INCHES;
    private final double stage4HeightInches = ElevatorConstants.STAGE_4_HEIGHT_INCHES;

    private final double kP = ElevatorConstants.kP;         // TUNE!
    private final double kI = ElevatorConstants.kI;         // TUNE!
    private final double kD = ElevatorConstants.kD;         // TUNE!

    private final double kA = ElevatorConstants.kA;         // TUNE!
    private final double kV = ElevatorConstants.kV;         // TUNE!
    private final double kG = ElevatorConstants.kG;         // TUNE!

    

    private final double kCruiseVelocity = ElevatorConstants.K_CRUISE_VELOCITY; // TUNE! inches per second (SLOWED DOWN for your request)
    private final double kAcceleration = ElevatorConstants.K_ACCELERATION;   // TUNE! inches per second squared (SLOWED DOWN)

    private final double ABSOLUTE_MAX_HEIGHT_INCHES = ElevatorConstants.ABSOLUTE_MAX_HEIGHT_INCHES; // Ensure this is less than actual physical limit
    private final double ABSOLUTE_MIN_HEIGHT_INCHES = 0.0;

    private final double ALLOWABLE_POSITION_ERROR_INCHES = ElevatorConstants.ALLOWABLE_POSITION_ERROR_INCHES; // TUNE!  How close is "close enough"?

    private final double MAX_MOTOR_CURRENT = ElevatorConstants.MAX_MOTOR_CURRENT; //Safe max continuous current for Krakens
    // ********** END CONFIGURATION **********

    public boolean isEncoderValid = true; // Safety flag, disable movement if encoder is bad

    public final Roller roller = new Roller();
    //public final Blinkin blinkin = new Blinkin();


    //CAN Bus watchdog
    private double lastGoodPosition = 0.0;
    private Timer watchdogTimer = new Timer();
    private double targetPositionTicksOverride = 0.0;


    public Elevator2() { // Removed arguments

        elevatorMotor1 = new TalonFX(ElevatorConstants.ELEVATOR_MASTER_MOTOR_ID, TunerConstants.kCANBus.getName()); //Pull motor IDs from elevator constants
        elevatorMotor2 = new TalonFX(ElevatorConstants.ELEVATOR_FOLLOWER_MOTOR_ID, TunerConstants.kCANBus.getName());





        TalonFXConfiguration motorConfigMaster = new TalonFXConfiguration();
        TalonFXConfiguration motorConfigFollower = new TalonFXConfiguration();

        // Configure Motion Magic

        // Create a SoftwareLimitSwitchConfigs object
        SoftwareLimitSwitchConfigs softLimits = new SoftwareLimitSwitchConfigs();
        softLimits.ForwardSoftLimitThreshold = ABSOLUTE_MAX_HEIGHT_INCHES * encoderTicksPerInch;
        softLimits.ReverseSoftLimitThreshold = ABSOLUTE_MIN_HEIGHT_INCHES;
        softLimits.ForwardSoftLimitEnable = true;
        softLimits.ReverseSoftLimitEnable = true;

        // Apply the software limits to the configuration
        motorConfigMaster.withSoftwareLimitSwitch(softLimits);
        motorConfigFollower.withSoftwareLimitSwitch(softLimits);


        // Configure PID
        motorConfigMaster.Slot0.kP = kP;
        motorConfigMaster.Slot0.kI = kI;
        motorConfigMaster.Slot0.kD = kD;
        motorConfigMaster.Slot0.kA = kA;
        motorConfigMaster.Slot0.kV = kV;
        motorConfigMaster.Slot0.kG = kG;

        motorConfigFollower.Slot0.kP = kP;
        motorConfigFollower.Slot0.kI = kI;
        motorConfigFollower.Slot0.kD = kD;
        motorConfigFollower.Slot0.kA = kA;
        motorConfigFollower.Slot0.kV = kV;
        motorConfigFollower.Slot0.kG = kG;

        //Check for this motor working correctly. We'll assume that it doesn't for now and set it correctly
        MotorOutputConfigs motorOutputConfigsMaster = new MotorOutputConfigs();
        motorOutputConfigsMaster.Inverted = InvertedValue.CounterClockwise_Positive; //Assumed the positive output had them going clockwise, this may not be correct and you should check.

        //Then call the apply function for it and set up the other code.
        motorConfigMaster.withMotorOutput(motorOutputConfigsMaster);

        //Create a motor output object and configure
        MotorOutputConfigs motorOutputConfigs = new MotorOutputConfigs();
        motorOutputConfigs.Inverted = InvertedValue.CounterClockwise_Positive;

        //Pass it to the set configuration code
        motorConfigFollower.withMotorOutput(motorOutputConfigs);


        elevatorMotor1.getConfigurator().apply(motorConfigMaster);
        elevatorMotor2.getConfigurator().apply(motorConfigFollower);

        // Configure Motor Neutral Mode to Brake (hold position when stopped)
        elevatorMotor1.setNeutralMode(NeutralModeValue.Brake);
        elevatorMotor2.setNeutralMode(NeutralModeValue.Brake);

        // Set the Follower motor to follow the Master
        // elevatorMotor2.setControl(followerRequest);

        // Reset encoder position
        elevatorMotor1.setPosition(0); // VERY IMPORTANT!  Zero at startup (or after homing)
        elevatorMotor2.setPosition(0);
        watchdogTimer.start();
    }

    public void moveToStage(int stage) {
        // Safety: We are no longer disabling movement if the encoder is bad.
        // if (!isEncoderValid) return;

        double targetPositionInches = 0;

        switch (stage) {
            case 0:
                targetPositionInches = groundHeightInches;
                break;
            case 1:
                targetPositionInches = stage1HeightInches;
                break;
            case 2:
                targetPositionInches = stage2HeightInches;
                break;
            case 3:
                targetPositionInches = stage3HeightInches;
                break;
            case 4:
                targetPositionInches = stage4HeightInches;
                break;
            default:
                System.out.println("Invalid stage requested.");
                return;
        }

        // Convert inches to encoder ticks
        double targetPositionTicks = targetPositionInches * encoderTicksPerInch;
        targetPositionTicksOverride = targetPositionTicks;


        //Command motor to drive to position with voltage output, using slot 0 for PID constants
        //elevatorMotor1.setControl(motionMagicRequest.withPosition(targetPositionTicks));   //uncomment these
        //elevatorMotor2.setControl(motionMagicRequest.withPosition(targetPositionTicks));
    }

    public int getCurrentStage() {
        double currentPositionInches = getCurrentPositionInches();

        if (Math.abs(currentPositionInches - groundHeightInches) < ALLOWABLE_POSITION_ERROR_INCHES) {
            return 0; //Corrected the return to 0
        } else if (Math.abs(currentPositionInches - stage1HeightInches) < ALLOWABLE_POSITION_ERROR_INCHES) {
            return 1;
        } else if (Math.abs(currentPositionInches - stage2HeightInches) < ALLOWABLE_POSITION_ERROR_INCHES) {
            return 2;
        } else if (Math.abs(currentPositionInches - stage3HeightInches) < ALLOWABLE_POSITION_ERROR_INCHES) {
            return 3;
        } else if (Math.abs(currentPositionInches - stage4HeightInches) < ALLOWABLE_POSITION_ERROR_INCHES) {
            return 4;
        } else {
            return -1; // Unknown stage
        }
    }

    public double getCurrentPositionInches() {
        return elevatorMotor1.getPosition().getValueAsDouble() / encoderTicksPerInch; //+ elevatorMotor2.getPosition().getValueAsDouble() / encoderTicksPerInch;
    }

    @Override
    public void periodic() {  //Periodic Subsystem run
        double currentPositionInches = getCurrentPositionInches();

        // Validate encoder position
        if (currentPositionInches > ABSOLUTE_MAX_HEIGHT_INCHES) {
           elevatorMotor1.set(0);
           elevatorMotor2.set(0);
           elevatorMotor1.setNeutralMode(NeutralModeValue.Brake);
           elevatorMotor2.setNeutralMode(NeutralModeValue.Brake);
           // elevatorMotor1.stopMotor();
           // elevatorMotor2.stopMotor();
        }
        else if (currentPositionInches < ABSOLUTE_MIN_HEIGHT_INCHES) {
            elevatorMotor1.set(0);
            elevatorMotor2.set(0);
            elevatorMotor1.setNeutralMode(NeutralModeValue.Brake);
            elevatorMotor2.setNeutralMode(NeutralModeValue.Brake);
            // elevatorMotor1.stopMotor();
            // elevatorMotor2.stopMotor();
        }



        //CAN Bus watchdog
        if(Math.abs(currentPositionInches-lastGoodPosition) > ALLOWABLE_POSITION_ERROR_INCHES && watchdogTimer.get() > 3.0){
            //  System.out.println("ERROR: Elevator position jumped unexpectedly.  Disabling Motor");
            //  elevatorMotor1.set(0);
            //  elevatorMotor2.set(0);
            //  isEncoderValid = false;
        }

        if (elevatorMotor1.getStatorCurrent().getValueAsDouble() > MAX_MOTOR_CURRENT || elevatorMotor2.getStatorCurrent().getValueAsDouble() > MAX_MOTOR_CURRENT) {
            System.out.println("Elevator motor current too high! Disabling.");
            elevatorMotor1.set(0);
            elevatorMotor2.set(0);
          //  isEncoderValid = false;
        }
        // RunCommand(Roller::sensorStopMotor, Roller);

        // Refresh and print these values

        // if((distance.getValueAsDouble() <= 0.05) && (distance.getValueAsDouble() != 0)){
        //     roller.rollerMotor.set(0);
        //     roller.hasPressedForward = false;
        //     roller.hasPressedBackward = false;
        // }
        List<Integer> stageList = Arrays.asList(0, 1, 2, 3, 4);


        if(stageList.contains(getCurrentStage())){
            //blinkin.elevatorOnStage = true;
        }
        // Update last good position and reset the watchdog
        lastGoodPosition = currentPositionInches;
        watchdogTimer.reset();
        watchdogTimer.start();


        // Log data to SmartDashboard for debugging
        SmartDashboard.putNumber("Elevator Position (inches)", currentPositionInches);
        SmartDashboard.putNumber("Elevator Current Stage", getCurrentStage());
        SmartDashboard.putBoolean("Encoder Valid", isEncoderValid);
        SmartDashboard.putNumber("Master Motor Current (Amps)", elevatorMotor1.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Follower Motor Current (Amps)", elevatorMotor2.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("kP", kP);
        SmartDashboard.putNumber("kI", kI);
        SmartDashboard.putNumber("kD", kD);
        SmartDashboard.putNumber("Cruise Velocity (in/s)", kCruiseVelocity);
        SmartDashboard.putNumber("Acceleration (in/s^2)", kAcceleration);
    }

    //Public calls for use with buttons
    public void setGround(){
      moveToStage(0);
      SmartDashboard.putNumber("stage", 0);

    }
    public void setStage1(){
      moveToStage(1);
      SmartDashboard.putNumber("stage", 1);

    }
    public void setStage2(){
        moveToStage(2);
        SmartDashboard.putNumber("stage", 2);

      }
    public void setStage3(){
        moveToStage(3);
        SmartDashboard.putNumber("stage", 3);

      }
    public void setStage4(){
        moveToStage(4);
        SmartDashboard.putNumber("stage", 4);

    }
}

//________________________________________________________________________________________________________________________