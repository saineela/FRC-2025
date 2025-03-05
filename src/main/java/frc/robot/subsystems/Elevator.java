package frc.robot.subsystems;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import com.ctre.phoenix6.SignalLogger;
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

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog.State;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.constants.ElevatorConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Blinkin;



public class Elevator extends SubsystemBase { // Extend SubsystemBase

    public final TalonFX elevatorMotorMaster; // Master motor
    public final TalonFX elevatorMotorFollower; // Follower motor



    // ********** CONFIGURATION **********
    private final double encoderTicksPerInch = ElevatorConstants.ENCODER_TICKS_PER_INCH; // Example value, calibrate this! (includes gear ratio)
    private final double groundHeightInches = ElevatorConstants.GROUND_HEIGHT_INCHES;
    private final double stage1HeightInches = ElevatorConstants.STAGE_1_HEIGHT_INCHES;
    private final double stage2HeightInches = ElevatorConstants.STAGE_2_HEIGHT_INCHES;
    private final double stage3HeightInches = ElevatorConstants.STAGE_3_HEIGHT_INCHES;
    private final double stage4HeightInches = ElevatorConstants.STAGE_4_HEIGHT_INCHES;
    private final double stage5HeightInches = ElevatorConstants.STAGE_5_HEIGHT_INCHES;


    private final double kP = ElevatorConstants.kP;         // TUNE!
    private final double kI = ElevatorConstants.kI;         // TUNE!
    private final double kD = ElevatorConstants.kD;         // TUNE!

    private final double kCruiseVelocity = ElevatorConstants.K_CRUISE_VELOCITY; // TUNE! inches per second (SLOWED DOWN for your request)
    private final double kAcceleration = ElevatorConstants.K_ACCELERATION;   // TUNE! inches per second squared (SLOWED DOWN)

    private final double ABSOLUTE_MAX_HEIGHT_INCHES = ElevatorConstants.ABSOLUTE_MAX_HEIGHT_INCHES; // Ensure this is less than actual physical limit
    private final double ABSOLUTE_MIN_HEIGHT_INCHES = 0.0;

    private final double ALLOWABLE_POSITION_ERROR_INCHES = ElevatorConstants.ALLOWABLE_POSITION_ERROR_INCHES; // TUNE!  How close is "close enough"?

    private final double MAX_MOTOR_CURRENT = ElevatorConstants.MAX_MOTOR_CURRENT; //Safe max continuous current for Krakens
    // ********** END CONFIGURATION **********

    public boolean isEncoderValid = true; // Safety flag, disable movement if encoder is bad

    private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0).withSlot(0);

    public final Roller roller = new Roller();
    public static final Blinkin blinkin = new Blinkin();


    //CAN Bus watchdog
    private double lastGoodPosition = 0.0;
    private Timer watchdogTimer = new Timer();

    private final SysIdRoutine routine = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            null,
            Seconds.of(4.0),
            (State state) -> SignalLogger.writeString("State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            volts -> setElevatorRawVoltage(volts), 
            null, 
            this
        )
    );

    public Elevator() { // Removed arguments

        elevatorMotorMaster = new TalonFX(ElevatorConstants.ELEVATOR_MASTER_MOTOR_ID, TunerConstants.kCANBus.getName()); //Pull motor IDs from elevator constants
        elevatorMotorFollower = new TalonFX(ElevatorConstants.ELEVATOR_FOLLOWER_MOTOR_ID, TunerConstants.kCANBus.getName());




        watchdogTimer.start();
    }

    public void moveToStage(int stage) {
        // if (!isEncoderValid) return; //comment out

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
            case 5:
                targetPositionInches = stage5HeightInches;
                break;
            default:
                System.out.println("Invalid stage requested.");
                return;
        }

        // Convert inches to encoder ticks
        double targetPositionRotations = targetPositionInches * ElevatorConstants.ROTATIONS_PER_INCH;
        SmartDashboard.putNumber("Elevator target (inches)", targetPositionRotations);

        //Command motor to drive to position with voltage output, using slot 0 for PID constants
        elevatorMotorMaster.setControl(motionMagicRequest.withPosition(targetPositionRotations));
        elevatorMotorFollower.setControl(motionMagicRequest.withPosition(targetPositionRotations));
        // elevatorMotorMaster.setVoltage(0.5);//change kG value
        // elevatorMotorFollower.setVoltage(0.5);//change kG value
    }

    public int getCurrentStage() {
        double currentPositionInches = getCurrentPositionInches();

        if (Math.abs(currentPositionInches - groundHeightInches) < ALLOWABLE_POSITION_ERROR_INCHES) {
            return 1;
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
        return (elevatorMotorMaster.getPosition().getValueAsDouble() / ElevatorConstants.ROTATIONS_PER_INCH + elevatorMotorFollower.getPosition().getValueAsDouble() / ElevatorConstants.ROTATIONS_PER_INCH)/2;
    }

    @Override
    public void periodic() {  //Periodic Subsystem run
        double currentPositionInches = getCurrentPositionInches();

        // Validate encoder position
        if (currentPositionInches > ABSOLUTE_MAX_HEIGHT_INCHES || currentPositionInches < ABSOLUTE_MIN_HEIGHT_INCHES) {
            // System.out.println("ERROR: Elevator position out of range!  Disabling motor.");
            // elevatorMotorMaster.set(0);
            // elevatorMotorFollower.set(0);
            // isEncoderValid = false;
        }

        //CAN Bus watchdog
        if(Math.abs(currentPositionInches-lastGoodPosition) > ALLOWABLE_POSITION_ERROR_INCHES && watchdogTimer.get() > 3.0){
            //  System.out.println("ERROR: Elevator position jumped unexpectedly.  Disabling Motor");
            //  elevatorMotorMaster.set(0);
            //  elevatorMotorFollower.set(0);
            //  isEncoderValid = false;
        }

        if (elevatorMotorMaster.getStatorCurrent().getValueAsDouble() > MAX_MOTOR_CURRENT || elevatorMotorFollower.getStatorCurrent().getValueAsDouble() > MAX_MOTOR_CURRENT) {
            System.out.println("Elevator motor current too high! Disabling.");
            elevatorMotorMaster.set(0);
            elevatorMotorFollower.set(0);
            isEncoderValid = false;
        }
        // RunCommand(Roller::sensorStopMotor, Roller);
 
        // Refresh and print these values
        
        // if((distance.getValueAsDouble() <= 0.05) && (distance.getValueAsDouble() != 0)){
        //     roller.rollerMotor.set(0);
        //     roller.hasPressedForward = false;
        //     roller.hasPressedBackward = false;
        // }
        List<Integer> stageList = Arrays.asList(1, 2, 3, 4);


        if(stageList.contains(getCurrentStage())){
            blinkin.elevatorOnStage = true;
        }
        // Update last good position and reset the watchdog
        lastGoodPosition = currentPositionInches;
        watchdogTimer.reset();
        watchdogTimer.start();


        // Log data to SmartDashboard for debugging
        SmartDashboard.putNumber("Elevator Position (inches)", currentPositionInches);
        // Raw Elevator Position
        SmartDashboard.putNumber("Elevator Rotor Position", elevatorMotorMaster.getPosition().getValueAsDouble());
        SmartDashboard.putNumber("Elevator Rotor Velocity", elevatorMotorMaster.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("Elevator Supply Voltage", elevatorMotorMaster.getSupplyVoltage().getValueAsDouble());
        SmartDashboard.putNumber("Elevator Current Stage", getCurrentStage());
        SmartDashboard.putBoolean("Encoder Valid", isEncoderValid);
        SmartDashboard.putNumber("Master Motor Current (Amps)", elevatorMotorMaster.getStatorCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Follower Motor Current (Amps)", elevatorMotorFollower.getStatorCurrent().getValueAsDouble());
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
    public void setStage5(){
        moveToStage(5);
        SmartDashboard.putNumber("stage", 5);

    }
    public void initialize(){
        
        TalonFXConfiguration motorConfigMaster = new TalonFXConfiguration();
        TalonFXConfiguration motorConfigFollower = new TalonFXConfiguration();
        var slot0Configs = motorConfigMaster.Slot0;
        slot0Configs.kS = ElevatorConstants.kS;
        slot0Configs.kG = ElevatorConstants.kG;
        slot0Configs.kV = ElevatorConstants.kV;
        slot0Configs.kA = ElevatorConstants.kA;
        slot0Configs.kP = ElevatorConstants.kP;
        slot0Configs.kI = ElevatorConstants.kI;
        slot0Configs.kD = ElevatorConstants.kD;

        var motionMagicConfigs = motorConfigMaster.MotionMagic;
        motionMagicConfigs.MotionMagicCruiseVelocity = ElevatorConstants.K_CRUISE_VELOCITY * ElevatorConstants.ROTATIONS_PER_INCH;
        motionMagicConfigs.MotionMagicAcceleration = ElevatorConstants.K_ACCELERATION * ElevatorConstants.ROTATIONS_PER_INCH;
        


        // Configure Motion Magic
        // motorConfigMaster.MotionMagic.MotionMagicCruiseVelocity = kCruiseVelocity * ElevatorConstants.ROTATIONS_PER_INCH;


        // Create a SoftwareLimitSwitchConfigs object
        // SoftwareLimitSwitchConfigs softLimits = new SoftwareLimitSwitchConfigs();
        // softLimits.ForwardSoftLimitThreshold = ABSOLUTE_MAX_HEIGHT_INCHES * ElevatorConstants.ROTATIONS_PER_INCH;
        // softLimits.ReverseSoftLimitThreshold = ABSOLUTE_MIN_HEIGHT_INCHES;
        // softLimits.ForwardSoftLimitEnable = true;
        // softLimits.ReverseSoftLimitEnable = true;

        // // Apply the software limits to the configuration
        // motorConfigMaster.withSoftwareLimitSwitch(softLimits);
        // motorConfigFollower.withSoftwareLimitSwitch(softLimits);


        // // Configure PID
        // motorConfigMaster.Slot0.kP = kP;
        // motorConfigMaster.Slot0.kI = kI;
        // motorConfigMaster.Slot0.kD = kD;
        // motorConfigMaster.Slot0.kS = ElevatorConstants.kS;

        // motorConfigMaster.Slot0.kG = ElevatorConstants.kG;

        // motorConfigFollower.Slot0.kP = kP;
        // motorConfigFollower.Slot0.kI = kI;
        // motorConfigFollower.Slot0.kD = kD;
        // motorConfigFollower.Slot0.kS = ElevatorConstants.kS;

        // motorConfigFollower.Slot0.kG = ElevatorConstants.kG;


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

        elevatorMotorMaster.getConfigurator().apply(motorConfigMaster);
        elevatorMotorFollower.getConfigurator().apply(motorConfigMaster);

        // Configure Motor Neutral Mode to Brake (hold position when stopped)
        elevatorMotorMaster.setNeutralMode(NeutralModeValue.Brake);
        elevatorMotorFollower.setNeutralMode(NeutralModeValue.Brake);

        // Set the Follower motor to follow the Master
        // elevatorMotorFollower.setControl(followerRequest);

        // Reset encoder position
        elevatorMotorMaster.setPosition(0); // VERY IMPORTANT!  Zero at startup (or after homing)
        elevatorMotorFollower.setPosition(0);
    }

    public void setElevatorRawVoltage(Voltage volts) {
        elevatorMotorMaster.setVoltage(volts.in(Volts));
        elevatorMotorFollower.setVoltage(volts.in(Volts));
    }

    public Command sysIdQuasistatic(Direction direction) {
        return routine.quasistatic(direction);
    }

    public Command sysIdDynamic(Direction direction) {
        return routine.dynamic(direction);
    }
}