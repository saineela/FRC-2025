package frc.robot.constants;

public final class ElevatorConstants {
    // Motor CAN IDs (IMPORTANT: Replace with actual values!)
    public static final int ELEVATOR_MASTER_MOTOR_ID = 30; // Change this value!
    public static final int ELEVATOR_FOLLOWER_MOTOR_ID = 31; // Change this value!

    // Elevator Parameters (Tune these!)
    public static final double ENCODER_TICKS_PER_INCH = 2824.82759/1000; // Calibrate!  Make this accurate!

    public static final double ENCODER_INCHES_PER_ROTATION = 10.5/7.75;
    public static final double ROTATIONS_PER_INCH = 7.75/10.5;

    public static final double PIVOT_ENCODER_TICKS_PER_INCH = 2824.82759/1000; // Calibrate!  Make this accurate!
    public static final double PIVOT_ENCODER_ZERO_VALUE = 12; // Calibrate!  Make this accurate!


    // max height inches is 12
    //15 in go to 17.5 inches
    //25 goes to x


    public static final double GROUND_HEIGHT_INCHES = 0.0; 
    public static final double STAGE_1_HEIGHT_INCHES = 0.5;
    public static final double STAGE_2_HEIGHT_INCHES = 9;//18 in
    public static final double STAGE_3_HEIGHT_INCHES = 24.0;//48
    public static final double STAGE_4_HEIGHT_INCHES = 48.0;//72
    public static final double STAGE_5_HEIGHT_INCHES = 56.0;//72

    // public static final double kP = 0.6;        // 0.25
    // public static final double kI = 0.0;         // TUNE!
    // public static final double kD = 0.0;         // TUNE!
    // public static final double kA = 0.2;         // TUNE!
    // public static final double kV = 0.7;         // TUNE!
    // public static final double kG = 0.4;         // TUNE! 

    // public static final double kP = 1;        // 0.25
    // public static final double kI = 0.0;         // TUNE!
    // public static final double kD = 0.0;         // TUNE!
    // public static final double kA = 0.1;         // TUNE!
    // public static final double kV = 0.6;         // TUNE!
    // public static final double kG = 0.4;         // TUNE! 

    // public static final double kS = 0.1;         // TUNE! 
    public static final double kP = 0.5;        // 0.25
    public static final double kI = 0.0;         // TUNE!
    public static final double kD = 0.0;         // TUNE!
    public static final double kA = 0.1;         // TUNE!
    public static final double kV = 0.6;         // TUNE!
    public static final double kG = 0.4;         // TUNE! 

    public static final double kS = 0.1;         // TUNE! 

    public static final double pivot_kP = 0.1;         // TUNE!
    public static final double pivot_kI = 0.0;         // TUNE!
    public static final double pivot_kD = 0.0;         // TUNE!

    /*
     * Start with kP: Set kI and kD to 0. Increase kP until the elevator oscillates. Then, reduce kP to about half of that value.

Tune kI: If there's a steady-state error (where the elevator consistently stops slightly below or above the target position), increase kI slowly until it's eliminated.

Tune kD: If there's overshoot or oscillations, increase kD slowly until they are damped.

Repeat: Iterate through these steps as needed.
     */

    public static final double K_CRUISE_VELOCITY = 24.0; // TUNE! inches per second (SLOWED DOWN for your request) //original: 25
    public static final double K_ACCELERATION = 5.0;   // TUNE! inches per second squared (SLOWED DOWN) //original: 3
    

    public static final double PIVOT_K_CRUISE_VELOCITY = 35.0; // TUNE! inches per second (SLOWED DOWN for your request)
    public static final double PIVOT_K_ACCELERATION = 25.0;   // TUNE! inches per second squared (SLOWED DOWN)

    public static final double ABSOLUTE_MAX_HEIGHT_INCHES = 50.0; // Ensure this is less than actual physical limit
    public static final double ABSOLUTE_MIN_HEIGHT_INCHES = -1;

    public static final double ALLOWABLE_POSITION_ERROR_INCHES = 1.0; // TUNE!  How close is "close enough"?

    public static final double MAX_MOTOR_CURRENT = 70.0; // Safe max continuous current for Krakens
    public static final int ROLLER_MOTOR_ID = 36; // Default motor ID, can be changed here
    public static final int PIVOT_MOTOR_ID = 40;
    public static final int SENSOR_ID = 45;

    public static final double FORWARD_ROLLER_SPEED = .21;
    public static final double BACKWARD_ROLLER_SPEED = .6;

    public static final double FORWARD_ROLLER_SPEED_ALGAE = .3;
    public static final double BACKWARD_ROLLER_SPEED_ALGAE = 1;

    public static final double DEGREES_TOP_CORAL = 72.6;
    public static final double DEGREES_MIDDLE_CORAL = 0;
    public static final double DEGREES_ALGAE = 160;
    public static final double DEGREES_ALGAE_SCORING = 36;
    public static final double errorInDegrees = 3;
    public static final double limitSpeed = 0.1;






}