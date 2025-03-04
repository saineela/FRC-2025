// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.PrintCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.constants.ElevatorConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Elevator2;

import frc.robot.subsystems.Roller;
import frc.robot.subsystems.Pivot;


//import frc.robot.subsystems.Blinkin;


public class RobotContainer {
private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
private double MaxAngularRate = RotationsPerSecond.of(1).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

/* Setting up bindings for necessary control of the swerve drive platform */
private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
        .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

private final Telemetry logger = new Telemetry(MaxSpeed);

private final CommandXboxController joystick = new CommandXboxController(0);


private final CommandXboxController joystick2 = new CommandXboxController(1);

public static final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

public static final Elevator elevator = new Elevator();
public static final Elevator2 elevator2 = new Elevator2();

public static final Roller roller = new Roller();
public static final Pivot pivot = new Pivot();
public static boolean isIntaking = false;
// public static final Blinkin blinkin = new Blinkin();

/* Path follower */
private final SendableChooser<Command> autoChooser;

public RobotContainer() {

        // Register Named Commands

    NamedCommands.registerCommand("MoveToStage4", MoveToStage4());
    NamedCommands.registerCommand("MoveToStage0", MoveToStage0());
    NamedCommands.registerCommand("Score", Score(.5, .25));
    NamedCommands.registerCommand("IntakeCommand", Intake(1));
    NamedCommands.registerCommand("OuttakeCommand", Outtake(2));
    NamedCommands.registerCommand("Outtake", Outtake(1));
    NamedCommands.registerCommand("StopMotor", stopMotor());


    NamedCommands.registerCommand("Intake", Intake(0.25));
    autoChooser = AutoBuilder.buildAutoChooser("Tests");
    SmartDashboard.putData("Auto Mode", autoChooser);





    configureBindings();
    
}

public static Command MoveToStage4() {
                return new ParallelCommandGroup(
                                new InstantCommand(() -> elevator.setStage4()),
                                new InstantCommand(() -> pivot.rotationTop()));
        }
public static Command Score(double timeout, double timeout2) {
            return new SequentialCommandGroup(
                            new InstantCommand(() -> drivetrain.driveTowardsAprilTagBotPose()),
                            new WaitCommand(timeout),
                            new InstantCommand(() -> roller.rollerOuttake()),
                            new WaitCommand(timeout2));
                            
}

public static Command MoveToStage0() {
    return new ParallelCommandGroup(
                    new InstantCommand(() -> elevator.setStage1()),
                    new InstantCommand(() -> pivot.rotationMiddle()));
}
public static Command Intake(double timeout) {
    return new SequentialCommandGroup(
                    new RunCommand(() -> roller.rollerMotor.set(0.4)),
                    new WaitCommand(timeout));
                }
public static Command stopMotor(){
    return new SequentialCommandGroup(
            new RunCommand(() -> roller.rollerMotor.set(0)));}
public static Command Outtake(double timeout) {
    return new SequentialCommandGroup(
            // new InstantCommand(() -> pivot.rotationTop()),
            new WaitCommand(timeout),

            new RunCommand(() -> roller.rollerMotor.set(1)),
            new WaitCommand(timeout));
}

private static void setIsIntaking(boolean value){
    isIntaking = value;
}

public static Command parellelPivot(double timeout){
    return new ParallelCommandGroup(
        new InstantCommand(() -> roller.rollerMotor.set(1)),
        new InstantCommand(() -> pivot.rotationMiddle())


            );
}


// public static Command Intake(double timeout) {
//     return new SequentialCommandGroup(
//                     new PrintCommand("intaking\n"),
//                     new InstantCommand(() -> rollerIntakAutonStart()),
//                     new WaitCommand(timeout),
//                     new InstantCommand(() -> stopRollerMotor()));

                    
// }
//   private Command Intake(double timeout) {
//     return Commands.sequence(
//             Commands.runOnce(() -> roller.rollerMotor.set(ElevatorConstants.FORWARD_ROLLER_SPEED)),
//             Commands.waitSeconds(timeout),
//             Commands.runOnce(() -> roller.rollerMotor.set(0)));
//   }
// private Command Outtake(double timeout) {
//     return Commands.sequence(
//             Commands.runOnce(() -> roller.rollerMotor.set(1)));}
  
// public static Command Outtake(double timeout) {
//     System.out.println("outtake:");
//     return new SequentialCommandGroup(
//                     new InstantCommand(() -> rollerMotorAutonStartOuttake()),
//                     new WaitCommand(timeout),
//                     new InstantCommand(() -> stopRollerMotor())

//                                         );
                    
                    
// }
// public static Command stopRoller(){
//     return new SequentialCommandGroup(
//         new InstantCommand(() -> stopRollerMotor())
//     );
// }



public static void rollerMotorAutonStartOuttake(){
    System.out.println("Starting outtake");
    roller.rollerMotor.set(ElevatorConstants.BACKWARD_ROLLER_SPEED);
}
public static void stopRollerMotor(){
    System.out.println("Stopping outtake");

    roller.rollerMotor.set(0);
}

public static void rollerIntakAutonStart(){
    System.out.println("Starting intake");

    roller.rollerMotor.set(ElevatorConstants.FORWARD_ROLLER_SPEED);
}




private void configureBindings() {
    roller.rollerMotor.set(0);

    // Note that X is defined as forward according to WPILib convention,
    // and Y is defined as to the left according to WPILib convention.
    drivetrain.setDefaultCommand(
        // Drivetrain will execute this command periodically
        drivetrain.applyRequest(() ->
            drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
        )

    );
    

    joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
    joystick.b().whileTrue(drivetrain.applyRequest(() ->
        point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
    ));

    joystick.pov(0).whileTrue(drivetrain.applyRequest(() ->
        forwardStraight.withVelocityX(0.5).withVelocityY(0))
    );
    joystick.pov(180).whileTrue(drivetrain.applyRequest(() ->
        forwardStraight.withVelocityX(-0.5).withVelocityY(0))
    );

    // Run SysId routines when holding back/start and X/Y.
    // Note that each routine should be run exactly once in a single log.
    joystick.y().whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
    joystick.a().whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
    joystick.b().whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
    joystick.x().whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

    // reset the field-centric heading on left bumper press
    joystick.leftBumper().onTrue(drivetrain.runOnce(() -> drivetrain.seedFieldCentric()));

    drivetrain.registerTelemetry(logger::telemeterize);

    // Drive towards AprilTag when x button is pressed.
    joystick.x().whileTrue(new RunCommand(drivetrain::driveTowardsAprilTagBotPoseLimelight2, drivetrain));//set limelight to right of robot
    joystick.b().whileTrue(new RunCommand(drivetrain::driveTowardsAprilTagBotPose, drivetrain));

    joystick2.a().onTrue(new InstantCommand(elevator::setStage1, elevator)); //A button -> Stage 1 (Button numbers may vary)
    joystick2.x().onTrue(new InstantCommand(elevator::setStage2, elevator)); //X button -> Stage 2 (Button numbers may vary)
    joystick2.y().onTrue(new InstantCommand(elevator::setStage3, elevator)); //Y button -> Stage 3 (Button numbers may vary)
    joystick2.b().onTrue(new InstantCommand(elevator::setStage4, elevator)); //B button -> Stage 4 (Button numbers may vary)
    joystick2.rightStick().onTrue(new InstantCommand(elevator:: setStage5, elevator));

    //joystick2.rightBumper().onTrue(new RunCommand(elevator::setGround, elevator)); //? button -> Stage 0 (Button numbers may vary)
    // joystick2.leftBumper().toggleOnTrue(new RunCommand(roller::rollerBackward, roller)); //? button Banana Roller Intake (Button numbers may vary)
    joystick2.leftBumper().onTrue(new InstantCommand(roller::rollerForward, roller)); //? button Banana Roller Outtake Button numbers may vary)
    joystick2.rightBumper().onTrue(new InstantCommand(roller::rollerOuttake, roller));


    joystick2.leftTrigger().onTrue(new InstantCommand(roller:: rollerAlgae, roller));
    joystick2.rightTrigger().onTrue(new InstantCommand(roller:: rollerOuttakeAlgae, roller));
    // if(joystick2.getLeftTriggerAxis()>= .5){
    //     new InstantCommand(roller:: rollerAlgae, roller);
    // }

    // if(joystick2.getLeftTriggerAxis()>= .5){
    //     new InstantCommand(roller:: rollerAlgae, roller);
    // }

    //D-Pad for Pivot angles.onTrue
    joystick2.pov(180).onTrue(new InstantCommand(pivot::rotationAlgaeOuttake, pivot));//Dpad-Up
    joystick2.pov(90).onTrue(new InstantCommand(pivot::rotationTop, pivot));//right
    joystick2.pov(0).onTrue(new InstantCommand(pivot::rotationMiddle, pivot));//Left
    joystick2.pov(270).onTrue(new InstantCommand(pivot::rotationAlgaeIntake, pivot));//Down //l4 scoring
    //new RunCommand(pivot::errorCorrection, pivot);

    // joystick2.pov(270).onTrue(new RunCommand(pivot::movedown, pivot));
    // joystick2.pov(90).onTrue(new RunCommand(pivot::moveup, pivot));


}

public Command getAutonomousCommand() {
    /* Run the path selected from the auto chooser */
    return autoChooser.getSelected();
}

}