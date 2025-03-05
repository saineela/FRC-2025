
package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.motorcontrol.Spark;



public class Blinkin extends SubsystemBase{
    Spark led = new Spark(3);
    private Timer watchdogTimer = new Timer();
    public boolean aprilTagAligned = false;
    public boolean elevatorOnStage = false;


    public Blinkin(){
        watchdogTimer.reset();
        watchdogTimer.start();

    }
  // setcolorIntake = green
// setcolorouttake = red
//setcolorAprilTagAligned = yellow
//setColorReadyToScore = blue
    public void setColor(String color){
        if(color == "green"){
            led.set(0.77);
            SmartDashboard.putString("Led Color", color);
        }else if (color == "red"){
            led.set(0.61);
            SmartDashboard.putString("Led Color", color);
        }else if (color == "yellow"){
            if(elevatorOnStage){
                led.set(0.87);
                SmartDashboard.putString("Led Color", "blue");
            }else{
                led.set(0.69);
                SmartDashboard.putString("Led Color", color);
            }
        } else{
            SmartDashboard.putString("Led Color", "no color");
        }
        
        watchdogTimer.reset();
        watchdogTimer.start();

    }


    

    @Override
    public void periodic(){
        if(led.get() != 0){
            if(watchdogTimer.get() > 3){
                led.set(0);
                watchdogTimer.reset();
                watchdogTimer.start();
            }
        }
    }



}
