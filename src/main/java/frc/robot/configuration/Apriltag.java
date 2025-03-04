package frc.robot.configuration;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.HashMap;
import java.util.Map;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Apriltag {

    private static final String FILE_PATH = "src/main/java/frc/robot/configuration/Apriltag.java"; // Make sure this path is correct

    private static final Map<Integer, String> apriltagConstraints = new HashMap<>();

    static {
        loadApriltagConstraints();
    }

    private static void loadApriltagConstraints() {
        try (BufferedReader reader = new BufferedReader(new FileReader(FILE_PATH))) {
            String line;
            while ((line = reader.readLine()) != null) {
                if (line.startsWith("//ID:")) { //Check for lines that start with "//ID:"
                    String[] parts = line.split(",");
                    int id = Integer.parseInt(parts[0].substring(4).split(":")[1]); //adjust the index to avoid "//" and to be able to parse int the rest is the same
                    String constraints = parts[1].substring(12).split(":")[1];
                    apriltagConstraints.put(id, constraints);
                }
            }
        } catch (IOException | NumberFormatException e) {
            System.err.println("Error reading Apriltag.java: " + e.getMessage());
            e.printStackTrace();
        }
    }

    public static String getConstraintsForApriltag(int apriltagId) {
        return apriltagConstraints.getOrDefault(apriltagId, "Constraints not found for ID: " + apriltagId);
    }

    public static void updateSmartDashboard(int apriltagId) {
        String constraints = getConstraintsForApriltag(apriltagId);
        SmartDashboard.putString("ConstraintsForApriltag", constraints);
    }

    public static void periodicUpdateSmartDashboard(int apriltagId) {
        String constraints = getConstraintsForApriltag(apriltagId);
        SmartDashboard.putString("ConstraintsForApriltag", constraints);
    }
}
//ID:1,Constraints:Do not move forward
//ID:2,Constraints:Move forward slowly
//ID:3,Constraints:Move backward quickly
//ID:4,Constraints:Rotate 90 degrees
//ID:22,Constraints:Beta