package org.frogforce503.robot2026.fields;
 
import java.io.FileNotFoundException;
import java.io.IOException;

import org.json.simple.parser.ParseException;
 
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
 
public class FieldConfig {
   // AprilTag Layout on Field
    public AprilTagFieldLayout fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

    private static FieldConfig instance;

    // ------------- CONSTANTS -------------
    // Trench Measurements
    public final double trenchWidthY = Units.inchesToMeters(49.86);

    // Hub Measurements
    public final double hubWidthY = Units.inchesToMeters(47.00); // Outer Edges
    public final double hubDepthX = Units.inchesToMeters(47.00); // Outer Edges

    // Depot Measurements
    public final double depotWidthY = Units.inchesToMeters(42.00); // Outer edges
    public final double depotDepthX = Units.inchesToMeters(27.00); // Outer edges

    // Tower Measurements
    public final double towerWidthY = Units.inchesToMeters(39.00); // Outer Edges of Base
    public final double towerDepthX = Units.inchesToMeters(45.00); // Outer edges of Base

    // Outpost Measurements
    public final double outpostWidthY = Units.inchesToMeters(32.00); // Opening of outpost where fuel goes through
    
    // Overall Field Measurements
    public final double wallToDepotY = Units.inchesToMeters(61.84); // Shortest distance from side wall to depot edge
    public final double depotToTowerY = Units.inchesToMeters(54.93); // Shortest distance from depot edge to tower base edge
    public final double towerToOutpostY = Units.inchesToMeters(85.85); // Shortest distance from tower base edge to outpost opening edge

    public final double towerToHubX = Units.inchesToMeters(115.05); // Shortest distance from tower base edge to hub wall

    public final double lobTargetToHubX = Units.feetToMeters(5);
    public final double lobTargetToHubY = Units.feetToMeters(6);

    // Field Coordinates
    public final Translation2d redHubCenter = fieldLayout.getTagPose(10).get().toPose2d().getTranslation()
        .plus(new Translation2d(-hubDepthX/2, 0));
    
    public final Translation2d blueHubCenter = fieldLayout.getTagPose(26).get().toPose2d().getTranslation()
        .plus(new Translation2d(hubDepthX/2, 0));

    public final Translation2d redLeftLobTarget = redHubCenter.plus(new Translation2d(lobTargetToHubX, -lobTargetToHubY));
    public final Translation2d redRightLobTarget = redHubCenter.plus(new Translation2d(lobTargetToHubX, lobTargetToHubY));

    public final Translation2d blueLeftLobTarget = blueHubCenter.plus(new Translation2d(-lobTargetToHubX, lobTargetToHubY));
    public final Translation2d blueRightLobTarget = blueHubCenter.plus(new Translation2d(-lobTargetToHubX, -lobTargetToHubY));

    public final Translation2d redTowerCenter = fieldLayout.getTagPose(15).get().toPose2d().getTranslation()
        .plus(new Translation2d(-towerDepthX, 0));

    public final Translation2d blueTowerCenter = fieldLayout.getTagPose(31).get().toPose2d().getTranslation()
        .plus(new Translation2d(towerDepthX, 0));

    public static FieldConfig getInstance() {
        if (instance == null) { instance = new FieldConfig(); }
        return instance;
    }

    private void loadConstants(String file) throws FileNotFoundException, IOException, ParseException {
        //  JSONObject field = (JSONObject) new JSONParser().parse(new FileReader(
        //         Filesystem.getDeployDirectory().getAbsolutePath() + "/fields/" + file
        // ));
    } 

    public void setVenue(VENUE venue) {
        try {
            loadConstants(venue.filePath);
        } catch (IOException | ParseException e) {
            e.printStackTrace();
        }
    }
 
    public enum VENUE {
        SHOP("Shop.json");
 
        public String filePath;
        private VENUE(String p) {
            filePath = p;
        }
        
    }
}
 
 
