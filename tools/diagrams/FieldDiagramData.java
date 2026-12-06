import java.util.List;
import org.firstinspires.ftc.teamcode.config.CameraPanConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;
import org.firstinspires.ftc.teamcode.navigation.PreloadedHiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;

/** Prints the actual compiled route endpoints for the diagram generator. */
public class FieldDiagramData {
  private static Waypoint last(List<Waypoint> points) { return points.get(points.size()-1); }
  private static void point(Alliance alliance, String name, Waypoint p, double servo) {
    System.out.println(alliance+"|"+name+"|"+p.getX()+"|"+p.getY()+"|"+p.getHeadingDegrees()+"|"+servo);
  }
  public static void main(String[] args) {
    for(Alliance alliance:Alliance.values()) {
      PreloadedHiveAutoRoute route=new PreloadedHiveAutoRoute(alliance);
      point(alliance,"Left bumper",last(route.leftHiveApproach()),CameraPanConfig.LEFT_BUMPER_POSITION);
      point(alliance,"Right bumper",last(route.rightHiveApproach()),CameraPanConfig.RIGHT_BUMPER_POSITION);
      point(alliance,"Garden pickup",route.pickupTarget(Stage.GARDEN_PICKUP),Double.NaN);
      point(alliance,"Flower 1 pickup",route.pickupTarget(Stage.FLOWER_1_PICKUP),Double.NaN);
      point(alliance,"Flower 2 pickup",route.pickupTarget(Stage.FLOWER_2_PICKUP),Double.NaN);
      point(alliance,"Park",last(route.parkFrom(new Waypoint(0,0,0))),Double.NaN);
    }
  }
}
