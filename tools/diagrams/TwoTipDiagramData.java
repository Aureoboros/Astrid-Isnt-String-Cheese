import java.util.List;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap;
import org.firstinspires.ftc.teamcode.navigation.BiobuzzFieldMap.Alliance;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;
import org.firstinspires.ftc.teamcode.navigation.PreloadedHiveAutoRoute;
import org.firstinspires.ftc.teamcode.navigation.Waypoint;

/** Exports the compiled primary two-tip route, including every approach and parking waypoint. */
public final class TwoTipDiagramData {
  private static void point(Alliance alliance, int number, String name, String type, Waypoint point) {
    System.out.println(alliance + "|" + number + "|" + name + "|" + type + "|"
        + point.getX() + "|" + point.getY() + "|" + point.getHeadingDegrees());
  }

  public static void main(String[] args) {
    BiobuzzFieldMap field = new BiobuzzFieldMap(RobotConfig.Autonomous.START_LENGTH_INCHES,
        RobotConfig.Autonomous.START_WIDTH_INCHES);
    for (Alliance alliance : Alliance.values()) {
      PreloadedHiveAutoRoute route = new PreloadedHiveAutoRoute(alliance);
      Waypoint current = route.startingPose(field);
      point(alliance, 0, "START", "TARGET", current);
      int number = 0;
      for (Stage stage : route.stages()) {
        number++;
        List<Waypoint> approach = route.approach(stage);
        for (Waypoint p : approach) { point(alliance, number, stage.name(), "APPROACH", p); }
        current = stage.isPickup() ? route.pickupTarget(stage) : approach.get(approach.size() - 1);
        point(alliance, number, stage.name(), "TARGET", current);
      }
      number++;
      List<Waypoint> parking = route.parkFrom(current);
      for (Waypoint p : parking) { point(alliance, number, "PARK", "APPROACH", p); }
      point(alliance, number, "PARK", "TARGET", parking.get(parking.size() - 1));
    }
  }
}
