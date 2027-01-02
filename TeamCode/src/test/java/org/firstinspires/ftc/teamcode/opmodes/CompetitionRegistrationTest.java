package org.firstinspires.ftc.teamcode.opmodes;

import java.util.HashSet;
import java.util.Set;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.junit.Test;
import static org.junit.Assert.*;
import org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage;

public final class CompetitionRegistrationTest {
  @Test public void pulledAutosHaveDistinctEnabledDriverStationEntries() {
    Set<String> names = new HashSet<>();
    for (Class<?> auto : new Class<?>[] {BluePreloadedHiveAuto.class,
        RedPreloadedHiveAuto.class, BluePreloaded3tipHiveAuto.class,
        RedPreloaded3tipHiveAuto.class, EightJustEight.class, FortyEight.class,
        AutoBBackup.class, AutoRBackup.class}) {
      assertNull(auto.getAnnotation(Disabled.class));
      Autonomous annotation = auto.getAnnotation(Autonomous.class);
      assertNotNull(annotation);
      assertTrue("Duplicate Driver Station name: " + annotation.name(), names.add(annotation.name()));
    }
    assertTrue(names.contains("2TipR"));
    assertTrue(names.contains("2TipB"));
    assertTrue(names.contains("3TipR"));
    assertTrue(names.contains("3TipB"));
    assertTrue(names.contains("AutoBBackup"));
    assertTrue(names.contains("AutoRBackup"));
  }

  @Test public void primaryTwoAndThreeTipAutosUseFourContactFlowerPickup() {
    assertTrue(new RedPreloadedHiveAuto().usesEncoderLimitedFlowerPickup());
    assertTrue(new BluePreloadedHiveAuto().usesEncoderLimitedFlowerPickup());
    assertTrue(new RedPreloaded3tipHiveAuto().usesEncoderLimitedFlowerPickup());
    assertTrue(new BluePreloaded3tipHiveAuto().usesEncoderLimitedFlowerPickup());
    assertFalse(new AutoRBackup().usesEncoderLimitedFlowerPickup());
    assertFalse(new AutoBBackup().usesEncoderLimitedFlowerPickup());
  }

  @Test public void onlyPrimaryTwoAndThreeTipAutosKeepShootOneSpunUpForWholeRoute() {
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {new RedPreloadedHiveAuto(),
        new BluePreloadedHiveAuto(), new RedPreloaded3tipHiveAuto(),
        new BluePreloaded3tipHiveAuto()}) {
      assertTrue(auto.keepShooterSpunUp());
    }
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {new AutoRBackup(), new AutoBBackup(),
        new OneTipRedAuto(), new OneTipBlueAuto()}) {
      assertFalse(auto.keepShooterSpunUp());
    }
  }

  @Test public void everyCompetitionFlowerPickupRunsIntakeDuringFinalApproach() {
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {
        new RedPreloadedHiveAuto(), new BluePreloadedHiveAuto(),
        new RedPreloaded3tipHiveAuto(), new BluePreloaded3tipHiveAuto(),
        new AutoRBackup(), new AutoBBackup(), new OneTipRedAuto(), new OneTipBlueAuto()}) {
      assertTrue(auto.intakeRunsDuringPickupApproach(Stage.FLOWER_1_PICKUP));
      assertTrue(auto.intakeRunsDuringPickupApproach(Stage.FLOWER_2_PICKUP));
      assertTrue(auto.intakeRunsDuringPickupApproach(Stage.GARDEN_PICKUP));
      assertFalse(auto.intakeRunsDuringPickupApproach(Stage.PRELOAD_SHOT));
    }
  }

  @Test public void threeTipFieldPickupIsOneSlowPassWithoutStationaryDwell() {
    RedPreloaded3tipHiveAuto red = new RedPreloaded3tipHiveAuto();
    BluePreloaded3tipHiveAuto blue = new BluePreloaded3tipHiveAuto();
    for (Preloaded3tipHiveAuto auto : new Preloaded3tipHiveAuto[] {red, blue}) {
      assertEquals(org.firstinspires.ftc.teamcode.config.Preloaded3tipHiveAutoConfig.FIELD_PICKUP_DRIVE_POWER,
          auto.pickupDrivePower(org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage.FIELD_PICKUP), 0);
      assertTrue(auto.skipsPickupHold(org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage.FIELD_PICKUP));
      assertFalse(auto.skipsPickupHold(org.firstinspires.ftc.teamcode.navigation.HiveAutoRoute.Stage.FLOWER_2_PICKUP));
    }
  }

  @Test public void primaryTwoAndThreeTipAutosSlowOnlyFinalFlowerPickupPasses() {
    for (BiobuzzHiveAuto auto : new BiobuzzHiveAuto[] {new RedPreloadedHiveAuto(),
        new BluePreloadedHiveAuto(), new RedPreloaded3tipHiveAuto(),
        new BluePreloaded3tipHiveAuto()}) {
      assertEquals(org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig.FLOWER_PICKUP_DRIVE_POWER,
          auto.pickupDrivePower(Stage.FLOWER_1_PICKUP), 0);
      assertEquals(org.firstinspires.ftc.teamcode.config.PreloadedHiveAutoConfig.FLOWER_PICKUP_DRIVE_POWER,
          auto.pickupDrivePower(Stage.FLOWER_2_PICKUP), 0);
      assertEquals(org.firstinspires.ftc.teamcode.config.HiveAutoConfig.MAX_DRIVE_POWER,
          auto.pickupDrivePower(Stage.GARDEN_PICKUP), 0);
    }
  }
}
