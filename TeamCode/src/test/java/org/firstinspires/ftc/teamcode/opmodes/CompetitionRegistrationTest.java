package org.firstinspires.ftc.teamcode.opmodes;

import java.util.HashSet;
import java.util.Set;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.junit.Test;
import static org.junit.Assert.*;

public final class CompetitionRegistrationTest {
  @Test public void pulledAutosHaveDistinctEnabledDriverStationEntries() {
    Set<String> names = new HashSet<>();
    for (Class<?> auto : new Class<?>[] {BluePreloadedHiveAuto.class,
        RedPreloadedHiveAuto.class, EightJustEight.class, FortyEight.class,
        AutoBBackup.class, AutoRBackup.class}) {
      assertNull(auto.getAnnotation(Disabled.class));
      Autonomous annotation = auto.getAnnotation(Autonomous.class);
      assertNotNull(annotation);
      assertTrue("Duplicate Driver Station name: " + annotation.name(), names.add(annotation.name()));
    }
    assertTrue(names.contains("BIOBUZZ: Red 2 Tips + Park"));
    assertTrue(names.contains("BIOBUZZ: Blue 2 Tips + Park"));
    assertTrue(names.contains("AutoBBackup"));
    assertTrue(names.contains("AutoRBackup"));
  }

  @Test public void primaryTwoAndThreeTipAutosUseFourRevolutionFlowerPickup() {
    assertTrue(new RedPreloadedHiveAuto().usesEncoderLimitedFlowerPickup());
    assertTrue(new BluePreloadedHiveAuto().usesEncoderLimitedFlowerPickup());
    assertTrue(new RedPreloaded3tipHiveAuto().usesEncoderLimitedFlowerPickup());
    assertTrue(new BluePreloaded3tipHiveAuto().usesEncoderLimitedFlowerPickup());
    assertFalse(new AutoRBackup().usesEncoderLimitedFlowerPickup());
    assertFalse(new AutoBBackup().usesEncoderLimitedFlowerPickup());
  }
}
