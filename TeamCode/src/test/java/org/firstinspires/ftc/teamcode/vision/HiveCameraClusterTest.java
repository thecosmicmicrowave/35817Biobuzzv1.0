package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.junit.Test;

public class HiveCameraClusterTest {

    @Test
    public void eachClusterMapsToItsCell() {
        assertEquals(HiveCell.A, TipJudge.cellOf(Alliance.BLUE, HiveCamera.clusterTagId("BLUE SCORING")));
        assertEquals(HiveCell.B, TipJudge.cellOf(Alliance.BLUE, HiveCamera.clusterTagId("BLUE AUDIENCE")));
        assertEquals(HiveCell.A, TipJudge.cellOf(Alliance.RED, HiveCamera.clusterTagId("RED AUDIENCE")));
        assertEquals(HiveCell.B, TipJudge.cellOf(Alliance.RED, HiveCamera.clusterTagId("RED SCORING")));
    }

    @Test
    public void unknownClustersAreIgnored() {
        assertEquals(-1, HiveCamera.clusterTagId("GOAL"));
        assertEquals(-1, HiveCamera.clusterTagId(null));
    }
}
