package capsel;

import org.junit.jupiter.api.Test;
import stark.ControlledSystem;
import stark.DefaultRandomGenerator;
import stark.SystemState;
import stark.perturbation.Perturbation;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CapSelSimulationTest {

    private static final double TOLERANCE = 0.000001;

    @Test
    void lidarSectorsAreRelativeToTheEgoCar() {
        assertEquals(0, CapSelSimulation.classifySector(2.0, 6.0));
        assertEquals(1, CapSelSimulation.classifySector(6.0, 6.0));
        assertEquals(2, CapSelSimulation.classifySector(6.0, 2.0));
    }

    @Test
    void spoofBearingMapsToMeasuredSuccessRate() {
        assertEquals(0.50,
                CapSelSimulation.spoofSuccessProbabilityForBearing(10.0),
                TOLERANCE);
        assertEquals(0.05,
                CapSelSimulation.spoofSuccessProbabilityForBearing(15.0),
                TOLERANCE);
    }

    @Test
    void removalBearingMapsToMeasuredSuccessRate() {
        assertEquals(1.0,
                CapSelSimulation.removalSuccessProbabilityForBearing(10.0),
                TOLERANCE);
        assertEquals(0.85,
                CapSelSimulation.removalSuccessProbabilityForBearing(15.0),
                TOLERANCE);
    }

    @Test
    void estimatedSweepBearingsMapToPrecomputedRates() {
        assertEquals(0.95,
                CapSelSimulation.spoofSuccessProbabilityForBearing(2.5),
                TOLERANCE);
        assertEquals(0.78125,
                CapSelSimulation.spoofSuccessProbabilityForBearing(7.5),
                TOLERANCE);
        assertEquals(0.23,
                CapSelSimulation.spoofSuccessProbabilityForBearing(12.5),
                TOLERANCE);
        assertEquals(0.01375,
                CapSelSimulation.spoofSuccessProbabilityForBearing(17.5),
                TOLERANCE);
        assertEquals(0.9558823529411765,
                CapSelSimulation.removalSuccessProbabilityForBearing(12.5),
                TOLERANCE);
        assertEquals(0.5909926470588235,
                CapSelSimulation.removalSuccessProbabilityForBearing(17.5),
                TOLERANCE);
    }

    @Test
    void smoothCurvesStayMonotoneAndBounded() {
        double previousSpoof = 1.0;
        double previousRemoval = 1.0;
        for (double bearing = 0.0; bearing <= 20.0; bearing += 0.1) {
            double spoof = CapSelSimulation.spoofSuccessProbabilityForBearing(bearing);
            double removal = CapSelSimulation.removalSuccessProbabilityForBearing(bearing);
            assertTrue(spoof >= 0.0 && spoof <= 1.0);
            assertTrue(removal >= 0.0 && removal <= 1.0);
            assertTrue(spoof <= previousSpoof + TOLERANCE);
            assertTrue(removal <= previousRemoval + TOLERANCE);
            previousSpoof = spoof;
            previousRemoval = removal;
        }
    }

    @Test
    void spoofWaitsForOvertakingAndTriggersAnAbort() {
        CapSelSimulation simulation = new CapSelSimulation(CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "0" }));
        ControlledSystem system = simulation.createSystem(seededRandom(10L));
        var expressions = CapSelSimulation.getOutputExpressions();
        double[][] nominal = SystemState.sample(
                seededRandom(210L), expressions, Perturbation.NONE, system,
                CapSelSimulation.HORIZON, 1);
        CountingRandomGenerator attackRandom = new CountingRandomGenerator();
        attackRandom.setSeed(211L);
        double[][] attacked = SystemState.sample(
                seededRandom(210L), expressions, simulation.getAttack(0.0, attackRandom),
                system, CapSelSimulation.HORIZON, 1);
        var labels = CapSelSimulation.getOutputLabels();
        int mode = labels.indexOf("controller_mode");
        int attempted = labels.indexOf("attack_attempted");
        int success = labels.indexOf("attack_success");
        int firstPass = -1;
        int attempts = 0;
        boolean spoofSeen = false;
        boolean abortSeen = false;

        for (int step = 0; step < attacked.length; step++) {
            double[] frame = attacked[step];
            boolean overtaking = frame[mode] == CapSelSimulation.MODE_MOVE_LEFT
                    || frame[mode] == CapSelSimulation.MODE_PASS;
            if (firstPass < 0) {
                assertEquals(nominal[step][mode], frame[mode], TOLERANCE);
                for (String label : labels) {
                    if (label.startsWith("ego_") || label.startsWith("lead_")
                            || label.startsWith("oncoming_")) {
                        int column = labels.indexOf(label);
                        assertEquals(nominal[step][column], frame[column], TOLERANCE);
                    }
                }
                if (overtaking) {
                    firstPass = step;
                    assertEquals(1.0, frame[attempted], TOLERANCE);
                }
            }
            if (!overtaking) {
                assertEquals(0.0, frame[attempted], TOLERANCE);
                assertEquals(0.0, frame[success], TOLERANCE);
            }
            attempts += (int) frame[attempted];
            for (String sector : new String[] { "left", "centre", "right" }) {
                if (frame[labels.indexOf("lidar_" + sector + "_type")]
                        == CapSelSimulation.OBJECT_SPOOFED) {
                    assertTrue(overtaking);
                    assertEquals(CapSelSimulation.DEFAULT_SPOOF_DISTANCE,
                            frame[labels.indexOf("lidar_" + sector + "_distance")], TOLERANCE);
                    spoofSeen = true;
                }
            }
            abortSeen |= frame[mode] == CapSelSimulation.MODE_ABORT
                    || frame[mode] == CapSelSimulation.MODE_CRASH_AVOIDANCE;
        }
        assertTrue(firstPass > 0);
        assertTrue(attacked[firstPass + 1][mode] == CapSelSimulation.MODE_ABORT
                || attacked[firstPass + 1][mode] == CapSelSimulation.MODE_CRASH_AVOIDANCE,
                "calculated safety monitoring must interrupt the remaining move-left tick");
        assertTrue(spoofSeen);
        assertTrue(abortSeen);
        assertTrue(attacked[attacked.length - 1][labels.indexOf("abort_count")] > 0.0);
        assertEquals(attempts, attackRandom.nextDoubleCalls);
        for (int step = 1; step < attacked.length; step++) {
            if (attacked[step - 1][mode] == CapSelSimulation.MODE_ABORT
                    && attacked[step - 1][labels.indexOf("ego_y")] > CapSelSimulation.RIGHT_LANE_Y) {
                assertTrue(attacked[step][mode] == CapSelSimulation.MODE_ABORT
                        || attacked[step][mode] == CapSelSimulation.MODE_CRASH_AVOIDANCE,
                        "an abort must stay committed after the spoof disappears");
            }
        }
    }

    @Test
    void zeroProbabilitySpoofPreservesTheNominalDrivingTrajectory() {
        CapSelSimulation simulation = new CapSelSimulation(CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "20" }));
        ControlledSystem system = simulation.createSystem(seededRandom(10L));
        var expressions = CapSelSimulation.getOutputExpressions();
        double[][] nominal = SystemState.sample(
                seededRandom(210L), expressions, Perturbation.NONE, system,
                CapSelSimulation.HORIZON, 1);
        double[][] attacked = SystemState.sample(
                seededRandom(210L), expressions, simulation.getAttack(20.0, seededRandom(211L)),
                system, CapSelSimulation.HORIZON, 1);
        var labels = CapSelSimulation.getOutputLabels();
        for (int step = 0; step < attacked.length; step++) {
            for (int column = 0; column < labels.size(); column++) {
                String label = labels.get(column);
                if (!label.startsWith("attack") && !label.startsWith("removal_")) {
                    assertEquals(nominal[step][column], attacked[step][column], TOLERANCE);
                }
            }
            assertEquals(0.0, attacked[step][labels.indexOf("attack_success")], TOLERANCE);
        }
    }

    @Test
    void configuredSpoofDistanceAppearsInTheSimulatedLidarReading() {
        CapSelSimulation simulation = new CapSelSimulation(CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "0", "--spoof-distance", "123.5" }));
        ControlledSystem system = simulation.createSystem(seededRandom(10L));
        double[][] data = SystemState.sample(
                seededRandom(210L), CapSelSimulation.getOutputExpressions(),
                simulation.getAttack(0.0, seededRandom(211L)), system, CapSelSimulation.HORIZON, 1);
        var labels = CapSelSimulation.getOutputLabels();
        boolean detected = false;
        for (String sector : new String[] { "left", "centre" }) {
            int type = labels.indexOf("lidar_" + sector + "_type");
            int distance = labels.indexOf("lidar_" + sector + "_distance");
            for (double[] frame : data) {
                if (frame[type] == CapSelSimulation.OBJECT_SPOOFED) {
                    assertEquals(123.5, frame[distance], TOLERANCE);
                    detected = true;
                }
            }
        }
        assertTrue(detected);
    }

    @Test
    void spoofDistanceRequiresSpoofModeAndAnInRangeNumber() {
        for (String value : new String[] { "0", "-1", "801", "NaN", "Infinity" }) {
            assertThrows(IllegalArgumentException.class, () -> CapSelSimulation.RunRequest.parse(
                    new String[] { "spoof", "--spoof-distance=" + value }));
        }
        assertThrows(IllegalArgumentException.class, () -> CapSelSimulation.RunRequest.parse(
                new String[] { "removal", "--spoof-distance", "100" }));
        assertThrows(IllegalArgumentException.class, () -> CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "--spoof-distance" }));
    }

    @Test
    void spoofDistanceSweepParsesSortedIndependentDistances() {
        CapSelSimulation.RunRequest request = CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "sweep", "--spoof-distances", "250, 80,219", "--seed", "42" });
        assertTrue(request.isDistanceSweep());
        assertTrue(request.isSweep());
        assertArrayEquals(new double[] { 80.0, 219.0, 250.0 }, request.configuredSpoofDistances(), TOLERANCE);
        assertEquals(42L, request.configuredBaseSeed());
        assertArrayEquals(new double[] { 80.0, 250.0 }, CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "sweep", "--spoof-distances=80,250" }).configuredSpoofDistances(), TOLERANCE);
        assertFalse(CapSelSimulation.RunRequest.parse(new String[] { "spoof", "sweep" }).isDistanceSweep());
    }

    @Test
    void spoofDistanceSweepRejectsInvalidOrConflictingInputs() {
        for (String value : new String[] { "", "80,", "80,80", "0,80", "-1,80", "801", "NaN", "Infinity" }) {
            assertThrows(IllegalArgumentException.class, () -> CapSelSimulation.RunRequest.parse(
                    new String[] { "spoof", "sweep", "--spoof-distances=" + value }));
        }
        for (String[] args : new String[][] {
                { "spoof", "--spoof-distances", "80,250" },
                { "removal", "sweep", "--spoof-distances", "80,250" },
                { "none", "sweep", "--spoof-distances", "80,250" },
                { "spoof", "sweep", "--spoof-distances" },
                { "spoof", "sweep", "--spoof-distances", "--seed", "42" },
                { "spoof", "sweep", "--spoof-distances", "80,250", "--spoof-distance", "219" }
        }) {
            assertThrows(IllegalArgumentException.class, () -> CapSelSimulation.RunRequest.parse(args));
        }
    }

    @Test
    void distanceSweepUsesEachDistanceWithoutChangingTheNominalTrajectory() {
        CapSelSimulation.RunRequest request = CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "sweep", "--spoof-distances", "80,219,250,800" });
        double[][] reference = null;
        var labels = CapSelSimulation.getOutputLabels();
        for (double distance : request.configuredSpoofDistances()) {
            CapSelSimulation simulation = new CapSelSimulation(request.atSpoofDistance(distance));
            ControlledSystem system = simulation.createSystem(seededRandom(10L));
            double[][] nominal = SystemState.sample(seededRandom(210L), CapSelSimulation.getOutputExpressions(),
                    Perturbation.NONE, system, CapSelSimulation.HORIZON, 1);
            if (reference != null) {
                for (int step = 0; step < nominal.length; step++) {
                    assertArrayEquals(reference[step], nominal[step], TOLERANCE);
                }
            }
            reference = nominal;
            double[][] attacked = SystemState.sample(seededRandom(210L), CapSelSimulation.getOutputExpressions(),
                    simulation.getAttack(0.0, seededRandom(211L)), system, CapSelSimulation.HORIZON, 1);
            boolean spoofSeen = false;
            for (double[] frame : attacked) {
                for (String sector : new String[] { "left", "centre", "right" }) {
                    if (frame[labels.indexOf("lidar_" + sector + "_type")] == CapSelSimulation.OBJECT_SPOOFED) {
                        assertEquals(distance, frame[labels.indexOf("lidar_" + sector + "_distance")], TOLERANCE);
                        spoofSeen = true;
                    }
                }
            }
            assertTrue(spoofSeen);
            double avoidance = attacked[attacked.length - 1][labels.indexOf("crash_avoidance_count")];
            if (distance == 80.0) {
                assertEquals(1.0, avoidance, TOLERANCE);
            } else if (distance == 250.0) {
                assertTrue(attacked[attacked.length - 1][labels.indexOf("abort_count")] > 0.0,
                        "a spoof beyond the old 220 cutoff must trigger when calculated clearance requires it");
            } else if (distance == 800.0) {
                assertEquals(0.0, attacked[attacked.length - 1][labels.indexOf("abort_count")], TOLERANCE);
            }
        }
    }

    @Test
    void overtakeTriggerUsesTheLiveRssGap() {
        assertFalse(CapSelSimulation.shouldConsiderOvertake(
                CapSelSimulation.OBJECT_LEAD, 101.0, 100.0));
        assertTrue(CapSelSimulation.shouldConsiderOvertake(
                CapSelSimulation.OBJECT_LEAD, 100.0, 100.0));
        assertTrue(CapSelSimulation.shouldConsiderOvertake(
                CapSelSimulation.OBJECT_LEAD, 99.0, 100.0));
        assertFalse(CapSelSimulation.shouldConsiderOvertake(
                CapSelSimulation.OBJECT_NONE, 50.0, 100.0));
    }

    @Test
    void overtakeProjectionUsesLeadSpeedAndProjectedEgoAcceleration() {
        double rssAt15 = CapSelSimulation.calculateRssSafetyDistance(15.0, 10.0);
        double rssAt18 = CapSelSimulation.calculateRssSafetyDistance(18.0, 10.0);
        double fasterLeadRss = CapSelSimulation.calculateRssSafetyDistance(18.0, 12.0);
        double requiredAt15 = CapSelSimulation.requiredOvertakeDistance(15.0, 10.0, rssAt15);
        double requiredAt18 = CapSelSimulation.requiredOvertakeDistance(18.0, 10.0, rssAt18);
        double fasterLead = CapSelSimulation.requiredOvertakeDistance(
                18.0, 12.0, fasterLeadRss);
        double closerLead = CapSelSimulation.requiredOvertakeDistance(
                18.0, 10.0, rssAt18 - 20.0);

        assertEquals(requiredAt18,
                CapSelSimulation.requiredOvertakeDistance(18.0), TOLERANCE);
        assertTrue(requiredAt18 > requiredAt15);
        assertTrue(fasterLead > requiredAt18);
        assertTrue(closerLead < requiredAt18);
    }

    @Test
    void overtakeProjectionRejectsALeadCarThatCannotBePassed() {
        double rssGap = CapSelSimulation.calculateRssSafetyDistance(18.0, 25.0);
        double requiredDistance = CapSelSimulation.requiredOvertakeDistance(
                18.0, 25.0, rssGap);
        assertEquals(Double.POSITIVE_INFINITY, requiredDistance);
    }

    @Test
    void abortReturnsOnlyWithAnRssGapAheadOrBehindTheLead() {
        assertArrayEquals(new double[] { 0.0, -1.0 },
                CapSelSimulation.rssAbortDecision(25.0, 300.0, 10.0), TOLERANCE);
        assertArrayEquals(new double[] { -1.0, 0.0 },
                CapSelSimulation.rssAbortDecision(25.0, 20.0, 10.0), TOLERANCE);
        assertArrayEquals(new double[] { 0.0, -1.0 },
                CapSelSimulation.rssAbortDecision(25.0, -80.0, 10.0), TOLERANCE);
        assertArrayEquals(new double[] { -1.0, 0.0 },
                CapSelSimulation.rssAbortDecision(25.0, -1.0, 10.0), TOLERANCE);
    }

    @Test
    void abortThresholdChangesWithEgoSpeedLeadGapAndOncomingSpeed() {
        double base = CapSelSimulation.requiredAbortDistance(25.0, 6.0, 20.0, 10.0, 18.0, 1.0, 0.0);
        double slowerEgo = CapSelSimulation.requiredAbortDistance(15.0, 6.0, 20.0, 10.0, 18.0, 1.0, 0.0);
        double fasterOncoming = CapSelSimulation.requiredAbortDistance(25.0, 6.0, 20.0, 10.0, 30.0, 1.0, 0.0);
        double largeLeadGap = CapSelSimulation.requiredAbortDistance(25.0, 6.0, 300.0, 10.0, 18.0, 1.0, 0.0);
        assertTrue(base > slowerEgo);
        assertTrue(fasterOncoming > base);
        assertTrue(base > largeLeadGap);
        assertTrue(base > 250.0, "a threat beyond 220 can require an abort");
        assertTrue(largeLeadGap < 200.0, "a threat below 220 need not require an abort yet");
        assertEquals(0.0, CapSelSimulation.requiredAbortDistance(25, 2, 20, 10, 18, 1, 0), TOLERANCE);
    }

    @Test
    void abortThresholdIncludesLaneReturnTimeAndTheCurrentLeadSpeed() {
        double slowLead = CapSelSimulation.requiredAbortDistance(25, 6, 20, 5, 18, 1, 0);
        double fasterLead = CapSelSimulation.requiredAbortDistance(25, 6, 20, 15, 18, 1, 0);
        double fullReturn = CapSelSimulation.requiredAbortDistance(25, 6, 300, 10, 18, 0, -1);
        double halfReturn = CapSelSimulation.requiredAbortDistance(25, 4, 300, 10, 18, 0, -1);
        assertTrue(slowLead > fasterLead);
        assertTrue(fullReturn > halfReturn);
        // Even with a clear lead gap, reserve the remaining physical lane change.
        assertTrue(halfReturn >= 25 + 18 + 5);
    }

    @Test
    void abortProjectionDistinguishesASafeReturnFromAnOncomingCollision() {
        // The lead is behind: returning right clears the oncoming lane in two ticks.
        assertFalse(CapSelSimulation.abortPathCollides(
                25.0, 6.0, -40.0, 10.0, 219.0, 0.0, 0.0, 0.0));
        // Even that return is too late when the oncoming car is already alongside.
        assertTrue(CapSelSimulation.abortPathCollides(
                25.0, 6.0, -40.0, 10.0, 20.0, 0.0, 0.0, 0.0));
        // A close lead car forces braking before the copied abort can return right.
        assertTrue(CapSelSimulation.abortPathCollides(
                25.0, 6.0, 20.0, 10.0, 80.0, 0.0, 0.0, 0.0));
    }

    @Test
    void abortProjectionIncludesTheRemainingActionAndLeadSpeed() {
        assertFalse(CapSelSimulation.abortPathCollides(
                25.0, 6.0, -40.0, 10.0, 90.0, 0.0, 0.0, 0.0));
        assertTrue(CapSelSimulation.abortPathCollides(
                25.0, 6.0, -40.0, 10.0, 90.0, 2.0, 0.0, 0.0));
        assertTrue(CapSelSimulation.abortPathCollides(
                25.0, 6.0, 100.0, 0.0, 150.0, 0.0, 0.0, 0.0));
        assertFalse(CapSelSimulation.abortPathCollides(
                25.0, 6.0, 100.0, 25.0, 150.0, 0.0, 0.0, 0.0));
    }

    @Test
    void fullBrakingCanSaveAnAbortThatWeakBrakingWouldLose() {
        assertTrue(CapSelSimulation.abortPathCollides(
                25, 6, 100, 10, 200, 0, 0, 0, 3));
        assertFalse(CapSelSimulation.abortPathCollides(
                25, 6, 100, 10, 200, 0, 0, 0, 5));
    }

    @Test
    void unsafeSpoofAbortUsesTheEmergencyLaneAndStaysStopped() {
        CapSelSimulation simulation = new CapSelSimulation(CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "0", "--spoof-distance", "80" }));
        ControlledSystem system = simulation.createSystem(seededRandom(10L));
        double[][] nominal = SystemState.sample(
                seededRandom(210L), CapSelSimulation.getOutputExpressions(),
                Perturbation.NONE, system, CapSelSimulation.HORIZON, 1);
        double[][] data = SystemState.sample(
                seededRandom(210L), CapSelSimulation.getOutputExpressions(),
                simulation.getAttack(0.0, seededRandom(211L)), system, CapSelSimulation.HORIZON, 1);
        var labels = CapSelSimulation.getOutputLabels();
        int mode = labels.indexOf("controller_mode");
        int avoidance = labels.indexOf("crash_avoidance");
        int count = labels.indexOf("crash_avoidance_count");
        int speed = labels.indexOf("ego_speed");
        int y = labels.indexOf("ego_y");
        boolean active = false;
        boolean stopped = false;
        double expectedAbortCount = 0.0;
        double previousSpeed = Double.POSITIVE_INFINITY;
        for (int step = 0; step < data.length; step++) {
            double[] frame = data[step];
            for (String label : labels) {
                if (label.startsWith("oncoming_") && !label.equals("oncoming_ttc")) {
                    int column = labels.indexOf(label);
                    assertEquals(nominal[step][column], frame[column], TOLERANCE,
                            "emergency braking must not change the oncoming traffic");
                }
            }
            if (frame[mode] == CapSelSimulation.MODE_CRASH_AVOIDANCE) {
                if (!active) {
                    assertTrue(step > 0);
                    assertTrue(data[step - 1][mode] == CapSelSimulation.MODE_MOVE_LEFT
                            || data[step - 1][mode] == CapSelSimulation.MODE_PASS
                            || data[step - 1][mode] == CapSelSimulation.MODE_ABORT);
                    expectedAbortCount = data[step - 1][labels.indexOf("abort_count")]
                            + (data[step - 1][mode] == CapSelSimulation.MODE_ABORT ? 0.0 : 1.0);
                }
                active = true;
                assertEquals(1.0, frame[avoidance], TOLERANCE);
                assertEquals(1.0, frame[count], TOLERANCE);
                assertTrue(frame[speed] <= previousSpeed);
                previousSpeed = frame[speed];
                if (stopped) {
                    assertEquals(0.0, frame[speed], TOLERANCE);
                    assertEquals(CapSelSimulation.EMERGENCY_LANE_Y, frame[y], TOLERANCE);
                }
                stopped |= frame[speed] == 0.0 && frame[y] == CapSelSimulation.EMERGENCY_LANE_Y;
            } else {
                assertFalse(active, "crash avoidance must remain latched");
                assertTrue(frame[y] <= CapSelSimulation.LEFT_LANE_Y);
                assertEquals(0.0, frame[count], TOLERANCE);
            }
        }
        assertTrue(active);
        assertTrue(stopped);
        assertEquals(expectedAbortCount, data[data.length - 1][labels.indexOf("abort_count")], TOLERANCE);
        assertEquals(0.0, data[data.length - 1][labels.indexOf("crash")], TOLERANCE);
    }

    @Test
    void oncomingTrafficSamplesAroundItsTargetRateWithRssSpacing() {
        DefaultRandomGenerator random = seededRandom(42L);
        double speed = CapSelSimulation.ONCOMING_SPEED;
        double rssGap = CapSelSimulation.calculateRssSafetyDistance(speed, speed);
        int total = 0;
        int samples = 20_000;
        for (int i = 0; i < samples; i++) {
            int headway = CapSelSimulation.sampleOncomingSpawnInterval(random);
            assertTrue(headway * speed >= rssGap);
            total += headway;
        }
        assertEquals(3600.0 / CapSelSimulation.ONCOMING_VEHICLES_PER_HOUR,
                (double) total / samples, 0.75);
    }

    @Test
    void collisionCheckCatchesCrossingsBetweenSavedFrames() {
        assertTrue(CapSelSimulation.sweptVehiclesOverlap(12.464, -30.536, 0.0, 0.0));
        assertTrue(CapSelSimulation.sweptVehiclesOverlap(-12.464, 30.536, 0.0, 0.0));
        assertTrue(CapSelSimulation.sweptVehiclesOverlap(6.0, 5.0, 2.0, 2.0));
        assertFalse(CapSelSimulation.sweptVehiclesOverlap(6.0, 7.0, 0.0, 0.0));
    }

    @Test
    void collisionCheckRequiresLongitudinalAndLateralOverlapAtTheSameTime() {
        assertFalse(CapSelSimulation.sweptVehiclesOverlap(12.464, -30.536, 4.0, 4.0));
        assertFalse(CapSelSimulation.sweptVehiclesOverlap(12.464, -30.536, 4.0, 2.0));
        assertTrue(CapSelSimulation.sweptVehiclesOverlap(12.464, -30.536, 2.0, 0.0));
        assertFalse(CapSelSimulation.sweptVehiclesOverlap(30.0, 0.0, 2.0, 4.0));
        assertTrue(CapSelSimulation.sweptVehiclesOverlap(30.0, 0.0, 4.0, 2.0));
    }

    @Test
    void nominalTrafficRemainsCrashAndAbortFreeAcrossSeeds() {
        CapSelSimulation simulation = new CapSelSimulation(CapSelSimulation.RunRequest.parse(
                new String[] { "none" }));
        var labels = CapSelSimulation.getOutputLabels();
        var expressions = CapSelSimulation.getOutputExpressions();
        int crashColumn = labels.indexOf("crash");
        int abortColumn = labels.indexOf("abort_count");
        int completeColumn = labels.indexOf("overtake_complete");
        int modeColumn = labels.indexOf("controller_mode");
        int avoidanceColumn = labels.indexOf("crash_avoidance_count");
        for (long seed : new long[] { 10L, 42L, 101L, 202L, 303L, 4172297109663331294L }) {
            ControlledSystem system = simulation.createSystem(seededRandom(seed));
            DefaultRandomGenerator environment = seededRandom(seed + 200L);
            int completions = 0;
            int starts = 0;
            for (int run = 0; run < 100; run++) {
                double[][] data = SystemState.sample(
                        environment, expressions, Perturbation.NONE, system,
                        CapSelSimulation.HORIZON, 1);
                double[] last = data[CapSelSimulation.HORIZON - 1];
                assertEquals(0.0, last[crashColumn], TOLERANCE,
                        "nominal crash for seed " + seed + ", run " + run);
                assertEquals(0.0, last[abortColumn], TOLERANCE,
                        "nominal abort for seed " + seed + ", run " + run);
                assertEquals(0.0, last[avoidanceColumn], TOLERANCE,
                        "nominal crash avoidance for seed " + seed + ", run " + run);
                for (double[] step : data) {
                    if (step[modeColumn] == CapSelSimulation.MODE_MOVE_LEFT) {
                        starts++;
                        break;
                    }
                }
                if (last[completeColumn] > 0.5) {
                    completions++;
                }
            }
            if (seed == 10L) {
                assertEquals(100, completions, "default-seed nominal completions");
            }
            System.out.printf("Nominal seed %d: %d/100 started, %d/100 completed%n",
                    seed, starts, completions);
        }
    }

    @Test
    void removalIsSampledOncePerOncomingEncounter() {
        CapSelSimulation simulation = new CapSelSimulation(
                CapSelSimulation.RunRequest.parse(new String[] { "removal", "0" }));
        ControlledSystem system = simulation.createSystem(seededRandom(10L));
        CountingRandomGenerator attackRandom = new CountingRandomGenerator();
        attackRandom.setSeed(211L);

        SystemState.sample(
                seededRandom(210L),
                CapSelSimulation.getOutputExpressions(),
                simulation.getAttack(0.0, attackRandom),
                system,
                CapSelSimulation.HORIZON,
                1);

        assertTrue(attackRandom.nextDoubleCalls > 1);
        assertTrue(attackRandom.nextDoubleCalls < 20);
    }

    @Test
    void removalRunIsReproducibleWithSeparatedRandomStreams() {
        double[][] first = sampleRemovalRun(15.0);
        double[][] second = sampleRemovalRun(15.0);

        assertEquals(first.length, second.length);
        for (int step = 0; step < first.length; step++) {
            assertArrayEquals(first[step], second[step], TOLERANCE);
        }
    }

    private static double[][] sampleRemovalRun(double bearing) {
        CapSelSimulation simulation = new CapSelSimulation(
                CapSelSimulation.RunRequest.parse(
                        new String[] { "removal", Double.toString(bearing) }));
        ControlledSystem system = simulation.createSystem(seededRandom(10L));
        return SystemState.sample(
                seededRandom(210L),
                CapSelSimulation.getOutputExpressions(),
                simulation.getAttack(bearing, seededRandom(211L)),
                system,
                CapSelSimulation.HORIZON,
                1);
    }

    @Test
    void outcomeCountExcludesAvoidanceStartedAfterACrash() {
        double[][] data = { { 0.0, 0.0 }, { 1.0, 0.0 }, { 1.0, 1.0 }, { 1.0, 1.0 } };
        assertEquals(new CapSelSimulation.RunCounts(1, 0),
                CapSelSimulation.countRunOutcomes(data, 0, 1));
    }

    @Test
    void outcomeCountRetainsAvoidanceStartedBeforeALaterCrash() {
        double[][] data = { { 0.0, 0.0 }, { 0.0, 1.0 }, { 1.0, 1.0 }, { 1.0, 1.0 } };
        assertEquals(new CapSelSimulation.RunCounts(1, 1),
                CapSelSimulation.countRunOutcomes(data, 0, 1));
    }

    @Test
    void avoidanceStartedBeforeMotionCountsOnTheCollisionTick() {
        double[][] data = { { 0.0, 0.0 }, { 1.0, 1.0 }, { 1.0, 1.0 } };
        assertEquals(new CapSelSimulation.RunCounts(1, 1),
                CapSelSimulation.countRunOutcomes(data, 0, 1));
    }

    @Test
    void sustainedEmergencyModeCountsAsOneManeuver() {
        double[][] data = { { 0.0, 0.0 }, { 0.0, 1.0 }, { 0.0, 1.0 }, { 0.0, 1.0 } };
        assertEquals(new CapSelSimulation.RunCounts(0, 1),
                CapSelSimulation.countRunOutcomes(data, 0, 1));
    }

    @Test
    void removalRunsNeverIncrementAvoidancesAfterTheFirstCrash() {
        CapSelSimulation simulation = new CapSelSimulation(
                CapSelSimulation.RunRequest.parse(new String[] { "removal", "15" }));
        // This layout includes collisions under removal with the calculated controller.
        ControlledSystem system = simulation.createSystem(seededRandom(2L));
        var expressions = CapSelSimulation.getOutputExpressions();
        var labels = CapSelSimulation.getOutputLabels();
        int crash = labels.indexOf("crash");
        int avoidances = labels.indexOf("crash_avoidance_count");
        int flag = labels.indexOf("crash_avoidance");
        DefaultRandomGenerator environment = seededRandom(202L);
        var attack = simulation.getAttack(15.0, seededRandom(203L));
        int crashedRuns = 0;
        for (int run = 0; run < 50; run++) {
            double[][] data = SystemState.sample(
                    environment, expressions, attack, system, CapSelSimulation.HORIZON, 1);
            boolean alreadyCrashed = false;
            double previousCount = 0.0;
            for (double[] frame : data) {
                if (alreadyCrashed) {
                    assertEquals(previousCount, frame[avoidances], TOLERANCE,
                            "avoidance count increased after a removal crash");
                }
                assertEquals(frame[avoidances] > 0.5 ? 1.0 : 0.0, frame[flag], TOLERANCE);
                alreadyCrashed |= frame[crash] > 0.5;
                previousCount = frame[avoidances];
            }
            if (alreadyCrashed) {
                crashedRuns++;
            }
        }
        assertTrue(crashedRuns > 0, "the regression must exercise collided trajectories");
    }

    private static DefaultRandomGenerator seededRandom(long seed) {
        DefaultRandomGenerator random = new DefaultRandomGenerator();
        random.setSeed(seed);
        return random;
    }

    private static final class CountingRandomGenerator extends DefaultRandomGenerator {
        private int nextDoubleCalls;

        @Override
        public double nextDouble() {
            nextDoubleCalls++;
            return super.nextDouble();
        }
    }

    @Test
    void attackModeNamesAreAccepted() {
        assertEquals(CapSelSimulation.AttackType.NONE,
                CapSelSimulation.AttackType.parse("none"));
        assertEquals(CapSelSimulation.AttackType.SPOOF,
                CapSelSimulation.AttackType.parse("spoof"));
        assertEquals(CapSelSimulation.AttackType.REMOVAL,
                CapSelSimulation.AttackType.parse("removal"));
    }

    @Test
    void defaultSeedPreservesTheExistingReproducibleRun() {
        CapSelSimulation.RunRequest request = CapSelSimulation.RunRequest.parse(
                new String[] { "removal", "sweep" });

        assertEquals(CapSelSimulation.DEFAULT_BASE_SEED, request.configuredBaseSeed());
        assertFalse(request.randomSeedRequested());
        assertFalse(request.usesSeedSpecificOutput());
        assertEquals("default", request.seedMode());
    }

    @Test
    void explicitAndRandomSeedOptionsAreParsed() {
        CapSelSimulation.RunRequest explicit = CapSelSimulation.RunRequest.parse(
                new String[] { "removal", "sweep", "--seed", "824739221" });
        CapSelSimulation.RunRequest equalsForm = CapSelSimulation.RunRequest.parse(
                new String[] { "spoof", "sweep", "--seed=-42" });
        CapSelSimulation.RunRequest random = CapSelSimulation.RunRequest.parse(
                new String[] { "removal", "sweep", "--random-seed" });

        assertEquals(824739221L, explicit.configuredBaseSeed());
        assertTrue(explicit.usesSeedSpecificOutput());
        assertEquals("explicit", explicit.seedMode());
        assertEquals(-42L, equalsForm.configuredBaseSeed());
        assertTrue(random.randomSeedRequested());
        assertTrue(random.usesSeedSpecificOutput());
        assertEquals("random", random.seedMode());
    }

    @Test
    void conflictingOrMissingSeedOptionsAreRejected() {
        assertThrows(IllegalArgumentException.class,
                () -> CapSelSimulation.RunRequest.parse(
                        new String[] { "removal", "sweep", "--random-seed", "--seed", "1" }));
        assertThrows(IllegalArgumentException.class,
                () -> CapSelSimulation.RunRequest.parse(
                        new String[] { "removal", "sweep", "--seed" }));
    }
}
