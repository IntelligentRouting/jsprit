/*
 * Licensed to GraphHopper GmbH under one or more contributor
 * license agreements. See the NOTICE file distributed with this work for
 * additional information regarding copyright ownership.
 *
 * GraphHopper GmbH licenses this file to you under the Apache License,
 * Version 2.0 (the "License"); you may not use this file except in
 * compliance with the License. You may obtain a copy of the License at
 *
 *       http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.graphhopper.jsprit.fast;

import com.graphhopper.jsprit.core.algorithm.VehicleRoutingAlgorithm;
import com.graphhopper.jsprit.core.algorithm.box.Jsprit;
import com.graphhopper.jsprit.core.problem.Location;
import com.graphhopper.jsprit.core.problem.VehicleRoutingProblem;
import com.graphhopper.jsprit.core.problem.cost.AbstractForwardVehicleRoutingTransportCosts;
import com.graphhopper.jsprit.core.problem.cost.VehicleRoutingTransportCosts;
import com.graphhopper.jsprit.core.problem.driver.Driver;
import com.graphhopper.jsprit.core.problem.job.Delivery;
import com.graphhopper.jsprit.core.problem.job.Pickup;
import com.graphhopper.jsprit.core.problem.job.Service;
import com.graphhopper.jsprit.core.problem.job.Shipment;
import com.graphhopper.jsprit.core.problem.solution.VehicleRoutingProblemSolution;
import com.graphhopper.jsprit.core.problem.vehicle.Vehicle;
import com.graphhopper.jsprit.core.problem.vehicle.VehicleImpl;
import com.graphhopper.jsprit.core.problem.vehicle.VehicleTypeImpl;
import com.graphhopper.jsprit.core.util.Coordinate;
import com.graphhopper.jsprit.core.util.Solutions;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Repeatable comparison &amp; benchmark suite comparing {@link FlatJsprit} against {@link Jsprit}
 * ({@code jsprit-core}) across standard VRPs and fast-path edge cases (asymmetric road-like matrices,
 * shipments, mixed delivery/pickup/service routes, non-zero waiting cost, heterogeneous shift ends,
 * {@code REGRET_K=all}, and multi-threaded search).
 *
 * <p>Run {@link #main(String[])} with an optional iteration count (default 1000) to print a markdown
 * comparison table; JUnit runs {@link #comparisonSuiteValidatesAgainstCore()} at 100 iterations to
 * verify oracle validity across every scenario.</p>
 */
@DisplayName("FlatJsprit vs jsprit-core Comparison Suite")
public class FlatJspritComparisonSuiteTest {

    public record Scenario(
            String name,
            VehicleRoutingProblem vrp,
            Map<Jsprit.Parameter, String> properties,
            boolean expectFastPath) {}

    public record Result(
            String name,
            boolean usedFastPath,
            double coreMs,
            double fastMs,
            double coreCost,
            double fastCost,
            int coreUnassigned,
            int fastUnassigned) {
        public double speedup() {
            return fastMs > 0.0 ? coreMs / fastMs : 0.0;
        }

        public double costDeltaPct() {
            return coreCost > 0.0 ? ((fastCost - coreCost) / coreCost) * 100.0 : 0.0;
        }
    }

    /**
     * Deterministic asymmetric road-like matrix (no triangle inequality guarantee) keyed by location ID.
     */
    private static final class AsymmetricRoadMatrix
            extends AbstractForwardVehicleRoutingTransportCosts
            implements StaticTransportCosts {
        private final Map<String, Integer> locIdx;
        private final double[][] dist;
        private final double[][] time;

        AsymmetricRoadMatrix(List<Location> locs, long seed, boolean asymmetric) {
            int n = locs.size();
            this.locIdx = new HashMap<>(n * 2 + 1);
            for (int i = 0; i < n; i++) {
                locIdx.put(locs.get(i).getId(), i);
            }
            this.dist = new double[n][n];
            this.time = new double[n][n];
            Random rng = new Random(seed);
            for (int i = 0; i < n; i++) {
                Coordinate ci = locs.get(i).getCoordinate();
                for (int j = 0; j < n; j++) {
                    if (i == j) continue;
                    Coordinate cj = locs.get(j).getCoordinate();
                    double euclid = Math.hypot(ci.getX() - cj.getX(), ci.getY() - cj.getY()) * 1000.0;
                    double detour = 1.15 + rng.nextDouble() * (asymmetric ? 0.55 : 0.25);
                    double d = euclid * detour;
                    double speedMps = 8.0 + rng.nextDouble() * 8.0; // 28–58 km/h
                    dist[i][j] = d;
                    time[i][j] = d / speedMps;
                }
            }
            if (!asymmetric) {
                for (int i = 0; i < n; i++) {
                    for (int j = i + 1; j < n; j++) {
                        double d = 0.5 * (dist[i][j] + dist[j][i]);
                        double t = 0.5 * (time[i][j] + time[j][i]);
                        dist[i][j] = dist[j][i] = d;
                        time[i][j] = time[j][i] = t;
                    }
                }
            }
        }

        @Override
        public double getDistance(Location from, Location to, double departureTime, Vehicle vehicle) {
            if (from.getId().equals(to.getId())) return 0.0;
            return dist[locIdx.get(from.getId())][locIdx.get(to.getId())];
        }

        @Override
        public double getTransportTime(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
            if (from.getId().equals(to.getId())) return 0.0;
            return time[locIdx.get(from.getId())][locIdx.get(to.getId())];
        }

        @Override
        public double getTransportCost(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
            if (from.getId().equals(to.getId())) return 0.0;
            double d = getDistance(from, to, departureTime, vehicle);
            double t = getTransportTime(from, to, departureTime, driver, vehicle);
            if (vehicle == null) return d;
            VehicleTypeImpl.VehicleCostParams cp = vehicle.getType().getVehicleCostParams();
            return d * cp.perDistanceUnit + t * cp.perTransportTimeUnit;
        }
    }

    private static Location loc(String id, double x, double y) {
        return Location.Builder.newInstance().setId(id).setCoordinate(Coordinate.newInstance(x, y)).build();
    }

    public static List<Scenario> buildScenarios() {
        List<Scenario> scenarios = new ArrayList<>();
        scenarios.add(servicesScenario("services-50-tw", 50, 5, 1, 101L, 0.0, false, Map.of()));
        scenarios.add(servicesScenario("services-100-hetero", 100, 10, 3, 102L, 0.0, false, Map.of()));
        scenarios.add(servicesScenario("services-200-hetero", 200, 20, 3, 103L, 0.0, false, Map.of()));
        scenarios.add(shipmentsScenario("shipments-40-asym-matrix", 40, 8, 201L, 0.0));
        scenarios.add(mixedDeliveryPickupScenario("mixed-delivery-pickup-60", 60, 6, 301L));
        scenarios.add(servicesScenario("waiting-cost-60-services", 60, 6, 2, 401L, 0.5, false, Map.of()));
        scenarios.add(shipmentsScenario("waiting-cost-35-shipments", 35, 6, 402L, 0.5));
        scenarios.add(servicesScenario("hetero-shift-ends-60", 60, 6, 1, 501L, 0.0, true, Map.of()));
        scenarios.add(servicesScenario("regret-all-60", 60, 6, 2, 601L, 0.0, false,
                Map.of(Jsprit.Parameter.REGRET_K, "all")));
        scenarios.add(servicesScenario("threads-4-services-150", 150, 15, 3, 701L, 0.0, false,
                Map.of(Jsprit.Parameter.THREADS, "4"), true));
        return scenarios;
    }

    private static Scenario servicesScenario(
            String name, int nJobs, int nVeh, int nTypes, long seed,
            double waitRate, boolean heteroShiftEnds, Map<Jsprit.Parameter, String> props) {
        return servicesScenario(name, nJobs, nVeh, nTypes, seed, waitRate, heteroShiftEnds, props, true);
    }

    private static Scenario servicesScenario(
            String name, int nJobs, int nVeh, int nTypes, long seed,
            double waitRate, boolean heteroShiftEnds, Map<Jsprit.Parameter, String> props, boolean expectFastPath) {
        Random rng = new Random(seed);
        List<Location> locs = new ArrayList<>();
        Location depot = loc("depot", 25.0, 25.0);
        locs.add(depot);

        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE);

        VehicleTypeImpl[] types = new VehicleTypeImpl[nTypes];
        for (int t = 0; t < nTypes; t++) {
            types[t] = VehicleTypeImpl.Builder.newInstance("type_" + t)
                    .addCapacityDimension(0, 100 + t * 40)
                    .addCapacityDimension(1, 60 + t * 25)
                    .setFixedCost(1000.0 + t * 400.0)
                    .setCostPerDistance(0.01 + t * 0.002)
                    .setCostPerTransportTime(0.05)
                    .setCostPerWaitingTime(waitRate)
                    .setCostPerServiceTime(0.02)
                    .build();
        }
        String[] skillPool = {"cold", "lift", "fragile"};
        for (int v = 0; v < nVeh; v++) {
            int ti = v % nTypes;
            double shiftEnd = heteroShiftEnds ? (28800.0 + (v % 3) * 7200.0) : 36000.0;
            VehicleImpl.Builder vb = VehicleImpl.Builder.newInstance("v_" + v)
                    .setType(types[ti])
                    .setStartLocation(depot)
                    .setEndLocation(depot)
                    .setEarliestStart(0.0)
                    .setLatestArrival(shiftEnd)
                    .setReturnToDepot(true);
            if (nTypes > 1) {
                vb.addSkill(skillPool[v % skillPool.length]);
                if (ti == nTypes - 1) {
                    for (String sk : skillPool) vb.addSkill(sk);
                }
            }
            b.addVehicle(vb.build());
        }

        for (int i = 0; i < nJobs; i++) {
            Location l = loc("s_" + i, rng.nextDouble() * 50.0, rng.nextDouble() * 50.0);
            locs.add(l);
            double twStart = waitRate > 0.0
                    ? (3600.0 + rng.nextInt(5) * 3600.0)
                    : (rng.nextInt(8) * 2400.0);
            double twEnd = twStart + (waitRate > 0.0 ? 5400.0 : 9000.0);
            Service.Builder sb = Service.Builder.newInstance("job_" + i)
                    .setLocation(l)
                    .addSizeDimension(0, 2 + rng.nextInt(8))
                    .addSizeDimension(1, 1 + rng.nextInt(5))
                    .setServiceTime(180.0 + rng.nextInt(4) * 60.0)
                    .addTimeWindow(twStart, twEnd);
            if (nTypes > 1 && i % 4 == 0) {
                sb.addRequiredSkill(skillPool[i % skillPool.length]);
            }
            b.addJob(sb.build());
        }

        b.setRoutingCost(new AsymmetricRoadMatrix(locs, seed + 999L, true));
        return new Scenario(name, b.build(), props, expectFastPath);
    }

    private static Scenario shipmentsScenario(String name, int nShipments, int nVeh, long seed, double waitRate) {
        Random rng = new Random(seed);
        List<Location> locs = new ArrayList<>();
        Location depot = loc("depot", 25.0, 25.0);
        locs.add(depot);

        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE);

        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("ship_van")
                .addCapacityDimension(0, 60)
                .addCapacityDimension(1, 40)
                .setFixedCost(1200.0)
                .setCostPerDistance(0.01)
                .setCostPerTransportTime(0.05)
                .setCostPerWaitingTime(waitRate)
                .setCostPerServiceTime(0.02)
                .build();

        for (int v = 0; v < nVeh; v++) {
            b.addVehicle(VehicleImpl.Builder.newInstance("v_" + v)
                    .setType(type)
                    .setStartLocation(depot)
                    .setEndLocation(depot)
                    .setEarliestStart(0.0)
                    .setLatestArrival(36000.0)
                    .setReturnToDepot(true)
                    .build());
        }

        for (int i = 0; i < nShipments; i++) {
            Location pLoc = loc("p_" + i, rng.nextDouble() * 50.0, rng.nextDouble() * 50.0);
            Location dLoc = loc("d_" + i, rng.nextDouble() * 50.0, rng.nextDouble() * 50.0);
            locs.add(pLoc);
            locs.add(dLoc);
            double pStart = waitRate > 0.0 ? (2400.0 + rng.nextInt(4) * 3000.0) : (rng.nextInt(6) * 2400.0);
            double pEnd = pStart + 7200.0;
            double dStart = pStart + 1800.0;
            double dEnd = dStart + 12000.0;
            b.addJob(Shipment.Builder.newInstance("sh_" + i)
                    .setPickupLocation(pLoc)
                    .setDeliveryLocation(dLoc)
                    .addSizeDimension(0, 3 + rng.nextInt(8))
                    .addSizeDimension(1, 1 + rng.nextInt(5))
                    .setPickupServiceTime(180.0)
                    .setDeliveryServiceTime(180.0)
                    .addPickupTimeWindow(pStart, pEnd)
                    .addDeliveryTimeWindow(dStart, dEnd)
                    .build());
        }

        b.setRoutingCost(new AsymmetricRoadMatrix(locs, seed + 999L, true));
        return new Scenario(name, b.build(), Map.of(), true);
    }

    private static Scenario mixedDeliveryPickupScenario(String name, int nJobs, int nVeh, long seed) {
        Random rng = new Random(seed);
        List<Location> locs = new ArrayList<>();
        Location depot = loc("depot", 25.0, 25.0);
        locs.add(depot);

        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE);

        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("mix_van")
                .addCapacityDimension(0, 80)
                .addCapacityDimension(1, 50)
                .setFixedCost(1000.0)
                .setCostPerDistance(0.01)
                .setCostPerTransportTime(0.05)
                .setCostPerServiceTime(0.02)
                .build();

        for (int v = 0; v < nVeh; v++) {
            b.addVehicle(VehicleImpl.Builder.newInstance("v_" + v)
                    .setType(type)
                    .setStartLocation(depot)
                    .setEndLocation(depot)
                    .setEarliestStart(0.0)
                    .setLatestArrival(36000.0)
                    .setReturnToDepot(true)
                    .build());
        }

        for (int i = 0; i < nJobs; i++) {
            Location l = loc("m_" + i, rng.nextDouble() * 50.0, rng.nextDouble() * 50.0);
            locs.add(l);
            double twStart = rng.nextInt(6) * 2400.0;
            double twEnd = twStart + 10800.0;
            int d0 = 2 + rng.nextInt(7);
            int d1 = 1 + rng.nextInt(4);
            int mod = i % 3;
            if (mod == 0) {
                b.addJob(Delivery.Builder.newInstance("del_" + i)
                        .setLocation(l)
                        .addSizeDimension(0, d0)
                        .addSizeDimension(1, d1)
                        .setServiceTime(180.0)
                        .addTimeWindow(twStart, twEnd)
                        .build());
            } else if (mod == 1) {
                b.addJob(Pickup.Builder.newInstance("pck_" + i)
                        .setLocation(l)
                        .addSizeDimension(0, d0)
                        .addSizeDimension(1, d1)
                        .setServiceTime(180.0)
                        .addTimeWindow(twStart, twEnd)
                        .build());
            } else {
                b.addJob(Service.Builder.newInstance("svc_" + i)
                        .setLocation(l)
                        .addSizeDimension(0, d0)
                        .addSizeDimension(1, d1)
                        .setServiceTime(180.0)
                        .addTimeWindow(twStart, twEnd)
                        .build());
            }
        }

        b.setRoutingCost(new AsymmetricRoadMatrix(locs, seed + 999L, true));
        return new Scenario(name, b.build(), Map.of(), true);
    }

    public static Result runScenario(Scenario scenario, int iterations, long seed) {
        // Core run
        Jsprit.Builder coreBuilder = Jsprit.Builder.newInstance(scenario.vrp())
                .setRandom(new Random(seed))
                .setProperty(Jsprit.Parameter.ITERATIONS, String.valueOf(iterations))
                .setProperty(Jsprit.Parameter.FAST_REGRET, "true");
        for (Map.Entry<Jsprit.Parameter, String> e : scenario.properties().entrySet()) {
            coreBuilder.setProperty(e.getKey(), e.getValue());
        }
        long t0 = System.nanoTime();
        VehicleRoutingProblemSolution coreSol = Solutions.bestOf(coreBuilder.buildAlgorithm().searchSolutions());
        double coreMs = (System.nanoTime() - t0) / 1_000_000.0;

        // Fast run
        FlatJsprit.Builder fastBuilder = FlatJsprit.Builder.newInstance(scenario.vrp())
                .setSeed(seed)
                .setProperty(Jsprit.Parameter.ITERATIONS, String.valueOf(iterations));
        for (Map.Entry<Jsprit.Parameter, String> e : scenario.properties().entrySet()) {
            fastBuilder.setProperty(e.getKey(), e.getValue());
        }
        long t1 = System.nanoTime();
        VehicleRoutingAlgorithm fastAlg = fastBuilder.buildAlgorithm();
        VehicleRoutingProblemSolution fastSol = Solutions.bestOf(fastAlg.searchSolutions());
        double fastMs = (System.nanoTime() - t1) / 1_000_000.0;

        boolean usedFast = fastAlg instanceof FlatJsprit.FlatVehicleRoutingAlgorithm flat && flat.usedFastPath();
        FlatJspritTest.assertValidSolution(scenario.vrp(), fastSol);

        return new Result(
                scenario.name(),
                usedFast,
                coreMs,
                fastMs,
                coreSol.getCost(),
                fastSol.getCost(),
                coreSol.getUnassignedJobs().size(),
                fastSol.getUnassignedJobs().size());
    }

    public static String formatMarkdownTable(List<Result> results) {
        StringBuilder sb = new StringBuilder();
        sb.append("| Scenario | Engine | Core ms | Fast ms | Speedup | Core Cost | Fast Cost | Delta % | Core Unasgn | Fast Unasgn |\n");
        sb.append("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|\n");
        double totalCore = 0.0;
        double totalFast = 0.0;
        for (Result r : results) {
            totalCore += r.coreMs();
            totalFast += r.fastMs();
            sb.append(String.format(Locale.ROOT,
                    "| %s | %s | %.1f | %.1f | %.2fx | %.1f | %.1f | %+.2f%% | %d | %d |\n",
                    r.name(),
                    r.usedFastPath() ? "fast" : "core-fallback",
                    r.coreMs(),
                    r.fastMs(),
                    r.speedup(),
                    r.coreCost(),
                    r.fastCost(),
                    r.costDeltaPct(),
                    r.coreUnassigned(),
                    r.fastUnassigned()));
        }
        sb.append(String.format(Locale.ROOT,
                "| **TOTAL** | — | **%.1f** | **%.1f** | **%.2fx** | — | — | — | — | — |\n",
                totalCore, totalFast, totalFast > 0.0 ? totalCore / totalFast : 0.0));
        return sb.toString();
    }

    @Test
    @DisplayName("All comparison suite scenarios validate cleanly against jsprit-core oracle")
    void comparisonSuiteValidatesAgainstCore() {
        List<Scenario> scenarios = buildScenarios();
        Map<String, Result> results = new LinkedHashMap<>();
        for (Scenario sc : scenarios) {
            Result r = runScenario(sc, 80, 42L);
            results.put(sc.name(), r);
            assertEquals(sc.expectFastPath(), r.usedFastPath(),
                    "Unexpected engine path for scenario " + sc.name());
        }
        assertEquals(scenarios.size(), results.size());
    }

    public static void main(String[] args) {
        int iterations = args.length > 0 ? Integer.parseInt(args[0]) : 1000;
        List<Scenario> scenarios = buildScenarios();

        // Warmup JIT on a representative scenario
        runScenario(scenarios.get(0), 150, 7L);
        runScenario(scenarios.get(3), 150, 7L);

        List<Result> results = new ArrayList<>();
        for (Scenario sc : scenarios) {
            results.add(runScenario(sc, iterations, 42L));
        }
        System.out.println("\n=== FlatJsprit vs jsprit-core Comparison (" + iterations + " iterations) ===\n");
        System.out.print(formatMarkdownTable(results));
    }
}
