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
import com.graphhopper.jsprit.core.algorithm.listener.AlgorithmStartsListener;
import com.graphhopper.jsprit.core.algorithm.listener.IterationEndsListener;
import com.graphhopper.jsprit.core.algorithm.state.StateManager;
import com.graphhopper.jsprit.core.algorithm.termination.IterationWithoutImprovementTermination;
import com.graphhopper.jsprit.core.algorithm.termination.TimeTermination;
import com.graphhopper.jsprit.core.algorithm.termination.VariationCoefficientTermination;
import com.graphhopper.jsprit.core.problem.Capacity;
import com.graphhopper.jsprit.core.problem.Location;
import com.graphhopper.jsprit.core.problem.VehicleRoutingProblem;
import com.graphhopper.jsprit.core.problem.constraint.ConstraintManager;
import com.graphhopper.jsprit.core.problem.constraint.HardRouteConstraint;
import com.graphhopper.jsprit.core.problem.cost.AbstractForwardVehicleRoutingTransportCosts;
import com.graphhopper.jsprit.core.problem.cost.VehicleRoutingActivityCosts;
import com.graphhopper.jsprit.core.problem.cost.VehicleRoutingTransportCosts;
import com.graphhopper.jsprit.core.problem.driver.Driver;
import com.graphhopper.jsprit.core.problem.job.Break;
import com.graphhopper.jsprit.core.problem.job.Delivery;
import com.graphhopper.jsprit.core.problem.job.EnRouteDelivery;
import com.graphhopper.jsprit.core.problem.job.Job;
import com.graphhopper.jsprit.core.problem.job.Pickup;
import com.graphhopper.jsprit.core.problem.job.Service;
import com.graphhopper.jsprit.core.problem.job.Shipment;
import com.graphhopper.jsprit.core.problem.solution.VehicleRoutingProblemSolution;
import com.graphhopper.jsprit.core.problem.solution.route.VehicleRoute;
import com.graphhopper.jsprit.core.problem.solution.route.activity.BreakActivity;
import com.graphhopper.jsprit.core.problem.solution.route.activity.DeliverShipment;
import com.graphhopper.jsprit.core.problem.solution.route.activity.DeliveryActivity;
import com.graphhopper.jsprit.core.problem.solution.route.activity.PickupActivity;
import com.graphhopper.jsprit.core.problem.solution.route.activity.PickupShipment;
import com.graphhopper.jsprit.core.problem.solution.route.activity.TimeWindow;
import com.graphhopper.jsprit.core.problem.solution.route.activity.TourActivity;
import com.graphhopper.jsprit.core.problem.vehicle.Vehicle;
import com.graphhopper.jsprit.core.problem.vehicle.VehicleImpl;
import com.graphhopper.jsprit.core.problem.vehicle.VehicleTypeImpl;
import com.graphhopper.jsprit.core.util.Coordinate;
import com.graphhopper.jsprit.core.util.EuclideanCosts;
import com.graphhopper.jsprit.core.util.Solutions;
import com.graphhopper.jsprit.core.util.UnassignedJobReasonTracker;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

@DisplayName("FlatJsprit Dual-Oracle & Eligibility Tests")
class FlatJspritTest {

    private abstract static class StaticForwardTransportCosts
            extends AbstractForwardVehicleRoutingTransportCosts
            implements StaticTransportCosts {}

    /**
     * Independently verifies every route of a materialized {@link VehicleRoutingProblemSolution}
     * against jsprit's own transport costs, capacities, time windows, skills, shipment precedence,
     * fleet uniqueness, and total route cost.
     */
    static void assertValidSolution(VehicleRoutingProblem vrp, VehicleRoutingProblemSolution sol) {
        assertNotNull(sol);
        boolean finite = vrp.getFleetSize() == VehicleRoutingProblem.FleetSize.FINITE;
        Set<String> usedVehicles = new HashSet<>();
        Set<String> seenJobs = new HashSet<>();
        VehicleRoutingTransportCosts tc = vrp.getTransportCosts();
        double recomputedRoutesCost = 0.0;

        for (VehicleRoute route : sol.getRoutes()) {
            Vehicle v = route.getVehicle();
            assertNotNull(v);
            if (finite) {
                assertTrue(usedVehicles.add(v.getId()), "Duplicate vehicle used in finite fleet: " + v.getId());
            }

            Capacity vehCap = v.getType().getCapacityDimensions();
            int nDims = vehCap.getNuOfDimensions();
            int[] load = new int[nDims];

            // Pre-load depot deliveries (Delivery, not DeliverShipment)
            for (TourActivity act : route.getActivities()) {
                if (act instanceof DeliveryActivity && !(act instanceof DeliverShipment)) {
                    Capacity sz = act.getSize();
                    for (int d = 0; d < nDims; d++) {
                        load[d] += Math.abs(sz.get(d));
                        assertTrue(load[d] <= vehCap.get(d), "Initial delivery load exceeds capacity on " + v.getId());
                    }
                }
            }

            double time = v.getEarliestDeparture();
            Location prevLoc = v.getStartLocation();
            VehicleTypeImpl.VehicleCostParams cp = v.getType().getVehicleCostParams();
            double routeCost = cp.fix;
            Set<String> openShipments = new HashSet<>();

            for (TourActivity act : route.getActivities()) {
                Location curLoc = act.getLocation() != null ? act.getLocation() : prevLoc;
                double driveTime = tc.getTransportTime(prevLoc, curLoc, time, route.getDriver(), v);
                double driveCost = tc.getTransportCost(prevLoc, curLoc, time, route.getDriver(), v);
                assertTrue(Double.isFinite(driveTime) && driveTime >= 0.0, "Invalid leg travel time");
                double arrival = time + driveTime;
                double start = Math.max(arrival, act.getTheoreticalEarliestOperationStartTime());
                double waiting = start - arrival;
                assertTrue(start <= act.getTheoreticalLatestOperationStartTime() + 1e-5,
                        "Time window violated at " + act + ": start=" + start + " > latest=" + act.getTheoreticalLatestOperationStartTime());
                double end = start + act.getOperationTime();
                assertEquals(arrival, act.getArrTime(), 1e-4, "Materialized arrTime mismatch");
                assertEquals(end, act.getEndTime(), 1e-4, "Materialized endTime mismatch");

                routeCost += driveCost + waiting * cp.perWaitingTimeUnit + act.getOperationTime() * cp.perServiceTimeUnit;

                if (act instanceof TourActivity.JobActivity ja && !(act instanceof BreakActivity)) {
                    Job job = ja.getJob();
                    for (String reqSkill : job.getRequiredSkills().values()) {
                        assertTrue(v.getSkills().containsSkill(reqSkill),
                                "Vehicle " + v.getId() + " missing skill " + reqSkill + " for job " + job.getId());
                    }
                    if (act instanceof PickupShipment) {
                        assertTrue(openShipments.add(job.getId()), "Duplicate shipment pickup: " + job.getId());
                        assertTrue(seenJobs.add(job.getId()), "Duplicate job served: " + job.getId());
                        Capacity sz = job.getSize();
                        for (int d = 0; d < nDims; d++) {
                            load[d] += sz.get(d);
                            assertTrue(load[d] <= vehCap.get(d), "Shipment pickup exceeds capacity");
                        }
                    } else if (act instanceof DeliverShipment) {
                        assertTrue(openShipments.remove(job.getId()), "Shipment delivered before pickup: " + job.getId());
                        Capacity sz = job.getSize();
                        for (int d = 0; d < nDims; d++) {
                            load[d] -= sz.get(d);
                            assertTrue(load[d] >= 0, "Negative load after shipment delivery");
                        }
                    } else if (act instanceof DeliveryActivity) {
                        assertTrue(seenJobs.add(job.getId()), "Duplicate delivery job served: " + job.getId());
                        Capacity sz = job.getSize();
                        for (int d = 0; d < nDims; d++) {
                            load[d] -= sz.get(d);
                            assertTrue(load[d] >= 0, "Negative load after delivery");
                        }
                    } else if (act instanceof PickupActivity) {
                        assertTrue(seenJobs.add(job.getId()), "Duplicate pickup job served: " + job.getId());
                        Capacity sz = job.getSize();
                        for (int d = 0; d < nDims; d++) {
                            load[d] += sz.get(d);
                            assertTrue(load[d] <= vehCap.get(d), "Pickup exceeds capacity");
                        }
                    } else {
                        assertTrue(seenJobs.add(job.getId()), "Duplicate service job served: " + job.getId());
                        Capacity sz = job.getSize();
                        for (int d = 0; d < nDims; d++) {
                            load[d] += sz.get(d);
                            assertTrue(load[d] <= vehCap.get(d), "Service exceeds capacity");
                        }
                    }
                }

                time = end;
                prevLoc = curLoc;
            }

            assertTrue(openShipments.isEmpty(), "Unclosed shipments on route: " + openShipments);
            if (v.isReturnToDepot()) {
                double retTime = tc.getTransportTime(prevLoc, v.getEndLocation(), time, route.getDriver(), v);
                double retCost = tc.getTransportCost(prevLoc, v.getEndLocation(), time, route.getDriver(), v);
                time += retTime;
                routeCost += retCost;
            }
            assertTrue(time <= v.getLatestArrival() + 1e-5,
                    "Vehicle shift violated on " + v.getId() + ": end=" + time + " > latest=" + v.getLatestArrival());
            recomputedRoutesCost += routeCost;
        }

        for (Job un : sol.getUnassignedJobs()) {
            assertTrue(seenJobs.add(un.getId()), "Job both assigned and unassigned: " + un.getId());
        }
        assertEquals(vrp.getJobsInclusiveInitialJobsInRoutes().size(), seenJobs.size(),
                "Total assigned + unassigned jobs must equal all VRP jobs");

        if (sol.getUnassignedJobs().isEmpty()) {
            assertEquals(recomputedRoutesCost, sol.getCost(), 1e-3 * (1.0 + recomputedRoutesCost),
                    "Materialized solution cost must match independent jsprit cost calculation");
        }
    }

    @Test
    @DisplayName("Heterogeneous finite fleet with skills and multi-dim capacity matches jsprit validity and quality")
    void heterogeneousFleetValidAndCompetitive() {
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(new EuclideanCosts());
        Location depot = Location.Builder.newInstance().setIndex(0).setId("depot")
                .setCoordinate(Coordinate.newInstance(0, 0)).build();
        for (int i = 0; i < 6; i++) {
            var type = VehicleTypeImpl.Builder.newInstance("t-" + i)
                    .addCapacityDimension(0, 20)
                    .addCapacityDimension(1, 500 + (i % 3) * 300)
                    .setCostPerDistance(0.1 + (i % 3) * 0.05)
                    .setCostPerTransportTime(0.02)
                    .setCostPerWaitingTime(0.01)
                    .setFixedCost(25.0)
                    .build();
            VehicleImpl.Builder vb = VehicleImpl.Builder.newInstance("v-" + i)
                    .setType(type)
                    .setStartLocation(depot)
                    .setEarliestStart(0)
                    .setLatestArrival(1000)
                    .addSkill("__lock_" + i);
            if (i % 2 == 0) vb.addSkill("crane");
            b.addVehicle(vb.build());
        }
        Random rng = new Random(7);
        for (int i = 0; i < 25; i++) {
            Location loc = Location.Builder.newInstance().setIndex(i + 1).setId("loc-" + i)
                    .setCoordinate(Coordinate.newInstance(rng.nextDouble() * 80 - 40, rng.nextDouble() * 80 - 40)).build();
            Service.Builder sb = Service.Builder.newInstance("s-" + i)
                    .setLocation(loc)
                    .addSizeDimension(0, 1)
                    .addSizeDimension(1, 40 + rng.nextInt(80))
                    .setServiceTime(10)
                    .addTimeWindow(TimeWindow.newInstance(50 + rng.nextInt(200), 600 + rng.nextInt(300)));
            if (i % 5 == 0) sb.addRequiredSkill("crane");
            b.addJob(sb.build());
        }
        VehicleRoutingProblem vrp = b.build();

        VehicleRoutingAlgorithm alg = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(42L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "500")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());

        assertTrue(((FlatJsprit.FlatVehicleRoutingAlgorithm) alg).usedFastPath());
        assertTrue(sol.getUnassignedJobs().isEmpty());
        assertValidSolution(vrp, sol);
    }

    @Test
    @DisplayName("Shipments, multi-TW services, open routes, and breaks validate against jsprit oracle")
    void shipmentsMultiTwOpenRoutesAndBreaks() {
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("van")
                .addCapacityDimension(0, 5)
                .setCostPerDistance(1.0)
                .setCostPerWaitingTime(0.2)
                .setCostPerServiceTime(0.1)
                .build();
        Location depot = Location.Builder.newInstance().setIndex(0).setId("depot")
                .setCoordinate(Coordinate.newInstance(0, 0)).build();
        VehicleImpl v1 = VehicleImpl.Builder.newInstance("v1")
                .setType(type)
                .setStartLocation(depot)
                .setReturnToDepot(false)
                .setEarliestStart(0)
                .setLatestArrival(600)
                .setBreak(Break.Builder.newInstance("brk-1")
                        .setTimeWindow(TimeWindow.newInstance(150, 250))
                        .setServiceTime(30)
                        .build())
                .build();
        VehicleImpl v2 = VehicleImpl.Builder.newInstance("v2")
                .setType(type)
                .setStartLocation(depot)
                .setReturnToDepot(true)
                .setEarliestStart(0)
                .setLatestArrival(600)
                .build();

        Shipment sh1 = Shipment.Builder.newInstance("sh1")
                .setPickupLocation(Location.newInstance(10, 0))
                .setDeliveryLocation(Location.newInstance(25, 5))
                .addSizeDimension(0, 2)
                .setPickupServiceTime(5)
                .setDeliveryServiceTime(5)
                .addPickupTimeWindow(TimeWindow.newInstance(0, 200))
                .addDeliveryTimeWindow(TimeWindow.newInstance(40, 400))
                .build();
        Service multiTw = Service.Builder.newInstance("multiTw")
                .setLocation(Location.newInstance(15, 10))
                .addSizeDimension(0, 1)
                .setServiceTime(10)
                .addTimeWindow(TimeWindow.newInstance(10, 30))
                .addTimeWindow(TimeWindow.newInstance(200, 300))
                .build();
        Pickup p1 = Pickup.Builder.newInstance("p1")
                .setLocation(Location.newInstance(30, -5))
                .addSizeDimension(0, 1)
                .setServiceTime(5)
                .build();
        Delivery d1 = Delivery.Builder.newInstance("d1")
                .setLocation(Location.newInstance(5, -10))
                .addSizeDimension(0, 2)
                .setServiceTime(5)
                .build();

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(v1).addVehicle(v2)
                .addJob(sh1).addJob(multiTw).addJob(p1).addJob(d1)
                .build();

        VehicleRoutingAlgorithm alg = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(123L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "200")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());

        assertTrue(sol.getUnassignedJobs().isEmpty());
        assertValidSolution(vrp, sol);
    }

    @Test
    @DisplayName("Per-profile vehicle speeds produce distinct transport tables and exact costs")
    void perProfileTransportSpeedsMatchOracle() {
        VehicleTypeImpl fastType = VehicleTypeImpl.Builder.newInstance("fast")
                .addCapacityDimension(0, 10)
                .setMaxVelocity(2.0)
                .setCostPerDistance(1.0)
                .setCostPerTransportTime(0.5)
                .build();
        VehicleTypeImpl slowType = VehicleTypeImpl.Builder.newInstance("slow")
                .addCapacityDimension(0, 10)
                .setMaxVelocity(0.5)
                .setCostPerDistance(0.8)
                .setCostPerTransportTime(0.5)
                .build();
        Location depot = Location.newInstance(0, 0);
        VehicleImpl vFast = VehicleImpl.Builder.newInstance("vFast").setType(fastType)
                .setStartLocation(depot).setEarliestStart(0).setLatestArrival(100).build();
        VehicleImpl vSlow = VehicleImpl.Builder.newInstance("vSlow").setType(slowType)
                .setStartLocation(depot).setEarliestStart(0).setLatestArrival(100).build();

        // Far job at x=60: slow vehicle takes 120s each way (infeasible!), fast takes 30s each way (feasible!)
        Service farJob = Service.Builder.newInstance("far").setLocation(Location.newInstance(60, 0))
                .addSizeDimension(0, 1).build();
        Service nearJob = Service.Builder.newInstance("near").setLocation(Location.newInstance(5, 0))
                .addSizeDimension(0, 1).build();

        VehicleRoutingTransportCosts speedDependentCosts = new StaticForwardTransportCosts() {
            @Override
            public double getDistance(Location from, Location to, double departureTime, Vehicle vehicle) {
                return Math.hypot(
                        from.getCoordinate().getX() - to.getCoordinate().getX(),
                        from.getCoordinate().getY() - to.getCoordinate().getY());
            }

            @Override
            public double getTransportTime(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
                double speed = vehicle != null ? vehicle.getType().getMaxVelocity() : 1.0;
                return getDistance(from, to, departureTime, vehicle) / speed;
            }

            @Override
            public double getTransportCost(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
                double d = getDistance(from, to, departureTime, vehicle);
                double t = getTransportTime(from, to, departureTime, driver, vehicle);
                if (vehicle == null) return d;
                var cp = vehicle.getType().getVehicleCostParams();
                return d * cp.perDistanceUnit + t * cp.perTransportTimeUnit;
            }
        };

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(speedDependentCosts)
                .addVehicle(vSlow).addVehicle(vFast)
                .addJob(farJob).addJob(nearJob)
                .build();

        VehicleRoutingAlgorithm alg = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(7L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "100")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());

        assertTrue(sol.getUnassignedJobs().isEmpty());
        assertValidSolution(vrp, sol);
        boolean farOnFast = sol.getRoutes().stream()
                .anyMatch(r -> r.getVehicle().getId().equals("vFast") && r.getTourActivities().servesJob(farJob));
        assertTrue(farOnFast, "Far job must be assigned to the faster vehicle");
    }

    @Test
    @DisplayName("Infinite fleet and initial routes work and validate cleanly")
    void infiniteFleetAndInitialRoutes() {
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("t")
                .addCapacityDimension(0, 2)
                .setFixedCost(10.0)
                .build();
        VehicleImpl v = VehicleImpl.Builder.newInstance("v")
                .setType(type)
                .setStartLocation(Location.newInstance(0, 0))
                .build();
        Service s1 = Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).addSizeDimension(0, 1).build();
        Service s2 = Service.Builder.newInstance("s2").setLocation(Location.newInstance(20, 0)).addSizeDimension(0, 1).build();
        Service s3 = Service.Builder.newInstance("s3").setLocation(Location.newInstance(30, 0)).addSizeDimension(0, 1).build();
        Service s4 = Service.Builder.newInstance("s4").setLocation(Location.newInstance(40, 0)).addSizeDimension(0, 1).build();

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.INFINITE)
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(v)
                .addJob(s1).addJob(s2).addJob(s3).addJob(s4)
                .build();

        VehicleRoutingAlgorithm alg = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(1L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "100")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());

        assertTrue(sol.getUnassignedJobs().isEmpty());
        assertEquals(2, sol.getRoutes().size());
        assertValidSolution(vrp, sol);
    }

    @Test
    @DisplayName("TimeTermination works natively on the fast path")
    void timeTerminationWorksOnFastPath() {
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build())
                .addJob(Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).build())
                .addJob(Service.Builder.newInstance("s2").setLocation(Location.newInstance(20, 0)).build())
                .build();

        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setProperty(Jsprit.Parameter.ITERATIONS, "500000")
                .buildAlgorithm();
        TimeTermination tt = new TimeTermination(50);
        alg.addListener(tt);
        alg.addTerminationCriterion(tt);

        long t0 = System.currentTimeMillis();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
        long elapsed = System.currentTimeMillis() - t0;

        assertTrue(alg.usedFastPath());
        assertTrue(elapsed < 2000, "TimeTermination should stop well before 500k iterations, took " + elapsed + "ms");
        assertValidSolution(vrp, sol);
    }

    @Test
    @DisplayName("Custom constraints trigger AUTO fallback and STRICT rejection")
    void customConstraintTriggersFallbackOrStrictError() {
        VehicleImpl v = VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build();
        Service s1 = Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).build();
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(v).addJob(s1).build();

        StateManager sm = new StateManager(vrp);
        ConstraintManager cm = new ConstraintManager(vrp, sm);
        cm.addConstraint((HardRouteConstraint) ctx -> false); // reject everything

        FlatJsprit.Builder strictBuilder = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setStateAndConstraintManager(sm, cm);
        assertFalse(strictBuilder.checkEligibility().eligible());
        assertThrows(UnsupportedOperationException.class, strictBuilder::buildAlgorithm);

        VehicleRoutingAlgorithm autoAlg = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.AUTO)
                .setStateAndConstraintManager(sm, cm)
                .setProperty(Jsprit.Parameter.ITERATIONS, "10")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(autoAlg.searchSolutions());
        assertEquals(1, sol.getUnassignedJobs().size(), "Fallback must honor the custom constraint");
    }

    @Test
    @DisplayName("Time-dependent transport costs, non-linear tolls, and custom activity costs trigger fallback")
    void unsupportedCostFunctionsTriggerFallback() {
        VehicleImpl v = VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build();
        Service s1 = Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).build();
        Service s2 = Service.Builder.newInstance("s2").setLocation(Location.newInstance(20, 0)).build();

        // Time-dependent transport costs
        VehicleRoutingProblem timeDepVrp = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(v).addJob(s1).addJob(s2)
                .setRoutingCost(new AbstractForwardVehicleRoutingTransportCosts() {
                    @Override
                    public double getDistance(Location from, Location to, double dep, Vehicle veh) {
                        return 10.0;
                    }

                    @Override
                    public double getTransportTime(Location from, Location to, double dep, Driver d, Vehicle veh) {
                        return dep > 100.0 ? 25.0 : 10.0;
                    }

                    @Override
                    public double getTransportCost(Location from, Location to, double dep, Driver d, Vehicle veh) {
                        return getDistance(from, to, dep, veh);
                    }
                })
                .build();
        assertFalse(FlatJsprit.Builder.newInstance(timeDepVrp).checkEligibility().eligible());
        assertFalse(FlatJsprit.Builder.newInstance(timeDepVrp).trustStaticTransportCosts(true).checkEligibility().eligible());

        // Non-linear toll transport cost
        VehicleRoutingProblem tollVrp = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(v).addJob(s1).addJob(s2)
                .setRoutingCost(new AbstractForwardVehicleRoutingTransportCosts() {
                    @Override
                    public double getDistance(Location from, Location to, double dep, Vehicle veh) {
                        return 10.0;
                    }

                    @Override
                    public double getTransportTime(Location from, Location to, double dep, Driver d, Vehicle veh) {
                        return 10.0;
                    }

                    @Override
                    public double getTransportCost(Location from, Location to, double dep, Driver d, Vehicle veh) {
                        return 10.0 + 50.0; // flat toll breaks linear d*dr + t*tr
                    }
                })
                .build();
        assertFalse(FlatJsprit.Builder.newInstance(tollVrp).checkEligibility().eligible());
        assertFalse(FlatJsprit.Builder.newInstance(tollVrp).trustStaticTransportCosts(true).checkEligibility().eligible());

        // Custom activity costs
        VehicleRoutingProblem customActVrp = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(v).addJob(s1).addJob(s2)
                .setRoutingCost(new EuclideanCosts())
                .setActivityCosts(new VehicleRoutingActivityCosts() {
                    @Override
                    public double getActivityCost(TourActivity tourAct, double arrivalTime, Driver driver, Vehicle vehicle) {
                        return 5.0;
                    }

                    @Override
                    public double getActivityDuration(TourActivity tourAct, double arrivalTime, Driver driver, Vehicle vehicle) {
                        return tourAct.getOperationTime() + 2.0;
                    }
                })
                .build();
        assertFalse(FlatJsprit.Builder.newInstance(customActVrp).checkEligibility().eligible());
    }

    @Test
    @DisplayName("Per-iteration listener transparently falls back to standard Jsprit in AUTO mode")
    void perIterationListenerFallsBackInAutoMode() {
        VehicleImpl v = VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build();
        Service s1 = Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).build();
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(v).addJob(s1).build();

        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.AUTO)
                .setProperty(Jsprit.Parameter.ITERATIONS, "15")
                .buildAlgorithm();

        AtomicInteger iterCount = new AtomicInteger();
        alg.addListener((IterationEndsListener) (i, problem, solutions) -> iterCount.incrementAndGet());
        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());

        assertFalse(alg.usedFastPath());
        assertEquals(15, iterCount.get());
        assertTrue(sol.getUnassignedJobs().isEmpty());
    }

    @Test
    @DisplayName("Randomized 10-seed dual-oracle fuzz across mixed job types, TW, skills, and fleet modes")
    void randomizedDualOracleFuzz() {
        for (int seed = 1; seed <= 10; seed++) {
            Random rng = new Random(seed * 997L);
            boolean finite = (seed % 2 == 0);
            boolean open = (seed % 3 == 0);
            VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                    .setFleetSize(finite ? VehicleRoutingProblem.FleetSize.FINITE : VehicleRoutingProblem.FleetSize.INFINITE)
                    .setRoutingCost(new EuclideanCosts());
            Location depot = Location.newInstance(0, 0);

            int nVeh = 4;
            for (int v = 0; v < nVeh; v++) {
                var type = VehicleTypeImpl.Builder.newInstance("vt-" + v)
                        .addCapacityDimension(0, 6 + (v % 2) * 4)
                        .addCapacityDimension(1, 30 + (v % 3) * 20)
                        .setFixedCost(10.0 * (v + 1))
                        .setCostPerDistance(0.5 + 0.2 * v)
                        .setCostPerWaitingTime(0.05 * (v % 2))
                        .setCostPerServiceTime(0.02)
                        .build();
                VehicleImpl.Builder vb = VehicleImpl.Builder.newInstance("v-" + v)
                        .setType(type)
                        .setStartLocation(depot)
                        .setReturnToDepot(!open)
                        .setEarliestStart(0)
                        .setLatestArrival(600);
                if (v % 2 == 0) vb.addSkill("cold");
                b.addVehicle(vb.build());
            }

            for (int j = 0; j < 14; j++) {
                int kind = j % 4;
                double x1 = rng.nextDouble() * 60 - 30;
                double y1 = rng.nextDouble() * 60 - 30;
                int d0 = 1 + rng.nextInt(2);
                int d1 = 5 + rng.nextInt(10);
                if (kind == 0) {
                    Service.Builder sb = Service.Builder.newInstance("svc-" + j)
                            .setLocation(Location.newInstance(x1, y1))
                            .addSizeDimension(0, d0).addSizeDimension(1, d1)
                            .setServiceTime(5)
                            .addTimeWindow(TimeWindow.newInstance(20, 220))
                            .addTimeWindow(TimeWindow.newInstance(260, 500));
                    if (j % 4 == 0) sb.addRequiredSkill("cold");
                    b.addJob(sb.build());
                } else if (kind == 1) {
                    b.addJob(Pickup.Builder.newInstance("pk-" + j)
                            .setLocation(Location.newInstance(x1, y1))
                            .addSizeDimension(0, d0).addSizeDimension(1, d1)
                            .setServiceTime(5)
                            .build());
                } else if (kind == 2) {
                    b.addJob(Delivery.Builder.newInstance("dl-" + j)
                            .setLocation(Location.newInstance(x1, y1))
                            .addSizeDimension(0, d0).addSizeDimension(1, d1)
                            .setServiceTime(5)
                            .build());
                } else {
                    double x2 = rng.nextDouble() * 60 - 30;
                    double y2 = rng.nextDouble() * 60 - 30;
                    b.addJob(Shipment.Builder.newInstance("sh-" + j)
                            .setPickupLocation(Location.newInstance(x1, y1))
                            .setDeliveryLocation(Location.newInstance(x2, y2))
                            .addSizeDimension(0, d0).addSizeDimension(1, d1)
                            .setPickupServiceTime(5).setDeliveryServiceTime(5)
                            .build());
                }
            }

            VehicleRoutingProblem vrp = b.build();
            VehicleRoutingAlgorithm alg = FlatJsprit.Builder.newInstance(vrp)
                    .setMode(FlatJsprit.Mode.STRICT)
                    .setSeed(seed)
                    .setProperty(Jsprit.Parameter.ITERATIONS, "100")
                    .buildAlgorithm();
            VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
            assertValidSolution(vrp, sol);
        }
    }

    @Test
    @DisplayName("Incremental O(L^2) shipment evaluator handles asymmetric non-triangle-inequality matrices and mixed routes")
    void matrixShipmentsAsymmetricAndMixedRoutes() {
        for (long seed = 100; seed < 110; seed++) {
            Random rng = new Random(seed);
            boolean open = (seed % 2 == 0);
            int nLocs = 1 + 2 * 12 + 4; // depot + 12 shipments + 4 mixed services/deliveries
            Location[] locs = new Location[nLocs];
            for (int i = 0; i < nLocs; i++) {
                locs[i] = Location.Builder.newInstance()
                        .setIndex(i)
                        .setId("loc-" + i)
                        .setCoordinate(Coordinate.newInstance(rng.nextDouble() * 50, rng.nextDouble() * 50))
                        .build();
            }
            // Asymmetric non-triangle-inequality matrix (including deliberate shortcuts)
            double[][] dist = new double[nLocs][nLocs];
            double[][] time = new double[nLocs][nLocs];
            for (int i = 0; i < nLocs; i++) {
                for (int j = 0; j < nLocs; j++) {
                    if (i == j) continue;
                    double base = Math.hypot(
                            locs[i].getCoordinate().getX() - locs[j].getCoordinate().getX(),
                            locs[i].getCoordinate().getY() - locs[j].getCoordinate().getY());
                    // Asymmetric factor 0.3..1.9 breaks triangle inequality intentionally
                    double d = Math.max(0.5, base * (0.3 + rng.nextDouble() * 1.6));
                    dist[i][j] = d;
                    time[i][j] = d * (0.5 + rng.nextDouble() * 0.8);
                }
            }
            VehicleRoutingTransportCosts matrix = new StaticForwardTransportCosts() {
                @Override
                public double getTransportTime(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
                    return time[from.getIndex()][to.getIndex()];
                }

                @Override
                public double getTransportCost(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
                    double d = dist[from.getIndex()][to.getIndex()];
                    if (vehicle == null) return d;
                    VehicleTypeImpl.VehicleCostParams cp = vehicle.getType().getVehicleCostParams();
                    return d * cp.perDistanceUnit + time[from.getIndex()][to.getIndex()] * cp.perTransportTimeUnit;
                }

                @Override
                public double getDistance(Location from, Location to, double departureTime, Vehicle vehicle) {
                    return dist[from.getIndex()][to.getIndex()];
                }
            };

            VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                    .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                    .setRoutingCost(matrix);

            VehicleTypeImpl small = VehicleTypeImpl.Builder.newInstance("small")
                    .addCapacityDimension(0, 14).addCapacityDimension(1, 20)
                    .setFixedCost(10).setCostPerDistance(1.0).setCostPerTransportTime(0.2).build();
            VehicleTypeImpl large = VehicleTypeImpl.Builder.newInstance("large")
                    .addCapacityDimension(0, 24).addCapacityDimension(1, 35)
                    .setFixedCost(25).setCostPerDistance(1.3).setCostPerTransportTime(0.15).build();

            for (int v = 0; v < 4; v++) {
                b.addVehicle(VehicleImpl.Builder.newInstance("v-" + v)
                        .setType(v < 2 ? small : large)
                        .setStartLocation(locs[0])
                        .setReturnToDepot(!open)
                        .setEarliestStart(0)
                        .setLatestArrival(600)
                        .build());
            }

            int cursor = 1;
            for (int s = 0; s < 12; s++) {
                Location pLoc = locs[cursor++];
                Location dLoc = locs[cursor++];
                double pStart = rng.nextInt(150);
                b.addJob(Shipment.Builder.newInstance("sh-" + s)
                        .setPickupLocation(pLoc)
                        .setDeliveryLocation(dLoc)
                        .addSizeDimension(0, 2 + rng.nextInt(6))
                        .addSizeDimension(1, 3 + rng.nextInt(8))
                        .setPickupServiceTime(4)
                        .setDeliveryServiceTime(4)
                        .addPickupTimeWindow(TimeWindow.newInstance(pStart, pStart + 250))
                        .addDeliveryTimeWindow(TimeWindow.newInstance(pStart + 10, 580))
                        .build());
            }
            for (int m = 0; m < 4; m++) {
                Location loc = locs[cursor++];
                if (m % 2 == 0) {
                    b.addJob(Delivery.Builder.newInstance("del-" + m)
                            .setLocation(loc)
                            .addSizeDimension(0, 2).addSizeDimension(1, 3)
                            .setServiceTime(3)
                            .addTimeWindow(TimeWindow.newInstance(0, 550))
                            .build());
                } else {
                    b.addJob(Service.Builder.newInstance("svc-" + m)
                            .setLocation(loc)
                            .addSizeDimension(0, 2).addSizeDimension(1, 3)
                            .setServiceTime(3)
                            .addTimeWindow(TimeWindow.newInstance(10, 550))
                            .build());
                }
            }

            VehicleRoutingProblem vrp = b.build();
            VehicleRoutingAlgorithm alg = FlatJsprit.Builder.newInstance(vrp)
                    .setMode(FlatJsprit.Mode.STRICT)
                    .setSeed(seed)
                    .setProperty(Jsprit.Parameter.ITERATIONS, "250")
                    .buildAlgorithm();
            VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
            assertValidSolution(vrp, sol);
        }
    }

    @Test
    @DisplayName("Unsupported properties trigger fallback instead of silent ignore, while REGRET_K=all runs natively")
    void strictPropertyDetectionAndRegretAll() {
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE);
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("t")
                .addCapacityDimension(0, 20)
                .setFixedCost(100.0)
                .setCostPerDistance(1.0)
                .build();
        b.addVehicle(VehicleImpl.Builder.newInstance("v1").setType(type)
                .setStartLocation(Location.newInstance(0, 0)).build());
        b.addVehicle(VehicleImpl.Builder.newInstance("v2").setType(type)
                .setStartLocation(Location.newInstance(0, 0)).build());
        for (int i = 0; i < 8; i++) {
            b.addJob(Service.Builder.newInstance("j" + i)
                    .setLocation(Location.newInstance((i + 1) * 3, (i % 3) * 4))
                    .addSizeDimension(0, 2)
                    .build());
        }
        VehicleRoutingProblem vrp = b.build();

        // REGRET_K=all runs natively on jsprit-fast
        FlatJsprit.Builder regretAllBuilder = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(42L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "100")
                .setProperty(Jsprit.Parameter.REGRET_K, "all");
        assertTrue(regretAllBuilder.checkEligibility().eligible());
        FlatJsprit.FlatVehicleRoutingAlgorithm regretAllAlg =
                (FlatJsprit.FlatVehicleRoutingAlgorithm) regretAllBuilder.buildAlgorithm();
        VehicleRoutingProblemSolution regretAllSol = Solutions.bestOf(regretAllAlg.searchSolutions());
        assertTrue(regretAllAlg.usedFastPath());
        assertNull(regretAllAlg.getFallbackReason());
        assertValidSolution(vrp, regretAllSol);

        // Unsupported property (FIXED_COST_PARAM) must NOT be silently ignored
        FlatJsprit.Builder unsupportedBuilder = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setProperty(Jsprit.Parameter.FIXED_COST_PARAM, "0.5");
        FlatVrpCompiler.EligibilityResult elig = unsupportedBuilder.checkEligibility();
        assertFalse(elig.eligible());
        assertTrue(elig.reason().contains("unsupported property"), "Expected clear reason, got: " + elig.reason());
        assertThrows(UnsupportedOperationException.class, unsupportedBuilder::buildAlgorithm);

        // In AUTO mode it falls back cleanly to jsprit-core
        VehicleRoutingAlgorithm autoAlg = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.AUTO)
                .setProperty(Jsprit.Parameter.ITERATIONS, "50")
                .setProperty(Jsprit.Parameter.FIXED_COST_PARAM, "0.5")
                .buildAlgorithm();
        assertFalse(autoAlg instanceof FlatJsprit.FlatVehicleRoutingAlgorithm);
        assertValidSolution(vrp, Solutions.bestOf(autoAlg.searchSolutions()));
    }

    @Test
    @DisplayName("Mixed deliveries/pickups/shipments with non-zero waiting costs and heterogeneous shift ends match oracle")
    void mixedWaitingCostAndHeteroShiftEndsFuzz() {
        for (long seed = 500L; seed < 512L; seed++) {
            Random rng = new Random(seed);
            int nLocs = 28;
            Location[] locs = new Location[nLocs];
            for (int i = 0; i < nLocs; i++) {
                locs[i] = Location.Builder.newInstance()
                        .setId("wl_" + i)
                        .setCoordinate(Coordinate.newInstance(rng.nextDouble() * 40.0, rng.nextDouble() * 40.0))
                        .build();
            }
            double[][] dist = new double[nLocs][nLocs];
            double[][] time = new double[nLocs][nLocs];
            for (int i = 0; i < nLocs; i++) {
                for (int j = 0; j < nLocs; j++) {
                    if (i == j) continue;
                    double base = 5.0 + rng.nextDouble() * 35.0; // intentional non-triangle-inequality asymmetric matrix
                    dist[i][j] = base;
                    time[i][j] = base * (0.6 + rng.nextDouble() * 0.8);
                }
            }
            Map<String, Integer> idxMap = new HashMap<>();
            for (int i = 0; i < nLocs; i++) idxMap.put(locs[i].getId(), i);

            VehicleRoutingTransportCosts tc = new StaticForwardTransportCosts() {
                @Override
                public double getDistance(Location from, Location to, double t, Vehicle v) {
                    return dist[idxMap.get(from.getId())][idxMap.get(to.getId())];
                }
                @Override
                public double getTransportTime(Location from, Location to, double t, Driver d, Vehicle v) {
                    return time[idxMap.get(from.getId())][idxMap.get(to.getId())];
                }
                @Override
                public double getTransportCost(Location from, Location to, double t, Driver d, Vehicle v) {
                    double dVal = getDistance(from, to, t, v);
                    double tVal = getTransportTime(from, to, t, d, v);
                    if (v == null) return dVal;
                    VehicleTypeImpl.VehicleCostParams cp = v.getType().getVehicleCostParams();
                    return dVal * cp.perDistanceUnit + tVal * cp.perTransportTimeUnit;
                }
            };

            VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                    .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                    .setRoutingCost(tc);

            VehicleTypeImpl t1 = VehicleTypeImpl.Builder.newInstance("vt1")
                    .addCapacityDimension(0, 18).addCapacityDimension(1, 20)
                    .setFixedCost(80).setCostPerDistance(1.0).setCostPerTransportTime(0.4)
                    .setCostPerWaitingTime(0.75).setCostPerServiceTime(0.2)
                    .build();
            VehicleTypeImpl t2 = VehicleTypeImpl.Builder.newInstance("vt2")
                    .addCapacityDimension(0, 26).addCapacityDimension(1, 28)
                    .setFixedCost(120).setCostPerDistance(1.1).setCostPerTransportTime(0.35)
                    .setCostPerWaitingTime(0.5).setCostPerServiceTime(0.25)
                    .build();
            for (int v = 0; v < 6; v++) {
                b.addVehicle(VehicleImpl.Builder.newInstance("v_" + v)
                        .setType(v % 2 == 0 ? t1 : t2)
                        .setStartLocation(locs[0])
                        .setEndLocation(locs[0])
                        .setEarliestStart(0)
                        .setLatestArrival(320 + (v % 3) * 120)
                        .setReturnToDepot(v % 4 != 3)
                        .build());
            }

            int cursor = 1;
            for (int s = 0; s < 7; s++) {
                Location pLoc = locs[cursor++];
                Location dLoc = locs[cursor++];
                double pStart = 20 + rng.nextInt(140);
                b.addJob(Shipment.Builder.newInstance("sh_" + s)
                        .setPickupLocation(pLoc).setDeliveryLocation(dLoc)
                        .addSizeDimension(0, 2 + rng.nextInt(5)).addSizeDimension(1, 2 + rng.nextInt(5))
                        .setPickupServiceTime(5).setDeliveryServiceTime(5)
                        .addPickupTimeWindow(TimeWindow.newInstance(pStart, pStart + 140))
                        .addDeliveryTimeWindow(TimeWindow.newInstance(pStart + 25, 520))
                        .build());
            }
            for (int m = 0; m < 12; m++) {
                Location loc = locs[cursor++];
                double twS = 30 + rng.nextInt(160);
                int d0 = 2 + rng.nextInt(5);
                int d1 = 2 + rng.nextInt(5);
                if (m % 3 == 0) {
                    b.addJob(Delivery.Builder.newInstance("del_" + m).setLocation(loc)
                            .addSizeDimension(0, d0).addSizeDimension(1, d1).setServiceTime(5)
                            .addTimeWindow(TimeWindow.newInstance(twS, twS + 160)).build());
                } else if (m % 3 == 1) {
                    b.addJob(Pickup.Builder.newInstance("pck_" + m).setLocation(loc)
                            .addSizeDimension(0, d0).addSizeDimension(1, d1).setServiceTime(5)
                            .addTimeWindow(TimeWindow.newInstance(twS, twS + 160)).build());
                } else {
                    b.addJob(Service.Builder.newInstance("svc_" + m).setLocation(loc)
                            .addSizeDimension(0, d0).addSizeDimension(1, d1).setServiceTime(5)
                            .addTimeWindow(TimeWindow.newInstance(twS, twS + 160)).build());
                }
            }

            VehicleRoutingProblem vrp = b.build();
            VehicleRoutingAlgorithm alg = FlatJsprit.Builder.newInstance(vrp)
                    .setMode(FlatJsprit.Mode.STRICT)
                    .setSeed(seed)
                    .setProperty(Jsprit.Parameter.ITERATIONS, "200")
                    .buildAlgorithm();
            VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
            assertValidSolution(vrp, sol);
        }
    }

    @Test
    @DisplayName("Parallel multi-start THREADS>1 is deterministic, thread-safe with policyFactory, and valid")
    void parallelThreadsDeterministicAndValid() {
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE);
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("van")
                .addCapacityDimension(0, 40)
                .setFixedCost(100.0)
                .setCostPerDistance(1.0)
                .build();
        for (int v = 0; v < 4; v++) {
            b.addVehicle(VehicleImpl.Builder.newInstance("v" + v).setType(type)
                    .setStartLocation(Location.newInstance(20, 20)).build());
        }
        Random rng = new Random(77L);
        for (int i = 0; i < 30; i++) {
            b.addJob(Service.Builder.newInstance("j" + i)
                    .setLocation(Location.newInstance(rng.nextDouble() * 40, rng.nextDouble() * 40))
                    .addSizeDimension(0, 2 + rng.nextInt(4))
                    .build());
        }
        VehicleRoutingProblem vrp = b.build();

        AtomicInteger policyInstances = new AtomicInteger();
        FlatJsprit.FlatVehicleRoutingAlgorithm alg1 = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(1234L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "400")
                .setProperty(Jsprit.Parameter.THREADS, "4")
                .setPolicyFactory(m -> {
                    policyInstances.incrementAndGet();
                    return FlatVrpPolicy.STANDARD;
                })
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol1 = Solutions.bestOf(alg1.searchSolutions());
        assertTrue(alg1.usedFastPath());
        assertEquals(4, policyInstances.get(), "Each parallel worker should receive its own policy instance");
        assertValidSolution(vrp, sol1);

        FlatJsprit.FlatVehicleRoutingAlgorithm alg2 = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(1234L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "400")
                .setProperty(Jsprit.Parameter.THREADS, "4")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol2 = Solutions.bestOf(alg2.searchSolutions());
        assertEquals(sol1.getCost(), sol2.getCost(), 1e-9, "Parallel multi-start must be deterministic for same seed");
    }

    @Test
    @DisplayName("UnassignedJobReasonTracker stays on fast path and reports skill, TW, and capacity reasons")
    void unassignedJobReasonTrackerWorksOnFastPath() {
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE);
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("van")
                .addCapacityDimension(0, 10)
                .setFixedCost(50.0)
                .setCostPerDistance(1.0)
                .build();
        b.addVehicle(VehicleImpl.Builder.newInstance("v1")
                .setType(type)
                .setStartLocation(Location.newInstance(0, 0))
                .setEndLocation(Location.newInstance(0, 0))
                .setEarliestStart(0)
                .setLatestArrival(100)
                .addSkill("standard")
                .build());

        // 1 normal assignable job (no restrictive TW) + 4 unassignable jobs for distinct reasons
        b.addJob(Service.Builder.newInstance("ok-job")
                .setLocation(Location.newInstance(5, 0))
                .addSizeDimension(0, 4)
                .build());
        b.addJob(Service.Builder.newInstance("bad-skill")
                .setLocation(Location.newInstance(5, 0))
                .addSizeDimension(0, 2)
                .addRequiredSkill("refrigerated")
                .build());
        b.addJob(Service.Builder.newInstance("bad-tw")
                .setLocation(Location.newInstance(5, 0))
                .addSizeDimension(0, 2)
                .addTimeWindow(TimeWindow.newInstance(500, 600))
                .build());
        b.addJob(Service.Builder.newInstance("bad-cap")
                .setLocation(Location.newInstance(5, 0))
                .addSizeDimension(0, 50)
                .build());
        b.addJob(Service.Builder.newInstance("bad-shift")
                .setLocation(Location.newInstance(60, 0))
                .addSizeDimension(0, 2)
                .build());

        VehicleRoutingProblem vrp = b.build();
        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(42L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "100")
                .buildAlgorithm();
        UnassignedJobReasonTracker tracker = new UnassignedJobReasonTracker();
        alg.addListener(tracker);

        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
        assertTrue(alg.usedFastPath(), "UnassignedJobReasonTracker must not force fallback to jsprit-core");
        assertValidSolution(vrp, sol);
        assertEquals(4, sol.getUnassignedJobs().size());
        assertEquals(1, tracker.getMostLikelyReasonCode("bad-skill"), "Expected skill reason code (1)");
        assertEquals(2, tracker.getMostLikelyReasonCode("bad-tw"), "Expected time window reason code (2)");
        assertEquals(3, tracker.getMostLikelyReasonCode("bad-cap"), "Expected capacity reason code (3)");
        assertEquals(2, tracker.getMostLikelyReasonCode("bad-shift"), "Expected shift-end reason code (2)");
    }

    @Test
    @DisplayName("Unkeyed vehicle-dependent custom transport costs never merge vehicles or produce infeasible routes")
    void unkeyedVehicleDependentTransportCostsNeverProduceInfeasibleRoute() {
        VehicleTypeImpl sharedType = VehicleTypeImpl.Builder.newInstance("shared-type")
                .addCapacityDimension(0, 10)
                .setCostPerDistance(1.0)
                .setCostPerTransportTime(0.0)
                .build();
        Location depot = Location.newInstance(0, 0);
        Location stop = Location.newInstance(1, 0);

        VehicleImpl vFast = VehicleImpl.Builder.newInstance("vFast")
                .setType(sharedType)
                .setStartLocation(depot)
                .setEarliestStart(0)
                .setLatestArrival(5.0)
                .build();
        VehicleImpl vSlow = VehicleImpl.Builder.newInstance("vSlow")
                .setType(sharedType)
                .setStartLocation(depot)
                .setEarliestStart(0)
                .setLatestArrival(5.0)
                .addSkill("special")
                .build();
        Service s1 = Service.Builder.newInstance("s1")
                .setLocation(stop)
                .addRequiredSkill("special")
                .build();

        VehicleRoutingTransportCosts perVehicleIdCosts = new AbstractForwardVehicleRoutingTransportCosts() {
            @Override
            public double getDistance(Location from, Location to, double departureTime, Vehicle vehicle) {
                return from.equals(to) ? 0.0 : 1.0;
            }

            @Override
            public double getTransportTime(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
                if (from.equals(to)) return 0.0;
                return (vehicle != null && "vSlow".equals(vehicle.getId())) ? 10.0 : 1.0;
            }

            @Override
            public double getTransportCost(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
                return getDistance(from, to, departureTime, vehicle);
            }
        };

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(perVehicleIdCosts)
                .addVehicle(vFast)
                .addVehicle(vSlow)
                .addJob(s1)
                .build();

        // STRICT must reject unverified custom transport costs
        assertThrows(UnsupportedOperationException.class, () ->
                FlatJsprit.Builder.newInstance(vrp)
                        .setMode(FlatJsprit.Mode.STRICT)
                        .buildAlgorithm());

        // AUTO must fall back and return a feasible solution (s1 unassigned because vSlow round trip is 20 > 5)
        VehicleRoutingAlgorithm autoAlg = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.AUTO)
                .setProperty(Jsprit.Parameter.ITERATIONS, "20")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(autoAlg.searchSolutions());
        assertValidSolution(vrp, sol);
        assertEquals(1, sol.getUnassignedJobs().size(), "s1 must be unassigned because vSlow violates shift limit");

        // Even with trustStaticTransportCosts(true), unkeyed vehicles must NOT be merged into one table
        FlatJsprit.FlatVehicleRoutingAlgorithm trustedAlg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .trustStaticTransportCosts(true)
                .setProperty(Jsprit.Parameter.ITERATIONS, "20")
                .buildAlgorithm();
        VehicleRoutingProblemSolution trustedSol = Solutions.bestOf(trustedAlg.searchSolutions());
        assertTrue(trustedAlg.usedFastPath());
        assertValidSolution(vrp, trustedSol);
        assertEquals(1, trustedSol.getUnassignedJobs().size(),
                "With trustStaticTransportCosts(true), vFast and vSlow must get distinct tables so s1 stays unassigned");
    }

    @Test
    @DisplayName("Time-dependent custom transport costs with narrow spike never slip past probes")
    void customTimeDependentTransportCostsNeverSlipPastProbes() {
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("van")
                .addCapacityDimension(0, 10)
                .setCostPerDistance(1.0)
                .setCostPerTransportTime(0.0)
                .build();
        Location depot = Location.Builder.newInstance().setId("depot").setCoordinate(Coordinate.newInstance(0, 0)).build();
        Location stop = Location.Builder.newInstance().setId("stop").setCoordinate(Coordinate.newInstance(1, 0)).build();

        VehicleImpl v = VehicleImpl.Builder.newInstance("v1")
                .setType(type)
                .setStartLocation(depot)
                .setEarliestStart(0)
                .setLatestArrival(5.0)
                .build();
        Service s1 = Service.Builder.newInstance("s1")
                .setLocation(stop)
                .build();

        // Outbound depot->stop takes 1.0 always. Return stop->depot takes 1.0 at t=0, t=2.5, t=3600 (all 3 probe times),
        // but takes 10.0 at t=1.0 when the vehicle actually departs stop!
        VehicleRoutingTransportCosts sneakyTimeDep = new AbstractForwardVehicleRoutingTransportCosts() {
            @Override
            public double getDistance(Location from, Location to, double departureTime, Vehicle vehicle) {
                return from.equals(to) ? 0.0 : 1.0;
            }

            @Override
            public double getTransportTime(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
                if (from.equals(to)) return 0.0;
                if ("stop".equals(from.getId()) && "depot".equals(to.getId())
                        && departureTime >= 0.5 && departureTime <= 2.0) {
                    return 10.0;
                }
                return 1.0;
            }

            @Override
            public double getTransportCost(Location from, Location to, double departureTime, Driver driver, Vehicle vehicle) {
                return getDistance(from, to, departureTime, vehicle);
            }
        };

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(sneakyTimeDep)
                .addVehicle(v)
                .addJob(s1)
                .build();

        assertThrows(UnsupportedOperationException.class, () ->
                FlatJsprit.Builder.newInstance(vrp)
                        .setMode(FlatJsprit.Mode.STRICT)
                        .buildAlgorithm());

        VehicleRoutingAlgorithm autoAlg = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.AUTO)
                .setProperty(Jsprit.Parameter.ITERATIONS, "20")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(autoAlg.searchSolutions());
        assertValidSolution(vrp, sol);
        assertEquals(1, sol.getUnassignedJobs().size(), "s1 must be unassigned because return leg takes 10.0 at t=1.0");
    }

    @Test
    @DisplayName("Empty fleet with multiple jobs returns all jobs unassigned without crashing")
    void emptyFleetWithMultipleJobsReturnsAllUnassigned() {
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .addJob(Service.Builder.newInstance("j1").setLocation(Location.newInstance(1, 0)).build())
                .addJob(Service.Builder.newInstance("j2").setLocation(Location.newInstance(2, 0)).build())
                .addJob(Service.Builder.newInstance("j3").setLocation(Location.newInstance(3, 0)).build())
                .build();

        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setProperty(Jsprit.Parameter.ITERATIONS, "10")
                .buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
        assertTrue(alg.usedFastPath());
        assertTrue(sol.getRoutes().isEmpty());
        assertEquals(3, sol.getUnassignedJobs().size());
    }

    @Test
    @DisplayName("Composite listener implementing both AlgorithmStartsListener and IterationEndsListener triggers fallback")
    void compositeStartAndIterationListenerTriggersFallback() {
        VehicleImpl v = VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build();
        Service s1 = Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).build();
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(v).addJob(s1).build();

        AtomicBoolean started = new AtomicBoolean(false);
        AtomicInteger iterations = new AtomicInteger(0);
        class CompositeListener implements AlgorithmStartsListener, IterationEndsListener {
            @Override
            public void informAlgorithmStarts(VehicleRoutingProblem p, VehicleRoutingAlgorithm a, java.util.Collection<VehicleRoutingProblemSolution> sols) {
                started.set(true);
            }

            @Override
            public void informIterationEnds(int i, VehicleRoutingProblem p, java.util.Collection<VehicleRoutingProblemSolution> sols) {
                iterations.incrementAndGet();
            }
        }

        // AUTO mode must fall back and invoke both callbacks
        FlatJsprit.FlatVehicleRoutingAlgorithm autoAlg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.AUTO)
                .setProperty(Jsprit.Parameter.ITERATIONS, "10")
                .buildAlgorithm();
        autoAlg.addListener(new CompositeListener());
        autoAlg.searchSolutions();
        assertFalse(autoAlg.usedFastPath(), "Composite start+iteration listener must fall back to jsprit-core");
        assertTrue(started.get(), "AlgorithmStartsListener must be called");
        assertEquals(10, iterations.get(), "IterationEndsListener must be called every iteration");

        // STRICT mode must reject composite iteration listener
        FlatJsprit.FlatVehicleRoutingAlgorithm strictAlg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setProperty(Jsprit.Parameter.ITERATIONS, "10")
                .buildAlgorithm();
        strictAlg.addListener(new CompositeListener());
        assertThrows(UnsupportedOperationException.class, strictAlg::searchSolutions);
    }

    @Test
    @DisplayName("EnRouteDelivery insertion can switch route to a cheaper smaller-capacity vehicle")
    void enRouteDeliveryCanSwitchToSmallerCapacityVehicle() {
        Location depot = Location.newInstance(0, 0);
        VehicleTypeImpl bigType = VehicleTypeImpl.Builder.newInstance("big")
                .addCapacityDimension(0, 20)
                .setFixedCost(1000.0)
                .setCostPerDistance(1.0)
                .build();
        VehicleTypeImpl smallType = VehicleTypeImpl.Builder.newInstance("small")
                .addCapacityDimension(0, 10)
                .setFixedCost(10.0)
                .setCostPerDistance(1.0)
                .build();
        VehicleImpl vBig = VehicleImpl.Builder.newInstance("vBig").setType(bigType).setStartLocation(depot).build();
        VehicleImpl vSmall = VehicleImpl.Builder.newInstance("vSmall").setType(smallType).setStartLocation(depot).build();

        Pickup p1 = Pickup.Builder.newInstance("p1").setLocation(Location.newInstance(1, 0)).addSizeDimension(0, 10).build();
        Pickup p2 = Pickup.Builder.newInstance("p2").setLocation(Location.newInstance(3, 0)).addSizeDimension(0, 10).build();
        EnRouteDelivery ed = EnRouteDelivery.Builder.newInstance("ed").setLocation(Location.newInstance(2, 0)).addSizeDimension(0, 10).build();

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(vBig).addVehicle(vSmall)
                .addJob(p1).addJob(p2).addJob(ed)
                .build();

        FlatVrpCompiler.CompileResult compiled = FlatVrpCompiler.compile(vrp, new FlatVrpModel.Options(), 64);
        assertTrue(compiled.eligibility().eligible());
        FlatVrpModel model = compiled.compiled().getModel();

        // Build starting state: route 0 on vBig serves [p1, p2] (peakLoad=20); ed is unassigned; vSmall (cap=10) is free.
        FlatVrpModel.Route r0 = new FlatVrpModel.Route(0, 4);
        r0.push(model.jobFirst[0]);
        r0.push(model.jobFirst[1]);
        FlatVrpSchedule.Workspace w = new FlatVrpSchedule.Workspace(model);
        FlatVrpSchedule.evaluate(model, 0, r0.stops, r0.len, w, false, r0.score);
        assertTrue(r0.score.ok);

        FlatVrpModel.Solution sol = new FlatVrpModel.Solution(2, model.nJobs);
        sol.routes[0] = r0;
        sol.routeCount = 1;
        sol.unassigned[0] = 2; // ed
        sol.unassignedCount = 1;

        FlatVrpInsertion.Fleet fleet = new FlatVrpInsertion.Fleet(model);
        FlatVrpInsertion.FreePool pool = new FlatVrpInsertion.FreePool(model, fleet);
        FlatVrpInsertion.Cache cache = new FlatVrpInsertion.Cache(fleet);
        FlatVrpInsertion.InsertionState state = new FlatVrpInsertion.InsertionState(fleet, 2);
        FlatVrpInsertion.recreate(model, fleet, FlatVrpPolicy.STANDARD, sol,
                FlatVrpInsertion.METHOD_REGRET, pool, cache, state, w, new FlatVrpRuin.Rng(1L));

        assertEquals(0, sol.unassignedCount, "EnRouteDelivery must be inserted");
        assertEquals(1, sol.routeCount);
        assertEquals("vSmall", model.vehId[sol.routes[0].vehicle],
                "Inserting EnRouteDelivery between p1 and p2 lowers peak load to 10 and must allow switching to cheaper vSmall");
    }

    @Test
    @DisplayName("Sample probes cover first 8 consecutive pairs even at 17 locations")
    void sampleProbesCoverFirstEightConsecutivePairsAtSeventeenLocations() {
        Location[] locs = new Location[17];
        for (int i = 0; i < 17; i++) {
            locs[i] = Location.Builder.newInstance()
                    .setId("L" + i)
                    .setIndex(i)
                    .setCoordinate(Coordinate.newInstance(i * 2.0, 0.0))
                    .build();
        }
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("van")
                .addCapacityDimension(0, 100)
                .setCostPerDistance(1.0)
                .setCostPerTransportTime(0.0)
                .build();
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(VehicleImpl.Builder.newInstance("v1").setType(type).setStartLocation(locs[0]).build());
        for (int i = 1; i < 17; i++) {
            b.addJob(Service.Builder.newInstance("j" + i).setLocation(locs[i]).build());
        }
        // Non-linear toll ONLY on pair (L1, L2) — dropped at n=17 when stride=2
        b.setRoutingCost(new StaticForwardTransportCosts() {
            @Override
            public double getDistance(Location from, Location to, double dep, Vehicle v) {
                return Math.abs(from.getIndex() - to.getIndex()) * 2.0;
            }

            @Override
            public double getTransportTime(Location from, Location to, double dep, Driver d, Vehicle v) {
                return getDistance(from, to, dep, v);
            }

            @Override
            public double getTransportCost(Location from, Location to, double dep, Driver d, Vehicle v) {
                double dVal = getDistance(from, to, dep, v);
                if (from.getIndex() == 1 && to.getIndex() == 2) {
                    return dVal + 100.0; // flat toll on (1, 2)
                }
                return dVal;
            }
        });
        VehicleRoutingProblem vrp = b.build();

        assertFalse(FlatJsprit.Builder.newInstance(vrp).checkEligibility().eligible(),
                "Sample probes at n=17 must still check consecutive pair (1, 2) and detect non-linear toll");
    }

    @Test
    @DisplayName("Overriding an ineligible property with a supported value restores fast-path eligibility")
    void overridingIneligiblePropertyRestoresEligibility() {
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build())
                .addJob(Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).build())
                .build();

        FlatJsprit.Builder builder = FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setProperty(Jsprit.Parameter.FAST_REGRET, "false")
                .setProperty(Jsprit.Parameter.FAST_REGRET, "true")
                .setProperty(Jsprit.Parameter.ITERATIONS, "20");

        assertTrue(builder.checkEligibility().eligible(),
                "Re-enabling FAST_REGRET=true after FAST_REGRET=false must restore eligibility");
        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) builder.buildAlgorithm();
        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
        assertTrue(alg.usedFastPath());
        assertValidSolution(vrp, sol);
    }

    @Test
    @DisplayName("Parallel multi-start handles Integer.MAX_VALUE iterations without int overflow")
    void parallelThreadsHandlesIntegerMaxValueIterationsWithoutOverflow() {
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build())
                .addJob(Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).build())
                .addJob(Service.Builder.newInstance("s2").setLocation(Location.newInstance(20, 0)).build())
                .build();

        AtomicInteger totalIters = new AtomicInteger(0);
        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setProperty(Jsprit.Parameter.ITERATIONS, String.valueOf(Integer.MAX_VALUE))
                .setProperty(Jsprit.Parameter.THREADS, "4")
                .setPolicyFactory(m -> new FlatVrpPolicy() {
                    @Override
                    public boolean shouldStop(int iteration, double cost, boolean accepted, double bestCost) {
                        totalIters.incrementAndGet();
                        return iteration >= 25;
                    }
                })
                .buildAlgorithm();

        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
        assertTrue(alg.usedFastPath());
        assertValidSolution(vrp, sol);
        assertTrue(totalIters.get() >= 100,
                "4 workers running 25 iterations each must execute 100 iterations, got " + totalIters.get());
    }

    @Test
    @DisplayName("Parallel multi-start stops background workers promptly before throwing on worker-0 failure")
    void parallelWorkerCancellationStopsBackgroundWorkersOnFailure() throws Exception {
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build());
        for (int i = 0; i < 15; i++) {
            b.addJob(Service.Builder.newInstance("j" + i).setLocation(Location.newInstance(i + 1, i % 3)).build());
        }
        VehicleRoutingProblem vrp = b.build();

        Thread callerThread = Thread.currentThread();
        AtomicInteger bgWorkerIters = new AtomicInteger(0);
        java.util.concurrent.CountDownLatch bgStarted = new java.util.concurrent.CountDownLatch(1);

        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setProperty(Jsprit.Parameter.ITERATIONS, "20000")
                .setProperty(Jsprit.Parameter.THREADS, "4")
                .setPolicyFactory(m -> {
                    if (Thread.currentThread() == callerThread) {
                        // Wait briefly so at least one background worker is actively iterating, then fail on worker 0
                        try {
                            bgStarted.await(1, java.util.concurrent.TimeUnit.SECONDS);
                        } catch (InterruptedException ignored) {
                            Thread.currentThread().interrupt();
                        }
                        throw new IllegalStateException("Simulated worker-0 policy failure");
                    }
                    return new FlatVrpPolicy() {
                        @Override
                        public boolean shouldStop(int iteration, double cost, boolean accepted, double bestCost) {
                            bgStarted.countDown();
                            bgWorkerIters.incrementAndGet();
                            return false;
                        }
                    };
                })
                .buildAlgorithm();

        assertThrows(IllegalStateException.class, alg::searchSolutions);
        int countAtReturn = bgWorkerIters.get();
        Thread.sleep(80);
        int countAfterSleep = bgWorkerIters.get();
        assertEquals(countAtReturn, countAfterSleep,
                "Background workers must be stopped before searchSolutions() throws; saw "
                        + (countAfterSleep - countAtReturn) + " extra callbacks after exception");
    }

    @Test
    @DisplayName("IterationWithoutImprovementTermination runs natively on fast path and stops early")
    void iterationWithoutImprovementTerminationWorksOnFastPath() {
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build())
                .addJob(Service.Builder.newInstance("s1").setLocation(Location.newInstance(5, 0)).build())
                .addJob(Service.Builder.newInstance("s2").setLocation(Location.newInstance(10, 0)).build())
                .addJob(Service.Builder.newInstance("s3").setLocation(Location.newInstance(15, 0)).build())
                .build();

        AtomicInteger executedIters = new AtomicInteger(0);
        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(42L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "50000")
                .setProperty(Jsprit.Parameter.THRESHOLD_INI, "0.0")
                .setPolicy(new FlatVrpPolicy() {
                    @Override
                    public boolean shouldStop(int iteration, double cost, boolean accepted, double bestCost) {
                        executedIters.set(iteration);
                        return false;
                    }
                })
                .buildAlgorithm();
        alg.addTerminationCriterion(new IterationWithoutImprovementTermination(20));

        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
        assertTrue(alg.usedFastPath(), "IterationWithoutImprovementTermination must run on fast path");
        assertValidSolution(vrp, sol);
        assertTrue(executedIters.get() > 0 && executedIters.get() < 5000,
                "Expected early termination well below 50000 iterations, ran " + executedIters.get());
    }

    @Test
    @DisplayName("VariationCoefficientTermination runs natively on fast path when added as listener and termination")
    void variationCoefficientTerminationWorksOnFastPath() {
        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .setRoutingCost(new EuclideanCosts())
                .addVehicle(VehicleImpl.Builder.newInstance("v").setStartLocation(Location.newInstance(0, 0)).build())
                .addJob(Service.Builder.newInstance("s1").setLocation(Location.newInstance(5, 0)).build())
                .addJob(Service.Builder.newInstance("s2").setLocation(Location.newInstance(10, 0)).build())
                .addJob(Service.Builder.newInstance("s3").setLocation(Location.newInstance(15, 0)).build())
                .build();

        AtomicInteger executedIters = new AtomicInteger(0);
        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(42L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "50000")
                .setPolicy(new FlatVrpPolicy() {
                    @Override
                    public boolean shouldStop(int iteration, double cost, boolean accepted, double bestCost) {
                        executedIters.set(iteration);
                        return false;
                    }
                })
                .buildAlgorithm();
        VariationCoefficientTermination vct = new VariationCoefficientTermination(20, 0.01);
        alg.addListener(vct);
        alg.addTerminationCriterion(vct);

        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
        assertTrue(alg.usedFastPath(), "VariationCoefficientTermination must run on fast path");
        assertValidSolution(vrp, sol);
        assertTrue(executedIters.get() > 0 && executedIters.get() < 5000,
                "Expected early termination well below 50000 iterations, ran " + executedIters.get());
    }

    @Test
    @DisplayName("REGRET_K_STRATEGY (sum, avg, max) runs natively on fast path and rejects invalid values")
    void regretKStrategyWorksNativelyOnFastPath() {
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(new EuclideanCosts());
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("van")
                .addCapacityDimension(0, 20)
                .setFixedCost(50.0)
                .setCostPerDistance(1.0)
                .build();
        for (int v = 0; v < 4; v++) {
            b.addVehicle(VehicleImpl.Builder.newInstance("v" + v).setType(type)
                    .setStartLocation(Location.newInstance(0, 0)).build());
        }
        for (int i = 0; i < 16; i++) {
            b.addJob(Service.Builder.newInstance("j" + i)
                    .setLocation(Location.newInstance((i + 1) * 3, (i % 4) * 5))
                    .addSizeDimension(0, 2)
                    .build());
        }
        VehicleRoutingProblem vrp = b.build();

        for (String strategy : new String[]{"sum", "avg", "max"}) {
            FlatJsprit.Builder builder = FlatJsprit.Builder.newInstance(vrp)
                    .setMode(FlatJsprit.Mode.STRICT)
                    .setSeed(42L)
                    .setProperty(Jsprit.Parameter.ITERATIONS, "100")
                    .setProperty(Jsprit.Parameter.REGRET_K, "4")
                    .setProperty(Jsprit.Parameter.REGRET_K_STRATEGY, strategy);
            assertTrue(builder.checkEligibility().eligible(), "REGRET_K_STRATEGY=" + strategy + " must be eligible");
            FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) builder.buildAlgorithm();
            VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
            assertTrue(alg.usedFastPath());
            assertValidSolution(vrp, sol);
            assertTrue(sol.getUnassignedJobs().isEmpty());
        }

        assertFalse(FlatJsprit.Builder.newInstance(vrp)
                .setProperty(Jsprit.Parameter.REGRET_K_STRATEGY, "unknown_strategy")
                .checkEligibility().eligible(), "Unknown REGRET_K_STRATEGY must be ineligible");
    }

    @Test
    @DisplayName("String ruin (SISR) removes contiguous unlocked job strings without duplicates")
    void stringRuinRemovesValidUnlockedJobsWithinBounds() {
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(new EuclideanCosts());
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("van")
                .addCapacityDimension(0, 100)
                .setCostPerDistance(1.0)
                .build();
        b.addVehicle(VehicleImpl.Builder.newInstance("v1").setType(type)
                .setStartLocation(Location.newInstance(0, 0)).build());
        b.addVehicle(VehicleImpl.Builder.newInstance("v2").setType(type)
                .setStartLocation(Location.newInstance(0, 0)).build());
        for (int i = 0; i < 30; i++) {
            b.addJob(Service.Builder.newInstance("j" + i)
                    .setLocation(Location.newInstance(i + 1, (i % 5) * 2))
                    .addSizeDimension(0, 1)
                    .build());
        }
        VehicleRoutingProblem vrp = b.build();

        FlatVrpModel model = FlatVrpCompiler.compile(vrp, new FlatVrpModel.Options(), 64).compiled().getModel();
        FlatVrpModel.Route r1 = new FlatVrpModel.Route(0, 15);
        FlatVrpModel.Route r2 = new FlatVrpModel.Route(1, 15);
        for (int i = 0; i < 15; i++) r1.push(model.jobFirst[i]);
        for (int i = 15; i < 30; i++) r2.push(model.jobFirst[i]);
        FlatVrpModel.Route[] routes = {r1, r2};

        FlatVrpSchedule.Workspace w = new FlatVrpSchedule.Workspace(model);
        FlatVrpRuin.RuinWorkspace rw = new FlatVrpRuin.RuinWorkspace(model);
        FlatVrpRuin.Rng rng = new FlatVrpRuin.Rng(1234L);

        int removed = FlatVrpRuin.ruin(model, routes, 2, FlatVrpRuin.RUIN_STRING, 12, w, rw, rng);
        assertTrue(removed > 0 && removed <= 12, "String ruin must remove 1..12 jobs, got " + removed);
        Set<Integer> unique = new HashSet<>();
        for (int i = 0; i < removed; i++) {
            assertTrue(unique.add(rw.removed[i]), "String ruin must not return duplicate jobs");
        }
    }

    @Test
    @DisplayName("UnassignedJobReasonTracker bounds post-search shipment diagnostic work on long routes")
    void unassignedJobReasonTrackerBoundsShipmentDiagnosticsOnLongRoutes() {
        VehicleRoutingProblem.Builder b = VehicleRoutingProblem.Builder.newInstance()
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .setRoutingCost(new EuclideanCosts());
        VehicleTypeImpl type = VehicleTypeImpl.Builder.newInstance("truck")
                .addCapacityDimension(0, 1000)
                .setCostPerDistance(1.0)
                .build();
        b.addVehicle(VehicleImpl.Builder.newInstance("v1")
                .setType(type)
                .setStartLocation(Location.newInstance(0, 0))
                .setEarliestStart(0)
                .setLatestArrival(10000)
                .build());

        // 60 assignable services create a long active route (L=60)
        for (int i = 0; i < 60; i++) {
            b.addJob(Service.Builder.newInstance("svc-" + i)
                    .setLocation(Location.newInstance(i + 1, 0))
                    .addSizeDimension(0, 1)
                    .build());
        }
        // Two unassigned shipments: one violating time window, one exceeding vehicle capacity
        b.addJob(Shipment.Builder.newInstance("bad-sh-tw")
                .setPickupLocation(Location.newInstance(5, 0))
                .setDeliveryLocation(Location.newInstance(10, 0))
                .addSizeDimension(0, 1)
                .addPickupTimeWindow(TimeWindow.newInstance(20000, 21000))
                .addDeliveryTimeWindow(TimeWindow.newInstance(20000, 22000))
                .build());
        b.addJob(Shipment.Builder.newInstance("bad-sh-cap")
                .setPickupLocation(Location.newInstance(5, 0))
                .setDeliveryLocation(Location.newInstance(10, 0))
                .addSizeDimension(0, 2000)
                .build());

        VehicleRoutingProblem vrp = b.build();
        FlatJsprit.FlatVehicleRoutingAlgorithm alg = (FlatJsprit.FlatVehicleRoutingAlgorithm) FlatJsprit.Builder.newInstance(vrp)
                .setMode(FlatJsprit.Mode.STRICT)
                .setSeed(42L)
                .setProperty(Jsprit.Parameter.ITERATIONS, "10")
                .buildAlgorithm();
        UnassignedJobReasonTracker tracker = new UnassignedJobReasonTracker();
        alg.addListener(tracker);

        VehicleRoutingProblemSolution sol = Solutions.bestOf(alg.searchSolutions());
        assertTrue(alg.usedFastPath());
        assertValidSolution(vrp, sol);
        assertEquals(2, sol.getUnassignedJobs().size());
        assertEquals(2, tracker.getMostLikelyReasonCode("bad-sh-tw"), "Expected time window reason code (2)");
        assertEquals(3, tracker.getMostLikelyReasonCode("bad-sh-cap"), "Expected capacity reason code (3)");

        long twProbes = tracker.getFailedConstraintNamesFrequencyMapping().get("bad-sh-tw").getSumFreq();
        long capProbes = tracker.getFailedConstraintNamesFrequencyMapping().get("bad-sh-cap").getSumFreq();
        assertTrue(twProbes <= 64,
                "Shipment diagnostics on L=60 route must be bounded (not O(L^2)=1891 pairs), got " + twProbes);
        assertTrue(capProbes <= 2,
                "Over-capacity shipment must short-circuit in O(1) per route, got " + capProbes);
    }
}
