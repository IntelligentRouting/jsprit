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
package com.graphhopper.jsprit.core.algorithm.recreate;

import com.graphhopper.jsprit.core.algorithm.recreate.listener.InsertionListener;
import com.graphhopper.jsprit.core.algorithm.state.StateManager;
import com.graphhopper.jsprit.core.problem.Location;
import com.graphhopper.jsprit.core.problem.VehicleRoutingProblem;
import com.graphhopper.jsprit.core.problem.constraint.ConstraintManager;
import com.graphhopper.jsprit.core.problem.constraint.DependencyType;
import com.graphhopper.jsprit.core.problem.driver.Driver;
import com.graphhopper.jsprit.core.problem.job.Job;
import com.graphhopper.jsprit.core.problem.job.Service;
import com.graphhopper.jsprit.core.problem.solution.route.VehicleRoute;
import com.graphhopper.jsprit.core.problem.vehicle.*;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

@DisplayName("RegretInsertionFast Empty Route Cache Tests")
class RegretInsertionFastEmptyRouteCacheTest {

    private static final class CountingCalculator implements JobInsertionCostsCalculator {
        private final JobInsertionCostsCalculator delegate;
        final AtomicInteger emptyRouteCalls = new AtomicInteger();

        CountingCalculator(JobInsertionCostsCalculator delegate) {
            this.delegate = delegate;
        }

        @Override
        public InsertionData getInsertionData(VehicleRoute currentRoute, Job jobToInsert, Vehicle newVehicle,
                                              double newVehicleDepartureTime, Driver newDriver, double bestKnownCost) {
            if (!currentRoute.hasVehicle() && newVehicle == null) {
                emptyRouteCalls.incrementAndGet();
            }
            return delegate.getInsertionData(currentRoute, jobToInsert, newVehicle, newVehicleDepartureTime, newDriver, bestKnownCost);
        }

        @Override
        public List<InsertionData> getAllInsertionPositions(VehicleRoute currentRoute, Job jobToInsert, Vehicle newVehicle,
                                                            double newVehicleDepartureTime, Driver newDriver) {
            return delegate.getAllInsertionPositions(currentRoute, jobToInsert, newVehicle, newVehicleDepartureTime, newDriver);
        }
    }

    private static RegretInsertionFast buildFastRegret(VehicleRoutingProblem vrp, VehicleFleetManager fleetManager,
                                                       StateManager stateManager, ConstraintManager constraintManager,
                                                       CountingCalculator[] outCalc) {
        List<InsertionListener> listeners = new ArrayList<>();
        JobInsertionCostsCalculator baseCalc = new JobInsertionCostsCalculatorBuilder(listeners, new ArrayList<>())
                .setVehicleRoutingProblem(vrp)
                .setVehicleFleetManager(fleetManager)
                .setStateManager(stateManager)
                .setConstraintManager(constraintManager)
                .setLocalLevel(true)
                .setAllowVehicleSwitch(true)
                .build();
        CountingCalculator counting = new CountingCalculator(baseCalc);
        outCalc[0] = counting;
        RegretInsertionFast strategy = new RegretInsertionFast(counting, vrp, fleetManager);
        strategy.addListener(stateManager);
        for (InsertionListener l : listeners) {
            strategy.addListener(l);
        }
        return strategy;
    }

    @Test
    @DisplayName("Reuses empty-route evaluation once per job on infinite fleet")
    void reusesEmptyRouteEvaluationOnInfiniteFleet() {
        VehicleImpl v = VehicleImpl.Builder.newInstance("v")
                .setStartLocation(Location.newInstance(0, 0))
                .build();
        VehicleRoutingProblem.Builder vrpBuilder = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(v)
                .setFleetSize(VehicleRoutingProblem.FleetSize.INFINITE);
        List<Job> jobs = new ArrayList<>();
        for (int i = 1; i <= 6; i++) {
            Service s = Service.Builder.newInstance("s" + i)
                    .setLocation(Location.newInstance(i * 10, 0))
                    .build();
            vrpBuilder.addJob(s);
            jobs.add(s);
        }
        VehicleRoutingProblem vrp = vrpBuilder.build();
        StateManager sm = new StateManager(vrp);
        ConstraintManager cm = new ConstraintManager(vrp, sm);
        cm.addLoadConstraint();
        cm.addTimeWindowConstraint();
        VehicleFleetManager fm = new InfiniteFleetManagerFactory(vrp.getVehicles()).createFleetManager(vrp);

        CountingCalculator[] calcRef = new CountingCalculator[1];
        RegretInsertionFast strategy = buildFastRegret(vrp, fm, sm, cm, calcRef);

        List<VehicleRoute> routes = new ArrayList<>();
        List<Job> unassigned = new ArrayList<>(strategy.insertJobs(routes, jobs));

        assertTrue(unassigned.isEmpty());
        // Without caching, 6 jobs would trigger 6+5+4+3+2+1 = 21 empty-route evaluations.
        // With caching on an infinite fleet, each job is evaluated once.
        assertEquals(6, calcRef[0].emptyRouteCalls.get());
    }

    @Test
    @DisplayName("Recomputes empty-route insertion when cached vehicle is taken on finite fleet")
    void recomputesWhenSelectedVehicleIsTakenOnFiniteFleet() {
        VehicleType type = VehicleTypeImpl.Builder.newInstance("t")
                .addCapacityDimension(0, 1)
                .build();
        VehicleImpl vNear = VehicleImpl.Builder.newInstance("vNear")
                .setType(type)
                .setStartLocation(Location.newInstance(0, 0))
                .build();
        VehicleImpl vFar = VehicleImpl.Builder.newInstance("vFar")
                .setType(type)
                .setStartLocation(Location.newInstance(100, 0))
                .build();
        Service s1 = Service.Builder.newInstance("s1")
                .setLocation(Location.newInstance(5, 0))
                .addSizeDimension(0, 1)
                .build();
        Service s2 = Service.Builder.newInstance("s2")
                .setLocation(Location.newInstance(10, 0))
                .addSizeDimension(0, 1)
                .build();

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(vNear).addVehicle(vFar)
                .addJob(s1).addJob(s2)
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .build();
        StateManager sm = new StateManager(vrp);
        sm.updateLoadStates();
        sm.updateTimeWindowStates();
        ConstraintManager cm = new ConstraintManager(vrp, sm);
        cm.addLoadConstraint();
        cm.addTimeWindowConstraint();
        VehicleFleetManager fm = new FiniteFleetManagerFactory(vrp.getVehicles()).createFleetManager(vrp);

        CountingCalculator[] calcRef = new CountingCalculator[1];
        RegretInsertionFast strategy = buildFastRegret(vrp, fm, sm, cm, calcRef);

        List<VehicleRoute> routes = new ArrayList<>();
        List<Job> unassigned = new ArrayList<>(strategy.insertJobs(routes, Arrays.asList(s1, s2)));

        assertTrue(unassigned.isEmpty());
        assertEquals(2, routes.size());
        assertNotEquals(routes.get(0).getVehicle().getId(), routes.get(1).getVehicle().getId(),
                "Each route must use a distinct vehicle from the finite fleet");
    }

    @Test
    @DisplayName("Invalidates empty-route cache when vehicle switch frees a cheaper vehicle")
    void invalidatesCacheWhenVehicleSwitchFreesCheaperVehicle() {
        VehicleType smallCheap = VehicleTypeImpl.Builder.newInstance("smallCheap")
                .addCapacityDimension(0, 2)
                .setCostPerDistance(1.0)
                .build();
        VehicleType largeExpensive = VehicleTypeImpl.Builder.newInstance("largeExpensive")
                .addCapacityDimension(0, 5)
                .setCostPerDistance(10.0)
                .build();

        VehicleImpl vSmall = VehicleImpl.Builder.newInstance("vSmall")
                .setType(smallCheap)
                .setStartLocation(Location.newInstance(0, 0))
                .build();
        VehicleImpl vLarge = VehicleImpl.Builder.newInstance("vLarge")
                .setType(largeExpensive)
                .setStartLocation(Location.newInstance(0, 0))
                .build();

        // sExisting is already on a route with vSmall (load 1/2).
        Service sExisting = Service.Builder.newInstance("sExisting")
                .setLocation(Location.newInstance(10, 0))
                .addSizeDimension(0, 1)
                .build();
        // sBigFull (size 4) cannot fit on vSmall; inserting it into the existing route switches vSmall -> vLarge
        // (load 5/5) and frees vSmall back to the fleet.
        Service sBigFull = Service.Builder.newInstance("sBigFull")
                .setLocation(Location.newInstance(11, 0))
                .addSizeDimension(0, 4)
                .build();
        Service sOther = Service.Builder.newInstance("sOther")
                .setLocation(Location.newInstance(50, 0))
                .addSizeDimension(0, 1)
                .build();

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(vSmall).addVehicle(vLarge)
                .addJob(sExisting).addJob(sBigFull).addJob(sOther)
                .setFleetSize(VehicleRoutingProblem.FleetSize.FINITE)
                .build();
        StateManager sm = new StateManager(vrp);
        sm.updateLoadStates();
        sm.updateTimeWindowStates();
        ConstraintManager cm = new ConstraintManager(vrp, sm);
        cm.addLoadConstraint();
        cm.addTimeWindowConstraint();
        VehicleFleetManager fm = new FiniteFleetManagerFactory(vrp.getVehicles()).createFleetManager(vrp);

        CountingCalculator[] calcRef = new CountingCalculator[1];
        RegretInsertionFast strategy = buildFastRegret(vrp, fm, sm, cm, calcRef);

        VehicleRoute existingRoute = VehicleRoute.Builder.newInstance(vSmall)
                .setJobActivityFactory(vrp.getJobActivityFactory())
                .addService(sExisting)
                .build();
        List<VehicleRoute> routes = new ArrayList<>();
        routes.add(existingRoute);

        // Before insertion: existingRoute uses vSmall, so only vLarge is free.
        // Step 1: sBigFull has only 1 feasible route (existingRoute switched to vLarge) vs emptyRoute (vLarge);
        // sOther fits in existingRoute (vSmall) or emptyRoute (vLarge).
        // Force sBigFull to be inserted first by making sOther only fit on a new route (size 2 -> 1+2 > 2 on vSmall,
        // and if sBigFull is inserted first into existingRoute, existingRoute switches to vLarge (load 5/5) and releases vSmall!).
        // Verify with a clean setup where sBigFull definitely goes first (higher regret: cannot fit without switching):
        List<Job> unassigned = new ArrayList<>(strategy.insertJobs(routes, Arrays.asList(sBigFull, sOther)));

        assertTrue(unassigned.isEmpty());
        assertEquals(2, routes.size());
        // Both vehicles must be used cleanly; the route serving sBigFull must use vLarge and the other vSmall.
        boolean foundLargeWithBig = false;
        boolean foundSmallWithOther = false;
        for (VehicleRoute r : routes) {
            if (r.getTourActivities().servesJob(sBigFull)) {
                assertEquals("vLarge", r.getVehicle().getId());
                foundLargeWithBig = true;
            }
            if (r.getTourActivities().servesJob(sOther)) {
                assertEquals("vSmall", r.getVehicle().getId());
                foundSmallWithOther = true;
            }
        }
        assertTrue(foundLargeWithBig && foundSmallWithOther,
                "Released vSmall must be picked up by sOther after existingRoute switches to vLarge");
    }

    @Test
    @DisplayName("Disables empty-route caching when dynamic fixed-cost listener is attached")
    void disablesCacheWhenDynamicFixedCostListenerIsAttached() {
        VehicleImpl v = VehicleImpl.Builder.newInstance("v")
                .setStartLocation(Location.newInstance(0, 0))
                .build();
        VehicleRoutingProblem.Builder vrpBuilder = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(v)
                .setFleetSize(VehicleRoutingProblem.FleetSize.INFINITE);
        List<Job> jobs = new ArrayList<>();
        for (int i = 1; i <= 4; i++) {
            Service s = Service.Builder.newInstance("s" + i)
                    .setLocation(Location.newInstance(i * 10, 0))
                    .build();
            vrpBuilder.addJob(s);
            jobs.add(s);
        }
        VehicleRoutingProblem vrp = vrpBuilder.build();
        StateManager sm = new StateManager(vrp);
        ConstraintManager cm = new ConstraintManager(vrp, sm);
        IncreasingAbsoluteFixedCosts fixedCosts = new IncreasingAbsoluteFixedCosts(4);
        cm.addConstraint(fixedCosts);
        cm.addLoadConstraint();
        cm.addTimeWindowConstraint();
        VehicleFleetManager fm = new InfiniteFleetManagerFactory(vrp.getVehicles()).createFleetManager(vrp);

        CountingCalculator[] calcRef = new CountingCalculator[1];
        RegretInsertionFast strategy = buildFastRegret(vrp, fm, sm, cm, calcRef);
        strategy.addListener(fixedCosts);

        List<VehicleRoute> routes = new ArrayList<>();
        strategy.insertJobs(routes, jobs);

        // 4 + 3 + 2 + 1 = 10 empty-route evaluations (no caching when solutionCompletenessRatio varies)
        assertEquals(10, calcRef[0].emptyRouteCalls.get());
    }

    @Test
    @DisplayName("Bypasses empty-route cache for jobs with INTER_ROUTE dependency")
    void bypassesCacheForInterRouteDependencyJobs() {
        VehicleImpl v = VehicleImpl.Builder.newInstance("v")
                .setStartLocation(Location.newInstance(0, 0))
                .build();
        Service s1 = Service.Builder.newInstance("s1").setLocation(Location.newInstance(10, 0)).build();
        Service s2 = Service.Builder.newInstance("s2").setLocation(Location.newInstance(20, 0)).build();
        Service s3 = Service.Builder.newInstance("s3").setLocation(Location.newInstance(30, 0)).build();

        VehicleRoutingProblem vrp = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(v)
                .addJob(s1).addJob(s2).addJob(s3)
                .setFleetSize(VehicleRoutingProblem.FleetSize.INFINITE)
                .build();
        StateManager sm = new StateManager(vrp);
        ConstraintManager cm = new ConstraintManager(vrp, sm);
        cm.addLoadConstraint();
        cm.addTimeWindowConstraint();
        VehicleFleetManager fm = new InfiniteFleetManagerFactory(vrp.getVehicles()).createFleetManager(vrp);

        CountingCalculator[] calcRef = new CountingCalculator[1];
        RegretInsertionFast strategy = buildFastRegret(vrp, fm, sm, cm, calcRef);
        DependencyType[] deps = new DependencyType[vrp.getJobs().size() + 2];
        deps[vrp.getJobIndex(s1)] = DependencyType.INTER_ROUTE;
        deps[vrp.getJobIndex(s2)] = DependencyType.INTER_ROUTE;
        deps[vrp.getJobIndex(s3)] = DependencyType.INTER_ROUTE;
        strategy.setDependencyTypes(deps);

        List<VehicleRoute> routes = new ArrayList<>();
        strategy.insertJobs(routes, Arrays.asList(s1, s2, s3));

        // 3 + 2 + 1 = 6 empty-route evaluations (all bypassed)
        assertEquals(6, calcRef[0].emptyRouteCalls.get());
    }

    @Test
    @DisplayName("Bypasses empty-route cache when ConfigureLocalActivityInsertionCalculator is active with nonzero activity costs")
    void bypassesCacheForLocalActivityInsertionCalculatorWithNonZeroActivityCosts() {
        VehicleType type = VehicleTypeImpl.Builder.newInstance("t")
                .setCostPerDistance(1.0)
                .setCostPerServiceTime(10.0)
                .build();
        VehicleImpl v = VehicleImpl.Builder.newInstance("v")
                .setType(type)
                .setStartLocation(Location.newInstance(0, 0))
                .build();
        VehicleRoutingProblem.Builder vrpBuilder = VehicleRoutingProblem.Builder.newInstance()
                .addVehicle(v)
                .setFleetSize(VehicleRoutingProblem.FleetSize.INFINITE);
        List<Job> jobs = new ArrayList<>();
        for (int i = 1; i <= 4; i++) {
            Service s = Service.Builder.newInstance("s" + i)
                    .setLocation(Location.newInstance(i * 10, 0))
                    .setServiceTime(5.0)
                    .build();
            vrpBuilder.addJob(s);
            jobs.add(s);
        }
        VehicleRoutingProblem vrp = vrpBuilder.build();
        StateManager sm = new StateManager(vrp);
        ConstraintManager cm = new ConstraintManager(vrp, sm);
        cm.addLoadConstraint();
        cm.addTimeWindowConstraint();
        VehicleFleetManager fm = new InfiniteFleetManagerFactory(vrp.getVehicles()).createFleetManager(vrp);

        CountingCalculator[] calcRef = new CountingCalculator[1];
        RegretInsertionFast strategy = buildFastRegret(vrp, fm, sm, cm, calcRef);

        List<VehicleRoute> routes = new ArrayList<>();
        strategy.insertJobs(routes, jobs);

        // ConfigureLocalActivityInsertionCalculator scales nonzero activity costs by solutionCompletenessRatio
        // on every insertion, so empty-route costs change each step: 4 + 3 + 2 + 1 = 10 evaluations expected.
        assertEquals(10, calcRef[0].emptyRouteCalls.get());
    }
}
