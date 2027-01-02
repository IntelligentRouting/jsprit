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

import com.graphhopper.jsprit.core.problem.Location;
import com.graphhopper.jsprit.core.problem.VehicleRoutingProblem;
import com.graphhopper.jsprit.core.problem.cost.VehicleRoutingActivityCosts;
import com.graphhopper.jsprit.core.problem.cost.VehicleRoutingTransportCosts;
import com.graphhopper.jsprit.core.problem.cost.WaitingTimeCosts;
import com.graphhopper.jsprit.core.problem.job.Break;
import com.graphhopper.jsprit.core.problem.job.Delivery;
import com.graphhopper.jsprit.core.problem.job.EnRouteDelivery;
import com.graphhopper.jsprit.core.problem.job.EnRoutePickup;
import com.graphhopper.jsprit.core.problem.job.Job;
import com.graphhopper.jsprit.core.problem.job.Pickup;
import com.graphhopper.jsprit.core.problem.job.Service;
import com.graphhopper.jsprit.core.problem.job.Shipment;
import com.graphhopper.jsprit.core.problem.solution.VehicleRoutingProblemSolution;
import com.graphhopper.jsprit.core.problem.solution.route.VehicleRoute;
import com.graphhopper.jsprit.core.problem.solution.route.activity.TimeWindow;
import com.graphhopper.jsprit.core.problem.solution.route.activity.TourActivity;
import com.graphhopper.jsprit.core.problem.vehicle.Vehicle;
import com.graphhopper.jsprit.core.problem.vehicle.VehicleDependent;
import com.graphhopper.jsprit.core.problem.vehicle.VehicleTypeImpl;
import com.graphhopper.jsprit.core.util.CrowFlyCosts;
import com.graphhopper.jsprit.core.util.EuclideanCosts;
import com.graphhopper.jsprit.core.util.FastVehicleRoutingTransportCostsMatrix;
import com.graphhopper.jsprit.core.util.VehicleRoutingTransportCostsMatrix;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Compiles a standard {@link VehicleRoutingProblem} into a flat primitive {@link FlatVrpModel}
 * after verifying strict feature eligibility, and materializes {@link FlatVrpModel.Solution}
 * back into a canonical {@link VehicleRoutingProblemSolution}.
 */
public final class FlatVrpCompiler {

    public static final int DEFAULT_MAX_LOCATIONS = 4096;

    private FlatVrpCompiler() {}

    /**
     * Outcome of checking whether a {@link VehicleRoutingProblem} can be solved
     * by the compiled flat engine with exact semantics.
     */
    public record EligibilityResult(boolean eligible, String reason) {
        public static EligibilityResult ok() {
            return new EligibilityResult(true, null);
        }

        public static EligibilityResult ineligible(String reason) {
            return new EligibilityResult(false, reason);
        }
    }

    /**
     * Compiled flat model together with the original jsprit object mappings needed to
     * materialize a {@link VehicleRoutingProblemSolution}.
     */
    public static final class CompiledProblem {
        final FlatVrpModel model;
        final List<Vehicle> vehicles;
        final List<Job> jobs;
        final List<Location> locations;

        CompiledProblem(FlatVrpModel model, List<Vehicle> vehicles, List<Job> jobs, List<Location> locations) {
            this.model = model;
            this.vehicles = vehicles;
            this.jobs = jobs;
            this.locations = locations;
        }

        public FlatVrpModel getModel() {
            return model;
        }
    }

    public record CompileResult(EligibilityResult eligibility, CompiledProblem compiled) {}

    /**
     * Checks whether {@code vrp} is eligible for the flat engine without running a search.
     */
    public static EligibilityResult checkEligibility(VehicleRoutingProblem vrp, int maxLocations) {
        return checkEligibility(vrp, maxLocations, false);
    }

    /**
     * Checks whether {@code vrp} is eligible for the flat engine without running a search.
     *
     * @param trustStaticTransportCosts if {@code true}, allows unrecognized custom
     *     {@link VehicleRoutingTransportCosts} (subject to probe and linearity verification, and
     *     keyed per vehicle unless {@link VehicleDependent}) without requiring {@link StaticTransportCosts}
     */
    public static EligibilityResult checkEligibility(
            VehicleRoutingProblem vrp, int maxLocations, boolean trustStaticTransportCosts) {
        return compileInternal(vrp, new FlatVrpModel.Options(), maxLocations, trustStaticTransportCosts, true)
                .eligibility();
    }

    /**
     * Checks eligibility and compiles {@code vrp} into a {@link CompiledProblem} in a single pass.
     */
    public static CompileResult compile(VehicleRoutingProblem vrp, FlatVrpModel.Options options, int maxLocations) {
        return compile(vrp, options, maxLocations, false);
    }

    /**
     * Checks eligibility and compiles {@code vrp} into a {@link CompiledProblem} in a single pass.
     */
    public static CompileResult compile(
            VehicleRoutingProblem vrp,
            FlatVrpModel.Options options,
            int maxLocations,
            boolean trustStaticTransportCosts) {
        return compileInternal(vrp, options, maxLocations, trustStaticTransportCosts, false);
    }

    private static CompileResult compileInternal(
            VehicleRoutingProblem vrp,
            FlatVrpModel.Options options,
            int maxLocations,
            boolean trustStaticTransportCosts,
            boolean checkOnly) {
        if (vrp == null) {
            return new CompileResult(EligibilityResult.ineligible("vrp is null"), null);
        }
        VehicleRoutingActivityCosts actCosts = vrp.getActivityCosts();
        if (actCosts != null && actCosts.getClass() != WaitingTimeCosts.class) {
            return new CompileResult(
                    EligibilityResult.ineligible("custom VehicleRoutingActivityCosts: " + actCosts.getClass().getName()),
                    null);
        }

        List<Vehicle> vehicles = new ArrayList<>(vrp.getVehicles());
        Map<String, Integer> vehById = new HashMap<>(vehicles.size() * 2 + 1);
        for (int i = 0; i < vehicles.size(); i++) {
            Vehicle v = vehicles.get(i);
            if (v.getType() == null) {
                return new CompileResult(EligibilityResult.ineligible("vehicle has null type: " + v.getId()), null);
            }
            if (v.getStartLocation() == null) {
                return new CompileResult(EligibilityResult.ineligible("vehicle has null start location: " + v.getId()), null);
            }
            if (v.isReturnToDepot() && v.getEndLocation() == null) {
                return new CompileResult(EligibilityResult.ineligible("closed vehicle has null end location: " + v.getId()), null);
            }
            Break br = v.getBreak();
            if (br != null && br.getTimeWindows().size() > 1) {
                return new CompileResult(EligibilityResult.ineligible("multi-time-window break on vehicle: " + v.getId()), null);
            }
            vehById.put(v.getId(), i);
        }

        LinkedHashMap<String, Job> jobMap = new LinkedHashMap<>();
        for (Job j : vrp.getJobs().values()) {
            EligibilityResult jobCheck = checkSupportedJob(j);
            if (!jobCheck.eligible()) {
                return new CompileResult(jobCheck, null);
            }
            jobMap.put(j.getId(), j);
        }
        for (VehicleRoute ir : vrp.getInitialVehicleRoutes()) {
            if (ir.getVehicle() == null || !vehById.containsKey(ir.getVehicle().getId())) {
                return new CompileResult(EligibilityResult.ineligible("initial route vehicle not in fleet"), null);
            }
            if (Math.abs(ir.getDepartureTime() - ir.getVehicle().getEarliestDeparture()) > 1e-6) {
                return new CompileResult(EligibilityResult.ineligible("initial route has custom departure time"), null);
            }
            for (TourActivity act : ir.getActivities()) {
                if (!(act instanceof TourActivity.JobActivity ja)) {
                    return new CompileResult(EligibilityResult.ineligible("initial route contains non-job activity"), null);
                }
                Job j = ja.getJob();
                if (!(j instanceof Break)) {
                    EligibilityResult jobCheck = checkSupportedJob(j);
                    if (!jobCheck.eligible()) {
                        return new CompileResult(jobCheck, null);
                    }
                    jobMap.putIfAbsent(j.getId(), j);
                }
            }
        }
        List<Job> jobs = new ArrayList<>(jobMap.values());

        if (vehicles.isEmpty()) {
            if (checkOnly) {
                return new CompileResult(EligibilityResult.ok(), null);
            }
            FlatVrpModel emptyModel = new FlatVrpModel(
                    0, jobs.size(), 0, 0, 0,
                    vrp.getFleetSize() == VehicleRoutingProblem.FleetSize.INFINITE, true, false,
                    new double[0], new double[0], new String[0], new double[0], new double[0],
                    new int[0], new int[0], new int[0], new double[0], new int[0], new int[0],
                    new double[0], new double[0],
                    new String[jobs.size()], new int[jobs.size()], new boolean[jobs.size()], new boolean[jobs.size()],
                    new int[jobs.size()], new double[jobs.size()], new long[0], new boolean[jobs.size()], null,
                    new String[0], new int[0], new int[0], new boolean[0], new double[0], new double[0],
                    new double[0], new double[0], new int[0], new double[0], new double[0], new double[0],
                    new double[0], new double[0], new double[0], new int[0], new long[0], null, null, options);
            return new CompileResult(EligibilityResult.ok(), new CompiledProblem(emptyModel, vehicles, jobs, List.of()));
        }

        // Intern all distinct locations
        LinkedHashMap<Location, Integer> locIndex = new LinkedHashMap<>();
        List<Location> locations = new ArrayList<>();
        for (Vehicle v : vehicles) {
            internLoc(locIndex, locations, v.getStartLocation());
            if (v.getEndLocation() != null) {
                internLoc(locIndex, locations, v.getEndLocation());
            }
            Break br = v.getBreak();
            if (br != null && !br.hasVariableLocation() && br.getLocation() != null) {
                internLoc(locIndex, locations, br.getLocation());
            }
        }
        for (Job j : jobs) {
            if (j instanceof Shipment s) {
                if (s.getPickupLocation() == null || s.getDeliveryLocation() == null) {
                    return new CompileResult(EligibilityResult.ineligible("shipment missing pickup or delivery location: " + s.getId()), null);
                }
                internLoc(locIndex, locations, s.getPickupLocation());
                internLoc(locIndex, locations, s.getDeliveryLocation());
            } else if (j instanceof Service s && s.getLocation() != null) {
                internLoc(locIndex, locations, s.getLocation());
            }
        }

        int nLocs = locations.size();
        if (nLocs > maxLocations) {
            return new CompileResult(
                    EligibilityResult.ineligible("location count " + nLocs + " exceeds maxLocations " + maxLocations),
                    null);
        }

        VehicleRoutingTransportCosts tc = vrp.getTransportCosts();
        if (tc == null) {
            return new CompileResult(EligibilityResult.ineligible("transportCosts is null"), null);
        }

        if (!isVerifiedStaticTransportCosts(tc) && !trustStaticTransportCosts) {
            return new CompileResult(
                    EligibilityResult.ineligible("unverified custom VehicleRoutingTransportCosts: "
                            + tc.getClass().getName()
                            + " (implement StaticTransportCosts or opt in via trustStaticTransportCosts(true))"),
                    null);
        }

        // Partition vehicles into distinct transport profiles so each profile gets its own flat (dist, time) table.
        // Never merge unkeyed custom transport costs across vehicles via sample probing.
        List<Vehicle> profileReps = new ArrayList<>();
        int[] vehProfileIdx = new int[vehicles.size()];
        Map<Object, Integer> profileKeyToIdx = new HashMap<>();
        for (int i = 0; i < vehicles.size(); i++) {
            Vehicle v = vehicles.get(i);
            Object key = transportProfileKey(tc, v);
            Integer idx = profileKeyToIdx.get(key);
            if (idx == null) {
                idx = profileReps.size();
                profileReps.add(v);
                profileKeyToIdx.put(key, idx);
            }
            vehProfileIdx[i] = idx;
        }

        int nProfiles = profileReps.size();
        long totalCellsLong = (long) nProfiles * (long) nLocs * (long) nLocs;
        if (totalCellsLong > 64_000_000L) {
            return new CompileResult(
                    EligibilityResult.ineligible("flat transport tables would exceed 64M cells (" + totalCellsLong + ")"),
                    null);
        }

        boolean distanceOnlyCost = tc.getClass() == EuclideanCosts.class || tc.getClass() == CrowFlyCosts.class;

        // Verify transport costs are time-independent and linear in (distance, time)
        for (int pIdx = 0; pIdx < nProfiles; pIdx++) {
            Vehicle rep = profileReps.get(pIdx);
            EligibilityResult tcCheck = checkTransportTimeIndependence(tc, rep, locations);
            if (!tcCheck.eligible()) {
                return new CompileResult(tcCheck, null);
            }
        }

        if (checkOnly) {
            // Also sample linear cost check in checkOnly mode
            for (int vIdx = 0; vIdx < vehicles.size(); vIdx++) {
                EligibilityResult linCheck = checkLinearTransportSample(tc, vehicles.get(vIdx), locations, distanceOnlyCost);
                if (!linCheck.eligible()) {
                    return new CompileResult(linCheck, null);
                }
            }
            return new CompileResult(EligibilityResult.ok(), null);
        }

        int nVehicles = vehicles.size();
        int nJobs = jobs.size();
        int stride2 = nLocs * nLocs;
        double[] distances = new double[nProfiles * stride2];
        double[] times = new double[nProfiles * stride2];

        for (int pIdx = 0; pIdx < nProfiles; pIdx++) {
            Vehicle rep = profileReps.get(pIdx);
            VehicleTypeImpl.VehicleCostParams cp = rep.getType().getVehicleCostParams();
            double effTimeRate = distanceOnlyCost ? 0.0 : cp.perTransportTimeUnit;
            int base = pIdx * stride2;
            double refTime = clampVal(rep.getEarliestDeparture());
            for (int i = 0; i < nLocs; i++) {
                Location from = locations.get(i);
                int row = base + i * nLocs;
                for (int j = 0; j < nLocs; j++) {
                    if (i == j) continue;
                    Location to = locations.get(j);
                    double d = tc.getDistance(from, to, refTime, rep);
                    double t = tc.getTransportTime(from, to, refTime, null, rep);
                    if (!Double.isFinite(d) || !Double.isFinite(t) || d < 0.0 || t < 0.0) {
                        distances[row + j] = 0.0;
                        times[row + j] = -1.0;
                    } else {
                        double c = tc.getTransportCost(from, to, refTime, null, rep);
                        double expected = d * cp.perDistanceUnit + t * effTimeRate;
                        if (!Double.isFinite(c) || Math.abs(c - expected) > 1e-4 * (1.0 + Math.abs(c))) {
                            return new CompileResult(
                                    EligibilityResult.ineligible("non-linear transport cost: got " + c + ", expected " + expected),
                                    null);
                        }
                        distances[row + j] = d;
                        times[row + j] = t;
                    }
                }
            }
        }

        // Verify linear cost consistency for any non-representative vehicle sharing a profile
        for (int vIdx = 0; vIdx < nVehicles; vIdx++) {
            EligibilityResult linCheck = checkLinearTransportSample(tc, vehicles.get(vIdx), locations, distanceOnlyCost);
            if (!linCheck.eligible()) {
                return new CompileResult(linCheck, null);
            }
        }

        int nDims = 0;
        for (Vehicle v : vehicles) {
            nDims = Math.max(nDims, v.getType().getCapacityDimensions().getNuOfDimensions());
        }
        for (Job j : jobs) {
            nDims = Math.max(nDims, j.getSize().getNuOfDimensions());
        }

        // Vehicles
        String[] vehId = new String[nVehicles];
        int[] vehStart = new int[nVehicles];
        int[] vehEnd = new int[nVehicles];
        boolean[] vehClosed = new boolean[nVehicles];
        double[] vehEarliest = new double[nVehicles];
        double[] vehLatest = new double[nVehicles];
        double[] vehMaxDist = new double[nVehicles];
        double[] vehMaxDur = new double[nVehicles];
        int[] vehMaxJobs = new int[nVehicles];
        double[] vehFixed = new double[nVehicles];
        double[] vehDistRate = new double[nVehicles];
        double[] vehTimeRate = new double[nVehicles];
        double[] vehWaitRate = new double[nVehicles];
        double[] vehServiceRate = new double[nVehicles];
        double[] vehSpeed = new double[nVehicles];
        int[] vehTable = new int[nVehicles];
        long[] vehCap = new long[nVehicles * nDims];
        FlatVrpModel.Rest[] vehRest = null;
        List<Set<String>> vehSkills = new ArrayList<>(nVehicles);

        boolean simple = true;
        for (int i = 0; i < nVehicles; i++) {
            Vehicle v = vehicles.get(i);
            vehId[i] = v.getId();
            vehStart[i] = locIndex.get(v.getStartLocation());
            vehEnd[i] = v.getEndLocation() != null ? locIndex.get(v.getEndLocation()) : vehStart[i];
            vehClosed[i] = v.isReturnToDepot();
            vehEarliest[i] = clampVal(v.getEarliestDeparture());
            vehLatest[i] = clampVal(v.getLatestArrival());
            vehMaxDist[i] = FlatVrpModel.UNLIMITED;
            vehMaxDur[i] = FlatVrpModel.UNLIMITED;
            vehMaxJobs[i] = Integer.MAX_VALUE;
            VehicleTypeImpl.VehicleCostParams cp = v.getType().getVehicleCostParams();
            vehFixed[i] = cp.fix;
            vehDistRate[i] = cp.perDistanceUnit;
            vehTimeRate[i] = distanceOnlyCost ? 0.0 : cp.perTransportTimeUnit;
            vehWaitRate[i] = cp.perWaitingTimeUnit;
            vehServiceRate[i] = cp.perServiceTimeUnit;
            vehSpeed[i] = v.getType().getMaxVelocity();
            vehTable[i] = vehProfileIdx[i] * stride2;
            for (int d = 0; d < nDims; d++) {
                vehCap[i * nDims + d] = v.getType().getCapacityDimensions().get(d);
            }
            Break br = v.getBreak();
            if (br != null) {
                if (vehRest == null) vehRest = new FlatVrpModel.Rest[nVehicles];
                int brLoc = (br.hasVariableLocation() || br.getLocation() == null)
                        ? -1
                        : locIndex.get(br.getLocation());
                TimeWindow tw = br.getTimeWindow();
                vehRest[i] = new FlatVrpModel.Rest(
                        br.getId(), brLoc, clampVal(tw.getStart()), clampVal(tw.getEnd()), br.getServiceDuration());
                simple = false;
            }
            Set<String> skills = new HashSet<>();
            for (String s : v.getSkills().values()) {
                String norm = normalizeSkill(s);
                if (!norm.isEmpty()) skills.add(norm);
            }
            vehSkills.add(skills);
        }

        // Count visits
        int nVisits = 0;
        for (Job j : jobs) {
            nVisits += (j instanceof Shipment) ? 2 : 1;
        }

        String[] jobId = new String[nJobs];
        int[] jobFirst = new int[nJobs];
        boolean[] jobPaired = new boolean[nJobs];
        boolean[] jobLocked = new boolean[nJobs];
        int[] jobPriority = new int[nJobs];
        double[] jobMaxRide = new double[nJobs];
        long[] jobDemand = new long[nJobs * nDims];
        boolean[] jobHasSkillFilter = new boolean[nJobs];
        boolean[] jobAllowed = null;
        Map<String, Integer> jobById = new HashMap<>(nJobs * 2 + 1);

        int[] visitJob = new int[nVisits];
        int[] visitLoc = new int[nVisits];
        int[] visitKind = new int[nVisits];
        double[] visitDuration = new double[nVisits];
        int[] visitTwOffset = new int[nVisits];
        int[] visitTwCount = new int[nVisits];
        double[] twStartBuf = new double[Math.max(16, nVisits * 2)];
        double[] twEndBuf = new double[Math.max(16, nVisits * 2)];
        int twTotal = 0;

        int vCursor = 0;
        for (int jIdx = 0; jIdx < nJobs; jIdx++) {
            Job j = jobs.get(jIdx);
            jobId[jIdx] = j.getId();
            jobById.put(j.getId(), jIdx);
            jobFirst[jIdx] = vCursor;
            jobPaired[jIdx] = j instanceof Shipment;
            jobPriority[jIdx] = Math.max(1, Math.min(10, j.getPriority()));
            double maxInVeh = j.getMaxTimeInVehicle();
            if (Double.isFinite(maxInVeh) && maxInVeh >= 0.0 && maxInVeh < FlatVrpModel.UNLIMITED) {
                jobMaxRide[jIdx] = maxInVeh;
                simple = false;
            } else {
                jobMaxRide[jIdx] = FlatVrpModel.UNLIMITED;
            }
            for (int d = 0; d < nDims; d++) {
                jobDemand[jIdx * nDims + d] = j.getSize().get(d);
            }

            Collection<String> reqSkills = j.getRequiredSkills().values();
            if (!reqSkills.isEmpty()) {
                boolean anyDisallowed = false;
                boolean[] row = new boolean[nVehicles];
                for (int vi = 0; vi < nVehicles; vi++) {
                    boolean ok = true;
                    Set<String> vs = vehSkills.get(vi);
                    for (String rs : reqSkills) {
                        String norm = normalizeSkill(rs);
                        if (!norm.isEmpty() && !vs.contains(norm)) {
                            ok = false;
                            break;
                        }
                    }
                    row[vi] = ok;
                    if (!ok) anyDisallowed = true;
                }
                if (anyDisallowed) {
                    if (jobAllowed == null) {
                        jobAllowed = new boolean[nJobs * nVehicles];
                        Arrays.fill(jobAllowed, true);
                    }
                    jobHasSkillFilter[jIdx] = true;
                    System.arraycopy(row, 0, jobAllowed, jIdx * nVehicles, nVehicles);
                }
            }

            if (j instanceof Shipment s) {
                simple = false;
                int needed = s.getPickupTimeWindows().size() + s.getDeliveryTimeWindows().size();
                if (twTotal + needed > twStartBuf.length) {
                    twStartBuf = Arrays.copyOf(twStartBuf, Math.max(twTotal + needed + 16, twStartBuf.length * 2));
                    twEndBuf = Arrays.copyOf(twEndBuf, twStartBuf.length);
                }
                twTotal = fillVisit(
                        vCursor++, jIdx, FlatVrpModel.KIND_PICKUP_SHIPMENT, locIndex.get(s.getPickupLocation()),
                        s.getPickupServiceTime(), s.getPickupTimeWindows(),
                        visitJob, visitLoc, visitKind, visitDuration, visitTwOffset, visitTwCount,
                        twStartBuf, twEndBuf, twTotal, nVehicles, jobHasSkillFilter, jobAllowed,
                        vehEarliest, vehLatest, vehMaxDur);
                twTotal = fillVisit(
                        vCursor++, jIdx, FlatVrpModel.KIND_DELIVER_SHIPMENT, locIndex.get(s.getDeliveryLocation()),
                        s.getDeliveryServiceTime(), s.getDeliveryTimeWindows(),
                        visitJob, visitLoc, visitKind, visitDuration, visitTwOffset, visitTwCount,
                        twStartBuf, twEndBuf, twTotal, nVehicles, jobHasSkillFilter, jobAllowed,
                        vehEarliest, vehLatest, vehMaxDur);
            } else if (j instanceof Service s) {
                int kind;
                if (s instanceof EnRouteDelivery) {
                    kind = FlatVrpModel.KIND_EN_ROUTE_DELIVERY;
                    simple = false;
                } else if (s instanceof EnRoutePickup) {
                    kind = FlatVrpModel.KIND_EN_ROUTE_PICKUP;
                    simple = false;
                } else if (s instanceof Delivery) {
                    kind = FlatVrpModel.KIND_DELIVERY;
                    simple = false;
                } else if (s instanceof Pickup) {
                    kind = FlatVrpModel.KIND_PICKUP;
                } else {
                    kind = FlatVrpModel.KIND_SERVICE;
                }
                int loc = s.getLocation() != null ? locIndex.get(s.getLocation()) : -1;
                if (loc < 0) simple = false;
                int twNeeded = s.getTimeWindows().size();
                if (twTotal + twNeeded > twStartBuf.length) {
                    twStartBuf = Arrays.copyOf(twStartBuf, Math.max(twTotal + twNeeded + 16, twStartBuf.length * 2));
                    twEndBuf = Arrays.copyOf(twEndBuf, twStartBuf.length);
                }
                twTotal = fillVisit(
                        vCursor, jIdx, kind, loc, s.getServiceDuration(), s.getTimeWindows(),
                        visitJob, visitLoc, visitKind, visitDuration, visitTwOffset, visitTwCount,
                        twStartBuf, twEndBuf, twTotal, nVehicles, jobHasSkillFilter, jobAllowed,
                        vehEarliest, vehLatest, vehMaxDur);
                if (visitTwCount[vCursor] > 0) simple = false;
                vCursor++;
            }
        }

        // Initial routes
        Collection<VehicleRoute> initVrs = vrp.getInitialVehicleRoutes();
        FlatVrpModel.Route[] initialRoutes = new FlatVrpModel.Route[initVrs.size()];
        int irIdx = 0;
        for (VehicleRoute ir : initVrs) {
            int vi = vehById.get(ir.getVehicle().getId());
            List<TourActivity> acts = ir.getActivities();
            FlatVrpModel.Route r = new FlatVrpModel.Route(vi, acts.size());
            Set<Integer> seenPickup = new HashSet<>();
            for (TourActivity act : acts) {
                if (act instanceof TourActivity.JobActivity ja) {
                    Job j = ja.getJob();
                    if (j instanceof Break) continue;
                    int ji = jobById.get(j.getId());
                    jobLocked[ji] = true;
                    if (jobPaired[ji] && !seenPickup.add(ji)) {
                        r.push(jobFirst[ji] + 1);
                    } else {
                        r.push(jobFirst[ji]);
                    }
                }
            }
            initialRoutes[irIdx++] = r;
        }

        String[] locId = new String[nLocs];
        double[] locLat = new double[nLocs];
        double[] locLon = new double[nLocs];
        for (int i = 0; i < nLocs; i++) {
            Location l = locations.get(i);
            locId[i] = l.getId();
            if (l.getCoordinate() != null) {
                locLat[i] = l.getCoordinate().getY();
                locLon[i] = l.getCoordinate().getX();
            }
        }

        boolean isMatrix = !(tc.getClass() == EuclideanCosts.class || tc.getClass() == CrowFlyCosts.class);
        boolean infinite = vrp.getFleetSize() == VehicleRoutingProblem.FleetSize.INFINITE;

        FlatVrpModel model = new FlatVrpModel(
                nLocs, nJobs, nVisits, nVehicles, nDims,
                infinite, simple, isMatrix,
                distances, times, locId, locLat, locLon,
                visitJob, visitLoc, visitKind, visitDuration,
                visitTwOffset, visitTwCount,
                Arrays.copyOf(twStartBuf, twTotal),
                Arrays.copyOf(twEndBuf, twTotal),
                jobId, jobFirst, jobPaired, jobLocked, jobPriority, jobMaxRide, jobDemand,
                jobHasSkillFilter, jobAllowed,
                vehId, vehStart, vehEnd, vehClosed, vehEarliest, vehLatest, vehMaxDist, vehMaxDur,
                vehMaxJobs, vehFixed, vehDistRate, vehTimeRate, vehWaitRate, vehServiceRate,
                vehSpeed, vehTable, vehCap, vehRest, initialRoutes, options);

        return new CompileResult(EligibilityResult.ok(), new CompiledProblem(model, vehicles, jobs, locations));
    }

    /**
     * Materializes a {@link FlatVrpModel.Solution} into a canonical jsprit {@link VehicleRoutingProblemSolution}
     * with populated activity timestamps and selected time windows.
     */
    public static VehicleRoutingProblemSolution materialize(
            VehicleRoutingProblem vrp,
            CompiledProblem compiled,
            FlatVrpModel.Solution sol) {
        FlatVrpModel model = compiled.model;
        List<Vehicle> vehicles = compiled.vehicles;
        List<Job> jobs = compiled.jobs;
        List<Location> locations = compiled.locations;

        if (vehicles.isEmpty()) {
            return new VehicleRoutingProblemSolution(new ArrayList<>(), new ArrayList<>(jobs), sol.cost);
        }

        FlatVrpSchedule.Workspace w = new FlatVrpSchedule.Workspace(model);
        FlatVrpModel.Score score = new FlatVrpModel.Score();

        FlatVrpModel.Route[] sortedRoutes = Arrays.copyOf(sol.routes, sol.routeCount);
        Arrays.sort(sortedRoutes, Comparator.comparingInt(r -> r.vehicle));

        List<VehicleRoute> jspritRoutes = new ArrayList<>(sol.routeCount);
        for (FlatVrpModel.Route r : sortedRoutes) {
            if (r.len == 0) continue;
            FlatVrpSchedule.evaluate(model, r.vehicle, r.stops, r.len, w, true, score);
            Vehicle vehicle = vehicles.get(r.vehicle);
            VehicleRoute.Builder rb = VehicleRoute.Builder.newInstance(vehicle)
                    .setJobActivityFactory(vrp.getJobActivityFactory())
                    .setDepartureTime(vehicle.getEarliestDeparture());

            for (int a = 0; a < w.activityCount; a++) {
                FlatVrpSchedule.Activity act = w.activities[a];
                if (act.isBreak) {
                    Break br = vehicle.getBreak();
                    rb.addBreak(br, br.getTimeWindow(), locations.get(act.loc));
                } else {
                    Job job = jobs.get(act.job);
                    int kind = model.visitKind[act.visit];
                    if (kind == FlatVrpModel.KIND_PICKUP_SHIPMENT) {
                        Shipment sh = (Shipment) job;
                        rb.addPickup(sh, selectTimeWindow(sh.getPickupTimeWindows(), act.start));
                    } else if (kind == FlatVrpModel.KIND_DELIVER_SHIPMENT) {
                        Shipment sh = (Shipment) job;
                        rb.addDelivery(sh, selectTimeWindow(sh.getDeliveryTimeWindows(), act.start));
                    } else if (kind == FlatVrpModel.KIND_PICKUP) {
                        Pickup p = (Pickup) job;
                        rb.addPickup(p, selectTimeWindow(p.getTimeWindows(), act.start));
                    } else if (kind == FlatVrpModel.KIND_DELIVERY) {
                        Delivery d = (Delivery) job;
                        rb.addDelivery(d, selectTimeWindow(d.getTimeWindows(), act.start));
                    } else {
                        Service s = (Service) job;
                        rb.addService(s, selectTimeWindow(s.getTimeWindows(), act.start));
                    }
                }
            }
            VehicleRoute vr = rb.build();
            vr.getStart().setEndTime(vehicle.getEarliestDeparture());
            List<TourActivity> tourActs = vr.getActivities();
            for (int a = 0; a < w.activityCount && a < tourActs.size(); a++) {
                FlatVrpSchedule.Activity act = w.activities[a];
                TourActivity ta = tourActs.get(a);
                ta.setArrTime(act.arrival);
                ta.setEndTime(act.end);
            }
            if (!vehicle.isReturnToDepot() && !tourActs.isEmpty()) {
                vr.getEnd().setLocation(tourActs.get(tourActs.size() - 1).getLocation());
            }
            vr.getEnd().setArrTime(score.end);
            jspritRoutes.add(vr);
        }

        List<Job> unassigned = new ArrayList<>(sol.unassignedCount);
        for (int i = 0; i < sol.unassignedCount; i++) {
            unassigned.add(jobs.get(sol.unassigned[i]));
        }
        return new VehicleRoutingProblemSolution(jspritRoutes, unassigned, sol.cost);
    }

    private static TimeWindow selectTimeWindow(Collection<TimeWindow> windows, double opStart) {
        TimeWindow first = null;
        for (TimeWindow tw : windows) {
            if (first == null) first = tw;
            if (opStart >= tw.getStart() - 1e-6 && opStart <= tw.getEnd() + 1e-6) {
                return tw;
            }
        }
        return first != null ? first : TimeWindow.newInstance(0.0, Double.MAX_VALUE);
    }

    private static EligibilityResult checkSupportedJob(Job job) {
        Class<?> cls = job.getClass();
        if (cls == Service.class || cls == Pickup.class || cls == Delivery.class
                || cls == EnRoutePickup.class || cls == EnRouteDelivery.class
                || cls == Shipment.class) {
            return EligibilityResult.ok();
        }
        return EligibilityResult.ineligible("unsupported job class: " + cls.getName());
    }

    private static boolean isVerifiedStaticTransportCosts(VehicleRoutingTransportCosts tc) {
        Class<?> cls = tc.getClass();
        return cls == EuclideanCosts.class
                || cls == CrowFlyCosts.class
                || cls == VehicleRoutingTransportCostsMatrix.class
                || cls == FastVehicleRoutingTransportCostsMatrix.class
                || tc instanceof StaticTransportCosts;
    }

    private static Object transportProfileKey(VehicleRoutingTransportCosts tc, Vehicle v) {
        Class<?> cls = tc.getClass();
        if (cls == EuclideanCosts.class || cls == CrowFlyCosts.class) {
            return Double.valueOf(v.getType().getMaxVelocity());
        }
        if (cls == VehicleRoutingTransportCostsMatrix.class || cls == FastVehicleRoutingTransportCostsMatrix.class) {
            return "BUILTIN_MATRIX";
        }
        if (tc instanceof VehicleDependent vd) {
            return Arrays.asList(vd.vehicleKey(v), v.getType().getProfile(), v.getType().getMaxVelocity());
        }
        if (tc instanceof StaticTransportCosts stc && !stc.isVehicleInstanceDependent()) {
            return Arrays.asList(v.getType().getTypeId(), v.getType().getProfile(), v.getType().getMaxVelocity());
        }
        // Unkeyed custom transport (e.g. via trustStaticTransportCosts(true)) or vehicle-instance-dependent:
        // never merge distinct vehicles into a shared profile table.
        return "VEH:" + v.getId();
    }

    /**
     * Generates up to 48 (from, to) index pairs covering the first 8 consecutive forward/reverse legs,
     * strided legs across the full range, and cross-span legs so localized tolls, asymmetric vehicle
     * restrictions, or time-dependent edges are caught early.
     */
    private static int[][] sampleLocationPairs(int n) {
        if (n < 2) return new int[0][0];
        List<int[]> pairs = new ArrayList<>(48);
        Set<Long> seen = new HashSet<>(64);
        int firstConsec = Math.min(8, n - 1);
        for (int i = 0; i < firstConsec; i++) {
            addSamplePair(pairs, seen, i, i + 1);
            addSamplePair(pairs, seen, i + 1, i);
        }
        if (n - 1 > firstConsec) {
            int stride = Math.max(1, (n - 1) / 8);
            for (int i = firstConsec; i < n - 1 && pairs.size() < 32; i += stride) {
                addSamplePair(pairs, seen, i, i + 1);
                addSamplePair(pairs, seen, i + 1, i);
            }
        }
        // Cross-span pairs (first <-> last, quarters, opposite ends)
        int[][] cross = {
                {0, n - 1}, {n - 1, 0},
                {0, n / 2}, {n / 2, 0},
                {n / 2, n - 1}, {n - 1, n / 2},
                {n / 4, (3 * n) / 4}, {(3 * n) / 4, n / 4},
                {1, n - 1}, {n - 1, 1}
        };
        for (int[] c : cross) {
            if (c[0] != c[1] && c[0] >= 0 && c[1] >= 0 && c[0] < n && c[1] < n && pairs.size() < 48) {
                addSamplePair(pairs, seen, c[0], c[1]);
            }
        }
        return pairs.toArray(new int[0][]);
    }

    private static void addSamplePair(List<int[]> pairs, Set<Long> seen, int from, int to) {
        long key = (((long) from) << 32) | (to & 0xffffffffL);
        if (seen.add(key)) {
            pairs.add(new int[]{from, to});
        }
    }

    private static EligibilityResult checkTransportTimeIndependence(
            VehicleRoutingTransportCosts tc, Vehicle rep, List<Location> locs) {
        Class<?> cls = tc.getClass();
        if (cls == EuclideanCosts.class
                || cls == CrowFlyCosts.class
                || cls == VehicleRoutingTransportCostsMatrix.class
                || cls == FastVehicleRoutingTransportCostsMatrix.class) {
            return EligibilityResult.ok();
        }
        int n = locs.size();
        if (n < 2) return EligibilityResult.ok();
        double t0 = clampVal(rep.getEarliestDeparture());
        double t1 = t0 + 3600.0;
        double t2 = rep.getLatestArrival() < FlatVrpModel.UNLIMITED && rep.getLatestArrival() > t0
                ? 0.5 * (t0 + rep.getLatestArrival())
                : t0 + 14400.0;
        int[][] pairs = sampleLocationPairs(n);
        for (int[] pair : pairs) {
            Location a = locs.get(pair[0]);
            Location b = locs.get(pair[1]);
            double d0 = tc.getDistance(a, b, t0, rep);
            double tm0 = tc.getTransportTime(a, b, t0, null, rep);
            double c0 = tc.getTransportCost(a, b, t0, null, rep);
            for (double tx : new double[]{t1, t2}) {
                double dx = tc.getDistance(a, b, tx, rep);
                double tmx = tc.getTransportTime(a, b, tx, null, rep);
                double cx = tc.getTransportCost(a, b, tx, null, rep);
                if (Math.abs(d0 - dx) > 1e-5 * (1.0 + Math.abs(d0))
                        || Math.abs(tm0 - tmx) > 1e-5 * (1.0 + Math.abs(tm0))
                        || Math.abs(c0 - cx) > 1e-5 * (1.0 + Math.abs(c0))) {
                    return EligibilityResult.ineligible("time-dependent transport costs");
                }
            }
        }
        return EligibilityResult.ok();
    }

    private static EligibilityResult checkLinearTransportSample(
            VehicleRoutingTransportCosts tc, Vehicle v, List<Location> locs, boolean distanceOnlyCost) {
        int n = locs.size();
        if (n < 2) return EligibilityResult.ok();
        VehicleTypeImpl.VehicleCostParams cp = v.getType().getVehicleCostParams();
        double effTimeRate = distanceOnlyCost ? 0.0 : cp.perTransportTimeUnit;
        double t0 = clampVal(v.getEarliestDeparture());
        int[][] pairs = sampleLocationPairs(n);
        for (int[] pair : pairs) {
            Location a = locs.get(pair[0]);
            Location b = locs.get(pair[1]);
            double d = tc.getDistance(a, b, t0, v);
            double t = tc.getTransportTime(a, b, t0, null, v);
            if (!Double.isFinite(d) || !Double.isFinite(t) || d < 0.0 || t < 0.0) continue;
            double c = tc.getTransportCost(a, b, t0, null, v);
            double expected = d * cp.perDistanceUnit + t * effTimeRate;
            if (!Double.isFinite(c) || Math.abs(c - expected) > 1e-4 * (1.0 + Math.abs(c))) {
                return EligibilityResult.ineligible("non-linear transport cost for vehicle " + v.getId());
            }
        }
        return EligibilityResult.ok();
    }

    private static int internLoc(LinkedHashMap<Location, Integer> locIndex, List<Location> locations, Location loc) {
        Integer existing = locIndex.get(loc);
        if (existing != null) return existing;
        int idx = locations.size();
        locIndex.put(loc, idx);
        locations.add(loc);
        return idx;
    }

    private static double clampVal(double v) {
        if (Double.isNaN(v) || v < 0.0) return 0.0;
        return Math.min(v, FlatVrpModel.UNLIMITED);
    }

    private static String normalizeSkill(String s) {
        if (s == null) return "";
        return s.trim().toLowerCase(Locale.ROOT);
    }

    private static int fillVisit(
            int vIdx, int jIdx, int kind, int loc, double duration, Collection<TimeWindow> windows,
            int[] visitJob, int[] visitLoc, int[] visitKind, double[] visitDuration,
            int[] visitTwOffset, int[] visitTwCount, double[] twStartBuf, double[] twEndBuf, int twTotal,
            int nVehicles, boolean[] jobHasSkillFilter, boolean[] jobAllowed,
            double[] vehEarliest, double[] vehLatest, double[] vehMaxDur) {
        visitJob[vIdx] = jIdx;
        visitLoc[vIdx] = loc;
        visitKind[vIdx] = kind;
        visitDuration[vIdx] = duration;
        visitTwOffset[vIdx] = twTotal;

        if (windows == null || windows.isEmpty()) {
            visitTwCount[vIdx] = 0;
            return twTotal;
        }
        List<TimeWindow> sorted = new ArrayList<>(windows);
        if (sorted.size() > 1) {
            sorted.sort(Comparator.comparingDouble(TimeWindow::getStart));
        }
        if (sorted.size() == 1) {
            double s = clampVal(sorted.get(0).getStart());
            double e = clampVal(sorted.get(0).getEnd());
            boolean anyAllowed = false;
            boolean redundant = true;
            boolean filtered = jobHasSkillFilter[jIdx];
            int base = jIdx * nVehicles;
            for (int vi = 0; vi < nVehicles; vi++) {
                if (filtered && !jobAllowed[base + vi]) continue;
                anyAllowed = true;
                double limit = Math.min(vehLatest[vi], vehEarliest[vi] + vehMaxDur[vi]);
                if (s > vehEarliest[vi] || e < limit) {
                    redundant = false;
                    break;
                }
            }
            if (anyAllowed && redundant) {
                visitTwCount[vIdx] = 0;
                return twTotal;
            }
        }
        int count = sorted.size();
        for (int k = 0; k < count; k++) {
            twStartBuf[twTotal + k] = clampVal(sorted.get(k).getStart());
            twEndBuf[twTotal + k] = clampVal(sorted.get(k).getEnd());
        }
        visitTwCount[vIdx] = count;
        return twTotal + count;
    }
}
