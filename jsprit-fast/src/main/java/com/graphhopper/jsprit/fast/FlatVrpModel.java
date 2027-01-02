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

import java.util.Arrays;
import java.util.HashMap;

/**
 * Immutable, flat primitive-array representation of a VRP instance.
 * Data-oriented layout so the inner search, ruin, and
 * insertion loops avoid HashMaps, boxed primitives, and object-graph chasing.
 */
public final class FlatVrpModel {

    public static final double UNLIMITED = 1.0e100;

    public static final int KIND_SERVICE = 0;
    public static final int KIND_PICKUP = 1;
    public static final int KIND_DELIVERY = 2;
    public static final int KIND_PICKUP_SHIPMENT = 3;
    public static final int KIND_DELIVER_SHIPMENT = 4;
    public static final int KIND_EN_ROUTE_PICKUP = 5;
    public static final int KIND_EN_ROUTE_DELIVERY = 6;

    public static final int VIOL_NONE = 0;
    public static final int VIOL_SKILLS = 1;
    public static final int VIOL_JOBS = 2;
    public static final int VIOL_CAPACITY = 3;
    public static final int VIOL_BACKHAUL = 4;
    public static final int VIOL_PRECEDENCE = 5;
    public static final int VIOL_TRAVEL = 6;
    public static final int VIOL_WINDOW = 7;
    public static final int VIOL_RIDE = 8;
    public static final int VIOL_DISTANCE = 9;
    public static final int VIOL_SHIFT = 10;
    public static final int VIOL_DURATION = 11;

    public static final int REGRET_SUM = 0;
    public static final int REGRET_AVG = 1;
    public static final int REGRET_MAX = 2;

    public static final class Rest {
        public final String id;
        public final int loc; // -1 if no fixed location
        public final double winStart;
        public final double winEnd;
        public final double duration;

        public Rest(String id, int loc, double winStart, double winEnd, double duration) {
            this.id = id;
            this.loc = loc;
            this.winStart = winStart;
            this.winEnd = winEnd;
            this.duration = duration;
        }
    }

    public static final class Options {
        public long seed = 42L;
        public int iterations = 2000;
        public double noiseProbability = 0.2;
        public double noiseLevel = 0.15;
        public double threshold = 0.03;
        public double alpha = 0.15;
        public int regretK = 2;
        public int regretKStrategy = REGRET_SUM;
        public boolean vehicleSwitch = true;
        public boolean backhauls = false;
        public boolean pickupsFirst = false;
        public int threads = 1;
    }

    public static final class Score {
        public boolean ok;
        public double cost;
        public double end;
        public double distance;
        public double penalty;
        public double driving;
        public double waiting;
        public double service;
        public double rest;
        public int jobs;
        public int violation;

        public void reset() {
            ok = false;
            cost = 0.0;
            end = 0.0;
            distance = 0.0;
            penalty = 0.0;
            driving = 0.0;
            waiting = 0.0;
            service = 0.0;
            rest = 0.0;
            jobs = 0;
            violation = VIOL_NONE;
        }

        public void copyFrom(Score s) {
            ok = s.ok;
            cost = s.cost;
            end = s.end;
            distance = s.distance;
            penalty = s.penalty;
            driving = s.driving;
            waiting = s.waiting;
            service = s.service;
            rest = s.rest;
            jobs = s.jobs;
            violation = s.violation;
        }

        public Score copy() {
            Score s = new Score();
            s.copyFrom(this);
            return s;
        }
    }

    public static final class Route {
        public int vehicle;
        public int[] stops;
        public int len;
        public final Score score = new Score();

        public Route(int vehicle, int initialCapacity) {
            this.vehicle = vehicle;
            this.stops = new int[Math.max(4, initialCapacity)];
            this.len = 0;
        }

        public void clear(int vehicle) {
            this.vehicle = vehicle;
            this.len = 0;
            this.score.reset();
        }

        public void ensureCapacity(int cap) {
            if (stops.length < cap) {
                stops = Arrays.copyOf(stops, Math.max(cap, stops.length * 2));
            }
        }

        public void push(int visit) {
            if (len == stops.length) {
                stops = Arrays.copyOf(stops, stops.length * 2);
            }
            stops[len++] = visit;
        }

        public Route copy() {
            Route r = new Route(vehicle, len);
            System.arraycopy(stops, 0, r.stops, 0, len);
            r.len = len;
            r.score.copyFrom(score);
            return r;
        }
    }

    public static final class Solution {
        public Route[] routes;
        public int routeCount;
        public int[] unassigned;
        public int unassignedCount;
        public double cost;
        public int iterations;

        public Solution(int routeCap, int jobCap) {
            this.routes = new Route[Math.max(4, routeCap)];
            this.unassigned = new int[Math.max(4, jobCap)];
        }

        public Solution copy() {
            Solution s = new Solution(routeCount, unassignedCount);
            s.routeCount = routeCount;
            for (int i = 0; i < routeCount; i++) {
                s.routes[i] = routes[i].copy();
            }
            s.unassignedCount = unassignedCount;
            System.arraycopy(unassigned, 0, s.unassigned, 0, unassignedCount);
            s.cost = cost;
            s.iterations = iterations;
            return s;
        }
    }

    public final int nLocs;
    public final int nJobs;
    public final int nVisits;
    public final int nVehicles;
    public final int nDims;

    public final boolean infinite;
    public final boolean simple;
    public final boolean isMatrix;
    public final boolean hasSkills;
    public final boolean hasRest;

    // Flat row-major travel tables. A negative time marks an unreachable edge.
    public final double[] distances;
    public final double[] times;
    public final double[] locLat;
    public final double[] locLon;
    public final String[] locId;

    // Visits (paired jobs occupy [jobFirst[j], jobFirst[j] + 1])
    public final int[] visitJob;
    public final int[] visitLoc; // -1 if locationless
    public final int[] visitKind;
    public final double[] visitDuration;
    public final int[] visitTwOffset;
    public final int[] visitTwCount;
    public final double[] twStart;
    public final double[] twEnd;

    // Jobs
    public final String[] jobId;
    public final int[] jobFirst;
    public final boolean[] jobPaired;
    public final boolean[] jobLocked;
    public final int[] jobPriority;
    public final double[] jobMaxRide;
    public final long[] jobDemand; // nJobs * nDims
    public final boolean[] jobHasSkillFilter; // nJobs
    public final boolean[] jobAllowed; // nJobs * nVehicles (null if !hasSkills)

    // Vehicles
    public final String[] vehId;
    public final int[] vehStart;
    public final int[] vehEnd;
    public final boolean[] vehClosed;
    public final double[] vehEarliest;
    public final double[] vehLatest;
    public final double[] vehMaxDist;
    public final double[] vehMaxDur;
    public final int[] vehMaxJobs;
    public final double[] vehFixed;
    public final double[] vehDistRate;
    public final double[] vehTimeRate;
    public final double[] vehWaitRate;
    public final double[] vehServiceRate;
    public final double[] vehSpeed;
    public final int[] vehTable; // profile offset into distances/times
    public final long[] vehCap; // nVehicles * nDims
    public final Rest[] vehRest; // null if !hasRest
    public final int[] vehGroup;

    public final Route[] initialRoutes;
    public final double maxCost;
    public final Options options;

    public FlatVrpModel(
            int nLocs, int nJobs, int nVisits, int nVehicles, int nDims,
            boolean infinite, boolean simple, boolean isMatrix,
            double[] distances, double[] times,
            String[] locId, double[] locLat, double[] locLon,
            int[] visitJob, int[] visitLoc, int[] visitKind, double[] visitDuration,
            int[] visitTwOffset, int[] visitTwCount, double[] twStart, double[] twEnd,
            String[] jobId, int[] jobFirst, boolean[] jobPaired, boolean[] jobLocked,
            int[] jobPriority, double[] jobMaxRide, long[] jobDemand,
            boolean[] jobHasSkillFilter, boolean[] jobAllowed,
            String[] vehId, int[] vehStart, int[] vehEnd, boolean[] vehClosed,
            double[] vehEarliest, double[] vehLatest, double[] vehMaxDist, double[] vehMaxDur,
            int[] vehMaxJobs, double[] vehFixed, double[] vehDistRate, double[] vehTimeRate,
            double[] vehWaitRate, double[] vehServiceRate, double[] vehSpeed, int[] vehTable,
            long[] vehCap, Rest[] vehRest, Route[] initialRoutes, Options options) {
        this.nLocs = nLocs;
        this.nJobs = nJobs;
        this.nVisits = nVisits;
        this.nVehicles = nVehicles;
        this.nDims = nDims;
        this.infinite = infinite;
        this.simple = simple;
        this.isMatrix = isMatrix;
        this.distances = distances;
        this.times = times;
        this.locId = locId;
        this.locLat = locLat;
        this.locLon = locLon;
        this.visitJob = visitJob;
        this.visitLoc = visitLoc;
        this.visitKind = visitKind;
        this.visitDuration = visitDuration;
        this.visitTwOffset = visitTwOffset;
        this.visitTwCount = visitTwCount;
        this.twStart = twStart;
        this.twEnd = twEnd;
        this.jobId = jobId;
        this.jobFirst = jobFirst;
        this.jobPaired = jobPaired;
        this.jobLocked = jobLocked;
        this.jobPriority = jobPriority;
        this.jobMaxRide = jobMaxRide;
        this.jobDemand = jobDemand;
        this.jobHasSkillFilter = jobHasSkillFilter;
        this.jobAllowed = jobAllowed;
        this.vehId = vehId;
        this.vehStart = vehStart;
        this.vehEnd = vehEnd;
        this.vehClosed = vehClosed;
        this.vehEarliest = vehEarliest;
        this.vehLatest = vehLatest;
        this.vehMaxDist = vehMaxDist;
        this.vehMaxDur = vehMaxDur;
        this.vehMaxJobs = vehMaxJobs;
        this.vehFixed = vehFixed;
        this.vehDistRate = vehDistRate;
        this.vehTimeRate = vehTimeRate;
        this.vehWaitRate = vehWaitRate;
        this.vehServiceRate = vehServiceRate;
        this.vehSpeed = vehSpeed;
        this.vehTable = vehTable;
        this.vehCap = vehCap;
        this.vehRest = vehRest;
        this.initialRoutes = initialRoutes != null ? initialRoutes : new Route[0];
        this.options = options != null ? options : new Options();

        boolean skills = false;
        if (jobAllowed != null && jobHasSkillFilter != null) {
            for (int j = 0; j < nJobs; j++) {
                if (jobHasSkillFilter[j]) {
                    skills = true;
                    break;
                }
            }
        }
        this.hasSkills = skills;

        boolean rest = false;
        if (vehRest != null) {
            for (int v = 0; v < nVehicles; v++) {
                if (vehRest[v] != null) {
                    rest = true;
                    break;
                }
            }
        }
        this.hasRest = rest;

        this.vehGroup = computeVehicleGroups();
        this.maxCost = computeMaxJobDistance();
    }

    public boolean isJobAllowed(int job, int vehicle) {
        return !hasSkills || !jobHasSkillFilter[job] || jobAllowed[job * nVehicles + vehicle];
    }

    public double legDistance(int v, int from, int to) {
        if (from == to || from < 0 || to < 0) return 0.0;
        return distances[vehTable[v] + from * nLocs + to];
    }

    public double legTime(int v, int from, int to) {
        if (from == to || from < 0 || to < 0) return 0.0;
        return times[vehTable[v] + from * nLocs + to];
    }

    public double legCost(int v, int from, int to) {
        if (from == to || from < 0 || to < 0) return 0.0;
        int cell = vehTable[v] + from * nLocs + to;
        return distances[cell] * vehDistRate[v] + times[cell] * vehTimeRate[v];
    }

    public double euclideanFallback(int a, int b) {
        double dx = locLon[a] - locLon[b];
        double dy = locLat[a] - locLat[b];
        return Math.hypot(dx, dy);
    }

    public double jobDistance(int a, int b) {
        if (a == b) return 0.0;
        int table0 = nVehicles > 0 ? vehTable[0] : 0;
        if (!jobPaired[a] && !jobPaired[b]) {
            int x = visitLoc[jobFirst[a]];
            int y = visitLoc[jobFirst[b]];
            if (x == y || x < 0 || y < 0) return 0.0;
            int cell = table0 + x * nLocs + y;
            return times[cell] >= 0.0 ? distances[cell] : euclideanFallback(x, y);
        }
        int n = jobPaired[a] ? 2 : 1;
        int m = jobPaired[b] ? 2 : 1;
        int fa = jobFirst[a];
        int fb = jobFirst[b];
        double sum = 0.0;
        for (int i = 0; i < n; i++) {
            int x = visitLoc[fa + i];
            for (int j = 0; j < m; j++) {
                int y = visitLoc[fb + j];
                if (x == y || x < 0 || y < 0) continue;
                int cell = table0 + x * nLocs + y;
                double t = times[cell];
                sum += t >= 0.0 ? distances[cell] : euclideanFallback(x, y);
            }
        }
        return sum / (n * m);
    }

    public double maxTransportCost() {
        double max = 0.0;
        for (int i = 0; i < nVehicles; i++) {
            double dr = vehDistRate[i];
            double tr = vehTimeRate[i];
            int tbl = vehTable[i];
            boolean dup = false;
            for (int j = 0; j < i; j++) {
                if (vehTable[j] == tbl && vehDistRate[j] == dr && vehTimeRate[j] == tr) {
                    dup = true;
                    break;
                }
            }
            if (dup) continue;
            for (int a = 0; a < nLocs; a++) {
                int row = tbl + a * nLocs;
                for (int b = 0; b < nLocs; b++) {
                    if (a == b) continue;
                    int cell = row + b;
                    double t = times[cell];
                    if (t < 0.0) continue;
                    double c = distances[cell] * dr + t * tr;
                    if (c > max) max = c;
                }
            }
        }
        return max;
    }

    private double computeMaxJobDistance() {
        if (nVehicles == 0 || nVisits == 0 || nLocs == 0) {
            return 0.0;
        }
        double max = 0.0;
        for (int a = 0; a < nJobs; a++) {
            for (int b = 0; b < nJobs; b++) {
                double d = jobDistance(a, b);
                if (d > max) max = d;
            }
        }
        return max;
    }

    private static long mixHash(long h, long x) {
        return (h ^ x) * 1099511628211L;
    }

    private int[] computeVehicleGroups() {
        int[] restricted = new int[nJobs];
        int rCount = 0;
        if (hasSkills) {
            for (int j = 0; j < nJobs; j++) {
                if (jobHasSkillFilter[j]) {
                    restricted[rCount++] = j;
                }
            }
        }
        int[] groups = new int[nVehicles];
        HashMap<Long, int[]> buckets = new HashMap<>();
        for (int i = 0; i < nVehicles; i++) {
            if (hasRest && vehRest[i] != null) {
                groups[i] = i;
                continue;
            }
            long h = 0xcbf29ce484222325L;
            h = mixHash(h, vehStart[i]);
            h = mixHash(h, vehEnd[i]);
            h = mixHash(h, vehClosed[i] ? 1L : 0L);
            h = mixHash(h, Double.doubleToRawLongBits(vehEarliest[i]));
            h = mixHash(h, Double.doubleToRawLongBits(vehLatest[i]));
            h = mixHash(h, Double.doubleToRawLongBits(vehMaxDist[i]));
            h = mixHash(h, Double.doubleToRawLongBits(vehMaxDur[i]));
            h = mixHash(h, vehMaxJobs[i]);
            h = mixHash(h, Double.doubleToRawLongBits(vehSpeed[i]));
            h = mixHash(h, vehTable[i]);
            h = mixHash(h, Double.doubleToRawLongBits(vehFixed[i]));
            h = mixHash(h, Double.doubleToRawLongBits(vehDistRate[i]));
            h = mixHash(h, Double.doubleToRawLongBits(vehTimeRate[i]));
            h = mixHash(h, Double.doubleToRawLongBits(vehWaitRate[i]));
            h = mixHash(h, Double.doubleToRawLongBits(vehServiceRate[i]));
            int capBase = i * nDims;
            for (int d = 0; d < nDims; d++) {
                h = mixHash(h, vehCap[capBase + d]);
            }
            for (int k = 0; k < rCount; k++) {
                int j = restricted[k];
                h = mixHash(h, jobAllowed[j * nVehicles + i] ? 1L : 0L);
            }
            int group = i;
            int[] reps = buckets.get(h);
            if (reps != null) {
                for (int rep : reps) {
                    if (sameVehicleGroup(i, rep, restricted, rCount)) {
                        group = groups[rep];
                        break;
                    }
                }
            }
            if (group == i) {
                if (reps == null) {
                    buckets.put(h, new int[]{i});
                } else {
                    int[] grown = Arrays.copyOf(reps, reps.length + 1);
                    grown[reps.length] = i;
                    buckets.put(h, grown);
                }
            }
            groups[i] = group;
        }
        return groups;
    }

    private boolean sameVehicleGroup(int i, int j, int[] restricted, int rCount) {
        if (vehStart[j] != vehStart[i] || vehEnd[j] != vehEnd[i] || vehClosed[j] != vehClosed[i]
                || vehEarliest[j] != vehEarliest[i] || vehLatest[j] != vehLatest[i]
                || vehMaxDist[j] != vehMaxDist[i] || vehMaxDur[j] != vehMaxDur[i]
                || vehMaxJobs[j] != vehMaxJobs[i] || vehSpeed[j] != vehSpeed[i]
                || vehTable[j] != vehTable[i]
                || vehFixed[j] != vehFixed[i] || vehDistRate[j] != vehDistRate[i]
                || vehTimeRate[j] != vehTimeRate[i] || vehWaitRate[j] != vehWaitRate[i]
                || vehServiceRate[j] != vehServiceRate[i]) {
            return false;
        }
        if (hasRest && (vehRest[i] != null || vehRest[j] != null)) {
            return false;
        }
        int bi = i * nDims;
        int bj = j * nDims;
        for (int d = 0; d < nDims; d++) {
            if (vehCap[bi + d] != vehCap[bj + d]) return false;
        }
        for (int k = 0; k < rCount; k++) {
            int job = restricted[k];
            int base = job * nVehicles;
            if (jobAllowed[base + i] != jobAllowed[base + j]) return false;
        }
        return true;
    }
}
