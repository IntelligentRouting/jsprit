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

/**
 * Route schedule evaluation, time-window pruning bounds, break placement, and objective scoring.
 * Zero-allocation route schedule evaluation, bounds pruning, break placement, and objective scoring.
 */
public final class FlatVrpSchedule {

    private FlatVrpSchedule() {}

    /** Reusable prefix/suffix timing bounds for O(1) time-window feasibility checks. */
    public static final class Bounds {
        public double[] departures = new double[32];
        public double[] latest = new double[32];
        public double[] origStarts = new double[32];
        public double[] origWaits = new double[32];
        public double[] suffixWait = new double[32];
        public int len = 0; // 0 means unavailable/empty; otherwise n + 1

        public void clear() {
            len = 0;
        }

        public void ensure(int need) {
            if (departures.length < need) {
                int cap = Math.max(need, departures.length * 2);
                departures = new double[cap];
                latest = new double[cap];
                origStarts = new double[cap];
                origWaits = new double[cap];
                suffixWait = new double[cap];
            }
        }
    }

    /** Detailed activity entry populated only when detail=true and brief=false (final report). */
    public static final class Activity {
        public int job; // -1 for break
        public int visit; // -1 for break
        public int loc;
        public boolean isBreak;
        public double arrival;
        public double start;
        public double end;
        public double distance;
        public double cost;
    }

    /** Reusable per-worker scratch buffers; zero allocations in the search hot loop. */
    public static final class Workspace {
        public final long[] initialLoad;
        public final long[] peakLoad;
        public final long[] load;
        public final double[] pickupEnd;
        public final int[] pickupPos;

        // Multi-window search state
        public final int[] winOffset;
        public final int[] winSelected;
        public final double[] winDistance;
        public final long[] memoEpoch;
        public final double[] memoDistance;
        public long winEpoch = 0L;
        public int winReached = 0;
        public int winReplay = 0;

        // Brief stays (for ruin_points without allocating Activity objects)
        public boolean brief = false;
        public int stayCount = 0;
        public int[] stayLoc = new int[64];
        public double[] stayArrival = new double[64];
        public double[] stayDeparture = new double[64];
        public boolean[] stayRest = new boolean[64];

        // Detailed activities (for final report reconstruction only)
        public Activity[] activities = new Activity[64];
        public int activityCount = 0;

        // Scratch scores for break search
        final FlatVrpModel.Score breakBaseline = new FlatVrpModel.Score();
        final FlatVrpModel.Score breakTrial = new FlatVrpModel.Score();
        final FlatVrpModel.Score initialScore = new FlatVrpModel.Score();

        public Workspace(FlatVrpModel p) {
            int d = p.nDims;
            this.initialLoad = new long[d];
            this.peakLoad = new long[d];
            this.load = new long[d];
            this.pickupEnd = new double[p.nJobs];
            this.pickupPos = new int[p.nJobs];
            this.winOffset = new int[p.nVisits];
            this.winSelected = new int[p.nVisits];
            this.winDistance = new double[p.nVisits];
            int memoCount = 0;
            for (int i = 0; i < p.nVisits; i++) {
                winOffset[i] = memoCount;
                if (p.visitTwCount[i] > 1) {
                    memoCount += p.visitTwCount[i] - 1;
                }
            }
            this.memoEpoch = new long[memoCount];
            this.memoDistance = new double[memoCount];
        }

        void pushStay(int loc, double arrival, double departure, boolean rest) {
            if (stayCount == stayLoc.length) {
                int next = stayLoc.length * 2;
                stayLoc = Arrays.copyOf(stayLoc, next);
                stayArrival = Arrays.copyOf(stayArrival, next);
                stayDeparture = Arrays.copyOf(stayDeparture, next);
                stayRest = Arrays.copyOf(stayRest, next);
            }
            stayLoc[stayCount] = loc;
            stayArrival[stayCount] = arrival;
            stayDeparture[stayCount] = departure;
            stayRest[stayCount] = rest;
            stayCount++;
        }

        void pushActivity(int job, int visit, int loc, boolean isBreak,
                          double arrival, double start, double end, double distance, double cost) {
            if (activityCount == activities.length) {
                activities = Arrays.copyOf(activities, activities.length * 2);
            }
            Activity a = activities[activityCount];
            if (a == null) {
                a = new Activity();
                activities[activityCount] = a;
            }
            a.job = job;
            a.visit = visit;
            a.loc = loc;
            a.isBreak = isBreak;
            a.arrival = arrival;
            a.start = start;
            a.end = end;
            a.distance = distance;
            a.cost = cost;
            activityCount++;
        }
    }

    public static double serviceStart(FlatVrpModel p, int visit, double arrival) {
        int count = p.visitTwCount[visit];
        if (count == 0) return arrival;
        int off = p.visitTwOffset[visit];
        if (count == 1) {
            return arrival <= p.twEnd[off] ? Math.max(arrival, p.twStart[off]) : -1.0;
        }
        int end = off + count;
        for (int k = off; k < end; k++) {
            if (arrival <= p.twEnd[k]) {
                return Math.max(arrival, p.twStart[k]);
            }
        }
        return -1.0;
    }

    public static void fillBounds(FlatVrpModel p, int[] stops, int n, int vehicle, double maxEnd, Bounds b) {
        b.clear();
        if (p.simple || n == 0 || (p.hasRest && p.vehRest[vehicle] != null)) {
            return;
        }
        b.ensure(n + 1);
        int nLocs = p.nLocs;
        int tbl = p.vehTable[vehicle];
        double[] times = p.times;
        int[] visitLoc = p.visitLoc;
        double[] visitDur = p.visitDuration;

        int prev = p.vehStart[vehicle];
        double t = p.vehEarliest[vehicle];
        b.departures[0] = t;
        for (int i = 0; i < n; i++) {
            int visit = stops[i];
            int loc = visitLoc[visit];
            if (loc < 0) {
                b.clear();
                return;
            }
            double et = 0.0;
            if (prev != loc) {
                et = times[tbl + prev * nLocs + loc];
                if (et < 0.0) {
                    b.clear();
                    return;
                }
            }
            double arr = t + et;
            double start = serviceStart(p, visit, arr);
            if (start < 0.0) {
                b.clear();
                return;
            }
            b.origStarts[i] = start;
            b.origWaits[i] = start - arr;
            t = start + visitDur[visit];
            b.departures[i + 1] = t;
            prev = loc;
        }
        b.suffixWait[n] = 0.0;
        for (int i = n - 1; i >= 0; i--) {
            b.suffixWait[i] = b.origWaits[i] + b.suffixWait[i + 1];
        }

        b.latest[n] = maxEnd;
        boolean closed = p.vehClosed[vehicle];
        int next = p.vehEnd[vehicle];
        for (int i = n - 1; i >= 0; i--) {
            int visit = stops[i];
            int loc = visitLoc[visit];
            double returnTime = 0.0;
            if (closed || i + 1 < n) {
                if (loc != next) {
                    returnTime = times[tbl + loc * nLocs + next];
                    if (returnTime < 0.0) {
                        b.clear();
                        return;
                    }
                }
            }
            double latest = b.latest[i + 1] - visitDur[visit] - returnTime;
            int twCount = p.visitTwCount[visit];
            if (twCount > 0) {
                int off = p.visitTwOffset[visit];
                double chosen = -1.0;
                for (int k = 0; k < twCount; k++) {
                    if (p.twStart[off + k] > latest + 1.0e-8) break;
                    chosen = Math.min(p.twEnd[off + k], latest);
                }
                if (chosen < 0.0) {
                    b.clear();
                    return;
                }
                b.latest[i] = chosen;
            } else {
                b.latest[i] = latest;
            }
            next = loc;
        }
        if (b.latest[0] < p.vehEarliest[vehicle] - 1.0e-8) {
            b.clear();
            return;
        }
        b.len = n + 1;
    }

    /**
     * Exact change in total waiting time on {@code stops[startIdx .. n-1]} when arrival at
     * {@code stops[startIdx]} becomes {@code arrAtStartIdx} (single-window routes only).
     * Exits in O(1) when the suffix has no waiting or as soon as a stop absorbs the time shift.
     */
    public static double downstreamWaitingDelta(
            FlatVrpModel p, int[] stops, int n, int vehicle, Bounds b, int startIdx, double arrAtStartIdx) {
        if (startIdx >= n) return 0.0;
        if (b.suffixWait[startIdx] == 0.0 && arrAtStartIdx >= b.origStarts[startIdx]) {
            return 0.0;
        }
        int nLocs = p.nLocs;
        int tbl = p.vehTable[vehicle];
        double[] times = p.times;
        int[] visitLoc = p.visitLoc;
        double[] visitDur = p.visitDuration;
        int[] twCount = p.visitTwCount;
        int[] twOff = p.visitTwOffset;
        double[] twStart = p.twStart;
        double[] origStarts = b.origStarts;
        double[] origWaits = b.origWaits;
        double[] suffixWait = b.suffixWait;

        double deltaWait = 0.0;
        double arr = arrAtStartIdx;
        for (int k = startIdx; k < n; k++) {
            int visit = stops[k];
            double start = (twCount[visit] > 0 && arr < twStart[twOff[visit]]) ? twStart[twOff[visit]] : arr;
            deltaWait += (start - arr) - origWaits[k];
            double origStart = origStarts[k];
            if (start == origStart) {
                return deltaWait;
            }
            if (k + 1 < n && suffixWait[k + 1] == 0.0 && start > origStart) {
                return deltaWait;
            }
            if (k + 1 < n) {
                double dep = start + visitDur[visit];
                int from = visitLoc[visit];
                int to = visitLoc[stops[k + 1]];
                arr = dep + (from == to ? 0.0 : times[tbl + from * nLocs + to]);
            }
        }
        return deltaWait;
    }

    public static boolean fitsFor(FlatVrpModel p, int[] stops, int n, int vehicle, Bounds b, int visit, int pos) {
        int loc = p.visitLoc[visit];
        int from = pos == 0 ? p.vehStart[vehicle] : p.visitLoc[stops[pos - 1]];
        double inTime = 0.0;
        if (from != loc) {
            inTime = p.times[p.vehTable[vehicle] + from * p.nLocs + loc];
            if (inTime < 0.0) return false;
        }
        double start = serviceStart(p, visit, b.departures[pos] + inTime);
        if (start < 0.0) return false;
        double travel = 0.0;
        if (pos < n) {
            int nextLoc = p.visitLoc[stops[pos]];
            if (loc != nextLoc) {
                travel = p.times[p.vehTable[vehicle] + loc * p.nLocs + nextLoc];
                if (travel < 0.0) return false;
            }
        } else if (p.vehClosed[vehicle]) {
            int endLoc = p.vehEnd[vehicle];
            if (loc != endLoc) {
                travel = p.times[p.vehTable[vehicle] + loc * p.nLocs + endLoc];
                if (travel < 0.0) return false;
            }
        }
        return start + p.visitDuration[visit] + travel <= b.latest[pos] + 1.0e-8;
    }

    private static boolean drive(FlatVrpModel p, int vehicle, int from, int to, FlatVrpModel.Score score) {
        if (from == to || from < 0 || to < 0) return true;
        int cell = p.vehTable[vehicle] + from * p.nLocs + to;
        double t = p.times[cell];
        if (t < 0.0) return false;
        double d = p.distances[cell];
        score.distance += d;
        score.driving += t;
        score.end += t;
        score.cost += d * p.vehDistRate[vehicle] + t * p.vehTimeRate[vehicle];
        return true;
    }

    private static void finishSchedule(FlatVrpModel p, int vehicle, int last, FlatVrpModel.Score score, boolean checkLimits) {
        if (p.vehClosed[vehicle] && !drive(p, vehicle, last, p.vehEnd[vehicle], score)) {
            score.violation = FlatVrpModel.VIOL_TRAVEL;
        } else if (checkLimits && score.distance > p.vehMaxDist[vehicle]) {
            score.violation = FlatVrpModel.VIOL_DISTANCE;
        } else if (checkLimits && score.end > p.vehLatest[vehicle]) {
            score.violation = FlatVrpModel.VIOL_SHIFT;
        } else if (checkLimits && score.end - p.vehEarliest[vehicle] > p.vehMaxDur[vehicle]) {
            score.violation = FlatVrpModel.VIOL_DURATION;
        } else {
            score.ok = true;
        }
    }

    private static void simpleSchedule(FlatVrpModel p, int vehicle, int[] stops, int n, Workspace w, FlatVrpModel.Score score) {
        score.reset();
        if (n > p.vehMaxJobs[vehicle]) {
            score.violation = FlatVrpModel.VIOL_JOBS;
            return;
        }
        int nDims = p.nDims;
        int capBase = vehicle * nDims;
        long[] cap = p.vehCap;
        long[] load = w.load;
        for (int d = 0; d < nDims; d++) load[d] = 0L;

        if (p.hasSkills) {
            for (int i = 0; i < n; i++) {
                int j = p.visitJob[stops[i]];
                if (!p.isJobAllowed(j, vehicle)) {
                    score.violation = FlatVrpModel.VIOL_SKILLS;
                    return;
                }
            }
        }

        score.jobs = n;
        score.end = p.vehEarliest[vehicle];
        int last = p.vehStart[vehicle];
        double svcRate = p.vehServiceRate[vehicle];
        int nLocs = p.nLocs;
        int tbl = p.vehTable[vehicle];
        double[] distances = p.distances;
        double[] times = p.times;
        double distRate = p.vehDistRate[vehicle];
        double timeRate = p.vehTimeRate[vehicle];

        for (int i = 0; i < n; i++) {
            int visit = stops[i];
            int j = p.visitJob[visit];
            int demBase = j * nDims;
            for (int d = 0; d < nDims; d++) {
                long nextLoad = load[d] + p.jobDemand[demBase + d];
                if (nextLoad > cap[capBase + d]) {
                    score.reset();
                    score.violation = FlatVrpModel.VIOL_CAPACITY;
                    return;
                }
                load[d] = nextLoad;
            }
            int loc = p.visitLoc[visit];
            if (last != loc) {
                int cell = tbl + last * nLocs + loc;
                double t = times[cell];
                if (t < 0.0) {
                    score.reset();
                    score.violation = FlatVrpModel.VIOL_TRAVEL;
                    return;
                }
                double d = distances[cell];
                score.distance += d;
                score.driving += t;
                score.end += t;
                score.cost += d * distRate + t * timeRate;
            }
            double dur = p.visitDuration[visit];
            score.service += dur;
            score.end += dur;
            score.cost += dur * svcRate;
            last = loc;
        }
        finishSchedule(p, vehicle, last, score, true);
    }

    private static void prepareSchedule(
            FlatVrpModel p, int vehicle, int[] stops, int n, Workspace w, boolean timingOnly, FlatVrpModel.Score out) {
        out.reset();
        int nDims = p.nDims;
        int capBase = vehicle * nDims;
        for (int d = 0; d < nDims; d++) w.initialLoad[d] = 0L;
        int jobs = 0;
        boolean collections = false;
        boolean drops = false;
        int maxJobs = p.vehMaxJobs[vehicle];

        for (int i = 0; i < n; i++) {
            int visit = stops[i];
            int j = p.visitJob[visit];
            if (!timingOnly && p.hasSkills && !p.isJobAllowed(j, vehicle)) {
                out.violation = FlatVrpModel.VIOL_SKILLS;
                return;
            }
            int kind = p.visitKind[visit];
            if (kind != FlatVrpModel.KIND_DELIVER_SHIPMENT) jobs++;
            if (!timingOnly && jobs > maxJobs) {
                out.violation = FlatVrpModel.VIOL_JOBS;
                return;
            }
            if (kind == FlatVrpModel.KIND_DELIVERY) {
                if (collections && p.options.backhauls) {
                    out.violation = FlatVrpModel.VIOL_BACKHAUL;
                    return;
                }
                int demBase = j * nDims;
                for (int d = 0; d < nDims; d++) {
                    long next = w.initialLoad[d] + p.jobDemand[demBase + d];
                    w.initialLoad[d] = next;
                    if (!timingOnly && next > p.vehCap[capBase + d]) {
                        out.violation = FlatVrpModel.VIOL_CAPACITY;
                        return;
                    }
                }
            } else if (kind == FlatVrpModel.KIND_PICKUP || kind == FlatVrpModel.KIND_SERVICE
                    || kind == FlatVrpModel.KIND_PICKUP_SHIPMENT || kind == FlatVrpModel.KIND_DELIVER_SHIPMENT) {
                collections = true;
            }
            if (kind == FlatVrpModel.KIND_DELIVER_SHIPMENT) drops = true;
            if (drops && p.options.pickupsFirst && kind == FlatVrpModel.KIND_PICKUP_SHIPMENT) {
                out.violation = FlatVrpModel.VIOL_PRECEDENCE;
                return;
            }
            if (p.jobPaired[j]) w.pickupEnd[j] = -1.0;
        }
        out.jobs = jobs;
        out.end = p.vehEarliest[vehicle];
    }

    private static boolean loadStop(FlatVrpModel p, int vehicle, int job, int kind, Workspace w,
                                    boolean trackPeak, boolean checkCap) {
        boolean unload = kind == FlatVrpModel.KIND_DELIVERY
                || kind == FlatVrpModel.KIND_DELIVER_SHIPMENT
                || kind == FlatVrpModel.KIND_EN_ROUTE_DELIVERY;
        int nDims = p.nDims;
        int demBase = job * nDims;
        int capBase = vehicle * nDims;
        for (int d = 0; d < nDims; d++) {
            long amount = p.jobDemand[demBase + d];
            long after = unload ? w.load[d] - amount : w.load[d] + amount;
            if (after < 0L || (checkCap && after > p.vehCap[capBase + d])) return false;
            w.load[d] = after;
            if (trackPeak && after > w.peakLoad[d]) w.peakLoad[d] = after;
        }
        return true;
    }

    private static double chooseStart(FlatVrpModel p, int visit, double arrival, int pos, double distance, Workspace w) {
        int first = pos < w.winReplay ? w.winSelected[visit] : 0;
        int count = p.visitTwCount[visit];
        int off = p.visitTwOffset[visit];
        for (int k = first; k < count; k++) {
            if (p.twEnd[off + k] < arrival) continue;
            w.winSelected[visit] = k;
            w.winDistance[visit] = distance;
            w.winReached = pos + 1;
            return Math.max(p.twStart[off + k], arrival);
        }
        return -1.0;
    }

    private static boolean retryWindow(FlatVrpModel p, int[] stops, int violation, Workspace w) {
        if (w.winReached == 0) return false;
        if (violation == FlatVrpModel.VIOL_PRECEDENCE || violation == FlatVrpModel.VIOL_CAPACITY) return false;
        int i = w.winReached;
        if (violation != FlatVrpModel.VIOL_RIDE) {
            if (w.winReplay == 0) return false;
            i = Math.min(i, w.winReplay - 1);
        }
        while (i > 0) {
            i--;
            int visit = stops[i];
            int count = p.visitTwCount[visit];
            if (count < 2) continue;
            int selected = w.winSelected[visit];
            double dist = w.winDistance[visit];
            int offset = w.winOffset[visit];
            for (int k = selected + 1; k < count; k++) {
                if (dist >= 0.0) {
                    int slot = offset + k - 1;
                    if (w.memoEpoch[slot] == w.winEpoch && w.memoDistance[slot] <= dist) continue;
                    w.memoEpoch[slot] = w.winEpoch;
                    w.memoDistance[slot] = dist;
                }
                w.winSelected[visit] = k;
                w.winReplay = i + 1;
                return true;
            }
        }
        return false;
    }

    private static void serve(FlatVrpModel.Score score, double waitRate, double svcRate, double start, double duration) {
        double wait = start - score.end;
        score.waiting += wait;
        score.end = start + duration;
        score.cost += wait * waitRate + duration * svcRate;
    }

    private static int takeBreak(FlatVrpModel p, int vehicle, int last, int loc, FlatVrpModel.Score score,
                                 Workspace w, boolean detail) {
        FlatVrpModel.Rest rest = p.vehRest[vehicle];
        if (rest == null) return FlatVrpModel.VIOL_NONE;
        if (!drive(p, vehicle, last, loc, score)) return FlatVrpModel.VIOL_TRAVEL;
        double arrival = score.end;
        if (arrival > rest.winEnd) return FlatVrpModel.VIOL_WINDOW;
        double start = Math.max(arrival, rest.winStart);
        serve(score, p.vehWaitRate[vehicle], p.vehServiceRate[vehicle], start, rest.duration);
        score.rest = rest.duration;
        if (detail && w.brief) {
            w.pushStay(loc, arrival, score.end, true);
        } else if (detail) {
            w.pushActivity(-1, -1, loc, true, arrival, start, score.end, score.distance, score.cost);
        }
        return FlatVrpModel.VIOL_NONE;
    }

    private static void simulateOnce(
            FlatVrpModel p, int vehicle, int[] stops, int n, Workspace w, boolean detail,
            FlatVrpModel.Score initial, int pauseBefore, int pauseLoc,
            boolean timingOnly, boolean checkLimits, FlatVrpModel.Score score) {
        score.copyFrom(initial);
        int last = p.vehStart[vehicle];
        int open = 0;
        boolean trackPeak = detail || timingOnly;
        int nDims = p.nDims;
        for (int d = 0; d < nDims; d++) {
            long il = w.initialLoad[d];
            w.load[d] = il;
            if (trackPeak) w.peakLoad[d] = il;
        }
        double waitRate = p.vehWaitRate[vehicle];
        double svcRate = p.vehServiceRate[vehicle];
        double vehEarliest = p.vehEarliest[vehicle];

        for (int i = 0; i <= n; i++) {
            if (pauseBefore == i) {
                int viol = takeBreak(p, vehicle, last, pauseLoc, score, w, detail);
                if (viol != FlatVrpModel.VIOL_NONE) {
                    score.reset();
                    score.violation = viol;
                    return;
                }
                last = pauseLoc;
            }
            if (i == n) break;
            int visit = stops[i];
            int j = p.visitJob[visit];
            int loc = p.visitLoc[visit] < 0 ? last : p.visitLoc[visit];
            if (!drive(p, vehicle, last, loc, score)) {
                score.reset();
                score.violation = FlatVrpModel.VIOL_TRAVEL;
                return;
            }
            double arrival = score.end;
            double start = arrival;
            int twCount = p.visitTwCount[visit];
            if (twCount == 1) {
                int off = p.visitTwOffset[visit];
                if (arrival > p.twEnd[off]) {
                    score.reset();
                    score.violation = FlatVrpModel.VIOL_WINDOW;
                    return;
                }
                start = Math.max(arrival, p.twStart[off]);
            } else if (twCount > 1) {
                double prefix = open == 0 ? score.distance : -1.0;
                start = chooseStart(p, visit, arrival, i, prefix, w);
                if (start < 0.0) {
                    score.reset();
                    score.violation = FlatVrpModel.VIOL_WINDOW;
                    return;
                }
            }
            int kind = p.visitKind[visit];
            if (kind == FlatVrpModel.KIND_DELIVER_SHIPMENT) {
                double pickup = w.pickupEnd[j];
                if (open == 0 || pickup < 0.0) {
                    score.reset();
                    score.violation = FlatVrpModel.VIOL_PRECEDENCE;
                    return;
                }
                if (start - pickup > p.jobMaxRide[j]) {
                    w.winReached = Math.min(w.winReached, w.pickupPos[j] + 1);
                    score.reset();
                    score.violation = FlatVrpModel.VIOL_RIDE;
                    return;
                }
                w.pickupEnd[j] = -1.0;
                open--;
            } else if ((kind == FlatVrpModel.KIND_DELIVERY || kind == FlatVrpModel.KIND_EN_ROUTE_DELIVERY)
                    && start - vehEarliest > p.jobMaxRide[j]) {
                int before = w.winReplay == 0 ? 0 : w.winReplay - 1;
                w.winReached = Math.min(w.winReached, before);
                score.reset();
                score.violation = FlatVrpModel.VIOL_RIDE;
                return;
            }
            if (!loadStop(p, vehicle, j, kind, w, trackPeak, !timingOnly)) {
                score.reset();
                score.violation = FlatVrpModel.VIOL_CAPACITY;
                return;
            }
            double dur = p.visitDuration[visit];
            serve(score, waitRate, svcRate, start, dur);
            score.service += dur;
            if (kind == FlatVrpModel.KIND_PICKUP_SHIPMENT) {
                w.pickupEnd[j] = score.end;
                w.pickupPos[j] = i;
                open++;
            }
            if (detail && w.brief) {
                w.pushStay(loc, arrival, score.end, false);
            } else if (detail) {
                w.pushActivity(j, visit, loc, false, arrival, start, score.end, score.distance, score.cost);
            }
            last = loc;
        }
        if (open != 0) {
            score.reset();
            score.violation = FlatVrpModel.VIOL_PRECEDENCE;
            return;
        }
        finishSchedule(p, vehicle, last, score, checkLimits);
    }

    private static void simulate(
            FlatVrpModel p, int vehicle, int[] stops, int n, Workspace w, boolean detail,
            FlatVrpModel.Score initial, int pauseBefore, int pauseLoc,
            boolean timingOnly, boolean checkLimits, FlatVrpModel.Score out) {
        w.winEpoch++;
        w.winReplay = 0;
        while (true) {
            w.winReached = 0;
            simulateOnce(p, vehicle, stops, n, w, detail, initial, pauseBefore, pauseLoc, timingOnly, checkLimits, out);
            if (out.ok || !retryWindow(p, stops, out.violation, w)) {
                return;
            }
            if (detail) {
                w.activityCount = 0;
                w.stayCount = 0;
            }
        }
    }

    private static void withBreak(
            FlatVrpModel p, int vehicle, int[] stops, int n, Workspace w, boolean detail,
            FlatVrpModel.Score initial, FlatVrpModel.Rest rest, FlatVrpModel.Score out) {
        FlatVrpModel.Score baseline = w.breakBaseline;
        simulate(p, vehicle, stops, n, w, false, initial, -1, 0, false, true, baseline);
        if (!baseline.ok) {
            out.copyFrom(baseline);
            return;
        }
        int chosenBefore = -1;
        int chosenLoc = 0;
        out.copyFrom(baseline);
        if (baseline.end > rest.winEnd) {
            int prev = p.vehStart[vehicle];
            FlatVrpModel.Score trial = w.breakTrial;
            for (int i = 0; i <= n; i++) {
                int next = (i == n) ? (p.vehClosed[vehicle] ? p.vehEnd[vehicle] : prev) : p.visitLoc[stops[i]];
                if (next < 0) next = prev;
                int count = (rest.loc >= 0 || prev == next) ? 1 : 2;
                for (int side = 0; side < count; side++) {
                    int loc = rest.loc >= 0 ? rest.loc : (side == 0 ? prev : next);
                    simulate(p, vehicle, stops, n, w, false, initial, i, loc, false, true, trial);
                    if (trial.ok && (chosenBefore < 0 || trial.cost < out.cost
                            || (trial.cost == out.cost && trial.end < out.end))) {
                        chosenBefore = i;
                        chosenLoc = loc;
                        out.copyFrom(trial);
                    }
                }
                prev = next;
            }
        }
        if (detail) {
            simulate(p, vehicle, stops, n, w, true, initial, chosenBefore, chosenLoc, false, true, out);
        }
        if (baseline.end > rest.winEnd && chosenBefore < 0) {
            out.penalty = 4.0 * (p.maxCost * 2.0 + rest.duration * p.vehServiceRate[vehicle]);
        }
    }

    public static void evaluateTiming(FlatVrpModel p, int vehicle, int[] stops, int n, Workspace w,
                                      boolean checkLimits, FlatVrpModel.Score out) {
        if (n == 0) {
            Arrays.fill(w.peakLoad, 0L);
            out.reset();
            out.ok = true;
            out.end = p.vehEarliest[vehicle];
            return;
        }
        prepareSchedule(p, vehicle, stops, n, w, true, w.initialScore);
        if (w.initialScore.violation != FlatVrpModel.VIOL_NONE) {
            out.copyFrom(w.initialScore);
            return;
        }
        simulate(p, vehicle, stops, n, w, false, w.initialScore, -1, 0, true, checkLimits, out);
    }

    public static void evaluate(FlatVrpModel p, int vehicle, int[] stops, int n, Workspace w,
                                boolean detail, FlatVrpModel.Score out) {
        if (detail) {
            w.activityCount = 0;
            w.stayCount = 0;
        }
        if (n == 0) {
            Arrays.fill(w.initialLoad, 0L);
            Arrays.fill(w.peakLoad, 0L);
            Arrays.fill(w.load, 0L);
            out.reset();
            out.ok = true;
            out.end = p.vehEarliest[vehicle];
            return;
        }
        if (p.simple && !detail) {
            simpleSchedule(p, vehicle, stops, n, w, out);
            return;
        }
        prepareSchedule(p, vehicle, stops, n, w, false, w.initialScore);
        if (w.initialScore.violation != FlatVrpModel.VIOL_NONE) {
            out.copyFrom(w.initialScore);
            return;
        }
        if (p.hasRest && p.vehRest[vehicle] != null) {
            withBreak(p, vehicle, stops, n, w, detail, w.initialScore, p.vehRest[vehicle], out);
            return;
        }
        simulate(p, vehicle, stops, n, w, detail, w.initialScore, -1, 0, false, true, out);
    }

    public static double routeCost(FlatVrpModel p, int vehicle, FlatVrpModel.Score score) {
        double fixed = score.jobs > 0 ? p.vehFixed[vehicle] : 0.0;
        return fixed + score.cost + score.penalty;
    }

    public static double objective(FlatVrpModel p, FlatVrpModel.Route[] routes, int routeCount,
                                   int[] missing, int missingCount) {
        double cost = 0.0;
        for (int i = 0; i < routeCount; i++) {
            FlatVrpModel.Route r = routes[i];
            cost += routeCost(p, r.vehicle, r.score);
        }
        for (int i = 0; i < missingCount; i++) {
            int j = missing[i];
            cost += p.maxCost * 2.0 * (11 - p.jobPriority[j]);
        }
        return cost;
    }
}
