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
 * High-speed regret & best insertion engine with fleet equivalence groups,
 * timing groups, SoA choice caches, and focused fast paths.
 * Zero-allocation regret-k and best insertion engine over flat primitive arrays.
 */
public final class FlatVrpInsertion {

    private FlatVrpInsertion() {}

    public static final int METHOD_REGRET = 0;
    public static final int METHOD_BEST = 1;

    /** Structure-of-Arrays storage for insertion choices — zero Choice object allocations. */
    public static final class ChoiceTable {
        public int[] route;
        public int[] vehicle;
        public int[] first;
        public int[] second;
        public double[] delta;

        public ChoiceTable(int capacity) {
            int cap = Math.max(4, capacity);
            this.route = new int[cap];
            this.vehicle = new int[cap];
            this.first = new int[cap];
            this.second = new int[cap];
            this.delta = new double[cap];
            Arrays.fill(this.delta, Double.MAX_VALUE);
        }

        public void ensure(int need) {
            if (delta.length < need) {
                int old = delta.length;
                int cap = Math.max(need, old * 2);
                route = Arrays.copyOf(route, cap);
                vehicle = Arrays.copyOf(vehicle, cap);
                first = Arrays.copyOf(first, cap);
                second = Arrays.copyOf(second, cap);
                delta = Arrays.copyOf(delta, cap);
                Arrays.fill(delta, old, cap, Double.MAX_VALUE);
            }
        }

        public void set(int idx, int r, int v, int f, int s, double d) {
            route[idx] = r;
            vehicle[idx] = v;
            first[idx] = f;
            second[idx] = s;
            delta[idx] = d;
        }

        public void clearSlot(int idx) {
            delta[idx] = Double.MAX_VALUE;
        }

        public void copySlot(ChoiceTable src, int srcIdx, int dstIdx) {
            route[dstIdx] = src.route[srcIdx];
            vehicle[dstIdx] = src.vehicle[srcIdx];
            first[dstIdx] = src.first[srcIdx];
            second[dstIdx] = src.second[srcIdx];
            delta[dstIdx] = src.delta[srcIdx];
        }
    }

    public static final class TimingGroup {
        public final int rep;
        public int[] members;
        public int memberCount;
        public double maxEnd;
        public boolean sameEnd = true;
        public boolean samePricing = true;
        public boolean zeroTimeService;
        public boolean zeroWaiting;
        public final boolean hasRest;

        TimingGroup(int rep, int firstGroup, double maxEnd, boolean zeroTS, boolean zeroWait, boolean hasRest) {
            this.rep = rep;
            this.members = new int[]{firstGroup};
            this.memberCount = 1;
            this.maxEnd = maxEnd;
            this.zeroTimeService = zeroTS;
            this.zeroWaiting = zeroWait;
            this.hasRest = hasRest;
        }

        void addMember(int g) {
            if (memberCount == members.length) {
                members = Arrays.copyOf(members, members.length * 2);
            }
            members[memberCount++] = g;
        }
    }

    /** Operational equivalence groups and coarser timing groups built once per solve. */
    public static final class Fleet {
        public final int equivCount;
        public final int[] equivOf;
        public final int[] equivRep;

        // Flattened GroupPricing fields
        public final double[] pFixed;
        public final double[] pDistRate;
        public final double[] pTimeRate;
        public final double[] pWaitRate;
        public final double[] pServiceRate;
        public final double[] pMaxDist;
        public final double[] pEarliest;
        public final double[] pLatest;
        public final double[] pMaxDur;
        public final double[] pMaxEnd;
        public final int[] pMaxJobs;

        public final int[] timingOfEquiv;
        public final TimingGroup[] timing;
        public final boolean monotoneWindowed;
        public final boolean hasMultiWindows;
        public final boolean hasSkills;

        public Fleet(FlatVrpModel p) {
            int n = p.nVehicles;
            this.equivOf = new int[n];
            int[] reps = new int[n];
            int gc = 0;
            HashMap<Integer, Integer> repToDense = new HashMap<>();
            for (int i = 0; i < n; i++) {
                int rep = p.vehGroup[i];
                Integer g = repToDense.get(rep);
                if (g != null) {
                    equivOf[i] = g;
                } else {
                    int idx = gc++;
                    repToDense.put(rep, idx);
                    reps[idx] = i;
                    equivOf[i] = idx;
                }
            }
            this.equivCount = gc;
            this.equivRep = Arrays.copyOf(reps, gc);
            this.pFixed = new double[gc];
            this.pDistRate = new double[gc];
            this.pTimeRate = new double[gc];
            this.pWaitRate = new double[gc];
            this.pServiceRate = new double[gc];
            this.pMaxDist = new double[gc];
            this.pEarliest = new double[gc];
            this.pLatest = new double[gc];
            this.pMaxDur = new double[gc];
            this.pMaxEnd = new double[gc];
            this.pMaxJobs = new int[gc];

            for (int g = 0; g < gc; g++) {
                int v = equivRep[g];
                pFixed[g] = p.vehFixed[v];
                pDistRate[g] = p.vehDistRate[v];
                pTimeRate[g] = p.vehTimeRate[v];
                pWaitRate[g] = p.vehWaitRate[v];
                pServiceRate[g] = p.vehServiceRate[v];
                pMaxDist[g] = p.vehMaxDist[v];
                pEarliest[g] = p.vehEarliest[v];
                pLatest[g] = p.vehLatest[v];
                pMaxDur[g] = p.vehMaxDur[v];
                pMaxEnd[g] = Math.min(p.vehLatest[v], p.vehEarliest[v] + p.vehMaxDur[v]);
                pMaxJobs[g] = p.vehMaxJobs[v];
            }

            boolean multi = false;
            boolean mono = !p.simple;
            for (int i = 0; i < p.nVisits; i++) {
                if (p.visitTwCount[i] > 1) multi = true;
                int kind = p.visitKind[i];
                if (p.visitLoc[i] < 0 || p.visitTwCount[i] > 1
                        || (kind != FlatVrpModel.KIND_SERVICE && kind != FlatVrpModel.KIND_PICKUP)) {
                    mono = false;
                }
            }
            this.hasMultiWindows = multi;
            this.monotoneWindowed = mono;
            this.hasSkills = p.hasSkills;

            this.timingOfEquiv = new int[gc];
            TimingGroup[] tgs = new TimingGroup[gc];
            int tc = 0;
            for (int g = 0; g < gc; g++) {
                int gv = equivRep[g];
                double endLimit = pMaxEnd[g];
                int found = -1;
                for (int t = 0; t < tc; t++) {
                    if (sameTimingVehicle(p, tgs[t].rep, gv, multi)) {
                        found = t;
                        break;
                    }
                }
                if (found < 0) {
                    boolean zeroTS = pTimeRate[g] == 0.0 && pServiceRate[g] == 0.0;
                    boolean zeroW = pWaitRate[g] == 0.0;
                    boolean rest = p.hasRest && p.vehRest[gv] != null;
                    tgs[tc] = new TimingGroup(gv, g, endLimit, zeroTS, zeroW, rest);
                    timingOfEquiv[g] = tc++;
                } else {
                    TimingGroup tg = tgs[found];
                    tg.addMember(g);
                    if (endLimit != tg.maxEnd) {
                        tg.sameEnd = false;
                        if (endLimit > tg.maxEnd) tg.maxEnd = endLimit;
                    }
                    int g0 = tg.members[0];
                    if (pFixed[g] != pFixed[g0] || pDistRate[g] != pDistRate[g0]
                            || pTimeRate[g] != pTimeRate[g0] || pServiceRate[g] != pServiceRate[g0]
                            || pMaxDist[g] != pMaxDist[g0] || pMaxEnd[g] != pMaxEnd[g0]) {
                        tg.samePricing = false;
                    }
                    if (pTimeRate[g] != 0.0 || pServiceRate[g] != 0.0) tg.zeroTimeService = false;
                    if (pWaitRate[g] != 0.0) tg.zeroWaiting = false;
                    timingOfEquiv[g] = found;
                }
            }
            this.timing = Arrays.copyOf(tgs, tc);
        }

        private static boolean sameTimingVehicle(FlatVrpModel p, int a, int b, boolean multiWindows) {
            if (p.hasRest && (p.vehRest[a] != null || p.vehRest[b] != null)) return false;
            if (p.vehStart[a] != p.vehStart[b] || p.vehEnd[a] != p.vehEnd[b]
                    || p.vehClosed[a] != p.vehClosed[b] || p.vehEarliest[a] != p.vehEarliest[b]
                    || p.vehSpeed[a] != p.vehSpeed[b] || p.vehTable[a] != p.vehTable[b]) {
                return false;
            }
            if (multiWindows && (p.vehLatest[a] != p.vehLatest[b]
                    || p.vehMaxDist[a] != p.vehMaxDist[b] || p.vehMaxDur[a] != p.vehMaxDur[b])) {
                return false;
            }
            return true;
        }
    }

    public static final class RouteInfo {
        public boolean locked;
        public final long[] load;
        public final boolean[] allowedGroup;
        public final FlatVrpSchedule.Bounds[] tgBounds;
        public final FlatVrpModel.Score[] tgBase;
        public final boolean[] tgReady;

        public RouteInfo(FlatVrpModel p, Fleet fleet) {
            this.load = (p.simple || fleet.monotoneWindowed) ? new long[p.nDims] : null;
            this.allowedGroup = fleet.hasSkills ? new boolean[fleet.equivCount] : null;
            int tc = fleet.timing.length;
            this.tgBounds = new FlatVrpSchedule.Bounds[tc];
            this.tgBase = new FlatVrpModel.Score[tc];
            this.tgReady = new boolean[tc];
            for (int t = 0; t < tc; t++) {
                this.tgBounds[t] = new FlatVrpSchedule.Bounds();
                this.tgBase[t] = new FlatVrpModel.Score();
            }
        }
    }

    public static final class FreePool {
        public final int[] rep;
        public final int[] groups;
        public int groupCount;
        public final boolean[] used;

        public FreePool(FlatVrpModel p, Fleet fleet) {
            this.rep = new int[fleet.equivCount];
            this.groups = new int[fleet.equivCount];
            this.used = new boolean[p.nVehicles];
        }
    }

    /** Epoch-stamped flat insertion cache owned by FlatVrpSearch across all iterations. */
    public static final class Cache {
        public long epoch = 0L;
        public long[] routeEpochs = new long[32];
        public long[] routeEpoch = new long[64];
        public final ChoiceTable routeChoice = new ChoiceTable(64);
        public long[] ownEpoch = new long[64];
        public final ChoiceTable ownChoice = new ChoiceTable(64);
        public long[] freshEpoch = new long[64];
        public final ChoiceTable freshChoice = new ChoiceTable(64);
        public final ChoiceTable scratchChoices;
        public int[] slots = new int[64];

        public Cache(Fleet fleet) {
            this.scratchChoices = new ChoiceTable(Math.max(4, fleet.equivCount));
        }

        void ensureRouteEpochLen(int need) {
            if (routeEpochs.length < need) {
                routeEpochs = Arrays.copyOf(routeEpochs, Math.max(need, routeEpochs.length * 2));
            }
        }

        void ensureSlotsLen(int need) {
            if (slots.length < need) {
                slots = Arrays.copyOf(slots, Math.max(need, slots.length * 2));
            }
        }

        void ensureCapacity(int routesLen, int pCap, int gc, boolean switchCache, boolean useRowCache) {
            if (!useRowCache) return;
            int fNeed = pCap * gc;
            if (freshEpoch.length < fNeed) {
                freshEpoch = Arrays.copyOf(freshEpoch, Math.max(fNeed, freshEpoch.length * 2));
                freshChoice.ensure(fNeed);
            }
            if (switchCache) {
                int need = routesLen * pCap * gc;
                if (routeEpoch.length < need) {
                    routeEpoch = Arrays.copyOf(routeEpoch, Math.max(need, routeEpoch.length * 2));
                    routeChoice.ensure(need);
                }
            } else {
                int need = routesLen * pCap;
                if (ownEpoch.length < need) {
                    ownEpoch = Arrays.copyOf(ownEpoch, Math.max(need, ownEpoch.length * 2));
                    ownChoice.ensure(need);
                }
            }
        }
    }

    /** Reusable scratch buffers for candidate evaluation, disjoint from Cache and RouteInfo. */
    public static final class InsertionState {
        public int[] trial = new int[64];
        public int trialLen = 0;
        public final ChoiceTable top;
        public int topCount = 0;
        public final int[] eligible;
        public int eligibleCount = 0;
        public final int[] needed;
        public int neededCount = 0;
        public final long[] tgMark;
        public final int[] tgList;
        public int tgListCount = 0;
        public long tgStamp = 0L;
        public final FlatVrpRuin.Rng noiseRng = new FlatVrpRuin.Rng(0L);
        public int limit = 1;
        public boolean switchCache = false;
        public RouteInfo[] infos = new RouteInfo[32];
        public int infosAllocated = 0;
        final FlatVrpModel.Score scratchScore = new FlatVrpModel.Score();
        final FlatVrpModel.Score applyScore = new FlatVrpModel.Score();

        public InsertionState(Fleet fleet, int regretK) {
            this.top = new ChoiceTable(Math.max(2, regretK));
            this.eligible = new int[Math.max(1, fleet.equivCount)];
            this.needed = new int[Math.max(1, fleet.equivCount)];
            this.tgMark = new long[Math.max(1, fleet.timing.length)];
            this.tgList = new int[Math.max(1, fleet.timing.length)];
        }

        void ensureTrial(int need) {
            if (trial.length < need) {
                trial = new int[Math.max(need, trial.length * 2)];
            }
        }

        RouteInfo ensureInfo(FlatVrpModel p, Fleet fleet, int idx) {
            if (idx >= infos.length) {
                infos = Arrays.copyOf(infos, Math.max(idx + 1, infos.length * 2));
            }
            while (infosAllocated <= idx) {
                infos[infosAllocated++] = new RouteInfo(p, fleet);
            }
            return infos[idx];
        }
    }

    private static double noise(FlatVrpModel p, InsertionState state) {
        if (p.options.noiseProbability > 0.0 && state.noiseRng.nextDouble() < p.options.noiseProbability) {
            return p.options.noiseLevel * p.maxCost * state.noiseRng.nextDouble();
        }
        return 0.0;
    }

    private static void offer(InsertionState state, int route, int vehicle, int first, int second, double delta) {
        if (delta == Double.MAX_VALUE) return;
        int limit = state.limit;
        ChoiceTable top = state.top;
        int count = state.topCount;
        if (count == limit && top.delta[limit - 1] <= delta) return;
        int i = count;
        if (i == limit) {
            i--;
        } else {
            state.topCount = count + 1;
        }
        while (i > 0 && top.delta[i - 1] > delta) {
            top.copySlot(top, i - 1, i);
            i--;
        }
        top.set(i, route, vehicle, first, second, delta);
    }

    private static int assemble(InsertionState state, int[] stops, int n, int jobFirst, boolean paired, int first, int second) {
        int outLen = n + (paired ? 2 : 1);
        state.ensureTrial(outLen);
        int[] out = state.trial;
        int k = 0;
        for (int i = 0; i <= n; i++) {
            if (i == first) out[k++] = jobFirst;
            if (paired && i == second) out[k++] = jobFirst + 1;
            if (i < n) out[k++] = stops[i];
        }
        state.trialLen = k;
        return k;
    }

    private static boolean isRouteLocked(FlatVrpModel p, FlatVrpModel.Route r) {
        for (int i = 0; i < r.len; i++) {
            if (p.jobLocked[p.visitJob[r.stops[i]]]) return true;
        }
        return false;
    }

    private static void refreshRouteInfo(FlatVrpModel p, Fleet fleet, FlatVrpModel.Route r, RouteInfo info) {
        info.locked = isRouteLocked(p, r);
        if (info.load != null) {
            int nDims = p.nDims;
            Arrays.fill(info.load, 0L);
            for (int i = 0; i < r.len; i++) {
                int j = p.visitJob[r.stops[i]];
                int base = j * nDims;
                for (int d = 0; d < nDims; d++) {
                    info.load[d] += p.jobDemand[base + d];
                }
            }
        }
        if (info.allowedGroup != null) {
            int gc = fleet.equivCount;
            Arrays.fill(info.allowedGroup, true);
            for (int i = 0; i < r.len; i++) {
                int j = p.visitJob[r.stops[i]];
                if (!p.jobHasSkillFilter[j]) continue;
                int base = j * p.nVehicles;
                for (int g = 0; g < gc; g++) {
                    if (info.allowedGroup[g] && !p.jobAllowed[base + fleet.equivRep[g]]) {
                        info.allowedGroup[g] = false;
                    }
                }
            }
        }
        Arrays.fill(info.tgReady, false);
    }

    private static void simpleBaseScore(FlatVrpModel p, int vehicle, int[] stops, int n, FlatVrpModel.Score score) {
        score.reset();
        score.jobs = n;
        score.end = p.vehEarliest[vehicle];
        int last = p.vehStart[vehicle];
        int nLocs = p.nLocs;
        int tbl = p.vehTable[vehicle];
        double[] distances = p.distances;
        double[] times = p.times;
        for (int i = 0; i < n; i++) {
            int visit = stops[i];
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
            }
            double dur = p.visitDuration[visit];
            score.end += dur;
            score.service += dur;
            last = loc;
        }
        if (p.vehClosed[vehicle]) {
            int endLoc = p.vehEnd[vehicle];
            if (last != endLoc) {
                int cell = tbl + last * nLocs + endLoc;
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
            }
        }
        score.ok = true;
    }

    private static void ensureTgRoute(
            FlatVrpModel p, Fleet fleet, FlatVrpModel.Route r, RouteInfo info, int tgIdx,
            FlatVrpSchedule.Workspace w) {
        if (info.tgReady[tgIdx]) return;
        info.tgReady[tgIdx] = true;
        TimingGroup tg = fleet.timing[tgIdx];
        int ownTg = fleet.timingOfEquiv[fleet.equivOf[r.vehicle]];
        if (tgIdx == ownTg) {
            info.tgBase[tgIdx].copyFrom(r.score);
            if (!p.simple && !tg.hasRest) {
                FlatVrpSchedule.fillBounds(p, r.stops, r.len, tg.rep, tg.maxEnd, info.tgBounds[tgIdx]);
            } else {
                info.tgBounds[tgIdx].clear();
            }
            return;
        }
        if (p.simple) {
            simpleBaseScore(p, tg.rep, r.stops, r.len, info.tgBase[tgIdx]);
        } else if (!tg.hasRest) {
            FlatVrpSchedule.evaluateTiming(p, tg.rep, r.stops, r.len, w, fleet.hasMultiWindows, info.tgBase[tgIdx]);
            if (info.tgBase[tgIdx].ok) {
                FlatVrpSchedule.fillBounds(p, r.stops, r.len, tg.rep, tg.maxEnd, info.tgBounds[tgIdx]);
            } else {
                info.tgBounds[tgIdx].clear();
            }
        }
    }

    private static void evalTgRest(
            FlatVrpModel p, Fleet fleet, FlatVrpModel.Route r, int ri, int job, double base,
            int ownG, int[] freeRep, ChoiceTable out, int outOffset,
            InsertionState state, FlatVrpSchedule.Workspace w) {
        int g = state.eligible[0];
        int veh = g == ownG ? r.vehicle : (freeRep[g] >= 0 ? freeRep[g] : fleet.equivRep[g]);
        int n = r.len;
        int jFirst = p.jobFirst[job];
        boolean paired = p.jobPaired[job];
        double bestDelta = Double.MAX_VALUE;
        int bestFirst = 0;
        int bestSecond = 0;
        FlatVrpModel.Score sc = state.scratchScore;
        for (int first = 0; first <= n; first++) {
            int last = paired ? n : first;
            for (int second = first; second <= last; second++) {
                int len = assemble(state, r.stops, n, jFirst, paired, first, second);
                FlatVrpSchedule.evaluate(p, veh, state.trial, len, w, false, sc);
                if (!sc.ok) continue;
                double delta = FlatVrpSchedule.routeCost(p, veh, sc) - base + noise(p, state);
                if (delta < bestDelta) {
                    bestDelta = delta;
                    bestFirst = first;
                    bestSecond = second;
                }
            }
        }
        if (bestDelta < Double.MAX_VALUE) {
            out.set(outOffset + g, ri, veh, bestFirst, bestSecond, bestDelta);
        }
    }

    private static void evalTgSimple(
            FlatVrpModel p, Fleet fleet, FlatVrpModel.Route r, int ri,
            FlatVrpModel.Score tgBase, TimingGroup tg, int job, double base, double jobExtra,
            ChoiceTable out, int outOffset, InsertionState state, FlatVrpSchedule.Workspace w) {
        int rep = tg.rep;
        int visit = p.jobFirst[job];
        int visitLoc = p.visitLoc[visit];
        double visitDur = p.visitDuration[visit];
        int n = r.len;
        int[] stops = r.stops;
        int prev = p.vehStart[rep];
        int endLoc = p.vehEnd[rep];
        boolean closed = p.vehClosed[rep];
        int nLocs = p.nLocs;
        int tbl = p.vehTable[rep];
        double[] distances = p.distances;
        double[] times = p.times;
        int[] visitLocArr = p.visitLoc;

        int k = state.eligibleCount;
        int[] elig = state.eligible;
        double baseDist = tgBase.distance;
        double baseDriving = tgBase.driving;
        double baseEnd = tgBase.end;
        double baseService = tgBase.service;

        if (k == 1 || tg.samePricing) {
            int g0 = elig[0];
            double fixed = fleet.pFixed[g0];
            double distRate = fleet.pDistRate[g0];
            double timeRate = fleet.pTimeRate[g0];
            double svcRate = fleet.pServiceRate[g0];
            double maxDist = fleet.pMaxDist[g0];
            double maxEnd = fleet.pMaxEnd[g0];
            int gRep = fleet.equivRep[g0];
            boolean zeroTS = tg.zeroTimeService;
            double bestDelta = Double.MAX_VALUE;
            int bestPos = 0;

            for (int i = 0; i <= n; i++) {
                boolean isLast = i == n;
                int next = isLast ? endLoc : visitLocArr[stops[i]];
                int from = prev;
                prev = next;

                double ad = 0.0, at = 0.0;
                if (from != visitLoc) {
                    int c = tbl + from * nLocs + visitLoc;
                    at = times[c];
                    if (at < 0.0) continue;
                    ad = distances[c];
                }
                double bd = 0.0, bt = 0.0, od = 0.0, ot = 0.0;
                if (!isLast || closed) {
                    if (visitLoc != next) {
                        int c = tbl + visitLoc * nLocs + next;
                        bt = times[c];
                        if (bt < 0.0) continue;
                        bd = distances[c];
                    }
                    if (from != next) {
                        int c = tbl + from * nLocs + next;
                        ot = times[c];
                        od = distances[c];
                    }
                }
                double newDist = baseDist + ad + bd - od;
                double dt = at + bt - ot;
                double newDriving = baseDriving + dt;
                double newEnd = baseEnd + dt + visitDur;
                double newService = baseService + visitDur;
                double tol = 1.0e-12 * (1.0 + newEnd + newDist + baseDist + baseEnd);
                double endTol = tol * 2.0;
                double jitter = noise(p, state);
                double rc;
                if (newDist + tol < maxDist && newEnd + endTol < maxEnd) {
                    double vc = zeroTS
                            ? (newDist * distRate)
                            : (newDist * distRate + newDriving * timeRate + newService * svcRate);
                    rc = fixed + vc + jobExtra;
                } else if (newDist - tol > maxDist || newEnd - endTol > maxEnd) {
                    continue;
                } else {
                    int len = assemble(state, stops, n, visit, false, i, i);
                    FlatVrpSchedule.evaluate(p, gRep, state.trial, len, w, false, state.scratchScore);
                    if (!state.scratchScore.ok) continue;
                    rc = FlatVrpSchedule.routeCost(p, gRep, state.scratchScore);
                }
                double delta = rc - base + jitter;
                if (delta < bestDelta) {
                    bestDelta = delta;
                    bestPos = i;
                }
            }
            if (bestDelta < Double.MAX_VALUE) {
                for (int idx = 0; idx < k; idx++) {
                    int g = elig[idx];
                    out.set(outOffset + g, ri, fleet.equivRep[g], bestPos, bestPos, bestDelta);
                }
            }
            return;
        }

        boolean zeroTS = tg.zeroTimeService;
        for (int i = 0; i <= n; i++) {
            boolean isLast = i == n;
            int next = isLast ? endLoc : visitLocArr[stops[i]];
            int from = prev;
            prev = next;

            double ad = 0.0, at = 0.0;
            if (from != visitLoc) {
                int c = tbl + from * nLocs + visitLoc;
                at = times[c];
                if (at < 0.0) continue;
                ad = distances[c];
            }
            double bd = 0.0, bt = 0.0, od = 0.0, ot = 0.0;
            if (!isLast || closed) {
                if (visitLoc != next) {
                    int c = tbl + visitLoc * nLocs + next;
                    bt = times[c];
                    if (bt < 0.0) continue;
                    bd = distances[c];
                }
                if (from != next) {
                    int c = tbl + from * nLocs + next;
                    ot = times[c];
                    od = distances[c];
                }
            }
            double newDist = baseDist + ad + bd - od;
            double dt = at + bt - ot;
            double newDriving = baseDriving + dt;
            double newEnd = baseEnd + dt + visitDur;
            double newService = baseService + visitDur;
            double tol = 1.0e-12 * (1.0 + newEnd + newDist + baseDist + baseEnd);
            double distHi = newDist + tol;
            double distLo = newDist - tol;
            double endTol = tol * 2.0;
            double endHi = newEnd + endTol;
            double endLo = newEnd - endTol;
            boolean assembled = false;
            int trialLen = 0;
            double jitter = noise(p, state);

            for (int idx = 0; idx < k; idx++) {
                int g = elig[idx];
                double maxDist = fleet.pMaxDist[g];
                double maxEnd = fleet.pMaxEnd[g];
                double rc;
                if (distHi < maxDist && endHi < maxEnd) {
                    double vc = zeroTS
                            ? (newDist * fleet.pDistRate[g])
                            : (newDist * fleet.pDistRate[g] + newDriving * fleet.pTimeRate[g] + newService * fleet.pServiceRate[g]);
                    rc = fleet.pFixed[g] + vc + jobExtra;
                } else if (distLo > maxDist || endLo > maxEnd) {
                    continue;
                } else {
                    if (!assembled) {
                        trialLen = assemble(state, stops, n, visit, false, i, i);
                        assembled = true;
                    }
                    int gRep = fleet.equivRep[g];
                    FlatVrpSchedule.evaluate(p, gRep, state.trial, trialLen, w, false, state.scratchScore);
                    if (!state.scratchScore.ok) continue;
                    rc = FlatVrpSchedule.routeCost(p, gRep, state.scratchScore);
                }
                double delta = rc - base + jitter;
                int slot = outOffset + g;
                if (delta < out.delta[slot]) {
                    out.set(slot, ri, fleet.equivRep[g], i, i, delta);
                }
            }
        }
    }

    private static void evalTgMonotone(
            FlatVrpModel p, Fleet fleet, FlatVrpModel.Route r, int ri,
            FlatVrpModel.Score tgBase, FlatVrpSchedule.Bounds bArr, TimingGroup tg,
            int job, double base, double jobExtra,
            ChoiceTable out, int outOffset, InsertionState state, FlatVrpSchedule.Workspace w) {
        int rep = tg.rep;
        double tgMaxEnd = tg.maxEnd;
        boolean zeroTS = tg.zeroTimeService;
        int visit = p.jobFirst[job];
        int visitLoc = p.visitLoc[visit];
        double visitDur = p.visitDuration[visit];
        int n = r.len;
        int[] stops = r.stops;
        int prev = p.vehStart[rep];
        int endLoc = p.vehEnd[rep];
        boolean closed = p.vehClosed[rep];
        int nLocs = p.nLocs;
        int tbl = p.vehTable[rep];
        double[] distances = p.distances;
        double[] times = p.times;
        int[] visitLocArr = p.visitLoc;
        double[] departures = bArr.departures;
        double[] latest = bArr.latest;

        int k = state.eligibleCount;
        int[] elig = state.eligible;
        double baseDist = tgBase.distance;
        double baseDriving = tgBase.driving;
        double baseService = tgBase.service;
        boolean hasTw = p.visitTwCount[visit] > 0;
        double twS = hasTw ? p.twStart[p.visitTwOffset[visit]] : 0.0;
        double twE = hasTw ? p.twEnd[p.visitTwOffset[visit]] : FlatVrpModel.UNLIMITED;

        if (k == 1 || tg.samePricing) {
            int g0 = elig[0];
            double fixed = fleet.pFixed[g0];
            double distRate = fleet.pDistRate[g0];
            double timeRate = fleet.pTimeRate[g0];
            double svcRate = fleet.pServiceRate[g0];
            double maxDist = fleet.pMaxDist[g0];
            int gRep = fleet.equivRep[g0];
            double bestDelta = Double.MAX_VALUE;
            int bestPos = 0;

            for (int i = 0; i <= n; i++) {
                boolean isLast = i == n;
                int next = isLast ? endLoc : visitLocArr[stops[i]];
                int from = prev;
                prev = next;

                double ad = 0.0, at = 0.0;
                if (from != visitLoc) {
                    int c = tbl + from * nLocs + visitLoc;
                    at = times[c];
                    if (at < 0.0) continue;
                    ad = distances[c];
                }
                double arr = departures[i] + at;
                double start;
                if (hasTw) {
                    if (arr > twE) continue;
                    start = arr < twS ? twS : arr;
                } else {
                    start = arr;
                }
                double bd = 0.0, bt = 0.0;
                if (!isLast || closed) {
                    if (visitLoc != next) {
                        int c = tbl + visitLoc * nLocs + next;
                        bt = times[c];
                        if (bt < 0.0) continue;
                        bd = distances[c];
                    }
                }
                double endAfter = start + visitDur + bt;
                double lat = latest[i];
                double tolT = 1.0e-12 * (1.0 + endAfter + lat);
                if (endAfter > lat + tolT) continue;
                boolean assembled = false;
                int trialLen = 0;
                if (Math.abs(endAfter - lat) <= tolT) {
                    trialLen = assemble(state, stops, n, visit, false, i, i);
                    assembled = true;
                    FlatVrpSchedule.evaluateTiming(p, rep, state.trial, trialLen, w, false, state.scratchScore);
                    if (!state.scratchScore.ok || state.scratchScore.end > tgMaxEnd) continue;
                }
                double od = 0.0, ot = 0.0;
                if ((!isLast || closed) && from != next) {
                    int c = tbl + from * nLocs + next;
                    od = distances[c];
                    ot = times[c];
                }
                double newDist = baseDist + ad + bd - od;
                double newDriving = baseDriving + at + bt - ot;
                double newService = baseService + visitDur;
                double tolD = 1.0e-12 * (1.0 + newDist + baseDist);
                double jitter = noise(p, state);
                double rc;
                if (newDist + tolD < maxDist) {
                    double vc = zeroTS
                            ? (newDist * distRate)
                            : (newDist * distRate + newDriving * timeRate + newService * svcRate);
                    rc = fixed + vc + jobExtra;
                } else if (newDist - tolD > maxDist) {
                    continue;
                } else {
                    if (!assembled) trialLen = assemble(state, stops, n, visit, false, i, i);
                    FlatVrpSchedule.evaluate(p, gRep, state.trial, trialLen, w, false, state.scratchScore);
                    if (!state.scratchScore.ok) continue;
                    rc = FlatVrpSchedule.routeCost(p, gRep, state.scratchScore);
                }
                double delta = rc - base + jitter;
                if (delta < bestDelta) {
                    bestDelta = delta;
                    bestPos = i;
                }
            }
            if (bestDelta < Double.MAX_VALUE) {
                for (int idx = 0; idx < k; idx++) {
                    int g = elig[idx];
                    out.set(outOffset + g, ri, fleet.equivRep[g], bestPos, bestPos, bestDelta);
                }
            }
            return;
        }

        for (int i = 0; i <= n; i++) {
            boolean isLast = i == n;
            int next = isLast ? endLoc : visitLocArr[stops[i]];
            int from = prev;
            prev = next;

            double ad = 0.0, at = 0.0;
            if (from != visitLoc) {
                int c = tbl + from * nLocs + visitLoc;
                at = times[c];
                if (at < 0.0) continue;
                ad = distances[c];
            }
            double arr = departures[i] + at;
            double start;
            if (hasTw) {
                if (arr > twE) continue;
                start = arr < twS ? twS : arr;
            } else {
                start = arr;
            }
            double bd = 0.0, bt = 0.0;
            if (!isLast || closed) {
                if (visitLoc != next) {
                    int c = tbl + visitLoc * nLocs + next;
                    bt = times[c];
                    if (bt < 0.0) continue;
                    bd = distances[c];
                }
            }
            double endAfter = start + visitDur + bt;
            double lat = latest[i];
            double tolT = 1.0e-12 * (1.0 + endAfter + lat);
            if (endAfter > lat + tolT) continue;
            boolean assembled = false;
            int trialLen = 0;
            if (Math.abs(endAfter - lat) <= tolT) {
                trialLen = assemble(state, stops, n, visit, false, i, i);
                assembled = true;
                FlatVrpSchedule.evaluateTiming(p, rep, state.trial, trialLen, w, false, state.scratchScore);
                if (!state.scratchScore.ok || state.scratchScore.end > tgMaxEnd) continue;
            }
            double od = 0.0, ot = 0.0;
            if ((!isLast || closed) && from != next) {
                int c = tbl + from * nLocs + next;
                od = distances[c];
                ot = times[c];
            }
            double newDist = baseDist + ad + bd - od;
            double newDriving = baseDriving + at + bt - ot;
            double newService = baseService + visitDur;
            double tolD = 1.0e-12 * (1.0 + newDist + baseDist);
            double distHi = newDist + tolD;
            double distLo = newDist - tolD;
            double jitter = noise(p, state);

            for (int idx = 0; idx < k; idx++) {
                int g = elig[idx];
                double maxDist = fleet.pMaxDist[g];
                double rc;
                if (distHi < maxDist) {
                    double vc = zeroTS
                            ? (newDist * fleet.pDistRate[g])
                            : (newDist * fleet.pDistRate[g] + newDriving * fleet.pTimeRate[g] + newService * fleet.pServiceRate[g]);
                    rc = fleet.pFixed[g] + vc + jobExtra;
                } else if (distLo > maxDist) {
                    continue;
                } else {
                    if (!assembled) {
                        trialLen = assemble(state, stops, n, visit, false, i, i);
                        assembled = true;
                    }
                    int gRep = fleet.equivRep[g];
                    FlatVrpSchedule.evaluate(p, gRep, state.trial, trialLen, w, false, state.scratchScore);
                    if (!state.scratchScore.ok) continue;
                    rc = FlatVrpSchedule.routeCost(p, gRep, state.scratchScore);
                }
                double delta = rc - base + jitter;
                int slot = outOffset + g;
                if (delta < out.delta[slot]) {
                    out.set(slot, ri, fleet.equivRep[g], i, i, delta);
                }
            }
        }
    }

    private static void evalTgGeneral(
            FlatVrpModel p, Fleet fleet, FlatVrpModel.Route r, int ri,
            FlatVrpSchedule.Bounds bArr, int rep, int job, double base,
            ChoiceTable out, int outOffset, InsertionState state, FlatVrpSchedule.Workspace w) {
        int n = r.len;
        int jFirst = p.jobFirst[job];
        boolean paired = p.jobPaired[job];
        boolean prune = bArr.len > 0 && p.visitLoc[jFirst] >= 0 && (!paired || !p.isMatrix);
        int k = state.eligibleCount;
        int[] elig = state.eligible;
        int nDims = p.nDims;
        FlatVrpModel.Score sc = state.scratchScore;

        for (int first = 0; first <= n; first++) {
            if (prune && !FlatVrpSchedule.fitsFor(p, r.stops, n, rep, bArr, jFirst, first)) continue;
            int last = paired ? n : first;
            for (int second = first; second <= last; second++) {
                if (prune && paired && !FlatVrpSchedule.fitsFor(p, r.stops, n, rep, bArr, jFirst + 1, second)) continue;
                int len = assemble(state, r.stops, n, jFirst, paired, first, second);
                FlatVrpSchedule.evaluateTiming(p, rep, state.trial, len, w, fleet.hasMultiWindows, sc);
                if (!sc.ok) continue;
                double scN = sc.jobs;
                double scExtra = sc.penalty + FlatVrpSchedule.shortfall(p, sc.jobs) + p.options.balance * scN * scN;
                double jitter = noise(p, state);
                for (int idx = 0; idx < k; idx++) {
                    int g = elig[idx];
                    if (sc.jobs > fleet.pMaxJobs[g] || sc.distance > fleet.pMaxDist[g]
                            || sc.end > fleet.pLatest[g] || sc.end - fleet.pEarliest[g] > fleet.pMaxDur[g]) {
                        continue;
                    }
                    int gRep = fleet.equivRep[g];
                    int capBase = gRep * nDims;
                    boolean fitsCap = true;
                    for (int d = 0; d < nDims; d++) {
                        if (w.peakLoad[d] > p.vehCap[capBase + d]) {
                            fitsCap = false;
                            break;
                        }
                    }
                    if (!fitsCap) continue;
                    double vc = sc.distance * fleet.pDistRate[g] + sc.driving * fleet.pTimeRate[g]
                            + sc.waiting * fleet.pWaitRate[g] + (sc.service + sc.rest) * fleet.pServiceRate[g];
                    double fixed = sc.jobs > 0 ? fleet.pFixed[g] : 0.0;
                    double delta = fixed + vc + scExtra - base + jitter;
                    int slot = outOffset + g;
                    if (delta < out.delta[slot]) {
                        out.set(slot, ri, gRep, first, second, delta);
                    }
                }
            }
        }
    }

    private static void evalTimingGroup(
            FlatVrpModel p, Fleet fleet, FlatVrpModel.Route r, int ri, RouteInfo info,
            int tgIdx, int job, double base, int ownG, int[] freeRep,
            ChoiceTable out, int outOffset, InsertionState state, FlatVrpSchedule.Workspace w) {
        int eligCount = 0;
        boolean monotone = p.simple || fleet.monotoneWindowed;
        int nDims = p.nDims;
        int demBase = job * nDims;
        for (int idx = 0; idx < state.neededCount; idx++) {
            int g = state.needed[idx];
            out.clearSlot(outOffset + g);
            if (info.allowedGroup != null && !info.allowedGroup[g]) continue;
            int gRep = fleet.equivRep[g];
            if (!p.isJobAllowed(job, gRep)) continue;
            if (r.score.jobs + 1 > fleet.pMaxJobs[g]) continue;
            if (monotone) {
                int capBase = gRep * nDims;
                boolean fitsCap = true;
                for (int d = 0; d < nDims; d++) {
                    if (info.load[d] + p.jobDemand[demBase + d] > p.vehCap[capBase + d]) {
                        fitsCap = false;
                        break;
                    }
                }
                if (!fitsCap) continue;
            }
            state.eligible[eligCount++] = g;
        }
        state.eligibleCount = eligCount;
        if (eligCount == 0) return;

        TimingGroup tg = fleet.timing[tgIdx];
        if (tg.hasRest) {
            evalTgRest(p, fleet, r, ri, job, base, ownG, freeRep, out, outOffset, state, w);
            return;
        }
        ensureTgRoute(p, fleet, r, info, tgIdx, w);
        FlatVrpModel.Score tgBase = info.tgBase[tgIdx];
        int newJobs = tgBase.jobs + 1;
        double nj = newJobs;
        double jobExtra = FlatVrpSchedule.shortfall(p, newJobs) + p.options.balance * nj * nj;

        if (p.simple && tgBase.ok) {
            evalTgSimple(p, fleet, r, ri, tgBase, tg, job, base, jobExtra, out, outOffset, state, w);
            return;
        }
        FlatVrpSchedule.Bounds bArr = info.tgBounds[tgIdx];
        if (fleet.monotoneWindowed && tg.sameEnd && tg.zeroWaiting && tgBase.ok && bArr.len > 0) {
            evalTgMonotone(p, fleet, r, ri, tgBase, bArr, tg, job, base, jobExtra, out, outOffset, state, w);
            return;
        }
        evalTgGeneral(p, fleet, r, ri, bArr, tg.rep, job, base, out, outOffset, state, w);
    }

    private static void evalEmptyTimingGroup(
            FlatVrpModel p, Fleet fleet, FlatVrpPolicy policy, int ri, int tgIdx, int job,
            ChoiceTable out, int outOffset, InsertionState state, FlatVrpSchedule.Workspace w) {
        int eligCount = 0;
        int nDims = p.nDims;
        int demBase = job * nDims;
        for (int idx = 0; idx < state.neededCount; idx++) {
            int g = state.needed[idx];
            out.clearSlot(outOffset + g);
            int gRep = fleet.equivRep[g];
            if (!p.isJobAllowed(job, gRep)) continue;
            if (fleet.pMaxJobs[g] == 0) continue;
            int capBase = gRep * nDims;
            boolean fitsCap = true;
            for (int d = 0; d < nDims; d++) {
                if (p.jobDemand[demBase + d] > p.vehCap[capBase + d]) {
                    fitsCap = false;
                    break;
                }
            }
            if (!fitsCap) continue;
            state.eligible[eligCount++] = g;
        }
        state.eligibleCount = eligCount;
        if (eligCount == 0) return;

        TimingGroup tg = fleet.timing[tgIdx];
        int jFirst = p.jobFirst[job];
        boolean paired = p.jobPaired[job];
        int len = assemble(state, state.trial, 0, jFirst, paired, 0, 0);
        FlatVrpModel.Score sc = state.scratchScore;

        if (tg.hasRest) {
            int g = state.eligible[0];
            int gv = fleet.equivRep[g];
            FlatVrpSchedule.evaluate(p, gv, state.trial, len, w, false, sc);
            if (!sc.ok) return;
            double prev = p.infinite ? 0.0 : FlatVrpSchedule.shortfall(p, 0);
            double base = prev - policy.insertionCostEmpty(p, gv);
            out.set(outOffset + g, ri, gv, 0, 0, FlatVrpSchedule.routeCost(p, gv, sc) - base);
            return;
        }
        FlatVrpSchedule.evaluateTiming(p, tg.rep, state.trial, len, w, fleet.hasMultiWindows, sc);
        if (!sc.ok) return;
        double scN = sc.jobs;
        double scExtra = sc.penalty + FlatVrpSchedule.shortfall(p, sc.jobs) + p.options.balance * scN * scN;
        double emptyPrev = p.infinite ? 0.0 : FlatVrpSchedule.shortfall(p, 0);

        for (int idx = 0; idx < eligCount; idx++) {
            int g = state.eligible[idx];
            if (sc.jobs > fleet.pMaxJobs[g] || sc.distance > fleet.pMaxDist[g]
                    || sc.end > fleet.pLatest[g] || sc.end - fleet.pEarliest[g] > fleet.pMaxDur[g]) {
                continue;
            }
            int gRep = fleet.equivRep[g];
            int capBase = gRep * nDims;
            boolean fitsCap = true;
            for (int d = 0; d < nDims; d++) {
                if (w.peakLoad[d] > p.vehCap[capBase + d]) {
                    fitsCap = false;
                    break;
                }
            }
            if (!fitsCap) continue;
            double base = emptyPrev - policy.insertionCostEmpty(p, gRep);
            double vc = sc.distance * fleet.pDistRate[g] + sc.driving * fleet.pTimeRate[g]
                    + sc.waiting * fleet.pWaitRate[g] + (sc.service + sc.rest) * fleet.pServiceRate[g];
            double fixed = sc.jobs > 0 ? fleet.pFixed[g] : 0.0;
            out.set(outOffset + g, ri, gRep, 0, 0, fixed + vc + scExtra - base);
        }
    }

    private static double regretScore(FlatVrpModel p, int job, ChoiceTable top, int topCount) {
        double bestDelta = top.delta[0];
        double value;
        if (topCount == 1) {
            value = 2147483647.0 - bestDelta;
        } else {
            value = 0.0;
            for (int i = 1; i < topCount; i++) {
                value += top.delta[i] - bestDelta;
            }
        }
        int bestVeh = top.vehicle[0];
        int vStart = p.vehStart[bestVeh];
        int vEnd = p.vehEnd[bestVeh];
        double far = 0.0;
        double width = FlatVrpModel.UNLIMITED;
        int n = p.jobPaired[job] ? 2 : 1;
        int first = p.jobFirst[job];
        for (int k = 0; k < n; k++) {
            int visit = first + k;
            int loc = p.visitLoc[visit];
            double d1 = p.legDistance(bestVeh, vStart, loc);
            if (d1 > far) far = d1;
            if (vEnd != vStart) {
                double d2 = p.legDistance(bestVeh, vEnd, loc);
                if (d2 > far) far = d2;
            }
            int twCount = p.visitTwCount[visit];
            if (twCount > 0) {
                int off = p.visitTwOffset[visit];
                double widest = 0.0;
                for (int t = 0; t < twCount; t++) {
                    double w = p.twEnd[off + t] - p.twStart[off + t];
                    if (w > widest) widest = w;
                }
                if (widest < width) width = widest;
            }
        }
        return (11 - p.jobPriority[job]) * value + 0.05 * far - Math.min(0.1 * width, 100000.0);
    }

    private static void collectFreeGroups(FlatVrpModel p, Fleet fleet, FlatVrpModel.Route[] routes, int routeCount, FreePool pool) {
        int gc = fleet.equivCount;
        pool.groupCount = 0;
        if (p.infinite) {
            for (int g = 0; g < gc; g++) {
                pool.rep[g] = fleet.equivRep[g];
                pool.groups[pool.groupCount++] = g;
            }
            return;
        }
        Arrays.fill(pool.used, false);
        for (int i = 0; i < routeCount; i++) {
            pool.used[routes[i].vehicle] = true;
        }
        Arrays.fill(pool.rep, -1);
        for (int v = 0; v < p.nVehicles; v++) {
            if (pool.used[v]) continue;
            int g = fleet.equivOf[v];
            if (pool.rep[g] < 0) {
                pool.rep[g] = v;
                pool.groups[pool.groupCount++] = g;
            }
        }
    }

    private static void markTiming(Fleet fleet, int g, InsertionState state) {
        int tg = fleet.timingOfEquiv[g];
        if (state.tgMark[tg] != state.tgStamp) {
            state.tgMark[tg] = state.tgStamp;
            state.tgList[state.tgListCount++] = tg;
        }
    }

    private static void choicesCachedSwitches(
            FlatVrpModel p, Fleet fleet, FlatVrpPolicy policy,
            FlatVrpModel.Route[] routes, int routeCount, FreePool pool,
            int job, int slot, int pCap, Cache cache, InsertionState state, FlatVrpSchedule.Workspace w) {
        int gc = fleet.equivCount;
        int rowStride = pCap * gc;
        for (int i = 0; i < routeCount; i++) {
            FlatVrpModel.Route r = routes[i];
            int ownG = fleet.equivOf[r.vehicle];
            RouteInfo info = state.infos[i];
            boolean canSwitch = p.options.vehicleSwitch && pool.groupCount > 0 && !info.locked;
            double base = FlatVrpSchedule.routeCost(p, r.vehicle, r.score) - policy.insertionCost(p, r);
            long ep = cache.routeEpochs[i];
            int offset = i * rowStride + slot * gc;

            state.tgStamp++;
            state.tgListCount = 0;
            if (cache.routeEpoch[offset + ownG] != ep) markTiming(fleet, ownG, state);
            if (canSwitch) {
                for (int gi = 0; gi < pool.groupCount; gi++) {
                    int g = pool.groups[gi];
                    if (g != ownG && cache.routeEpoch[offset + g] != ep) markTiming(fleet, g, state);
                }
            }
            for (int ti = 0; ti < state.tgListCount; ti++) {
                int tgIdx = state.tgList[ti];
                TimingGroup tg = fleet.timing[tgIdx];
                int nCount = 0;
                for (int m = 0; m < tg.memberCount; m++) {
                    int g = tg.members[m];
                    if (cache.routeEpoch[offset + g] != ep
                            && (g == ownG || (canSwitch && pool.rep[g] >= 0))) {
                        state.needed[nCount++] = g;
                    }
                }
                state.neededCount = nCount;
                if (nCount > 0) {
                    evalTimingGroup(p, fleet, r, i, info, tgIdx, job, base, ownG, pool.rep,
                            cache.routeChoice, offset, state, w);
                    for (int k = 0; k < nCount; k++) {
                        cache.routeEpoch[offset + state.needed[k]] = ep;
                    }
                }
            }

            int bestIdx = offset + ownG;
            double bestDelta = cache.routeChoice.delta[bestIdx];
            int bestVeh = r.vehicle;
            int bestFirst = cache.routeChoice.first[bestIdx];
            int bestSecond = cache.routeChoice.second[bestIdx];
            if (canSwitch) {
                for (int gi = 0; gi < pool.groupCount; gi++) {
                    int g = pool.groups[gi];
                    if (g == ownG) continue;
                    int idx = offset + g;
                    double d = cache.routeChoice.delta[idx];
                    if (d < bestDelta) {
                        bestDelta = d;
                        bestVeh = pool.rep[g];
                        bestFirst = cache.routeChoice.first[idx];
                        bestSecond = cache.routeChoice.second[idx];
                    }
                }
            }
            offer(state, i, bestVeh, bestFirst, bestSecond, bestDelta);
        }
    }

    private static void choicesUncachedSwitches(
            FlatVrpModel p, Fleet fleet, FlatVrpPolicy policy,
            FlatVrpModel.Route[] routes, int routeCount, FreePool pool,
            int job, int slot, int pCap, boolean useRowCache,
            Cache cache, InsertionState state, FlatVrpSchedule.Workspace w) {
        for (int i = 0; i < routeCount; i++) {
            FlatVrpModel.Route r = routes[i];
            int ownG = fleet.equivOf[r.vehicle];
            RouteInfo info = state.infos[i];
            boolean canSwitch = p.options.vehicleSwitch && pool.groupCount > 0 && !info.locked;
            double base = FlatVrpSchedule.routeCost(p, r.vehicle, r.score) - policy.insertionCost(p, r);
            long ep = cache.routeEpochs[i];
            int ownCell = i * pCap + slot;
            boolean needOwn = !useRowCache || cache.ownEpoch[ownCell] != ep;

            state.tgStamp++;
            state.tgListCount = 0;
            if (needOwn) markTiming(fleet, ownG, state);
            if (canSwitch) {
                for (int gi = 0; gi < pool.groupCount; gi++) {
                    int g = pool.groups[gi];
                    if (g != ownG) markTiming(fleet, g, state);
                }
            }
            for (int ti = 0; ti < state.tgListCount; ti++) {
                int tgIdx = state.tgList[ti];
                TimingGroup tg = fleet.timing[tgIdx];
                int nCount = 0;
                for (int m = 0; m < tg.memberCount; m++) {
                    int g = tg.members[m];
                    if ((g == ownG && needOwn) || (canSwitch && g != ownG && pool.rep[g] >= 0)) {
                        state.needed[nCount++] = g;
                    }
                }
                state.neededCount = nCount;
                if (nCount > 0) {
                    evalTimingGroup(p, fleet, r, i, info, tgIdx, job, base, ownG, pool.rep,
                            cache.scratchChoices, 0, state, w);
                }
            }

            if (needOwn && useRowCache) {
                double d = cache.scratchChoices.delta[ownG];
                cache.ownChoice.set(ownCell, i, r.vehicle,
                        cache.scratchChoices.first[ownG], cache.scratchChoices.second[ownG], d);
                cache.ownEpoch[ownCell] = ep;
            }
            double bestDelta;
            int bestVeh = r.vehicle;
            int bestFirst;
            int bestSecond;
            if (useRowCache) {
                bestDelta = cache.ownChoice.delta[ownCell];
                bestFirst = cache.ownChoice.first[ownCell];
                bestSecond = cache.ownChoice.second[ownCell];
            } else {
                bestDelta = cache.scratchChoices.delta[ownG];
                bestFirst = cache.scratchChoices.first[ownG];
                bestSecond = cache.scratchChoices.second[ownG];
            }
            if (canSwitch) {
                for (int gi = 0; gi < pool.groupCount; gi++) {
                    int g = pool.groups[gi];
                    if (g == ownG) continue;
                    double d = cache.scratchChoices.delta[g];
                    if (d < bestDelta) {
                        bestDelta = d;
                        bestVeh = pool.rep[g];
                        bestFirst = cache.scratchChoices.first[g];
                        bestSecond = cache.scratchChoices.second[g];
                    }
                }
            }
            offer(state, i, bestVeh, bestFirst, bestSecond, bestDelta);
        }
    }

    private static void choicesFast(
            FlatVrpModel p, Fleet fleet, FlatVrpPolicy policy,
            FlatVrpModel.Route[] routes, int routeCount, FreePool pool,
            int job, int slot, int pCap, long freshEp, boolean useRowCache,
            Cache cache, InsertionState state, FlatVrpSchedule.Workspace w) {
        state.topCount = 0;
        int gc = fleet.equivCount;
        if (useRowCache && state.switchCache) {
            choicesCachedSwitches(p, fleet, policy, routes, routeCount, pool, job, slot, pCap, cache, state, w);
        } else {
            choicesUncachedSwitches(p, fleet, policy, routes, routeCount, pool, job, slot, pCap, useRowCache, cache, state, w);
        }
        if (pool.groupCount == 0) return;

        int fOffset = useRowCache ? slot * gc : 0;
        state.tgStamp++;
        state.tgListCount = 0;
        for (int gi = 0; gi < pool.groupCount; gi++) {
            int g = pool.groups[gi];
            if (!useRowCache || cache.freshEpoch[fOffset + g] != freshEp) {
                markTiming(fleet, g, state);
            }
        }
        for (int ti = 0; ti < state.tgListCount; ti++) {
            int tgIdx = state.tgList[ti];
            TimingGroup tg = fleet.timing[tgIdx];
            int nCount = 0;
            for (int m = 0; m < tg.memberCount; m++) {
                int g = tg.members[m];
                if (pool.rep[g] >= 0 && (!useRowCache || cache.freshEpoch[fOffset + g] != freshEp)) {
                    state.needed[nCount++] = g;
                }
            }
            state.neededCount = nCount;
            if (nCount > 0) {
                if (useRowCache) {
                    evalEmptyTimingGroup(p, fleet, policy, routeCount, tgIdx, job, cache.freshChoice, fOffset, state, w);
                    for (int k = 0; k < nCount; k++) {
                        cache.freshEpoch[fOffset + state.needed[k]] = freshEp;
                    }
                } else {
                    evalEmptyTimingGroup(p, fleet, policy, routeCount, tgIdx, job, cache.scratchChoices, 0, state, w);
                }
            }
        }

        double freshDelta = Double.MAX_VALUE;
        int freshVeh = 0;
        ChoiceTable src = useRowCache ? cache.freshChoice : cache.scratchChoices;
        for (int gi = 0; gi < pool.groupCount; gi++) {
            int g = pool.groups[gi];
            double d = src.delta[fOffset + g];
            if (d < freshDelta) {
                freshDelta = d;
                freshVeh = pool.rep[g];
            }
        }
        if (freshDelta < Double.MAX_VALUE) {
            freshDelta += noise(p, state);
            offer(state, routeCount, freshVeh, 0, 0, freshDelta);
        }
    }

    private static void syncRouteState(FlatVrpModel p, Fleet fleet, FlatVrpModel.Route r, int idx, InsertionState state, Cache cache) {
        RouteInfo info = state.ensureInfo(p, fleet, idx);
        refreshRouteInfo(p, fleet, r, info);
        cache.epoch++;
        cache.ensureRouteEpochLen(idx + 1);
        cache.routeEpochs[idx] = cache.epoch;
    }

    private static boolean applyChoice(
            FlatVrpModel p, FlatVrpModel.Solution sol, int job,
            int routeIdx, int vehicle, int first, int second,
            InsertionState state, FlatVrpSchedule.Workspace w) {
        int jFirst = p.jobFirst[job];
        boolean paired = p.jobPaired[job];
        int newLen;
        if (routeIdx < sol.routeCount) {
            FlatVrpModel.Route existing = sol.routes[routeIdx];
            newLen = assemble(state, existing.stops, existing.len, jFirst, paired, first, second);
        } else {
            state.ensureTrial(2);
            state.trial[0] = jFirst;
            newLen = 1;
            if (paired) state.trial[newLen++] = jFirst + 1;
        }
        FlatVrpSchedule.evaluate(p, vehicle, state.trial, newLen, w, false, state.applyScore);
        if (!state.applyScore.ok) return false;

        if (routeIdx == sol.routeCount) {
            if (sol.routeCount == sol.routes.length) {
                sol.routes = Arrays.copyOf(sol.routes, sol.routes.length * 2);
            }
            FlatVrpModel.Route nr = sol.routes[sol.routeCount];
            if (nr == null) {
                nr = new FlatVrpModel.Route(vehicle, newLen);
                sol.routes[sol.routeCount] = nr;
            } else {
                nr.vehicle = vehicle;
                nr.ensureCapacity(newLen);
            }
            System.arraycopy(state.trial, 0, nr.stops, 0, newLen);
            nr.len = newLen;
            nr.score.copyFrom(state.applyScore);
            sol.routeCount++;
        } else {
            FlatVrpModel.Route r = sol.routes[routeIdx];
            r.vehicle = vehicle;
            r.ensureCapacity(newLen);
            System.arraycopy(state.trial, 0, r.stops, 0, newLen);
            r.len = newLen;
            r.score.copyFrom(state.applyScore);
        }
        return true;
    }

    private static boolean seedPair(
            FlatVrpModel p, FreePool pool, FlatVrpModel.Solution sol,
            int[] pending, int pendingCount, InsertionState state, FlatVrpSchedule.Workspace w) {
        state.ensureTrial(2);
        for (int i = 0; i < pendingCount; i++) {
            int a = pending[i];
            if (p.jobPaired[a]) continue;
            for (int j = 0; j < pendingCount; j++) {
                if (j == i) continue;
                int b = pending[j];
                if (p.jobPaired[b]) continue;
                state.trial[0] = p.jobFirst[a];
                state.trial[1] = p.jobFirst[b];
                for (int gi = 0; gi < pool.groupCount; gi++) {
                    int v = pool.rep[pool.groups[gi]];
                    FlatVrpSchedule.evaluate(p, v, state.trial, 2, w, false, state.applyScore);
                    if (state.applyScore.ok) {
                        if (sol.routeCount == sol.routes.length) {
                            sol.routes = Arrays.copyOf(sol.routes, sol.routes.length * 2);
                        }
                        FlatVrpModel.Route nr = new FlatVrpModel.Route(v, 4);
                        nr.stops[0] = state.trial[0];
                        nr.stops[1] = state.trial[1];
                        nr.len = 2;
                        nr.score.copyFrom(state.applyScore);
                        sol.routes[sol.routeCount++] = nr;
                        int hi = Math.max(i, j);
                        int lo = Math.min(i, j);
                        removeAt(pending, pendingCount, hi);
                        removeAt(pending, pendingCount - 1, lo);
                        return true;
                    }
                }
            }
        }
        return false;
    }

    private static void removeAt(int[] arr, int len, int idx) {
        int move = len - idx - 1;
        if (move > 0) System.arraycopy(arr, idx + 1, arr, idx, move);
    }

    private static void sortPendingByPriority(FlatVrpModel p, int[] arr, int len) {
        // Stable insertion sort (priority is 1..10, almost all equal to 2)
        for (int i = 1; i < len; i++) {
            int j = arr[i];
            int prio = p.jobPriority[j];
            int k = i - 1;
            while (k >= 0 && p.jobPriority[arr[k]] > prio) {
                arr[k + 1] = arr[k];
                k--;
            }
            arr[k + 1] = j;
        }
    }

    public static void recreate(
            FlatVrpModel p, Fleet fleet, FlatVrpPolicy policy,
            FlatVrpModel.Solution sol, int method,
            FreePool pool, Cache cache, InsertionState state,
            FlatVrpSchedule.Workspace w, FlatVrpRuin.Rng rng) {
        int pendingCount = sol.unassignedCount;
        if (pendingCount == 0) return;
        int[] pending = sol.unassigned;

        boolean sequential = method == METHOD_BEST;
        if (sequential) {
            rng.shuffle(pending, pendingCount);
            sortPendingByPriority(p, pending, pendingCount);
        }
        boolean byRegret = method == METHOD_REGRET;
        int gc = fleet.equivCount;
        int maxRoutes = sol.routeCount + pendingCount;
        if (!p.infinite && maxRoutes > p.nVehicles) maxRoutes = p.nVehicles;

        state.noiseRng.reseed(rng.nextLong());
        state.limit = byRegret ? p.options.regretK : 1;
        state.switchCache = !sequential && gc > 0 && ((long) pendingCount * maxRoutes <= 200000L / gc);

        int pCap = pendingCount;
        cache.ensureSlotsLen(pCap);
        for (int i = 0; i < pCap; i++) cache.slots[i] = i;
        for (int i = 0; i < sol.routeCount; i++) {
            syncRouteState(p, fleet, sol.routes[i], i, state, cache);
        }
        cache.epoch++;
        long freshEp = cache.epoch;
        cache.ensureCapacity(sol.routeCount, pCap, gc, state.switchCache, !sequential);

        while (pendingCount > 0) {
            collectFreeGroups(p, fleet, sol.routes, sol.routeCount, pool);
            double bestValue = -Double.MAX_VALUE;
            int chosenIndex = 0;
            int chosenRoute = 0;
            int chosenVeh = 0;
            int chosenFirst = 0;
            int chosenSecond = 0;
            double chosenDelta = Double.MAX_VALUE;

            for (int i = 0; i < pendingCount; i++) {
                int job = pending[i];
                int slot = cache.slots[i];
                choicesFast(p, fleet, policy, sol.routes, sol.routeCount, pool,
                        job, slot, pCap, freshEp, !sequential, cache, state, w);
                if (state.topCount == 0) continue;
                double rank = byRegret
                        ? regretScore(p, job, state.top, state.topCount)
                        : -state.top.delta[0];
                if (rank > bestValue
                        || (rank == bestValue && p.jobId[job].compareTo(p.jobId[pending[chosenIndex]]) < 0)) {
                    bestValue = rank;
                    chosenIndex = i;
                    chosenRoute = state.top.route[0];
                    chosenVeh = state.top.vehicle[0];
                    chosenFirst = state.top.first[0];
                    chosenSecond = state.top.second[0];
                    chosenDelta = state.top.delta[0];
                }
                if (sequential) break;
            }

            if (chosenDelta == Double.MAX_VALUE) {
                if (p.isMatrix && seedPair(p, pool, sol, pending, pendingCount, state, w)) {
                    pendingCount -= 2;
                    pCap = pendingCount;
                    cache.ensureSlotsLen(pCap);
                    for (int i = 0; i < pCap; i++) cache.slots[i] = i;
                    for (int i = 0; i < sol.routeCount; i++) {
                        syncRouteState(p, fleet, sol.routes[i], i, state, cache);
                    }
                    cache.epoch++;
                    freshEp = cache.epoch;
                    cache.ensureCapacity(sol.routeCount, pCap, gc, state.switchCache, !sequential);
                    continue;
                }
                break;
            }

            if (!applyChoice(p, sol, pending[chosenIndex], chosenRoute, chosenVeh, chosenFirst, chosenSecond, state, w)) {
                break;
            }
            syncRouteState(p, fleet, sol.routes[chosenRoute], chosenRoute, state, cache);
            cache.ensureCapacity(sol.routeCount, pCap, gc, state.switchCache, !sequential);
            removeAt(pending, pendingCount, chosenIndex);
            removeAt(cache.slots, pendingCount, chosenIndex);
            pendingCount--;
        }
        sol.unassignedCount = pendingCount;
    }
}
