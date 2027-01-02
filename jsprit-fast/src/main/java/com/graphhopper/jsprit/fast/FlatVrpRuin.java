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
 * Zero-allocation ruin operators (random, radialDynamic, worst, clusters, radial).
 */
public final class FlatVrpRuin {

    private FlatVrpRuin() {}

    public static final int RUIN_RADIAL_DYNAMIC = 0;
    public static final int RUIN_RANDOM = 1;
    public static final int RUIN_WORST = 2;
    public static final int RUIN_CLUSTERS = 3;
    public static final int RUIN_STRING = 4;

    /** Deterministic SplitMix64 PRNG with zero object allocations. */
    public static final class Rng {
        private long state;

        public Rng(long seed) {
            this.state = seed;
        }

        public void reseed(long seed) {
            this.state = seed;
        }

        public long nextLong() {
            long z = (state += 0x9e3779b97f4a7c15L);
            z = (z ^ (z >>> 30)) * 0xbf58476d1ce4e5b9L;
            z = (z ^ (z >>> 27)) * 0x94d049bb133111ebL;
            return z ^ (z >>> 31);
        }

        public int nextInt(int bound) {
            if (bound <= 1) return 0;
            return (int) Long.remainderUnsigned(nextLong(), bound);
        }

        public int range(int low, int high) {
            if (high <= low) return low;
            return low + nextInt(high - low);
        }

        public double nextDouble() {
            return (nextLong() >>> 11) * (1.0 / (1L << 53));
        }

        public double rangeDouble(double low, double high) {
            return low + nextDouble() * (high - low);
        }

        public void shuffle(int[] arr, int len) {
            for (int i = len - 1; i > 0; i--) {
                int j = nextInt(i + 1);
                int tmp = arr[i];
                arr[i] = arr[j];
                arr[j] = tmp;
            }
        }
    }

    /** Reusable scratch buffers for ruin steps; zero per-iteration allocations. */
    public static final class RuinWorkspace {
        public final int[] jobs;
        public final int[] removed;
        public final boolean[] taken;
        public final boolean[] removedFlag;
        public final double[] savings;
        public final int[] owner;
        public boolean[] touched;

        // Flat points buffer (used by worst & radialDynamic)
        int[] ptJob = new int[128];
        int[] ptLoc = new int[128];
        int[] ptVeh = new int[128];
        double[] ptArr = new double[128];
        double[] ptDep = new double[128];
        int ptCount = 0;

        int[] trackStart = new int[32];
        int[] trackLen = new int[32];

        // Ranking arrays (paired job + rank, sorted in-place without boxing)
        int[] rankJob = new int[128];
        double[] rankVal = new double[128];

        // DBSCAN cluster / SISR string scratch
        int[] members;
        int[] labels;
        int[] neighbors;
        int[] queue;
        int[] batch;
        int[] stringSeq;

        final FlatVrpModel.Score scratchScore = new FlatVrpModel.Score();

        public RuinWorkspace(FlatVrpModel p) {
            int nJobs = Math.max(1, p.nJobs);
            this.jobs = new int[nJobs];
            this.removed = new int[nJobs];
            this.taken = new boolean[nJobs];
            this.removedFlag = new boolean[nJobs + 1];
            this.savings = new double[nJobs];
            this.owner = new int[nJobs];
            this.touched = new boolean[Math.max(16, p.nVehicles)];
            this.members = new int[nJobs];
            this.labels = new int[nJobs];
            this.neighbors = new int[nJobs];
            this.queue = new int[nJobs];
            this.batch = new int[nJobs];
            this.stringSeq = new int[Math.max(16, p.nVisits)];
        }

        void ensureStringSeq(int need) {
            if (stringSeq.length < need) {
                stringSeq = new int[Math.max(need, stringSeq.length * 2)];
            }
        }

        void ensurePoints(int need) {
            if (ptJob.length < need) {
                int cap = Math.max(need, ptJob.length * 2);
                ptJob = Arrays.copyOf(ptJob, cap);
                ptLoc = Arrays.copyOf(ptLoc, cap);
                ptVeh = Arrays.copyOf(ptVeh, cap);
                ptArr = Arrays.copyOf(ptArr, cap);
                ptDep = Arrays.copyOf(ptDep, cap);
            }
        }

        void ensureRanks(int need) {
            if (rankJob.length < need) {
                int cap = Math.max(need, rankJob.length * 2);
                rankJob = Arrays.copyOf(rankJob, cap);
                rankVal = Arrays.copyOf(rankVal, cap);
            }
        }

        void ensureRoutes(int routeCount) {
            if (touched.length < routeCount) {
                touched = new boolean[Math.max(routeCount, touched.length * 2)];
            }
            if (trackStart.length < routeCount) {
                int cap = Math.max(routeCount, trackStart.length * 2);
                trackStart = new int[cap];
                trackLen = new int[cap];
            }
        }
    }

    /**
     * Selects up to {@code count} assigned, unlocked job indices into {@code rw.removed}.
     * @return number of jobs written into {@code rw.removed}.
     */
    public static int ruin(
            FlatVrpModel p,
            FlatVrpModel.Route[] routes,
            int routeCount,
            int strategy,
            int count,
            FlatVrpSchedule.Workspace work,
            RuinWorkspace rw,
            Rng rng) {
        if (count <= 0 || routeCount == 0) return 0;
        int jobCount = 0;
        int[] jobs = rw.jobs;
        for (int r = 0; r < routeCount; r++) {
            FlatVrpModel.Route route = routes[r];
            int[] stops = route.stops;
            int len = route.len;
            for (int i = 0; i < len; i++) {
                int visit = stops[i];
                int j = p.visitJob[visit];
                if (p.jobFirst[j] == visit && !p.jobLocked[j]) {
                    jobs[jobCount++] = j;
                }
            }
        }
        if (jobCount == 0) return 0;
        int n = Math.min(count, jobCount);

        return switch (strategy) {
            case RUIN_RANDOM -> {
                rng.shuffle(jobs, jobCount);
                System.arraycopy(jobs, 0, rw.removed, 0, n);
                yield n;
            }
            case RUIN_WORST -> worstRuin(p, routes, routeCount, jobs, jobCount, n, work, rw);
            case RUIN_RADIAL_DYNAMIC -> radialDynamic(p, routes, routeCount, count, work, rw, rng);
            case RUIN_CLUSTERS -> clusterRuin(p, routes, routeCount, jobs, jobCount, n, rw, rng);
            case RUIN_STRING -> stringRuin(p, routes, routeCount, jobs, jobCount, n, rw, rng);
            default -> 0;
        };
    }

    private static void appendRuinPoints(
            FlatVrpModel p, FlatVrpModel.Route route, FlatVrpSchedule.Workspace work,
            boolean includeFixed, RuinWorkspace rw) {
        int v = route.vehicle;
        work.brief = true;
        FlatVrpSchedule.evaluate(p, v, route.stops, route.len, work, true, rw.scratchScore);
        work.brief = false;
        if (!rw.scratchScore.ok) return;

        int fixed = p.nJobs;
        double start = p.vehEarliest[v];
        int stays = work.stayCount;
        rw.ensurePoints(rw.ptCount + stays + 2);

        if (includeFixed) {
            int idx = rw.ptCount++;
            rw.ptJob[idx] = fixed;
            rw.ptLoc[idx] = p.vehStart[v];
            rw.ptVeh[idx] = v;
            rw.ptArr[idx] = start;
            rw.ptDep[idx] = start;
        }
        int stopIdx = 0;
        for (int s = 0; s < stays; s++) {
            int j = fixed;
            if (!work.stayRest[s]) {
                j = p.visitJob[route.stops[stopIdx++]];
            }
            if (includeFixed || (j != fixed && !p.jobLocked[j])) {
                int idx = rw.ptCount++;
                rw.ptJob[idx] = j;
                rw.ptLoc[idx] = work.stayLoc[s];
                rw.ptVeh[idx] = v;
                rw.ptArr[idx] = work.stayArrival[s];
                rw.ptDep[idx] = work.stayDeparture[s];
            }
        }
        if (includeFixed && p.vehClosed[v]) {
            int idx = rw.ptCount++;
            rw.ptJob[idx] = fixed;
            rw.ptLoc[idx] = p.vehEnd[v];
            rw.ptVeh[idx] = v;
            rw.ptArr[idx] = rw.scratchScore.end;
            rw.ptDep[idx] = rw.scratchScore.end;
        }
    }

    private static int radialDynamic(
            FlatVrpModel p, FlatVrpModel.Route[] routes, int routeCount, int limit,
            FlatVrpSchedule.Workspace work, RuinWorkspace rw, Rng rng) {
        rw.ptCount = 0;
        for (int r = 0; r < routeCount; r++) {
            appendRuinPoints(p, routes[r], work, false, rw);
        }
        int m = rw.ptCount;
        if (m == 0) return 0;
        int anchor = rng.nextInt(m);
        int seedLoc = rw.ptLoc[anchor];
        int seedJob = rw.ptJob[anchor];
        rw.ensureRanks(m);
        for (int i = 0; i < m; i++) {
            int v = rw.ptVeh[i];
            int loc = rw.ptLoc[i];
            double t = p.legTime(v, seedLoc, loc);
            double d = t >= 0.0 ? p.legDistance(v, seedLoc, loc) : p.jobDistance(seedJob, rw.ptJob[i]);
            rw.rankJob[i] = rw.ptJob[i];
            rw.rankVal[i] = d;
        }
        rw.rankVal[anchor] = -1.0;
        sortRanks(rw.rankJob, rw.rankVal, 0, m - 1);

        boolean[] taken = rw.taken;
        Arrays.fill(taken, 0, p.nJobs, false);
        int outCount = 0;
        int removedActivities = 0;
        for (int i = 0; i < m && removedActivities < limit; i++) {
            int j = rw.rankJob[i];
            if (taken[j]) continue;
            taken[j] = true;
            rw.removed[outCount++] = j;
            removedActivities += p.jobPaired[j] ? 2 : 1;
        }
        return outCount;
    }

    private static void routeSavings(FlatVrpModel p, RuinWorkspace rw, int start, int len) {
        int end = start + len;
        int fixed = p.nJobs;
        for (int k = start; k < end; k++) {
            int j = rw.ptJob[k];
            if (j != fixed) rw.savings[j] = 0.0;
        }
        int i = start + 1;
        int prev = start;
        while (i < end) {
            int hereIdx = i;
            int hereJob = rw.ptJob[hereIdx];
            i++;
            if (rw.removedFlag[hereJob]) continue;
            int beforeLoc = rw.ptLoc[prev];
            prev = hereIdx;
            if (hereJob == fixed || p.jobLocked[hereJob]) continue;
            while (i < end && rw.removedFlag[rw.ptJob[i]]) i++;
            int v = rw.ptVeh[hereIdx];
            int hereLoc = rw.ptLoc[hereIdx];
            double delta = p.legCost(v, beforeLoc, hereLoc);
            if (i < end) {
                int nextLoc = rw.ptLoc[i];
                if (p.legTime(v, beforeLoc, nextLoc) < 0.0) continue;
                delta += p.legCost(v, hereLoc, nextLoc) - p.legCost(v, beforeLoc, nextLoc);
            }
            if (delta > 0.0) rw.savings[hereJob] += delta;
        }
    }

    private static int worstRuin(
            FlatVrpModel p, FlatVrpModel.Route[] routes, int routeCount,
            int[] jobs, int jobCount, int n,
            FlatVrpSchedule.Workspace work, RuinWorkspace rw) {
        rw.ensureRoutes(routeCount);
        Arrays.fill(rw.removedFlag, 0, p.nJobs + 1, false);
        Arrays.fill(rw.savings, 0, p.nJobs, 0.0);
        rw.ptCount = 0;

        for (int r = 0; r < routeCount; r++) {
            FlatVrpModel.Route route = routes[r];
            for (int i = 0; i < route.len; i++) {
                rw.owner[p.visitJob[route.stops[i]]] = r;
            }
            int s = rw.ptCount;
            appendRuinPoints(p, route, work, true, rw);
            int l = rw.ptCount - s;
            rw.trackStart[r] = s;
            rw.trackLen[r] = l;
            routeSavings(p, rw, s, l);
        }

        int outCount = 0;
        while (outCount < n) {
            int best = jobs[0];
            for (int k = 0; k < jobCount; k++) {
                int j = jobs[k];
                if (!rw.removedFlag[j] && (rw.removedFlag[best] || rw.savings[j] > rw.savings[best])) {
                    best = j;
                }
            }
            rw.removedFlag[best] = true;
            rw.removed[outCount++] = best;
            int tr = rw.owner[best];
            routeSavings(p, rw, rw.trackStart[tr], rw.trackLen[tr]);
        }
        return outCount;
    }

    private static int clusterRuin(
            FlatVrpModel p, FlatVrpModel.Route[] routes, int routeCount,
            int[] jobs, int jobCount, int n,
            RuinWorkspace rw, Rng rng) {
        rw.ensureRoutes(routeCount);
        Arrays.fill(rw.touched, 0, routeCount, false);
        for (int r = 0; r < routeCount; r++) {
            FlatVrpModel.Route route = routes[r];
            for (int i = 0; i < route.len; i++) {
                rw.owner[p.visitJob[route.stops[i]]] = r;
            }
        }
        int outCount = 0;
        int seed = jobs[rng.nextInt(jobCount)];
        int minPts = rng.range(1, 3);
        double factor = rng.rangeDouble(0.5, 1.5);

        for (int iter = 0; iter < routeCount; iter++) {
            int anchor = seed;
            if (rw.touched[rw.owner[seed]]) {
                double nearest = Double.MAX_VALUE;
                for (int k = 0; k < jobCount; k++) {
                    int j = jobs[k];
                    if (rw.touched[rw.owner[j]]) continue;
                    double d = p.jobDistance(seed, j);
                    if (d < nearest) {
                        nearest = d;
                        anchor = j;
                    }
                }
            }
            int r = rw.owner[anchor];
            if (rw.touched[r]) break;
            rw.touched[r] = true;

            int memCount = 0;
            FlatVrpModel.Route route = routes[r];
            for (int i = 0; i < route.len; i++) {
                int visit = route.stops[i];
                int j = p.visitJob[visit];
                if (visit == p.jobFirst[j] && !p.jobLocked[j]) {
                    rw.members[memCount++] = j;
                }
            }
            int batchCount = densityCluster(p, rw.members, memCount, minPts, factor, rw, rng);
            for (int k = 0; k < batchCount; k++) {
                rw.removed[outCount++] = rw.batch[k];
                if (outCount == n) return outCount;
            }
            if (batchCount > 0) {
                seed = rw.batch[rng.nextInt(batchCount)];
            }
        }
        return outCount;
    }

    /**
     * Slack Induction by String Removals (SISR): starts on a random job's route, removes a
     * contiguous (or split) string of stops around the anchor, then hops to the nearest
     * untouched route until the removal budget or route limit (1..5) is reached.
     */
    private static int stringRuin(
            FlatVrpModel p, FlatVrpModel.Route[] routes, int routeCount,
            int[] jobs, int jobCount, int n, RuinWorkspace rw, Rng rng) {
        rw.ensureRoutes(routeCount);
        Arrays.fill(rw.touched, 0, routeCount, false);
        for (int r = 0; r < routeCount; r++) {
            FlatVrpModel.Route route = routes[r];
            for (int i = 0; i < route.len; i++) {
                rw.owner[p.visitJob[route.stops[i]]] = r;
            }
        }
        Arrays.fill(rw.taken, 0, p.nJobs, false);

        int outCount = 0;
        int seed = jobs[rng.nextInt(jobCount)];
        int routeLimit = Math.min(routeCount, rng.range(1, 6));

        for (int step = 0; step < routeLimit; step++) {
            int anchor = seed;
            if (rw.touched[rw.owner[seed]]) {
                double nearest = Double.MAX_VALUE;
                for (int k = 0; k < jobCount; k++) {
                    int j = jobs[k];
                    if (rw.touched[rw.owner[j]]) continue;
                    double d = p.jobDistance(seed, j);
                    if (d < nearest) {
                        nearest = d;
                        anchor = j;
                    }
                }
            }
            int r = rw.owner[anchor];
            if (rw.touched[r]) break;
            rw.touched[r] = true;

            FlatVrpModel.Route route = routes[r];
            rw.ensureStringSeq(route.len);
            int seedVisit = p.jobFirst[anchor];
            if (p.jobPaired[anchor]) {
                seedVisit += rng.nextInt(2);
            }
            int seqLen = 0;
            int at = 0;
            for (int i = 0; i < route.len; i++) {
                int visit = route.stops[i];
                int j = p.visitJob[visit];
                if (p.jobLocked[j]) continue;
                if (visit == seedVisit) at = seqLen;
                rw.stringSeq[seqLen++] = j;
            }
            if (seqLen == 0) continue;

            int remaining = n - outCount;
            int length = Math.min(Math.min(remaining, rng.range(10, 30)), seqLen);
            if (length <= 0) break;
            int gap = 0;
            if (length < seqLen && rng.nextInt(2) == 1) {
                gap = 1;
                while (gap + length < seqLen && rng.nextDouble() >= 0.01) {
                    gap++;
                }
            }
            int span = length + gap;
            int lo = at + 1 > span ? (at + 1 - span) : 0;
            int hi = Math.min(at, seqLen - span);
            int start = lo < hi ? rng.range(lo, hi + 1) : lo;
            int keep = rng.nextInt(length);

            int batchCount = 0;
            for (int i = 0; i < span; i++) {
                if (i >= keep && i < keep + gap) continue;
                int j = rw.stringSeq[start + i];
                if (!rw.taken[j]) {
                    rw.taken[j] = true;
                    rw.batch[batchCount++] = j;
                    rw.removed[outCount++] = j;
                    if (outCount == n) return outCount;
                }
            }
            if (batchCount > 0) {
                seed = rw.batch[rng.nextInt(batchCount)];
            }
        }
        return outCount;
    }

    private static int collectNeighbors(FlatVrpModel p, int[] members, int n, int at, double eps, int[] out) {
        int count = 0;
        int ma = members[at];
        for (int i = 0; i < n; i++) {
            if (at != i && p.jobDistance(ma, members[i]) <= eps) {
                out[count++] = i;
            }
        }
        return count;
    }

    private static int densityCluster(
            FlatVrpModel p, int[] members, int n, int minPts, double factor,
            RuinWorkspace rw, Rng rng) {
        if (n < 2) {
            System.arraycopy(members, 0, rw.batch, 0, n);
            return n;
        }
        double minDist = Double.MAX_VALUE;
        double sum = 0.0;
        for (int k = 0; k < 10; k++) {
            int a = members[rng.nextInt(n)];
            int b = members[rng.nextInt(n)];
            double d = p.jobDistance(a, b);
            if (d < minDist) minDist = d;
            sum += d;
        }
        double eps = (sum / 10.0 - minDist) * factor;
        int unseen = n;
        int noise = n + 1;
        int[] labels = rw.labels;
        Arrays.fill(labels, 0, n, unseen);
        int clusters = 0;
        int[] neighbors = rw.neighbors;
        int[] queue = rw.queue;

        for (int i = 0; i < n; i++) {
            if (labels[i] != unseen) continue;
            int nbCount = collectNeighbors(p, members, n, i, eps, neighbors);
            if (nbCount < minPts) {
                labels[i] = noise;
                continue;
            }
            labels[i] = clusters;
            int qLen = 0;
            int head = 0;
            while (true) {
                if (nbCount >= minPts) {
                    for (int k = 0; k < nbCount; k++) {
                        int j = neighbors[k];
                        if (labels[j] == unseen) queue[qLen++] = j;
                        if (labels[j] >= unseen) labels[j] = clusters;
                    }
                }
                if (head == qLen) break;
                nbCount = collectNeighbors(p, members, n, queue[head++], eps, neighbors);
            }
            clusters++;
        }
        if (clusters == 0) {
            rng.shuffle(members, n);
            int take = Math.max(1, n / 3);
            System.arraycopy(members, 0, rw.batch, 0, take);
            return take;
        }
        int chosen = rng.nextInt(clusters);
        int outCount = 0;
        for (int i = 0; i < n; i++) {
            if (labels[i] == chosen) rw.batch[outCount++] = members[i];
        }
        return outCount;
    }

    /** In-place quicksort + insertion sort on paired (rankJob, rankVal) arrays. */
    private static void sortRanks(int[] jobs, double[] vals, int lo, int hi) {
        if (hi - lo < 16) {
            for (int i = lo + 1; i <= hi; i++) {
                double v = vals[i];
                int j = jobs[i];
                int k = i - 1;
                while (k >= lo && vals[k] > v) {
                    vals[k + 1] = vals[k];
                    jobs[k + 1] = jobs[k];
                    k--;
                }
                vals[k + 1] = v;
                jobs[k + 1] = j;
            }
            return;
        }
        int mid = (lo + hi) >>> 1;
        double pivot = vals[mid];
        int i = lo;
        int j = hi;
        while (i <= j) {
            while (vals[i] < pivot) i++;
            while (vals[j] > pivot) j--;
            if (i <= j) {
                double tv = vals[i]; vals[i] = vals[j]; vals[j] = tv;
                int tj = jobs[i]; jobs[i] = jobs[j]; jobs[j] = tj;
                i++;
                j--;
            }
        }
        if (lo < j) sortRanks(jobs, vals, lo, j);
        if (i < hi) sortRanks(jobs, vals, i, hi);
    }
}
