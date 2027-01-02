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
import java.util.concurrent.Callable;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Supplier;

/**
 * Main ruin-and-recreate ALNS search loop with Schrimpf threshold acceptance.
 * Compiled flat-array ALNS search loop, supporting deterministic parallel multi-start when
 * {@link FlatVrpModel.Options#threads} &gt; 1.
 */
public final class FlatVrpSearch {

    private static final double LN2 = Math.log(2.0);
    private static final long SEED_STRIDE = 0x9e3779b97f4a7c15L;

    private FlatVrpSearch() {}

    public static FlatVrpModel.Solution solve(FlatVrpModel p, FlatVrpPolicy policy) {
        FlatVrpPolicy effective = policy == null ? FlatVrpPolicy.STANDARD : policy;
        return solveSingle(p, effective, p.options.seed, p.options.iterations, true, null);
    }

    /**
     * Runs {@link FlatVrpSearch} using {@code policySupplier} so each parallel worker receives
     * an isolated {@link FlatVrpPolicy} instance when {@code p.options.threads > 1}.
     */
    public static FlatVrpModel.Solution solve(FlatVrpModel p, Supplier<FlatVrpPolicy> policySupplier) {
        Supplier<FlatVrpPolicy> supplier = policySupplier == null ? () -> FlatVrpPolicy.STANDARD : policySupplier;
        int threads = Math.max(1, p.options.threads);
        if (threads <= 1 || p.nJobs == 0 || p.options.iterations <= 1) {
            FlatVrpPolicy pol = supplier.get();
            return solveSingle(p, pol == null ? FlatVrpPolicy.STANDARD : pol, p.options.seed, p.options.iterations, true, null);
        }

        int workers = Math.min(threads, Math.max(1, p.options.iterations));
        int baseIters = p.options.iterations / workers;
        int remIters = p.options.iterations % workers;

        FlatVrpModel.Solution[] results = new FlatVrpModel.Solution[workers];
        AtomicBoolean cancelled = new AtomicBoolean(false);
        ExecutorService pool = Executors.newFixedThreadPool(workers - 1, r -> {
            Thread t = new Thread(r, "jsprit-fast-worker");
            t.setDaemon(true);
            return t;
        });
        try {
            @SuppressWarnings("unchecked")
            Future<FlatVrpModel.Solution>[] futures = new Future[workers - 1];
            for (int w = 1; w < workers; w++) {
                final int workerIdx = w;
                final int workerIters = baseIters + (workerIdx < remIters ? 1 : 0);
                final long workerSeed = p.options.seed + workerIdx * SEED_STRIDE;
                Callable<FlatVrpModel.Solution> task = () -> {
                    if (cancelled.get() || Thread.currentThread().isInterrupted()) {
                        return null;
                    }
                    FlatVrpPolicy pol = supplier.get();
                    return solveSingle(p, pol == null ? FlatVrpPolicy.STANDARD : pol, workerSeed, workerIters, false, cancelled);
                };
                futures[w - 1] = pool.submit(task);
            }
            // Worker 0 runs on the calling thread and emits monotonic progress callbacks
            int worker0Iters = baseIters + (remIters > 0 ? 1 : 0);
            FlatVrpPolicy pol0 = supplier.get();
            results[0] = solveSingle(p, pol0 == null ? FlatVrpPolicy.STANDARD : pol0, p.options.seed, worker0Iters, true, cancelled);

            for (int w = 1; w < workers; w++) {
                results[w] = futures[w - 1].get();
            }
        } catch (InterruptedException e) {
            cancelled.set(true);
            Thread.currentThread().interrupt();
            throw new RuntimeException("Interrupted during parallel jsprit-fast search", e);
        } catch (ExecutionException e) {
            cancelled.set(true);
            Throwable cause = e.getCause();
            if (cause instanceof RuntimeException re) throw re;
            throw new RuntimeException("Parallel jsprit-fast search failed", cause);
        } catch (Throwable t) {
            cancelled.set(true);
            throw t;
        } finally {
            cancelled.set(true);
            pool.shutdownNow();
            boolean wasInterrupted = Thread.interrupted();
            try {
                pool.awaitTermination(5, TimeUnit.SECONDS);
            } catch (InterruptedException ie) {
                wasInterrupted = true;
            } finally {
                if (wasInterrupted) {
                    Thread.currentThread().interrupt();
                }
            }
        }

        FlatVrpModel.Solution best = results[0];
        int totalIters = best.iterations;
        for (int w = 1; w < workers; w++) {
            FlatVrpModel.Solution cand = results[w];
            totalIters += cand.iterations;
            if (cand.cost < best.cost || (cand.cost == best.cost && cand.unassignedCount < best.unassignedCount)) {
                best = cand;
            }
        }
        best.iterations = totalIters;
        return best;
    }

    private static FlatVrpModel.Solution solveSingle(
            FlatVrpModel p, FlatVrpPolicy policy, long seed, int iterations, boolean reportProgress, AtomicBoolean cancelled) {
        if (policy == null) policy = FlatVrpPolicy.STANDARD;
        FlatVrpRuin.Rng rng = new FlatVrpRuin.Rng(seed);
        FlatVrpSchedule.Workspace w = new FlatVrpSchedule.Workspace(p);
        FlatVrpRuin.RuinWorkspace rw = new FlatVrpRuin.RuinWorkspace(p);
        FlatVrpInsertion.Fleet fleet = new FlatVrpInsertion.Fleet(p);
        FlatVrpInsertion.FreePool pool = new FlatVrpInsertion.FreePool(p, fleet);
        FlatVrpInsertion.Cache cache = new FlatVrpInsertion.Cache(fleet);
        FlatVrpInsertion.InsertionState state = new FlatVrpInsertion.InsertionState(fleet, p.options.regretK);

        FlatVrpModel.Solution current = initialSolution(p, fleet, policy, pool, cache, state, w, rng);
        policy.onSearchStart(current.cost);
        double threshold = Math.abs(current.cost) * p.options.threshold;
        FlatVrpModel.Solution best = current.copy();
        FlatVrpModel.Solution candidate = new FlatVrpModel.Solution(Math.max(8, current.routeCount + 4), p.nJobs);
        boolean[] skip = new boolean[p.nJobs];

        int rounds = p.nJobs == 0 ? 0 : iterations;
        int lastPercent = -1;
        int completed = 0;

        for (int i = 0; i < rounds; i++) {
            if (cancelled != null && (cancelled.get() || Thread.currentThread().isInterrupted())) {
                break;
            }
            int op = rng.nextInt(8);
            int strategy = switch (op) {
                case 0 -> FlatVrpRuin.RUIN_RADIAL_DYNAMIC;
                case 1, 2 -> FlatVrpRuin.RUIN_RANDOM;
                case 3, 4 -> FlatVrpRuin.RUIN_WORST;
                case 5 -> FlatVrpRuin.RUIN_CLUSTERS;
                default -> FlatVrpRuin.RUIN_STRING;
            };
            int method = op == 1 ? FlatVrpInsertion.METHOD_BEST : FlatVrpInsertion.METHOD_REGRET;
            int count;
            if (strategy == FlatVrpRuin.RUIN_RANDOM) {
                count = clamp(p.nJobs / 2, 5, 70);
            } else {
                int low = clamp(p.nJobs / 20, 3, 20);
                int high = clamp(p.nJobs * 3 / 10, 5, 50);
                count = low + rng.nextInt(Math.max(1, high - low));
            }

            boolean reused = perturb(
                    p, fleet, policy, current, candidate, strategy, method, count, skip, pool, cache, state, w, rw, rng);
            FlatVrpModel.Solution next = reused ? candidate : current;

            double cost = next.cost;
            double progress = (double) (i + 1) / rounds;
            double slack = threshold * Math.exp((-progress / p.options.alpha) * LN2);
            boolean accepted = reused && cost < current.cost + slack;

            if (reused && (cost < best.cost || (cost == best.cost && next.unassignedCount < best.unassignedCount))) {
                copySolutionInto(next, best);
            }
            if (accepted) {
                FlatVrpModel.Solution tmp = current;
                current = candidate;
                candidate = tmp;
            }
            completed = i + 1;

            if (reportProgress) {
                int pct = Math.min(99, (completed * 100) / rounds);
                if (pct != lastPercent) {
                    lastPercent = pct;
                    policy.onProgress(pct);
                }
            }
            if (policy.shouldStop(completed, cost, accepted, best.cost)) {
                break;
            }
        }
        best.iterations = completed;
        return best;
    }

    private static void copySolutionInto(FlatVrpModel.Solution src, FlatVrpModel.Solution dst) {
        if (dst.routes.length < src.routeCount) {
            dst.routes = Arrays.copyOf(dst.routes, Math.max(src.routeCount, dst.routes.length * 2));
        }
        dst.routeCount = src.routeCount;
        for (int i = 0; i < src.routeCount; i++) {
            FlatVrpModel.Route sr = src.routes[i];
            FlatVrpModel.Route dr = dst.routes[i];
            if (dr == null) {
                dr = new FlatVrpModel.Route(sr.vehicle, sr.len);
                dst.routes[i] = dr;
            } else {
                dr.vehicle = sr.vehicle;
                dr.ensureCapacity(sr.len);
            }
            System.arraycopy(sr.stops, 0, dr.stops, 0, sr.len);
            dr.len = sr.len;
            dr.score.copyFrom(sr.score);
        }
        if (dst.unassigned.length < src.unassignedCount) {
            dst.unassigned = new int[src.unassignedCount];
        }
        System.arraycopy(src.unassigned, 0, dst.unassigned, 0, src.unassignedCount);
        dst.unassignedCount = src.unassignedCount;
        dst.cost = src.cost;
    }

    private static int clamp(int value, int min, int max) {
        return Math.max(min, Math.min(max, value));
    }

    private static FlatVrpModel.Solution initialSolution(
            FlatVrpModel p, FlatVrpInsertion.Fleet fleet, FlatVrpPolicy policy,
            FlatVrpInsertion.FreePool pool, FlatVrpInsertion.Cache cache,
            FlatVrpInsertion.InsertionState state, FlatVrpSchedule.Workspace w, FlatVrpRuin.Rng rng) {
        FlatVrpModel.Solution sol = new FlatVrpModel.Solution(
                Math.max(p.initialRoutes.length, Math.min(p.nJobs, p.nVehicles)), p.nJobs);
        boolean[] present = new boolean[p.nJobs];
        for (FlatVrpModel.Route seed : p.initialRoutes) {
            FlatVrpModel.Route r = seed.copy();
            FlatVrpSchedule.evaluate(p, r.vehicle, r.stops, r.len, w, false, r.score);
            if (!r.score.ok) {
                throw new IllegalArgumentException("Infeasible initial route for " + p.vehId[r.vehicle]);
            }
            for (int i = 0; i < r.len; i++) {
                present[p.visitJob[r.stops[i]]] = true;
            }
            if (sol.routeCount == sol.routes.length) {
                sol.routes = Arrays.copyOf(sol.routes, sol.routes.length * 2);
            }
            sol.routes[sol.routeCount++] = r;
        }
        for (int j = 0; j < p.nJobs; j++) {
            if (!present[j]) {
                sol.unassigned[sol.unassignedCount++] = j;
            }
        }
        FlatVrpInsertion.recreate(p, fleet, policy, sol, FlatVrpInsertion.METHOD_REGRET, pool, cache, state, w, rng);
        double defCost = FlatVrpSchedule.objective(p, sol.routes, sol.routeCount, sol.unassigned, sol.unassignedCount);
        sol.cost = policy.objective(p, sol.routes, sol.routeCount, sol.unassigned, sol.unassignedCount, defCost);
        return sol;
    }

    private static boolean perturb(
            FlatVrpModel p, FlatVrpInsertion.Fleet fleet, FlatVrpPolicy policy,
            FlatVrpModel.Solution current, FlatVrpModel.Solution next,
            int strategy, int method, int count,
            boolean[] skip, FlatVrpInsertion.FreePool pool, FlatVrpInsertion.Cache cache,
            FlatVrpInsertion.InsertionState state, FlatVrpSchedule.Workspace w,
            FlatVrpRuin.RuinWorkspace rw, FlatVrpRuin.Rng rng) {
        int removedCount = FlatVrpRuin.ruin(p, current.routes, current.routeCount, strategy, count, w, rw, rng);
        next.routeCount = 0;

        // Pending = current.unassigned + removed
        System.arraycopy(current.unassigned, 0, next.unassigned, 0, current.unassignedCount);
        System.arraycopy(rw.removed, 0, next.unassigned, current.unassignedCount, removedCount);
        next.unassignedCount = current.unassignedCount + removedCount;

        Arrays.fill(skip, false);
        for (int i = 0; i < removedCount; i++) {
            skip[rw.removed[i]] = true;
        }

        for (int rIdx = 0; rIdx < current.routeCount; rIdx++) {
            FlatVrpModel.Route r = current.routes[rIdx];
            if (next.routeCount == next.routes.length) {
                next.routes = Arrays.copyOf(next.routes, next.routes.length * 2);
            }
            FlatVrpModel.Route nr = next.routes[next.routeCount];
            if (nr == null) {
                nr = new FlatVrpModel.Route(r.vehicle, r.len);
                next.routes[next.routeCount] = nr;
            } else {
                nr.vehicle = r.vehicle;
                nr.ensureCapacity(r.len);
                nr.len = 0;
            }
            for (int i = 0; i < r.len; i++) {
                int stop = r.stops[i];
                if (!skip[p.visitJob[stop]]) {
                    nr.stops[nr.len++] = stop;
                }
            }
            if (nr.len == 0) continue;
            if (nr.len == r.len) {
                nr.score.copyFrom(r.score);
            } else {
                FlatVrpSchedule.evaluate(p, r.vehicle, nr.stops, nr.len, w, false, nr.score);
            }
            if (!nr.score.ok) {
                boolean hasLocked = false;
                for (int i = 0; i < r.len; i++) {
                    if (p.jobLocked[p.visitJob[r.stops[i]]]) {
                        hasLocked = true;
                        break;
                    }
                }
                if (hasLocked) return false;
                for (int i = 0; i < nr.len; i++) {
                    int s = nr.stops[i];
                    int j = p.visitJob[s];
                    if (p.jobFirst[j] == s) {
                        next.unassigned[next.unassignedCount++] = j;
                    }
                }
            } else {
                next.routeCount++;
            }
        }

        FlatVrpInsertion.recreate(p, fleet, policy, next, method, pool, cache, state, w, rng);
        double defCost = FlatVrpSchedule.objective(p, next.routes, next.routeCount, next.unassigned, next.unassignedCount);
        next.cost = policy.objective(p, next.routes, next.routeCount, next.unassigned, next.unassignedCount, defCost);
        return true;
    }
}
