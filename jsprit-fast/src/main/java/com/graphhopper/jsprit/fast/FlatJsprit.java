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

import com.graphhopper.jsprit.core.algorithm.SearchStrategy;
import com.graphhopper.jsprit.core.algorithm.SearchStrategyManager;
import com.graphhopper.jsprit.core.algorithm.VehicleRoutingAlgorithm;
import com.graphhopper.jsprit.core.algorithm.acceptor.SolutionAcceptor;
import com.graphhopper.jsprit.core.algorithm.box.Jsprit;
import com.graphhopper.jsprit.core.algorithm.listener.AlgorithmEndsListener;
import com.graphhopper.jsprit.core.algorithm.listener.AlgorithmEventListener;
import com.graphhopper.jsprit.core.algorithm.listener.AlgorithmStartsListener;
import com.graphhopper.jsprit.core.algorithm.listener.IterationEndsListener;
import com.graphhopper.jsprit.core.algorithm.listener.IterationStartsListener;
import com.graphhopper.jsprit.core.algorithm.listener.SearchStrategyListener;
import com.graphhopper.jsprit.core.algorithm.listener.SearchStrategyModuleListener;
import com.graphhopper.jsprit.core.algorithm.listener.StrategySelectedListener;
import com.graphhopper.jsprit.core.algorithm.listener.VehicleRoutingAlgorithmListener;
import com.graphhopper.jsprit.core.algorithm.recreate.ActivityInsertionCostsCalculator;
import com.graphhopper.jsprit.core.algorithm.recreate.listener.InsertionListener;
import com.graphhopper.jsprit.core.algorithm.ruin.JobFilter;
import com.graphhopper.jsprit.core.algorithm.ruin.listener.RuinListener;
import com.graphhopper.jsprit.core.algorithm.state.StateManager;
import com.graphhopper.jsprit.core.algorithm.termination.IterationWithoutImprovementTermination;
import com.graphhopper.jsprit.core.algorithm.termination.PrematureAlgorithmTermination;
import com.graphhopper.jsprit.core.algorithm.termination.TimeTermination;
import com.graphhopper.jsprit.core.algorithm.termination.VariationCoefficientTermination;
import com.graphhopper.jsprit.core.problem.VehicleRoutingProblem;
import com.graphhopper.jsprit.core.problem.constraint.ConstraintManager;
import com.graphhopper.jsprit.core.problem.job.Job;
import com.graphhopper.jsprit.core.problem.solution.SolutionCostCalculator;
import com.graphhopper.jsprit.core.problem.solution.VehicleRoutingProblemSolution;
import com.graphhopper.jsprit.core.problem.solution.spec.SolutionSpec;
import com.graphhopper.jsprit.core.problem.vehicle.VehicleFleetManager;
import com.graphhopper.jsprit.core.util.UnassignedJobReasonTracker;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Properties;
import java.util.Random;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Function;
import java.util.function.Supplier;

/**
 * Entry point for the compiled flat-array ALNS fast path over standard jsprit problems.
 * <p>
 * Mirrors {@link Jsprit}: in {@link Mode#AUTO} (the default), eligible problems run on the
 * zero-allocation {@link FlatVrpSearch} engine while problems using custom constraints,
 * state updaters, activity costs, time-dependent transport costs, or per-iteration listeners
 * transparently fall back to {@link Jsprit.Builder}.
 */
public final class FlatJsprit {

    private static final Logger logger = LoggerFactory.getLogger(FlatJsprit.class);

    private FlatJsprit() {}

    public enum Mode {
        /** Use the compiled flat engine when eligible; fall back to standard {@link Jsprit} otherwise. */
        AUTO,
        /** Require the compiled flat engine; throw {@link UnsupportedOperationException} if ineligible. */
        STRICT,
        /** Always delegate to standard {@link Jsprit}. */
        FALLBACK
    }

    public static VehicleRoutingAlgorithm createAlgorithm(VehicleRoutingProblem vrp) {
        return Builder.newInstance(vrp).buildAlgorithm();
    }

    public static final class Builder {

        private final VehicleRoutingProblem vrp;
        private final Jsprit.Builder fallbackBuilder;
        private final Properties properties = new Properties();

        private Mode mode = Mode.AUTO;
        private int maxLocations = FlatVrpCompiler.DEFAULT_MAX_LOCATIONS;
        private boolean trustStaticTransportCosts = false;
        private FlatVrpPolicy policy = FlatVrpPolicy.STANDARD;
        private Function<FlatVrpModel, FlatVrpPolicy> policyFactory = null;
        private Long explicitSeed = null;
        private Random random = null;
        private String builderIneligibleReason = null;

        private Builder(VehicleRoutingProblem vrp) {
            this.vrp = vrp;
            this.fallbackBuilder = Jsprit.Builder.newInstance(vrp);
        }

        public static Builder newInstance(VehicleRoutingProblem vrp) {
            return new Builder(vrp);
        }

        public Builder setMode(Mode mode) {
            this.mode = mode == null ? Mode.AUTO : mode;
            return this;
        }

        public Builder setMaxLocations(int maxLocations) {
            this.maxLocations = maxLocations;
            return this;
        }

        /**
         * Opts in to running the compiled flat engine with a custom {@link com.graphhopper.jsprit.core.problem.cost.VehicleRoutingTransportCosts}
         * that does not implement {@link StaticTransportCosts}. Callers using this option assert
         * that distances and travel times are time-independent; unkeyed vehicles are still never
         * merged into a shared table unless {@link com.graphhopper.jsprit.core.problem.vehicle.VehicleDependent}
         * is implemented.
         */
        public Builder trustStaticTransportCosts(boolean trust) {
            this.trustStaticTransportCosts = trust;
            return this;
        }

        public Builder setPolicy(FlatVrpPolicy policy) {
            this.policy = policy == null ? FlatVrpPolicy.STANDARD : policy;
            this.policyFactory = null;
            return this;
        }

        /**
         * Supplies a factory invoked with the compiled {@link FlatVrpModel} so soft-objective
         * policies can precompute model-derived scaling constants (e.g. peak transport cost).
         */
        public Builder setPolicyFactory(Function<FlatVrpModel, FlatVrpPolicy> policyFactory) {
            this.policyFactory = policyFactory;
            return this;
        }

        public Builder setSeed(long seed) {
            this.explicitSeed = seed;
            this.random = new Random(seed);
            this.fallbackBuilder.setRandom(new Random(seed));
            return this;
        }

        public Builder setRandom(Random random) {
            this.random = random;
            if (random != null) {
                this.fallbackBuilder.setRandom(random);
            }
            return this;
        }

        public Builder setProperty(Jsprit.Parameter parameter, String value) {
            return setProperty(parameter.toString(), value);
        }

        public Builder setProperty(String key, String value) {
            if (key != null) {
                if (value == null) {
                    properties.remove(key);
                } else {
                    properties.setProperty(key, value);
                }
            }
            fallbackBuilder.setProperty(key, value);
            return this;
        }

        private String validateProperties() {
            for (String key : properties.stringPropertyNames()) {
                String value = properties.getProperty(key);
                if (key.equals(Jsprit.Parameter.ITERATIONS.toString())
                        || key.equals(Jsprit.Parameter.VEHICLE_SWITCH.toString())
                        || key.equals(Jsprit.Parameter.REGRET_K.toString())
                        || key.equals(Jsprit.Parameter.THRESHOLD_INI.toString())
                        || key.equals(Jsprit.Parameter.THRESHOLD_ALPHA.toString())
                        || key.equals(Jsprit.Parameter.INSERTION_NOISE_PROB.toString())
                        || key.equals(Jsprit.Parameter.INSERTION_NOISE_LEVEL.toString())) {
                    continue;
                }
                if (key.equals(Jsprit.Parameter.FAST_REGRET.toString())) {
                    if (value != null && !Boolean.parseBoolean(value)) {
                        return "FAST_REGRET=false requested";
                    }
                    continue;
                }
                if (key.equals(Jsprit.Parameter.REGRET_K_STRATEGY.toString())) {
                    if (parseRegretStrategy(value) < 0) {
                        return "unsupported REGRET_K_STRATEGY: " + value;
                    }
                    continue;
                }
                if (key.equals(Jsprit.Parameter.THREADS.toString())) {
                    try {
                        int threads = value == null ? 1 : Integer.parseInt(value);
                        if (threads < 1) {
                            return "invalid THREADS value: " + value;
                        }
                    } catch (NumberFormatException e) {
                        return "invalid THREADS value: " + value;
                    }
                    continue;
                }
                return "unsupported property: " + key + "=" + value;
            }
            return null;
        }

        public Builder setStateAndConstraintManager(StateManager stateManager, ConstraintManager constraintManager) {
            fallbackBuilder.setStateAndConstraintManager(stateManager, constraintManager);
            markIneligible("custom StateManager/ConstraintManager supplied");
            return this;
        }

        public Builder setObjectiveFunction(SolutionCostCalculator objectiveFunction) {
            fallbackBuilder.setObjectiveFunction(objectiveFunction);
            markIneligible("custom SolutionCostCalculator supplied");
            return this;
        }

        public Builder addSearchStrategy(SearchStrategy strategy, double weight) {
            fallbackBuilder.addSearchStrategy(strategy, weight);
            markIneligible("custom SearchStrategy supplied");
            return this;
        }

        public Builder setVehicleFleetManager(VehicleFleetManager fleetManager) {
            fallbackBuilder.setVehicleFleetManager(fleetManager);
            markIneligible("custom VehicleFleetManager supplied");
            return this;
        }

        public Builder setJobFilter(JobFilter jobFilter) {
            fallbackBuilder.setJobFilter(jobFilter);
            markIneligible("custom JobFilter supplied");
            return this;
        }

        public Builder setActivityInsertionCalculator(ActivityInsertionCostsCalculator calculator) {
            fallbackBuilder.setActivityInsertionCalculator(calculator);
            markIneligible("custom ActivityInsertionCostsCalculator supplied");
            return this;
        }

        public Builder setCustomAcceptor(SolutionAcceptor acceptor) {
            fallbackBuilder.setCustomAcceptor(acceptor);
            markIneligible("custom SolutionAcceptor supplied");
            return this;
        }

        private void markIneligible(String reason) {
            if (builderIneligibleReason == null) {
                builderIneligibleReason = reason;
            }
        }

        /**
         * Inspects whether this builder configuration and VRP are eligible for the flat engine.
         */
        public FlatVrpCompiler.EligibilityResult checkEligibility() {
            if (mode == Mode.FALLBACK) {
                return FlatVrpCompiler.EligibilityResult.ineligible("mode set to FALLBACK");
            }
            if (builderIneligibleReason != null) {
                return FlatVrpCompiler.EligibilityResult.ineligible(builderIneligibleReason);
            }
            String propReason = validateProperties();
            if (propReason != null) {
                return FlatVrpCompiler.EligibilityResult.ineligible(propReason);
            }
            return FlatVrpCompiler.checkEligibility(vrp, maxLocations, trustStaticTransportCosts);
        }

        public VehicleRoutingAlgorithm buildAlgorithm() {
            if (mode == Mode.FALLBACK) {
                logger.info("FlatJsprit using jsprit-core (mode=FALLBACK)");
                return fallbackBuilder.buildAlgorithm();
            }
            String ineligibleReason = builderIneligibleReason != null ? builderIneligibleReason : validateProperties();
            if (ineligibleReason != null) {
                if (mode == Mode.STRICT) {
                    throw new UnsupportedOperationException("Flat engine ineligible: " + ineligibleReason);
                }
                logger.warn("FlatJsprit falling back to jsprit-core: {}", ineligibleReason);
                return fallbackBuilder.buildAlgorithm();
            }

            FlatVrpModel.Options options = buildOptions();
            FlatVrpCompiler.CompileResult compiled =
                    FlatVrpCompiler.compile(vrp, options, maxLocations, trustStaticTransportCosts);
            if (!compiled.eligibility().eligible()) {
                if (mode == Mode.STRICT) {
                    throw new UnsupportedOperationException(
                            "Flat engine ineligible: " + compiled.eligibility().reason());
                }
                logger.warn("FlatJsprit falling back to jsprit-core: {}", compiled.eligibility().reason());
                return fallbackBuilder.buildAlgorithm();
            }

            FlatVrpModel model = compiled.compiled().getModel();
            Supplier<FlatVrpPolicy> policySupplier;
            if (policyFactory != null) {
                Function<FlatVrpModel, FlatVrpPolicy> pf = policyFactory;
                policySupplier = () -> {
                    FlatVrpPolicy p = pf.apply(model);
                    return p == null ? FlatVrpPolicy.STANDARD : p;
                };
            } else {
                FlatVrpPolicy fixedPolicy = policy == null ? FlatVrpPolicy.STANDARD : policy;
                if (options.threads > 1 && fixedPolicy != FlatVrpPolicy.STANDARD) {
                    logger.warn("FlatJsprit running single-threaded because a shared FlatVrpPolicy instance was passed; use setPolicyFactory(...) for THREADS={}", options.threads);
                    options.threads = 1;
                }
                policySupplier = () -> fixedPolicy;
            }
            return new FlatVehicleRoutingAlgorithm(
                    vrp, compiled.compiled(), options, policySupplier, mode, fallbackBuilder);
        }

        private static int parseRegretStrategy(String value) {
            if (value == null) return FlatVrpModel.REGRET_SUM;
            return switch (value.trim().toLowerCase(Locale.ROOT)) {
                case "sum" -> FlatVrpModel.REGRET_SUM;
                case "avg", "average" -> FlatVrpModel.REGRET_AVG;
                case "max" -> FlatVrpModel.REGRET_MAX;
                default -> -1;
            };
        }

        private FlatVrpModel.Options buildOptions() {
            FlatVrpModel.Options opts = new FlatVrpModel.Options();
            if (explicitSeed != null) {
                opts.seed = explicitSeed;
            } else if (random != null) {
                opts.seed = random.nextLong();
            }
            String iters = properties.getProperty(Jsprit.Parameter.ITERATIONS.toString());
            if (iters != null) {
                opts.iterations = Integer.parseInt(iters);
            }
            String vehSwitch = properties.getProperty(Jsprit.Parameter.VEHICLE_SWITCH.toString());
            if (vehSwitch != null) {
                opts.vehicleSwitch = Boolean.parseBoolean(vehSwitch);
            }
            String regretK = properties.getProperty(Jsprit.Parameter.REGRET_K.toString());
            if (regretK != null) {
                if (regretK.equalsIgnoreCase("all")) {
                    opts.regretK = 0;
                } else {
                    opts.regretK = Math.max(2, Integer.parseInt(regretK));
                }
            }
            String regretStrategy = properties.getProperty(Jsprit.Parameter.REGRET_K_STRATEGY.toString());
            if (regretStrategy != null) {
                int parsed = parseRegretStrategy(regretStrategy);
                if (parsed >= 0) {
                    opts.regretKStrategy = parsed;
                }
            }
            String threshold = properties.getProperty(Jsprit.Parameter.THRESHOLD_INI.toString());
            if (threshold != null) {
                opts.threshold = Double.parseDouble(threshold);
            }
            String alpha = properties.getProperty(Jsprit.Parameter.THRESHOLD_ALPHA.toString());
            if (alpha != null) {
                opts.alpha = Double.parseDouble(alpha);
            }
            String noiseProb = properties.getProperty(Jsprit.Parameter.INSERTION_NOISE_PROB.toString());
            if (noiseProb != null) {
                opts.noiseProbability = Double.parseDouble(noiseProb);
            }
            String noiseLevel = properties.getProperty(Jsprit.Parameter.INSERTION_NOISE_LEVEL.toString());
            if (noiseLevel != null) {
                opts.noiseLevel = Double.parseDouble(noiseLevel);
            }
            String threads = properties.getProperty(Jsprit.Parameter.THREADS.toString());
            if (threads != null) {
                opts.threads = Math.max(1, Integer.parseInt(threads));
            }
            return opts;
        }
    }

    /**
     * {@link VehicleRoutingAlgorithm} backed by {@link FlatVrpSearch}, with transparent
     * fallback to standard {@link Jsprit} if runtime listeners or unsupported hooks are attached.
     */
    public static final class FlatVehicleRoutingAlgorithm extends VehicleRoutingAlgorithm {

        private final VehicleRoutingProblem vrp;
        private final FlatVrpCompiler.CompiledProblem compiled;
        private final FlatVrpModel.Options options;
        private final Supplier<FlatVrpPolicy> policySupplier;
        private final Mode mode;
        private final Jsprit.Builder fallbackBuilder;

        private final List<VehicleRoutingAlgorithmListener> attachedListeners = new ArrayList<>();
        private final List<UnassignedJobReasonTracker> reasonTrackers = new ArrayList<>();
        private final List<VariationCoefficientTermination> vctListeners = new ArrayList<>();
        private final List<AlgorithmEventListener> attachedEventListeners = new ArrayList<>();
        private final List<PrematureAlgorithmTermination> terminations = new ArrayList<>();
        private final List<VehicleRoutingProblemSolution> addedInitialSolutions = new ArrayList<>();
        private final List<SolutionSpec> addedInitialSpecs = new ArrayList<>();

        private String runtimeFallbackReason = null;
        private boolean usedFastPath = false;

        FlatVehicleRoutingAlgorithm(
                VehicleRoutingProblem vrp,
                FlatVrpCompiler.CompiledProblem compiled,
                FlatVrpModel.Options options,
                Supplier<FlatVrpPolicy> policySupplier,
                Mode mode,
                Jsprit.Builder fallbackBuilder) {
            super(vrp, new SearchStrategyManager());
            this.vrp = vrp;
            this.compiled = compiled;
            this.options = options;
            this.policySupplier = policySupplier;
            this.mode = mode;
            this.fallbackBuilder = fallbackBuilder;
            super.setMaxIterations(options.iterations);
        }

        /**
         * Returns {@code true} if the last {@link #searchSolutions()} call executed on the flat engine.
         */
        public boolean usedFastPath() {
            return usedFastPath;
        }

        /**
         * Returns the runtime fallback reason if a listener, termination criterion, or initial
         * solution forced fallback to standard {@link Jsprit}, or {@code null} if eligible for fast path.
         */
        public String getFallbackReason() {
            return runtimeFallbackReason;
        }

        @Override
        public void setMaxIterations(int maxIterations) {
            super.setMaxIterations(maxIterations);
            this.options.iterations = maxIterations;
        }

        @Override
        public void addListener(VehicleRoutingAlgorithmListener l) {
            attachedListeners.add(l);
            if (l == null) return;
            if (l instanceof UnassignedJobReasonTracker tracker && l.getClass() == UnassignedJobReasonTracker.class) {
                reasonTrackers.add(tracker);
                return;
            }
            if (l instanceof VariationCoefficientTermination vct && l.getClass() == VariationCoefficientTermination.class) {
                vctListeners.add(vct);
                return;
            }
            if (hasUnsupportedListenerInterface(l)) {
                markRuntimeFallback("per-iteration listener attached: " + l.getClass().getName());
                return;
            }
            if (!(l instanceof AlgorithmStartsListener || l instanceof AlgorithmEndsListener)) {
                markRuntimeFallback("per-iteration listener attached: " + l.getClass().getName());
            }
        }

        private static boolean hasUnsupportedListenerInterface(VehicleRoutingAlgorithmListener l) {
            return l instanceof IterationStartsListener
                    || l instanceof IterationEndsListener
                    || l instanceof SearchStrategyListener
                    || l instanceof SearchStrategyModuleListener
                    || l instanceof StrategySelectedListener
                    || l instanceof InsertionListener
                    || l instanceof RuinListener;
        }

        @Override
        public void addEventListener(AlgorithmEventListener listener) {
            attachedEventListeners.add(listener);
            markRuntimeFallback("AlgorithmEventListener attached");
        }

        @Override
        public void setPrematureAlgorithmTermination(PrematureAlgorithmTermination termination) {
            terminations.clear();
            addTerminationCriterion(termination);
        }

        @Override
        public void addTerminationCriterion(PrematureAlgorithmTermination termination) {
            terminations.add(termination);
            if (termination == null) return;
            Class<?> cls = termination.getClass();
            if (cls != TimeTermination.class
                    && cls != IterationWithoutImprovementTermination.class
                    && cls != VariationCoefficientTermination.class) {
                markRuntimeFallback("custom PrematureAlgorithmTermination attached: " + cls.getName());
            }
        }

        @Override
        public void addInitialSolution(VehicleRoutingProblemSolution solution) {
            addedInitialSolutions.add(solution);
            markRuntimeFallback("initial solution supplied via addInitialSolution");
        }

        @Override
        public void addInitialSolution(SolutionSpec spec) {
            addedInitialSpecs.add(spec);
            markRuntimeFallback("initial SolutionSpec supplied via addInitialSolution");
        }

        private void markRuntimeFallback(String reason) {
            if (runtimeFallbackReason == null) {
                runtimeFallbackReason = reason;
            }
        }

        @Override
        public Collection<VehicleRoutingProblemSolution> searchSolutions() {
            if (runtimeFallbackReason != null) {
                if (mode == Mode.STRICT) {
                    throw new UnsupportedOperationException("Flat engine ineligible: " + runtimeFallbackReason);
                }
                logger.warn("FlatJsprit falling back to jsprit-core at runtime: {}", runtimeFallbackReason);
                usedFastPath = false;
                return runFallback();
            }

            usedFastPath = true;
            FlatVrpModel m = compiled.getModel();
            logger.info("FlatJsprit using jsprit-fast engine (jobs={}, vehicles={}, locations={}, iterations={}, threads={})",
                    m.nJobs, m.nVehicles, m.nLocs, options.iterations, options.threads);
            List<VehicleRoutingProblemSolution> solutions = new ArrayList<>(1);
            for (VehicleRoutingAlgorithmListener l : attachedListeners) {
                if (l instanceof AlgorithmStartsListener starts) {
                    starts.informAlgorithmStarts(vrp, this, solutions);
                }
            }

            Thread primaryThread = Thread.currentThread();
            AtomicBoolean sharedStop = new AtomicBoolean(false);
            Supplier<FlatVrpPolicy> effectiveSupplier = (terminations.isEmpty() && vctListeners.isEmpty())
                    ? policySupplier
                    : () -> wrapWithTerminations(
                            policySupplier.get(), vrp, terminations, vctListeners, primaryThread, sharedStop);
            FlatVrpModel.Solution raw = FlatVrpSearch.solve(compiled.model, effectiveSupplier);
            if (!reasonTrackers.isEmpty() && raw.unassignedCount > 0) {
                populateUnassignedReasons(compiled, raw, reasonTrackers);
            }
            VehicleRoutingProblemSolution materialized = FlatVrpCompiler.materialize(vrp, compiled, raw);
            solutions.add(materialized);

            for (VehicleRoutingAlgorithmListener l : attachedListeners) {
                if (l instanceof AlgorithmEndsListener ends) {
                    ends.informAlgorithmEnds(vrp, solutions);
                }
            }
            return Collections.unmodifiableList(solutions);
        }

        private Collection<VehicleRoutingProblemSolution> runFallback() {
            VehicleRoutingAlgorithm fallback = fallbackBuilder.buildAlgorithm();
            fallback.setMaxIterations(options.iterations);
            for (VehicleRoutingAlgorithmListener l : attachedListeners) {
                fallback.addListener(l);
            }
            for (AlgorithmEventListener el : attachedEventListeners) {
                fallback.addEventListener(el);
            }
            for (PrematureAlgorithmTermination t : terminations) {
                fallback.addTerminationCriterion(t);
            }
            for (VehicleRoutingProblemSolution sol : addedInitialSolutions) {
                fallback.addInitialSolution(sol);
            }
            for (SolutionSpec spec : addedInitialSpecs) {
                fallback.addInitialSolution(spec);
            }
            return fallback.searchSolutions();
        }

        private static final int MAX_DIAGNOSTIC_SERVICE_INTERVALS = 24;
        private static final int MAX_DIAGNOSTIC_SHIPMENT_INTERVALS = 8;

        private static void populateUnassignedReasons(
                FlatVrpCompiler.CompiledProblem compiled,
                FlatVrpModel.Solution raw,
                List<UnassignedJobReasonTracker> trackers) {
            FlatVrpModel m = compiled.getModel();
            List<Job> jobs = compiled.jobs;
            FlatVrpSchedule.Workspace w = new FlatVrpSchedule.Workspace(m);
            FlatVrpModel.Score score = new FlatVrpModel.Score();
            int maxRouteLen = 0;
            for (int r = 0; r < raw.routeCount; r++) {
                if (raw.routes[r].len > maxRouteLen) maxRouteLen = raw.routes[r].len;
            }
            int[] trial = new int[maxRouteLen + 2];
            int[] positions = new int[MAX_DIAGNOSTIC_SERVICE_INTERVALS + 1];
            boolean[] usedVeh = new boolean[m.nVehicles];
            for (int r = 0; r < raw.routeCount; r++) {
                usedVeh[raw.routes[r].vehicle] = true;
            }
            List<String> failed = new ArrayList<>();

            for (int u = 0; u < raw.unassignedCount; u++) {
                int j = raw.unassigned[u];
                failed.clear();
                int firstVisit = m.jobFirst[j];
                boolean paired = m.jobPaired[j];
                boolean enRouteDelivery = !paired && m.visitKind[firstVisit] == FlatVrpModel.KIND_EN_ROUTE_DELIVERY;

                // Probe active routes (bounded strided positions on long routes)
                for (int rIdx = 0; rIdx < raw.routeCount; rIdx++) {
                    FlatVrpModel.Route r = raw.routes[rIdx];
                    int v = r.vehicle;
                    if (m.hasSkills && !m.isJobAllowed(j, v)) {
                        failed.add("HardSkillConstraint");
                        continue;
                    }
                    if (r.score.jobs + 1 > m.vehMaxJobs[v]) {
                        failed.add("MaxJobsConstraint");
                        continue;
                    }
                    if (!enRouteDelivery && exceedsVehicleCapacity(m, j, v)) {
                        failed.add(violationToConstraintName(FlatVrpModel.VIOL_CAPACITY, paired));
                        continue;
                    }
                    int n = r.len;
                    int posCount = sampleDiagnosticPositions(
                            n, paired ? MAX_DIAGNOSTIC_SHIPMENT_INTERVALS : MAX_DIAGNOSTIC_SERVICE_INTERVALS, positions);
                    for (int p1 = 0; p1 < posCount; p1++) {
                        int first = positions[p1];
                        int p2End = paired ? posCount : (p1 + 1);
                        for (int p2 = p1; p2 < p2End; p2++) {
                            int second = positions[p2];
                            int len = assembleTrial(r.stops, n, firstVisit, paired, first, second, trial);
                            FlatVrpSchedule.evaluate(m, v, trial, len, w, false, score);
                            if (!score.ok) {
                                String name = violationToConstraintName(score.violation, paired);
                                if (name != null) failed.add(name);
                            }
                        }
                    }
                }

                // Probe unused vehicles (one per equivalence group) on empty routes
                boolean[] seenGroup = new boolean[m.nVehicles];
                for (int v = 0; v < m.nVehicles; v++) {
                    if (!m.infinite && usedVeh[v]) continue;
                    int rep = m.vehGroup[v];
                    if (seenGroup[rep]) continue;
                    seenGroup[rep] = true;
                    if (m.hasSkills && !m.isJobAllowed(j, v)) {
                        failed.add("HardSkillConstraint");
                        continue;
                    }
                    int len = assembleTrial(trial, 0, firstVisit, paired, 0, 0, trial);
                    FlatVrpSchedule.evaluate(m, v, trial, len, w, false, score);
                    if (!score.ok) {
                        String name = violationToConstraintName(score.violation, paired);
                        if (name != null) failed.add(name);
                    }
                }

                Job job = jobs.get(j);
                for (UnassignedJobReasonTracker tracker : trackers) {
                    tracker.informJobUnassigned(job, failed);
                }
            }
        }

        private static boolean exceedsVehicleCapacity(FlatVrpModel m, int job, int vehicle) {
            int nDims = m.nDims;
            int demBase = job * nDims;
            int capBase = vehicle * nDims;
            for (int d = 0; d < nDims; d++) {
                if (m.jobDemand[demBase + d] > m.vehCap[capBase + d]) {
                    return true;
                }
            }
            return false;
        }

        private static int sampleDiagnosticPositions(int n, int maxIntervals, int[] out) {
            if (n <= maxIntervals) {
                for (int i = 0; i <= n; i++) out[i] = i;
                return n + 1;
            }
            int count = 0;
            int prev = -1;
            for (int k = 0; k <= maxIntervals; k++) {
                int pos = (int) (((long) k * n) / maxIntervals);
                if (pos != prev) {
                    out[count++] = pos;
                    prev = pos;
                }
            }
            return count;
        }

        private static int assembleTrial(
                int[] stops, int n, int firstVisit, boolean paired, int first, int second, int[] out) {
            int pos = 0;
            for (int i = 0; i < first; i++) out[pos++] = stops[i];
            out[pos++] = firstVisit;
            if (paired) {
                for (int i = first; i < second; i++) out[pos++] = stops[i];
                out[pos++] = firstVisit + 1;
                for (int i = second; i < n; i++) out[pos++] = stops[i];
            } else {
                for (int i = first; i < n; i++) out[pos++] = stops[i];
            }
            return pos;
        }

        private static String violationToConstraintName(int violation, boolean paired) {
            return switch (violation) {
                case FlatVrpModel.VIOL_SKILLS -> "HardSkillConstraint";
                case FlatVrpModel.VIOL_WINDOW, FlatVrpModel.VIOL_SHIFT, FlatVrpModel.VIOL_DURATION ->
                        "VehicleDependentTimeWindowConstraints";
                case FlatVrpModel.VIOL_CAPACITY -> paired
                        ? "PickupAndDeliverShipmentLoadActivityLevelConstraint"
                        : "ServiceLoadActivityLevelConstraint";
                case FlatVrpModel.VIOL_DISTANCE -> "MaxDistanceConstraint";
                case FlatVrpModel.VIOL_RIDE -> "MaxTimeInVehicleConstraint";
                case FlatVrpModel.VIOL_TRAVEL -> "TravelConstraint";
                case FlatVrpModel.VIOL_JOBS -> "MaxJobsConstraint";
                default -> null;
            };
        }

        private static FlatVrpPolicy wrapWithTerminations(
                FlatVrpPolicy delegate,
                VehicleRoutingProblem vrp,
                List<PrematureAlgorithmTermination> terminations,
                List<VariationCoefficientTermination> vctListeners,
                Thread primaryThread,
                AtomicBoolean sharedStop) {
            return new FlatVrpPolicy() {
                @Override
                public double insertionCost(FlatVrpModel p, FlatVrpModel.Route r) {
                    return delegate.insertionCost(p, r);
                }

                @Override
                public double insertionCostEmpty(FlatVrpModel p, int vehicle) {
                    return delegate.insertionCostEmpty(p, vehicle);
                }

                @Override
                public double objective(
                        FlatVrpModel p, FlatVrpModel.Route[] routes, int routeCount,
                        int[] missing, int missingCount, double defaultCost) {
                    return delegate.objective(p, routes, routeCount, missing, missingCount, defaultCost);
                }

                @Override
                public void onSearchStart(double initialCost) {
                    delegate.onSearchStart(initialCost);
                    if (!vctListeners.isEmpty() && Thread.currentThread() == primaryThread) {
                        VehicleRoutingProblemSolution initSol = new VehicleRoutingProblemSolution(
                                Collections.emptyList(), Collections.emptyList(), initialCost);
                        List<VehicleRoutingProblemSolution> initList = Collections.singletonList(initSol);
                        for (int i = 0; i < vctListeners.size(); i++) {
                            vctListeners.get(i).informIterationStarts(1, vrp, initList);
                        }
                    }
                }

                @Override
                public void onProgress(int percent) {
                    delegate.onProgress(percent);
                }

                @Override
                public boolean shouldStop(int iteration, double candidate, boolean accepted, double best) {
                    if (delegate.shouldStop(iteration, candidate, accepted, best)) {
                        sharedStop.set(true);
                        return true;
                    }
                    if (sharedStop.get()) {
                        return true;
                    }
                    boolean isPrimary = Thread.currentThread() == primaryThread;
                    SearchStrategy.DiscoveredSolution discovered = null;
                    boolean stop = false;
                    for (int i = 0; i < terminations.size(); i++) {
                        PrematureAlgorithmTermination term = terminations.get(i);
                        if (term instanceof TimeTermination) {
                            if (term.isPrematureBreak(null)) {
                                stop = true;
                                break;
                            }
                        } else if (isPrimary) {
                            if (discovered == null) {
                                VehicleRoutingProblemSolution stub = new VehicleRoutingProblemSolution(
                                        Collections.emptyList(), Collections.emptyList(), candidate);
                                discovered = new SearchStrategy.DiscoveredSolution(stub, accepted, null);
                            }
                            if (term.isPrematureBreak(discovered)) {
                                stop = true;
                                break;
                            }
                        }
                    }
                    if (isPrimary && !vctListeners.isEmpty()) {
                        for (int i = 0; i < vctListeners.size(); i++) {
                            vctListeners.get(i).informIterationEnds(iteration, vrp, Collections.emptyList());
                        }
                    }
                    if (stop) {
                        sharedStop.set(true);
                        return true;
                    }
                    return false;
                }
            };
        }
    }
}
