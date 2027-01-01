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
package com.graphhopper.jsprit.core.problem.vehicle;

import com.graphhopper.jsprit.core.problem.VehicleRoutingProblem;
import com.graphhopper.jsprit.core.problem.job.Break;
import com.graphhopper.jsprit.core.problem.job.Job;
import com.graphhopper.jsprit.core.problem.solution.route.VehicleRoute;
import com.graphhopper.jsprit.core.problem.solution.route.activity.TourActivity;

import java.util.*;
import java.util.function.Function;

/**
 * A fixed partition of a fleet: every vehicle belongs to exactly one class, classes are numbered from 0.
 * <p>
 * The partition says which vehicles are the same with respect to one question. The state manager uses one
 * to decide which vehicles share their vehicle-dependent states: a state is computed once per class, for the
 * class' representative, and read for any vehicle of the class. The key function must therefore cover every
 * vehicle attribute a state updater reads.
 * <p>
 * The partition is built once and does not change during the search.
 */
public abstract class VehicleClasses {

    /** The class of the vehicle, in [0, {@link #size()}). */
    public abstract int classOf(Vehicle vehicle);

    /** Exclusive upper bound of the class numbers. */
    public abstract int size();

    /** One vehicle per class, in the order of the classes' first vehicle in the fleet. */
    public abstract List<Vehicle> representatives();

    /** The vehicles of the class in fleet order; empty for a class number no vehicle has. */
    public abstract List<Vehicle> members(int vehicleClass);

    /**
     * What a fleet manager uses by default when a {@link VehicleRoutingProblem} is available:
     * groups vehicles by their operational attributes (capacity dimensions, cost parameters, max velocity,
     * profile, userData, start/end locations, shift window, return flag, break) and only the skills actually
     * required by at least one job in the problem. Distinct {@code typeId} strings or unused per-vehicle
     * lock skills therefore do not split otherwise identical vehicles into separate classes.
     */
    public static VehicleClasses fleetDefault(VehicleRoutingProblem vrp) {
        return fleetDefault(vrp.getVehicles(), vrp);
    }

    public static VehicleClasses fleetDefault(Collection<? extends Vehicle> vehicles, VehicleRoutingProblem vrp) {
        Set<String> requiredSkills = new HashSet<>();
        for (Job job : vrp.getJobs().values()) {
            requiredSkills.addAll(job.getRequiredSkills().values());
        }
        for (VehicleRoute route : vrp.getInitialVehicleRoutes()) {
            for (TourActivity act : route.getActivities()) {
                if (act instanceof TourActivity.JobActivity ja) {
                    requiredSkills.addAll(ja.getJob().getRequiredSkills().values());
                }
            }
        }
        return by(vehicles, v -> problemFleetKey(v, requiredSkills));
    }

    private static Object problemFleetKey(Vehicle v, Set<String> requiredSkills) {
        VehicleType type = v.getType();
        VehicleTypeImpl.VehicleCostParams cp = type.getVehicleCostParams();
        List<Object> key = new ArrayList<>(18);
        key.add(type.getCapacityDimensions());
        key.add(cp.fix);
        key.add(cp.perDistanceUnit);
        key.add(cp.perTransportTimeUnit);
        key.add(cp.perWaitingTimeUnit);
        key.add(cp.perServiceTimeUnit);
        key.add(type.getMaxVelocity());
        key.add(type.getProfile());
        key.add(type.getUserData());
        key.add(v.getUserData());
        key.add(v.getStartLocation() == null ? null : v.getStartLocation().getId());
        key.add(v.getEndLocation() == null ? null : v.getEndLocation().getId());
        key.add(v.getEarliestDeparture());
        key.add(v.getLatestArrival());
        if (requiredSkills.isEmpty()) {
            key.add(Collections.emptySet());
        } else {
            Set<String> effective = null;
            for (String skill : v.getSkills().values()) {
                if (requiredSkills.contains(skill)) {
                    if (effective == null) effective = new HashSet<>();
                    effective.add(skill);
                }
            }
            key.add(effective == null ? Collections.emptySet() : effective);
        }
        key.add(v.isReturnToDepot());
        Break br = v.getBreak();
        if (br != null) {
            key.add(new ArrayList<>(br.getTimeWindows()));
            key.add(br.getServiceDuration());
            key.add(br.hasVariableLocation() || br.getLocation() == null ? null : br.getLocation().getId());
        }
        return key;
    }

    /**
     * What a fleet manager uses by default to decide which vehicles are interchangeable for an insertion:
     * type, start and end location, earliest start, latest end, skills, return flag (the fields of the
     * deprecated {@link VehicleTypeKey}) and the vehicle's break (time windows and duration). A problem with
     * further vehicle attributes that constraints or costs read has to bring its own classes.
     */
    public static VehicleClasses fleetDefault(Collection<? extends Vehicle> vehicles) {
        return by(vehicles, VehicleClasses::defaultFleetKey);
    }

    private static Object defaultFleetKey(Vehicle v) {
        List<Object> key = new ArrayList<>(9);
        key.add(v.getType().getTypeId());
        key.add(v.getStartLocation() == null ? null : v.getStartLocation().getId());
        key.add(v.getEndLocation() == null ? null : v.getEndLocation().getId());
        key.add(v.getEarliestDeparture());
        key.add(v.getLatestArrival());
        key.add(v.getSkills());
        key.add(v.isReturnToDepot());
        if (v.getBreak() != null) {
            key.add(new ArrayList<>(v.getBreak().getTimeWindows()));
            key.add(v.getBreak().getServiceDuration());
        }
        return key;
    }

    /**
     * Vehicles with equal {@link Vehicle#getVehicleTypeIdentifier()} form a class; the class number is the
     * problem's type key index. This is what the state manager did before classes existed.
     */
    public static VehicleClasses byTypeKey(VehicleRoutingProblem vrp) {
        return new ByTypeKey(vrp);
    }

    /**
     * Vehicles with equal keys form a class. A vehicle that is not one of the given vehicles is classified by
     * its key; if no given vehicle has that key, {@link #classOf(Vehicle)} throws.
     */
    public static VehicleClasses by(Collection<? extends Vehicle> vehicles, Function<Vehicle, ?> key) {
        return new ByKey(vehicles, key);
    }

    /**
     * Lock-free, zero-unboxing open-addressed identity lookup table from {@link Vehicle} instance to class id.
     * Built once during construction and never mutated, so concurrent reads are thread-safe.
     */
    private static final class VehicleIdentityIndex {
        private final Vehicle[] keys;
        private final int[] values;
        private final int mask;

        VehicleIdentityIndex(int expectedSize) {
            int cap = 8;
            int minCap = Math.max(8, expectedSize * 4);
            while (cap < minCap) cap <<= 1;
            this.keys = new Vehicle[cap];
            this.values = new int[cap];
            this.mask = cap - 1;
        }

        boolean putIfAbsent(Vehicle v, int classId) {
            int slot = mix(System.identityHashCode(v)) & mask;
            while (true) {
                Vehicle existing = keys[slot];
                if (existing == null) {
                    keys[slot] = v;
                    values[slot] = classId;
                    return true;
                }
                if (existing == v) return false;
                slot = (slot + 1) & mask;
            }
        }

        int get(Vehicle v) {
            int slot = mix(System.identityHashCode(v)) & mask;
            while (true) {
                Vehicle existing = keys[slot];
                if (existing == v) return values[slot];
                if (existing == null) return -1;
                slot = (slot + 1) & mask;
            }
        }

        private static int mix(int h) {
            h ^= (h >>> 16);
            return h * 0x85ebca6b;
        }
    }

    private static final class ByTypeKey extends VehicleClasses {

        private final VehicleRoutingProblem vrp;

        private final int size;

        private final List<Vehicle> representatives;

        private final List<List<Vehicle>> members = new ArrayList<>();

        private final VehicleIdentityIndex identityIndex;

        ByTypeKey(VehicleRoutingProblem vrp) {
            this.vrp = vrp;
            int max = 0;
            Map<VehicleTypeKey, Vehicle> byKey = new LinkedHashMap<>();
            identityIndex = new VehicleIdentityIndex(vrp.getVehicles().size());
            for (Vehicle v : vrp.getVehicles()) {
                int c = vrp.getVehicleTypeKeyIndex(v.getVehicleTypeIdentifier());
                identityIndex.putIfAbsent(v, c);
                max = Math.max(max, c);
                byKey.putIfAbsent(v.getVehicleTypeIdentifier(), v);
                while (members.size() <= c) members.add(new ArrayList<>());
                members.get(c).add(v);
            }
            size = max + 1;
            while (members.size() < size) members.add(new ArrayList<>());
            representatives = Collections.unmodifiableList(new ArrayList<>(byKey.values()));
        }

        @Override
        public List<Vehicle> members(int vehicleClass) {
            return Collections.unmodifiableList(members.get(vehicleClass));
        }

        @Override
        public int classOf(Vehicle vehicle) {
            int c = identityIndex.get(vehicle);
            if (c >= 0) return c;
            return vrp.getVehicleTypeKeyIndex(vehicle.getVehicleTypeIdentifier());
        }

        @Override
        public int size() {
            return size;
        }

        @Override
        public List<Vehicle> representatives() {
            return representatives;
        }
    }

    private static final class ByKey extends VehicleClasses {

        private final Function<Vehicle, ?> key;

        private final Map<Object, Integer> classOfKey = new HashMap<>();

        private final List<Vehicle> representatives;

        private final List<List<Vehicle>> members = new ArrayList<>();

        private final VehicleIdentityIndex identityIndex;

        ByKey(Collection<? extends Vehicle> vehicles, Function<Vehicle, ?> key) {
            this.key = key;
            List<Vehicle> reps = new ArrayList<>();
            identityIndex = new VehicleIdentityIndex(vehicles.size());
            for (Vehicle v : vehicles) {
                Object k = key.apply(v);
                Integer c = classOfKey.get(k);
                if (c == null) {
                    c = reps.size();
                    classOfKey.put(k, c);
                    reps.add(v);
                    members.add(new ArrayList<>());
                }
                if (identityIndex.putIfAbsent(v, c)) {
                    members.get(c).add(v);
                }
            }
            representatives = Collections.unmodifiableList(reps);
        }

        @Override
        public List<Vehicle> members(int vehicleClass) {
            return Collections.unmodifiableList(members.get(vehicleClass));
        }

        @Override
        public int classOf(Vehicle vehicle) {
            int c = identityIndex.get(vehicle);
            if (c >= 0) return c;
            Integer byKey = classOfKey.get(key.apply(vehicle));
            if (byKey == null)
                throw new IllegalArgumentException("vehicle " + vehicle.getId() + " belongs to no vehicle class: it is not part of the fleet the classes were built from and no vehicle of that fleet has its key");
            return byKey;
        }

        @Override
        public int size() {
            return representatives.size();
        }

        @Override
        public List<Vehicle> representatives() {
            return representatives;
        }
    }
}
