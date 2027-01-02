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

import com.graphhopper.jsprit.core.problem.cost.VehicleRoutingTransportCosts;

/**
 * Marker interface declaring that a custom {@link VehicleRoutingTransportCosts} implementation
 * has time-independent distances and travel times (so precomputing flat per-profile tables in
 * {@link FlatVrpCompiler} is exact).
 *
 * <p>Implementations whose distances or travel times vary across individual vehicles sharing the
 * same {@link com.graphhopper.jsprit.core.problem.vehicle.VehicleType} must either also implement
 * {@link com.graphhopper.jsprit.core.problem.vehicle.VehicleDependent} or override
 * {@link #isVehicleInstanceDependent()} to return {@code true}.</p>
 */
public interface StaticTransportCosts extends VehicleRoutingTransportCosts {

    /**
     * Returns {@code true} if distance or travel time may vary across vehicles that share the same
     * {@link com.graphhopper.jsprit.core.problem.vehicle.VehicleType} (type ID, profile, and max
     * velocity) when {@link com.graphhopper.jsprit.core.problem.vehicle.VehicleDependent} is not
     * implemented.
     */
    default boolean isVehicleInstanceDependent() {
        return false;
    }
}
