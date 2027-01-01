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

package com.graphhopper.jsprit.core.algorithm.state;

import com.graphhopper.jsprit.core.problem.Location;
import com.graphhopper.jsprit.core.problem.cost.VehicleRoutingActivityCosts;
import com.graphhopper.jsprit.core.problem.cost.VehicleRoutingTransportCosts;
import com.graphhopper.jsprit.core.problem.solution.route.RouteVisitor;
import com.graphhopper.jsprit.core.problem.solution.route.VehicleRoute;
import com.graphhopper.jsprit.core.problem.solution.route.activity.TourActivity;
import com.graphhopper.jsprit.core.problem.vehicle.Vehicle;
import com.graphhopper.jsprit.core.problem.vehicle.VehicleDependent;

import java.util.*;

public class UpdateVehicleDependentPracticalTimeWindows implements RouteVisitor, StateUpdater, VehicleDependent {

    @Override
    public void visit(VehicleRoute route) {
        if (route.isEmpty()) return;
        List<TourActivity> acts = route.getTourActivities().getActivities();
        int n = acts.size();
        if (n == 0) return;

        Collection<Vehicle> vehicles = vehiclesToUpdate.get(route);
        TourActivity routeStart = route.getStart();
        Location routeEndLocation = route.getEnd().getLocation();
        Location routeStartLocation = routeStart.getLocation();

        for (Vehicle vehicle : vehicles) {
            boolean switchNotFeasible = false;

            // Backward pass: compute latest operation start time for each activity
            double latestArrTimeAtPrevAct = vehicle.getLatestArrival();
            Location prevLocation = vehicle.isReturnToDepot() ? vehicle.getEndLocation() : routeEndLocation;
            for (int i = n - 1; i >= 0; i--) {
                TourActivity activity = acts.get(i);
                TourActivity prevActInForwardOrder = (i > 0) ? acts.get(i - 1) : routeStart;
                Location actLocation = activity.getLocation();
                double potentialLatestArrivalTimeAtCurrAct = latestArrTimeAtPrevAct
                        - transportCosts.getBackwardTransportTime(actLocation, prevLocation, latestArrTimeAtPrevAct, route.getDriver(), vehicle)
                        - activityCosts.getActivityDuration(prevActInForwardOrder, activity, latestArrTimeAtPrevAct, route.getDriver(), vehicle);
                double latestArrivalTime = Math.min(activity.getTheoreticalLatestOperationStartTime(), potentialLatestArrivalTimeAtCurrAct);
                if (!switchNotFeasible && latestArrivalTime < activity.getTheoreticalEarliestOperationStartTime()) {
                    stateManager.putTypedInternalRouteState(route, vehicle, InternalStates.SWITCH_NOT_FEASIBLE, true);
                    switchNotFeasible = true;
                }
                stateManager.putInternalActivityDouble(activity, vehicle, InternalStates.LATEST_OPERATION_START_TIME, latestArrivalTime);
                latestArrTimeAtPrevAct = latestArrivalTime;
                prevLocation = actLocation;
            }

            // Forward pass: check earliest arrival feasibility for vehicle switching
            double earliestDepartureAtPrevAct = vehicle.getEarliestDeparture();
            Location earliestLocation = vehicle.getStartLocation() != null ? vehicle.getStartLocation() : routeStartLocation;
            TourActivity prevAct = routeStart;
            for (int i = 0; i < n; i++) {
                TourActivity activity = acts.get(i);
                Location actLocation = activity.getLocation();
                double potentialEarliestArrivalTimeAtCurrAct = earliestDepartureAtPrevAct
                        + transportCosts.getTransportTime(earliestLocation, actLocation, earliestDepartureAtPrevAct, route.getDriver(), vehicle);
                if (!switchNotFeasible && potentialEarliestArrivalTimeAtCurrAct > activity.getTheoreticalLatestOperationStartTime()) {
                    stateManager.putTypedInternalRouteState(route, vehicle, InternalStates.SWITCH_NOT_FEASIBLE, true);
                    switchNotFeasible = true;
                }
                double earliestStart = Math.max(potentialEarliestArrivalTimeAtCurrAct, activity.getTheoreticalEarliestOperationStartTime());
                earliestDepartureAtPrevAct = earliestStart
                        + activityCosts.getActivityDuration(prevAct, activity, earliestStart, route.getDriver(), vehicle);
                earliestLocation = actLocation;
                prevAct = activity;
            }
        }
    }

    public interface VehiclesToUpdate {

        Collection<Vehicle> get(VehicleRoute route);

    }

    private VehiclesToUpdate vehiclesToUpdate = route -> Collections.singletonList(route.getVehicle());

    private final StateManager stateManager;

    private final VehicleRoutingTransportCosts transportCosts;

    private final VehicleRoutingActivityCosts activityCosts;

    public UpdateVehicleDependentPracticalTimeWindows(StateManager stateManager, VehicleRoutingTransportCosts tpCosts, VehicleRoutingActivityCosts activityCosts) {
        super();
        this.stateManager = stateManager;
        this.transportCosts = tpCosts;
        this.activityCosts = activityCosts;
    }

    public void setVehiclesToUpdate(VehiclesToUpdate vehiclesToUpdate) {
        this.vehiclesToUpdate = vehiclesToUpdate;
    }

    /** what the time-window states read from a vehicle, directly and through the cost functions */
    @Override
    public Object vehicleKey(Vehicle vehicle) {
        return Arrays.asList(vehicle.getEarliestDeparture(), vehicle.getLatestArrival(),
            VehicleDependent.locationKey(transportCosts, vehicle.getStartLocation()), VehicleDependent.locationKey(transportCosts, vehicle.getEndLocation()),
            vehicle.isReturnToDepot(), VehicleDependent.keyOf(transportCosts, vehicle), VehicleDependent.keyOf(activityCosts, vehicle));
    }

}

