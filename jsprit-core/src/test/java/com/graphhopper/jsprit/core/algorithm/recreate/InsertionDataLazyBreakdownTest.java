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
package com.graphhopper.jsprit.core.algorithm.recreate;

import org.junit.jupiter.api.Test;

import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

class InsertionDataLazyBreakdownTest {

    @Test
    void lazyBreakdownMaterializesOnceOnDemand() {
        InsertionData data = new InsertionData(42.0, -1, 0, null, null);
        AtomicInteger calls = new AtomicInteger();
        data.setCostBreakdownSupplier(() -> {
            calls.incrementAndGet();
            InsertionCostBreakdown b = new InsertionCostBreakdown();
            b.add("ActivityInsertion", 42.0);
            return b;
        });

        assertEquals(0, calls.get(), "Supplier must not run before getCostBreakdown()");
        InsertionCostBreakdown first = data.getCostBreakdown();
        InsertionCostBreakdown second = data.getCostBreakdown();
        assertEquals(1, calls.get(), "Supplier must run exactly once");
        assertSame(first, second);
        assertEquals(42.0, first.getTotal(), 1e-9);

        InsertionCostBreakdown explicit = new InsertionCostBreakdown();
        explicit.add("Override", 7.0);
        data.setCostBreakdown(explicit);
        assertSame(explicit, data.getCostBreakdown());
    }
}
