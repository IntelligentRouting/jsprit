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

package com.graphhopper.jsprit.core.problem;

import java.util.Collection;
import java.util.Collections;
import java.util.HashSet;
import java.util.Set;

/**
 * Skill container managing skills
 */
public class Skills {

    private static final String[] EMPTY_ARRAY = new String[0];

    private static final Skills EMPTY = new Skills();

    /**
     * Returns an immutable empty {@link Skills} instance.
     */
    public static Skills empty() {
        return EMPTY;
    }

    public static class Builder {

        /**
         * Returns new instance of skill-builder.
         *
         * @return builder
         */
        public static Builder newInstance() {
            return new Builder();
        }

        private Set<String> skills = new HashSet<>();

        /**
         * Adds skill. Skill is transformed into lowerCase.
         *
         * @param skill skill to be added
         * @return builder
         */
        public Builder addSkill(String skill) {
            skills.add(skill.trim().toLowerCase());
            return this;
        }

        /**
         * Adds a collection of skills.
         *
         * @param skills collection of skills to be added
         * @return builder
         */
        public Builder addAllSkills(Collection<String> skills) {
            for (String skill : skills) addSkill(skill);
            return this;
        }

        /**
         * Adds all already-normalized skills from another {@link Skills} instance.
         *
         * @param other skills to add
         * @return builder
         */
        public Builder addAllSkills(Skills other) {
            if (other != null) {
                for (int i = 0; i < other.skillArray.length; i++) {
                    skills.add(other.skillArray[i]);
                }
            }
            return this;
        }

        /**
         * Builds the skill container and returns it.
         *
         * @return skills
         */
        public Skills build() {
            return skills.isEmpty() ? EMPTY : new Skills(this);
        }

    }

    private final Set<String> skills;

    private final Set<String> unmodifiableSkills;

    private final String[] skillArray;

    private Skills() {
        this.skills = Collections.emptySet();
        this.unmodifiableSkills = Collections.emptySet();
        this.skillArray = EMPTY_ARRAY;
    }

    private Skills(Builder builder) {
        this.skills = new HashSet<>(builder.skills);
        this.unmodifiableSkills = Collections.unmodifiableSet(this.skills);
        this.skillArray = this.skills.toArray(new String[0]);
    }

    /**
     * Returns true if this container holds no skills.
     */
    public boolean isEmpty() {
        return skillArray.length == 0;
    }

    /**
     * Returns an unmodifiable set of skills. All skills are inLowerCase.
     *
     * @return set of skills in this containter
     */
    public Set<String> values() {
        return unmodifiableSkills;
    }

    public String toString() {
        StringBuilder s = new StringBuilder("[");
        for (int i = 0; i < skillArray.length; i++) {
            if (i > 0) s.append(", ");
            s.append(skillArray[i]);
        }
        s.append("]");
        return s.toString();
    }

    /**
     * Not case sensitive.
     *
     * @param skill which is checked whether it is in skill container or not
     * @return true if skill is included, false otherwise
     */
    public boolean containsSkill(String skill) {
        if (skillArray.length == 0) return false;
        return skills.contains(skill.trim().toLowerCase());// trim to be consistent with addSkill()
    }

    /**
     * Returns true if this container holds every skill present in {@code required}.
     */
    public boolean containsAll(Skills required) {
        if (required == null || required.skillArray.length == 0) return true;
        if (this.skillArray.length < required.skillArray.length) return false;
        for (int i = 0; i < required.skillArray.length; i++) {
            if (!this.skills.contains(required.skillArray[i])) {
                return false;
            }
        }
        return true;
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (o == null || getClass() != o.getClass()) return false;

        Skills skills1 = (Skills) o;

        return skills != null ? skills.equals(skills1.skills) : skills1.skills == null;
    }

    @Override
    public int hashCode() {
        return skills != null ? skills.hashCode() : 0;
    }
}
