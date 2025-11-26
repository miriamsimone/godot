/**************************************************************************/
/*  movement_quality_analyzer.cpp                                         */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#include "movement_quality_analyzer.h"

void MovementQualityAnalyzer::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_velocity_threshold", "threshold"), &MovementQualityAnalyzer::set_velocity_threshold);
	ClassDB::bind_method(D_METHOD("get_velocity_threshold"), &MovementQualityAnalyzer::get_velocity_threshold);

	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "velocity_threshold", PROPERTY_HINT_RANGE, "0.001,1.0,0.001,or_greater"), "set_velocity_threshold", "get_velocity_threshold");

	// Signals
	ADD_SIGNAL(MethodInfo("integrated_movement_detected",
			PropertyInfo(Variant::FLOAT, "magnitude"),
			PropertyInfo(Variant::FLOAT, "coherence"),
			PropertyInfo(Variant::FLOAT, "integration"),
			PropertyInfo(Variant::PACKED_INT32_ARRAY, "active_joints")));

	ADD_SIGNAL(MethodInfo("isolated_movement_detected",
			PropertyInfo(Variant::FLOAT, "magnitude"),
			PropertyInfo(Variant::FLOAT, "coherence"),
			PropertyInfo(Variant::FLOAT, "integration"),
			PropertyInfo(Variant::PACKED_INT32_ARRAY, "active_joints")));
}

void MovementQualityAnalyzer::set_velocity_threshold(float p_threshold) {
	velocity_threshold = MAX(0.001f, p_threshold);
}

float MovementQualityAnalyzer::get_velocity_threshold() const {
	return velocity_threshold;
}

void MovementQualityAnalyzer::_process_modification(double p_delta) {
	// Basic validation
	if (!is_inside_tree() || p_delta <= 0.0) {
		return;
	}

	Skeleton3D *skeleton = get_skeleton();
	if (!skeleton) {
		return;
	}

	int bone_count = skeleton->get_bone_count();
	if (bone_count == 0) {
		return;
	}

	// Capture current pose (global transforms for all bones)
	LocalVector<Transform3D> current_pose;
	current_pose.resize(bone_count);
	for (int i = 0; i < bone_count; i++) {
		current_pose[i] = skeleton->get_bone_global_pose(i);
	}

	// Initialize previous pose on first frame (need 2 frames for velocity calculation)
	if (!has_previous) {
		previous_pose = current_pose;
		has_previous = true;
		return;
	}

	// Analyze energy transfer using cotangent bundle approach (current + previous frames)
	EnergyFlow flow = analyze_energy_transfer(current_pose, previous_pose, p_delta);

	// Emit appropriate signal based on movement quality
	// Integrated movement: high coherence (>0.6), reasonable body participation (>0.2), and multiple joints (>1)
	// Isolated movement: single joint or low coherence or low integration
	if (flow.magnitude > velocity_threshold) {
		if (flow.coherence > 0.6f && flow.integration > 0.2f && flow.active_joints.size() > 1) {
			emit_signal("integrated_movement_detected", flow.magnitude, flow.coherence, flow.integration, flow.active_joints);
		} else {
			emit_signal("isolated_movement_detected", flow.magnitude, flow.coherence, flow.integration, flow.active_joints);
		}
	}

	// Store current as previous for next frame
	previous_pose = current_pose;
}

MovementQualityAnalyzer::EnergyFlow MovementQualityAnalyzer::analyze_energy_transfer(
		const LocalVector<Transform3D> &p_current,
		const LocalVector<Transform3D> &p_previous,
		float p_delta) {
	EnergyFlow result;

	Skeleton3D *skeleton = get_skeleton();
	if (!skeleton || p_delta <= 0.0f) {
		return result;
	}

	int bone_count = p_current.size();

	// 1. Compute joint velocities (positional)
	LocalVector<float> velocities;
	velocities.resize(bone_count);

	float max_velocity = 0.0f;
	for (int i = 0; i < bone_count; i++) {
		Vector3 pos_curr = p_current[i].origin;
		Vector3 pos_prev = p_previous[i].origin;
		velocities[i] = (pos_curr - pos_prev).length() / p_delta;
		max_velocity = MAX(max_velocity, velocities[i]);
	}

	result.magnitude = max_velocity;

	// 2. Identify active joints (velocity above threshold)
	PackedInt32Array active_joints;
	for (int i = 0; i < bone_count; i++) {
		if (velocities[i] > velocity_threshold) {
			active_joints.push_back(i);
		}
	}

	result.active_joints = active_joints;

	if (active_joints.size() == 0) {
		return result;
	}

	// 3. Calculate integration score (body participation)
	result.integration = compute_integration_score(active_joints.size(), bone_count);

	// 4. Calculate coherence (energy flow continuity)
	result.coherence = compute_flow_coherence(active_joints, velocities, skeleton);

	return result;
}

float MovementQualityAnalyzer::compute_flow_coherence(
		const PackedInt32Array &p_active_joints,
		const LocalVector<float> &p_velocities,
		Skeleton3D *p_skeleton) {
	if (p_active_joints.size() <= 1) {
		return 1.0f; // Single joint is perfectly coherent by definition
	}

	// Calculate mass-weighted kinetic energies for each active joint
	// Mass estimation: m ∝ L^1.5, so mass_weight ∝ sqrt(L)
	// See Winter's "Biomechanics and Motor Control" for empirical data on segment mass distribution
	LocalVector<float> weighted_energies;
	weighted_energies.resize(p_active_joints.size());

	for (int i = 0; i < p_active_joints.size(); i++) {
		int joint_idx = p_active_joints[i];
		float velocity = p_velocities[joint_idx];
		float bone_length = get_bone_length(p_skeleton, joint_idx);
		float mass_weight = Math::sqrt(MAX(bone_length, 0.01f)); // Minimum length to avoid division issues
		// Kinetic energy: KE = (1/2) * m * v^2, we omit the 1/2 constant as it cancels in ratios
		weighted_energies[i] = mass_weight * velocity * velocity;
	}

	// Energy continuity check: find minimum ratio between consecutive active joints
	// This detects both blocked joints (low energy downstream) and energy leaks (sudden drops)
	// A ratio close to 1.0 means energy flows smoothly without losses or blocks
	float min_ratio = 1.0f;
	const float EPSILON = 0.0001f;

	// Check for gaps in the kinetic chain indicating blocked/frozen joints
	// Key insight: In integrated movement, energy should flow from proximal (root) to distal (extremities)
	// If only distal joints are active while proximal joints are frozen, that's isolated/blocked movement

	if (p_active_joints.size() > 0) {
		int first_active = p_active_joints[0];

		// If there's a large gap before the first active joint, it means proximal joints are frozen
		// This is a clear sign of blocked movement (e.g., frozen pelvis/spine with only arms moving)
		if (first_active > 2) {  // More than 2 frozen proximal joints
			// Severe penalty for frozen root joints
			// The further from root the movement starts, the worse the coherence
			min_ratio = MIN(min_ratio, 0.2f / float(first_active));
		}

		// Also check for gaps between consecutive active joints
		for (int i = 1; i < p_active_joints.size(); i++) {
			int prev_joint = p_active_joints[i - 1];
			int curr_joint = p_active_joints[i];

			int gap = curr_joint - prev_joint;
			if (gap > 1) {
				// Gap in middle of chain = blocked joints
				min_ratio = MIN(min_ratio, 1.0f / float(gap));
			}
		}
	}

	// Then check energy ratios between consecutive active joints
	for (int i = 1; i < p_active_joints.size(); i++) {
		if (weighted_energies[i - 1] > EPSILON) {
			float ratio = weighted_energies[i] / weighted_energies[i - 1];
			min_ratio = MIN(min_ratio, ratio);
		}
	}

	return CLAMP(min_ratio, 0.0f, 1.0f);
}

float MovementQualityAnalyzer::compute_integration_score(int p_active_count, int p_total_count) {
	if (p_total_count == 0) {
		return 0.0f;
	}
	// Simple body participation metric
	// TODO: Could replace with Shannon entropy for energy distribution evenness
	return float(p_active_count) / float(p_total_count);
}

float MovementQualityAnalyzer::get_bone_length(Skeleton3D *p_skeleton, int p_bone_idx) {
	if (!p_skeleton || p_bone_idx < 0 || p_bone_idx >= p_skeleton->get_bone_count()) {
		return 0.1f; // Default length
	}

	// Get the bone's rest transform to calculate its length
	Transform3D rest = p_skeleton->get_bone_rest(p_bone_idx);
	float length = rest.origin.length();

	// If this bone has children, use distance to first child as length
	int child_count = p_skeleton->get_bone_children(p_bone_idx).size();
	if (child_count > 0) {
		PackedInt32Array children = p_skeleton->get_bone_children(p_bone_idx);
		int child_idx = children[0];
		Transform3D child_rest = p_skeleton->get_bone_rest(child_idx);
		length = child_rest.origin.length();
	}

	return MAX(length, 0.01f); // Minimum length to avoid issues
}
