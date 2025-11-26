/**************************************************************************/
/*  pose_distance.cpp                                                     */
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

#include "pose_distance.h"

#include "core/math/math_funcs.h"
#include "scene/resources/skeleton_profile.h"

PoseDistance *PoseDistance::singleton = nullptr;

void PoseDistance::_initialize_rom_limits() {
	// Initialize ROM limits based on SkeletonProfileHumanoid bones
	// Values in degrees based on human anatomical range of motion
	// Most joints default to MUSCLE constraint type

	// Spine and neck (MUSCLE - default)
	rom_limits["Root"] = 360.0; // Root can rotate freely
	rom_limits["Hips"] = 120.0; // Hip flexion
	rom_limits["Spine"] = 60.0; // Spine flexion
	rom_limits["Chest"] = 45.0; // Chest rotation
	rom_limits["UpperChest"] = 45.0;
	rom_limits["Neck"] = 50.0; // Neck flexion
	rom_limits["Head"] = 50.0; // Head rotation

	constraint_types["Root"] = MUSCLE;
	constraint_types["Hips"] = MUSCLE;
	constraint_types["Spine"] = MUSCLE;
	constraint_types["Chest"] = MUSCLE;
	constraint_types["UpperChest"] = MUSCLE;
	constraint_types["Neck"] = MUSCLE;
	constraint_types["Head"] = MUSCLE;

	// Face (limited motion) - MUSCLE
	rom_limits["LeftEye"] = 45.0;
	rom_limits["RightEye"] = 45.0;
	rom_limits["Jaw"] = 35.0;

	constraint_types["LeftEye"] = MUSCLE;
	constraint_types["RightEye"] = MUSCLE;
	constraint_types["Jaw"] = MUSCLE;

	// Left arm
	rom_limits["LeftShoulder"] = 180.0; // Shoulder flexion/abduction - MUSCLE
	rom_limits["LeftUpperArm"] = 180.0; // Shoulder joint - MUSCLE
	rom_limits["LeftLowerArm"] = 145.0; // Elbow flexion - HYBRID
	rom_limits["LeftHand"] = 80.0; // Wrist flexion/extension - BONE

	constraint_types["LeftShoulder"] = MUSCLE;
	constraint_types["LeftUpperArm"] = MUSCLE;
	constraint_types["LeftLowerArm"] = HYBRID; // Elbow: flexion (muscle) vs extension (bone)
	constraint_types["LeftHand"] = BONE; // Wrist: hard bone stop

	// Right arm (mirror of left)
	rom_limits["RightShoulder"] = 180.0;
	rom_limits["RightUpperArm"] = 180.0;
	rom_limits["RightLowerArm"] = 145.0;
	rom_limits["RightHand"] = 80.0;

	constraint_types["RightShoulder"] = MUSCLE;
	constraint_types["RightUpperArm"] = MUSCLE;
	constraint_types["RightLowerArm"] = HYBRID;
	constraint_types["RightHand"] = BONE;

	// Left hand fingers (MUSCLE - default for all)
	rom_limits["LeftThumbMetacarpal"] = 50.0;
	rom_limits["LeftThumbProximal"] = 80.0;
	rom_limits["LeftThumbDistal"] = 80.0;
	rom_limits["LeftIndexProximal"] = 90.0;
	rom_limits["LeftIndexIntermediate"] = 100.0;
	rom_limits["LeftIndexDistal"] = 90.0;
	rom_limits["LeftMiddleProximal"] = 90.0;
	rom_limits["LeftMiddleIntermediate"] = 100.0;
	rom_limits["LeftMiddleDistal"] = 90.0;
	rom_limits["LeftRingProximal"] = 90.0;
	rom_limits["LeftRingIntermediate"] = 100.0;
	rom_limits["LeftRingDistal"] = 90.0;
	rom_limits["LeftLittleProximal"] = 90.0;
	rom_limits["LeftLittleIntermediate"] = 100.0;
	rom_limits["LeftLittleDistal"] = 90.0;

	constraint_types["LeftThumbMetacarpal"] = MUSCLE;
	constraint_types["LeftThumbProximal"] = MUSCLE;
	constraint_types["LeftThumbDistal"] = MUSCLE;
	constraint_types["LeftIndexProximal"] = MUSCLE;
	constraint_types["LeftIndexIntermediate"] = MUSCLE;
	constraint_types["LeftIndexDistal"] = MUSCLE;
	constraint_types["LeftMiddleProximal"] = MUSCLE;
	constraint_types["LeftMiddleIntermediate"] = MUSCLE;
	constraint_types["LeftMiddleDistal"] = MUSCLE;
	constraint_types["LeftRingProximal"] = MUSCLE;
	constraint_types["LeftRingIntermediate"] = MUSCLE;
	constraint_types["LeftRingDistal"] = MUSCLE;
	constraint_types["LeftLittleProximal"] = MUSCLE;
	constraint_types["LeftLittleIntermediate"] = MUSCLE;
	constraint_types["LeftLittleDistal"] = MUSCLE;

	// Right hand fingers (mirror of left) - MUSCLE
	rom_limits["RightThumbMetacarpal"] = 50.0;
	rom_limits["RightThumbProximal"] = 80.0;
	rom_limits["RightThumbDistal"] = 80.0;
	rom_limits["RightIndexProximal"] = 90.0;
	rom_limits["RightIndexIntermediate"] = 100.0;
	rom_limits["RightIndexDistal"] = 90.0;
	rom_limits["RightMiddleProximal"] = 90.0;
	rom_limits["RightMiddleIntermediate"] = 100.0;
	rom_limits["RightMiddleDistal"] = 90.0;
	rom_limits["RightRingProximal"] = 90.0;
	rom_limits["RightRingIntermediate"] = 100.0;
	rom_limits["RightRingDistal"] = 90.0;
	rom_limits["RightLittleProximal"] = 90.0;
	rom_limits["RightLittleIntermediate"] = 100.0;
	rom_limits["RightLittleDistal"] = 90.0;

	constraint_types["RightThumbMetacarpal"] = MUSCLE;
	constraint_types["RightThumbProximal"] = MUSCLE;
	constraint_types["RightThumbDistal"] = MUSCLE;
	constraint_types["RightIndexProximal"] = MUSCLE;
	constraint_types["RightIndexIntermediate"] = MUSCLE;
	constraint_types["RightIndexDistal"] = MUSCLE;
	constraint_types["RightMiddleProximal"] = MUSCLE;
	constraint_types["RightMiddleIntermediate"] = MUSCLE;
	constraint_types["RightMiddleDistal"] = MUSCLE;
	constraint_types["RightRingProximal"] = MUSCLE;
	constraint_types["RightRingIntermediate"] = MUSCLE;
	constraint_types["RightRingDistal"] = MUSCLE;
	constraint_types["RightLittleProximal"] = MUSCLE;
	constraint_types["RightLittleIntermediate"] = MUSCLE;
	constraint_types["RightLittleDistal"] = MUSCLE;

	// Left leg
	rom_limits["LeftUpperLeg"] = 120.0; // Hip flexion - MUSCLE
	rom_limits["LeftLowerLeg"] = 135.0; // Knee flexion - HYBRID
	rom_limits["LeftFoot"] = 50.0; // Ankle plantarflexion - BONE
	rom_limits["LeftToes"] = 45.0; // MUSCLE

	constraint_types["LeftUpperLeg"] = MUSCLE;
	constraint_types["LeftLowerLeg"] = HYBRID; // Knee: flexion (muscle) vs extension (bone)
	constraint_types["LeftFoot"] = BONE; // Ankle: hard bone stop
	constraint_types["LeftToes"] = MUSCLE;

	// Right leg (mirror of left)
	rom_limits["RightUpperLeg"] = 120.0;
	rom_limits["RightLowerLeg"] = 135.0;
	rom_limits["RightFoot"] = 50.0;
	rom_limits["RightToes"] = 45.0;

	constraint_types["RightUpperLeg"] = MUSCLE;
	constraint_types["RightLowerLeg"] = HYBRID;
	constraint_types["RightFoot"] = BONE;
	constraint_types["RightToes"] = MUSCLE;
}

void PoseDistance::_initialize_joint_couplings() {
	// Initialize kinematic chain couplings based on biomechanics
	// Format: child_bone -> {neutral_angle, coupling_strength}

	// Arm coupling: Shoulder rotation influences elbow
	// When shoulder swings back (+), elbow extends (smaller angle)
	// When shoulder swings forward (-), elbow flexes (larger angle)
	JointCoupling elbow_coupling;
	elbow_coupling.neutral_angle = 27.5; // Elbow angle when shoulder at 0°
	elbow_coupling.coupling_strength = 0.375; // How much shoulder influences elbow

	joint_couplings["LeftLowerArm"] = elbow_coupling;
	joint_couplings["RightLowerArm"] = elbow_coupling;

	// Could add more couplings here:
	// - Hip influences knee
	// - Wrist follows elbow
	// - etc.
}

void PoseDistance::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_rom_limit", "bone_name"), &PoseDistance::get_rom_limit);
	ClassDB::bind_method(D_METHOD("get_constraint_type", "bone_name"), &PoseDistance::get_constraint_type);
	ClassDB::bind_method(D_METHOD("get_hinge_axis", "bone_name"), &PoseDistance::get_hinge_axis);
	ClassDB::bind_method(D_METHOD("get_signed_angle", "bone_name", "rotation"), &PoseDistance::get_signed_angle);
	ClassDB::bind_method(D_METHOD("get_coupled_angle", "parent_bone", "parent_angle", "child_bone"), &PoseDistance::get_coupled_angle);
	ClassDB::bind_method(D_METHOD("compute_configuration_difficulty", "bone_name", "rotation"), &PoseDistance::compute_configuration_difficulty);

	BIND_ENUM_CONSTANT(MUSCLE);
	BIND_ENUM_CONSTANT(BONE);
	BIND_ENUM_CONSTANT(HYBRID);
}

PoseDistance *PoseDistance::get_singleton() {
	return singleton;
}

real_t PoseDistance::get_rom_limit(const StringName &p_bone_name) const {
	if (rom_limits.has(p_bone_name)) {
		return rom_limits[p_bone_name];
	}
	// Default ROM for unknown bones
	return 90.0;
}

PoseDistance::ConstraintType PoseDistance::get_constraint_type(const StringName &p_bone_name) const {
	if (constraint_types.has(p_bone_name)) {
		return constraint_types[p_bone_name];
	}
	// Default to MUSCLE for unknown bones
	return MUSCLE;
}

Vector3 PoseDistance::get_hinge_axis(const StringName &p_bone_name) const {
	// Create SkeletonProfileHumanoid to get reference pose
	Ref<SkeletonProfileHumanoid> profile;
	profile.instantiate();

	int bone_idx = profile->find_bone(p_bone_name);
	if (bone_idx >= 0) {
		Transform3D ref_pose = profile->get_reference_pose(bone_idx);
		// For most hinge joints, rotation happens around the local Z-axis
		// This is the standard in Godot's humanoid skeleton
		return ref_pose.basis.get_column(2).normalized();
	}

	// Default to global Z-axis if bone not found
	return Vector3(0, 0, 1);
}

real_t PoseDistance::get_signed_angle(const StringName &p_bone_name, const Quaternion &p_rotation) const {
	// Get the hinge axis for this bone
	Vector3 hinge_axis = get_hinge_axis(p_bone_name);

	// Convert quaternion to axis-angle representation
	Vector3 quat_axis;
	real_t quat_angle;
	p_rotation.get_axis_angle(quat_axis, quat_angle);

	// Project the rotation onto the hinge axis to get signed angle
	// The sign tells us if it's flexion (+) or extension (-)
	real_t projected_rotation = quat_axis.dot(hinge_axis);
	real_t signed_angle_rad = quat_angle * SIGN(projected_rotation);

	// Convert to degrees
	return Math::rad_to_deg(signed_angle_rad);
}

real_t PoseDistance::get_coupled_angle(const StringName &p_parent_bone, real_t p_parent_angle, const StringName &p_child_bone) const {
	// Check if this child bone has a coupling defined
	if (!joint_couplings.has(p_child_bone)) {
		// No coupling defined, return neutral angle (0)
		return 0.0;
	}

	const JointCoupling &coupling = joint_couplings[p_child_bone];

	// Calculate coupled angle based on parent's rotation
	// Formula: child_angle = neutral + (parent_angle * coupling_strength)
	// Example: elbow = 27.5 + (shoulder * 0.375)
	//   - shoulder at +60° (back) → elbow = 27.5 + 22.5 = 50° (straighter)
	//   - shoulder at -60° (forward) → elbow = 27.5 - 22.5 = 5° (more bent)
	real_t coupled_angle = coupling.neutral_angle + (p_parent_angle * coupling.coupling_strength);

	return coupled_angle;
}

real_t PoseDistance::compute_configuration_difficulty(const StringName &p_bone_name, const Quaternion &p_rotation) const {
	// Get the rotation angle from the quaternion
	// Quaternion angle formula: angle = 2 * acos(w)
	real_t angle_rad = 2.0 * Math::acos(CLAMP(p_rotation.w, -1.0, 1.0));
	real_t angle_deg = Math::rad_to_deg(angle_rad);

	// Get ROM limit for this bone
	real_t rom_limit = get_rom_limit(p_bone_name);

	// Compute difficulty as ratio of current angle to ROM limit
	// 0.0 = neutral/comfortable, 1.0 = at limit
	real_t difficulty = CLAMP(angle_deg / rom_limit, 0.0, 1.0);

	// Get constraint type for this bone (default to MUSCLE if not set)
	ConstraintType type = MUSCLE;
	if (constraint_types.has(p_bone_name)) {
		type = constraint_types[p_bone_name];
	}

	// Apply different difficulty curves based on constraint type
	switch (type) {
		case MUSCLE:
			// Smoothstep: gradual spring-like resistance
			// Good for muscle/tissue-limited joints (shoulders, hips, neck, fingers)
			difficulty = difficulty * difficulty * (3.0 - 2.0 * difficulty);
			break;

		case BONE:
			// Steep exponential: gentle until very close, then hard wall
			// Good for bone-limited joints (wrists, ankles)
			difficulty = Math::pow(difficulty, (real_t)5.0);
			break;

		case HYBRID:
			// Intermediate curve: steeper than muscle, softer than bone
			// Good for joints with mixed constraints (elbows, knees)
			difficulty = Math::pow(difficulty, (real_t)3.0);
			break;
	}

	return difficulty;
}

PoseDistance::PoseDistance() {
	ERR_FAIL_COND_MSG(singleton != nullptr, "PoseDistance singleton already exists.");
	singleton = this;
	_initialize_rom_limits();
	_initialize_joint_couplings();
}

PoseDistance::~PoseDistance() {
	if (singleton == this) {
		singleton = nullptr;
	}
}
