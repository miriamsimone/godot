/**************************************************************************/
/*  pose_distance.h                                                       */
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

#pragma once

#include "core/object/object.h"
#include "core/templates/hash_map.h"
#include "scene/3d/skeleton_3d.h"
#include "scene/resources/skeleton_profile.h"

class PoseDistance : public Object {
	GDCLASS(PoseDistance, Object);

public:
	enum ConstraintType {
		MUSCLE, // Smooth spring-like resistance (shoulders, hips, spine, neck, fingers)
		BONE,   // Hard stop (wrists, ankles)
		HYBRID  // Intermediate behavior (elbows, knees - between muscle and bone)
	};

private:
	static PoseDistance *singleton;

	// Cached skeleton profile for reference poses
	Ref<SkeletonProfileHumanoid> skeleton_profile;

	// ROM limits in degrees for each joint
	HashMap<StringName, real_t> rom_limits;

	// Constraint types for each joint
	HashMap<StringName, ConstraintType> constraint_types;

	// Joint coupling for kinematic chains
	struct JointCoupling {
		real_t neutral_angle = 0.0;     // Child's angle when parent is at 0°
		real_t coupling_strength = 0.0; // How much parent rotation influences child
	};
	HashMap<StringName, JointCoupling> joint_couplings;

	void _initialize_rom_limits();
	void _initialize_joint_couplings();

protected:
	static void _bind_methods();

public:
	static PoseDistance *get_singleton();

	// Get the ROM limit in degrees for a specific bone
	real_t get_rom_limit(const StringName &p_bone_name) const;

	// Get the constraint type for a specific bone
	ConstraintType get_constraint_type(const StringName &p_bone_name) const;

	// Get the hinge axis for a bone from SkeletonProfileHumanoid reference pose
	Vector3 get_hinge_axis(const StringName &p_bone_name) const;

	// Get signed rotation angle in degrees around the bone's hinge axis
	// Positive = typical flexion direction, Negative = extension/hyperextension
	real_t get_signed_angle(const StringName &p_bone_name, const Quaternion &p_rotation) const;

	// Get coupled target angle for a child joint based on parent joint rotation
	// Returns the natural angle the child should be at given parent's current angle
	// Example: get_coupled_angle("LeftUpperArm", 60.0, "LeftLowerArm") -> ~5° (elbow extends when shoulder back)
	real_t get_coupled_angle(const StringName &p_parent_bone, real_t p_parent_angle, const StringName &p_child_bone) const;

	// Compute configuration difficulty (0.0 = easy/neutral, 1.0 = at limit)
	real_t compute_configuration_difficulty(const StringName &p_bone_name, const Quaternion &p_rotation) const;

	PoseDistance();
	~PoseDistance();
};

VARIANT_ENUM_CAST(PoseDistance::ConstraintType);
