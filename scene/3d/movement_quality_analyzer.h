/**************************************************************************/
/*  movement_quality_analyzer.h                                           */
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

#include "scene/3d/skeleton_modifier_3d.h"

class MovementQualityAnalyzer : public SkeletonModifier3D {
	GDCLASS(MovementQualityAnalyzer, SkeletonModifier3D);

private:
	// Configuration
	float velocity_threshold = 0.01f;

	// State tracking
	LocalVector<Transform3D> previous_pose;
	bool has_previous = false;

	// Energy flow analysis
	struct EnergyFlow {
		float magnitude = 0.0f;
		float coherence = 0.0f;
		float integration = 0.0f;
		PackedInt32Array active_joints;
	};

	EnergyFlow analyze_energy_transfer(const LocalVector<Transform3D> &p_current, const LocalVector<Transform3D> &p_previous, float p_delta);
	float compute_flow_coherence(const PackedInt32Array &p_active_joints, const LocalVector<float> &p_velocities, Skeleton3D *p_skeleton);
	float compute_integration_score(int p_active_count, int p_total_count);
	float get_bone_length(Skeleton3D *p_skeleton, int p_bone_idx);

protected:
	static void _bind_methods();
	virtual void _process_modification(double p_delta) override;

public:
	void set_velocity_threshold(float p_threshold);
	float get_velocity_threshold() const;
};
