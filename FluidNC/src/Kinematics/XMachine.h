// Copyright (c) 2026 -	Bart Dring
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

/*
	XMachine.h

	XMachine is a four-cord ("dual WallPlotter") kinematic system: a tool head
	suspended by two cords from above (a standard WallPlotter pair) plus two
	cords from below (a mirrored WallPlotter pair). All four cords are driven
	by stepper motors, so the head position is defined by all four cord
	lengths, with no programmatic slip/wind compensation.

	Top pair:  standard WallPlotter behavior.
	Bottom pair: mirrored. When the top pair lowers the head (its cords pay
	out), the bottom pair raises it (its cords wind in), and vice versa.
	Left/right pulling is identical for both pairs. This mirroring follows
	directly from the bottom anchors being the mirror of the top anchors
	across the X axis, combined with the same cord-to-motor mapping as the
	standard WallPlotter (left cord motor runs backward).
*/

#include "Kinematics.h"

namespace Kinematics {
    class XMachine : public KinematicSystem {
    public:
        XMachine(const char* name) : KinematicSystem(name) {}

        XMachine(const XMachine&)            = delete;
        XMachine(XMachine&&)                 = delete;
        XMachine& operator=(const XMachine&) = delete;
        XMachine& operator=(XMachine&&)      = delete;

        // Kinematic Interface

        void init() override;
        bool canHome(AxisMask axisMask) override;
        void init_position() override;
        bool cartesian_to_motors(float* target, plan_line_data_t* pl_data, float* position) override;
        void motors_to_cartesian(float* cartesian, float* motors, axis_t n_axis) override;
        bool transform_cartesian_to_motors(float* motors, float* cartesian) override;
        bool kinematics_homing(AxisMask& axisMask) override;

        // Configuration handlers:
        void validate() override;
        void group(Configuration::HandlerBase& handler) override;
        void afterParse() override {}

        ~XMachine() {}

    private:
        // Geometric cord lengths from a cartesian position.
        void xy_to_lengths(float x, float y, float& top_left, float& top_right, float& bottom_left, float& bottom_right);
        // Inverse of the top-pair mapping used in motors_to_cartesian().
        void lengths_to_xy(float left_length, float right_length, float& x, float& y);
        bool is_cord_axis(axis_t axis) const;

        // State
        float zero_top_left;     //  The top-left cord offset corresponding to cartesian (0, 0).
        float zero_top_right;    //  The top-right cord offset corresponding to cartesian (0, 0).
        float zero_bottom_left;  //  The bottom-left cord offset corresponding to cartesian (0, 0).
        float zero_bottom_right; //  The bottom-right cord offset corresponding to cartesian (0, 0).
        float last_motor_segment_end[MAX_N_AXIS];

        // Parameters
        int32_t _left_top_axis     = 0;
        float   _left_top_anchor_x = -100;
        float   _left_top_anchor_y = 100;

        int32_t _right_top_axis     = 1;
        float   _right_top_anchor_x = 100;
        float   _right_top_anchor_y = 100;

        int32_t _left_bottom_axis     = 3;
        float   _left_bottom_anchor_x = -100;
        float   _left_bottom_anchor_y = -100;

        int32_t _right_bottom_axis     = 4;
        float   _right_bottom_anchor_x = 100;
        float   _right_bottom_anchor_y = -100;

        float _segment_length = 10;
    };
}  //  namespace Kinematics
