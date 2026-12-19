// QuadPlotter - a 4-cord "4-tape" cable-driven plotter kinematic system.
//
// A tool head on a horizontal table is suspended by four cords, one machine
// axis per cord, with each cord wound on a motor drum whose anchor point is
// arbitrary (not necessarily a table corner).  Cord lengths are the machine
// coordinates; the head position is recovered from the two RIGID cords
// (forward0/forward1) via circle-circle intersection.  The remaining two
// cords usually run through spring tensioners: they stay taut but are
// redundant, so they are ignored in forward kinematics and only followed in
// inverse kinematics.
//
// Cords are converted from cartesian space to motor space by
// transform_cartesian_to_motors(), and from motor to cartesian space by
// motors_to_cartesian().
//
// Cords run as segments and feedrate is scaled in cartesian space the same
// way as WallPlotter/XMachine do it.

#pragma once

#include "Kinematics.h"

namespace Kinematics {
    class QuadPlotter : public KinematicSystem {
        private:
        // Four arbitrary cord anchors (drum centers), in the cartesian frame.
        float _anchor_x[4] = { -100.0f,  100.0f, 100.0f, -100.0f };
        float _anchor_y[4] = {  100.0f,  100.0f, -100.0f, -100.0f };

        // Machine axis used by each cord.
        int32_t _axis[4] = { 0, 1, 3, 4 };

        // Anchor indices of the two rigid (non-spring) cords used for
        // forward kinematics.  Must be different.
        int32_t _forward0 = 0;
        int32_t _forward1 = 1;

        // Cartesian point assumed at motor step zero (machine start position).
        float _home_x = 0.0f;
        float _home_y = 0.0f;

        // Cord length (mm) of one cartesian motion segment.
        float _segment_length = 10.0f;

        // Cord lengths at the machine start position (zero lengths).
        float zero_length[4];

        // Raw cord lengths at the end of the last sent segment, for feedrate
        // scaling; passthrough (cartesian) values on non-cord axes.
        float last_motor_segment_end[MAX_N_AXIS];

        // Cord length from (x, y) to each of the four anchors.
        void xy_to_lengths(float x, float y, float lengths[4]) const;

        // Head position from the four cord lengths: circle-circle intersection
        // with the two RIGID anchors (_forward0, _forward1); the mirror-image
        // branch is chosen as the one whose distances to the remaining anchors
        // best match the remaining (usually spring-loaded) cord lengths.
        void lengths_to_xy(const float lengths[4], float& x, float& y) const;

        bool is_cord_axis(axis_t axis) const {
            for (int i = 0; i < 4; i++) {
                if (axis == _axis[i]) {
                    return true;
                }
            }
            return false;
        }

    public:
        QuadPlotter(const char* name) : KinematicSystem(name) {}

        // Configuration interface.
        void group(Configuration::HandlerBase& handler) override;
        void validate() override;

        // Kinematic system interface.
        void init() override;
        void init_position() override;

        // Segment the cartesian move, scaling the feedrate by the cord-length
        // ratio of each segment (see WallPlotter/XMachine).
        bool cartesian_to_motors(float* target, plan_line_data_t* pl_data, float* position) override;

        // Inverse kinematics: cord length per axis = hypot to the anchor,
        // measured from the zero length at (home_x, home_y).  Positive motor
        // value = cord pays out (lengthens).  Z and any other non-cord axes
        // pass through.
        bool transform_cartesian_to_motors(float* motors, float* cartesian) override;

        // Forward kinematics: triangulate from the two rigid cords only.
        void motors_to_cartesian(float* cartesian, float* motors, axis_t n_axis) override;

        bool canHome(AxisMask axisMask) override;

        // No homing on this kinematics.
        bool kinematics_homing(AxisMask& axisMask) override { return false; }
    };
}
