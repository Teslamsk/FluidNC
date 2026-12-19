#include "QuadPlotter.h"

#include "Machine/MachineConfig.h"
#include "Limit.h"

#include <cmath>

namespace Kinematics {
    void QuadPlotter::group(Configuration::HandlerBase& handler) {
        // A tool head on a horizontal table suspended by four cords (a "4-tape"
        // cable-driven plotter), one machine axis per cord. Each cord is
        // attached to the head and wound on a motor drum whose anchor point is
        // arbitrary. Two of the cords (forward0, forward1) are rigid and define
        // the head position; the other two cords usually run through spring
        // tensioners (stayed taut but redundant) and are only followed, never
        // used for positioning.

        // @config anchor0_x
        // @default -100
        // @tuning per-machine
        // X position of cord 0's anchor point (motor drum center), mm.
        handler.item("anchor0_x", _anchor_x[0]);
        // @config anchor0_y
        // @default 100
        // @tuning per-machine
        // Y position of cord 0's anchor point (motor drum center), mm.
        handler.item("anchor0_y", _anchor_y[0]);
        // @config anchor1_x
        // @default 100
        // @tuning per-machine
        // X position of cord 1's anchor point (motor drum center), mm.
        handler.item("anchor1_x", _anchor_x[1]);
        // @config anchor1_y
        // @default 100
        // @tuning per-machine
        // Y position of cord 1's anchor point (motor drum center), mm.
        handler.item("anchor1_y", _anchor_y[1]);
        // @config anchor2_x
        // @default 100
        // @tuning per-machine
        // X position of cord 2's anchor point (motor drum center), mm.
        handler.item("anchor2_x", _anchor_x[2]);
        // @config anchor2_y
        // @default -100
        // @tuning per-machine
        // Y position of cord 2's anchor point (motor drum center), mm.
        handler.item("anchor2_y", _anchor_y[2]);
        // @config anchor3_x
        // @default -100
        // @tuning per-machine
        // X position of cord 3's anchor point (motor drum center), mm.
        handler.item("anchor3_x", _anchor_x[3]);
        // @config anchor3_y
        // @default -100
        // @tuning per-machine
        // Y position of cord 3's anchor point (motor drum center), mm.
        handler.item("anchor3_y", _anchor_y[3]);

        // @config axis0
        // @default 0
        // @tuning per-machine
        // Machine axis driven by cord 0.
        handler.item("axis0", _axis[0], 0, MAX_N_AXIS - 1);
        // @config axis1
        // @default 1
        // @tuning per-machine
        // Machine axis driven by cord 1.
        handler.item("axis1", _axis[1], 0, MAX_N_AXIS - 1);
        // @config axis2
        // @default 3
        // @tuning per-machine
        // Machine axis driven by cord 2.
        handler.item("axis2", _axis[2], 0, MAX_N_AXIS - 1);
        // @config axis3
        // @default 4
        // @tuning per-machine
        // Machine axis driven by cord 3.
        handler.item("axis3", _axis[3], 0, MAX_N_AXIS - 1);

        // @config forward0
        // @default 0
        // @tuning per-machine
        // Anchor index of the first RIGID cord (used for forward kinematics).
        handler.item("forward0", _forward0, 0, 3);
        // @config forward1
        // @default 1
        // @tuning per-machine
        // Anchor index of the second RIGID cord (used for forward kinematics).
        handler.item("forward1", _forward1, 0, 3);

        // @config home_x
        // @default 0
        // @tuning per-machine
        // X position of the head at motor step zero (machine start position).
        handler.item("home_x", _home_x);
        // @config home_y
        // @default 0
        // @tuning per-machine
        // Y position of the head at motor step zero (machine start position).
        handler.item("home_y", _home_y);

        // @config segment_length
        // @default 10
        // @tuning per-machine
        // Cord length (mm) of one motion segment.
        handler.item("segment_length", _segment_length);
    }

    void QuadPlotter::validate() {
        const char* names[4] = { "axis0", "axis1", "axis2", "axis3" };
        for (int i = 0; i < 4; i++) {
            for (int j = i + 1; j < 4; j++) {
                if (_axis[i] == _axis[j]) {
                    log_config_error(names[i] << " and " << names[j] << " must be different machine axes");
                }
            }
        }

        if (_forward0 == _forward1) {
            log_config_error("forward0 and forward1 must be different anchor indices");
            return;
        }
        float dx = _anchor_x[_forward1] - _anchor_x[_forward0];
        float dy = _anchor_y[_forward1] - _anchor_y[_forward0];
        if (hypot_f(dx, dy) < 1.0f) {
            log_config_error("forward anchors must be at least 1 mm apart");
        }
    }

    void QuadPlotter::init() {
        log_info("Kinematic system: " << name());

        // The machine is assumed to start at cartesian (home_x, home_y) with
        // all motors at step zero; derive the cord zero lengths from that
        // point so motor values are cord length relative to the start.
        xy_to_lengths(_home_x, _home_y, zero_length);

        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            bool is_cord = false;
            for (int i = 0; i < 4; i++) {
                if (axis == _axis[i]) {
                    last_motor_segment_end[axis] = zero_length[i];
                    is_cord = true;
                    break;
                }
            }
            if (!is_cord) {
                last_motor_segment_end[axis] = 0.0f;
            }
        }
        init_position();
    }

    // Initialize the machine position: set all steps to zero and derive the
    // motor min/max from the cartesian limits.
    void QuadPlotter::init_position() {
        auto  n_axis = Axes::_numberAxis;
        float min_mpos[MAX_N_AXIS];
        float max_mpos[MAX_N_AXIS];

        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            set_steps(axis, 0);  // Set to zeros
            min_mpos[axis] = limitsMinPosition(axis);
            max_mpos[axis] = limitsMaxPosition(axis);
        }
        transform_cartesian_to_motors(_min_motor_pos, min_mpos);
        transform_cartesian_to_motors(_max_motor_pos, max_mpos);
    }

    bool QuadPlotter::transform_cartesian_to_motors(float* motors, float* cartesian) {
        float lengths[4];
        xy_to_lengths(cartesian[X_AXIS], cartesian[Y_AXIS], lengths);

        // Uniform convention: positive motor value = cord pays out
        // (lengthens). If a drum is mounted so that winding out is the
        // opposite direction, invert that motor's direction in config.yaml.
        for (int i = 0; i < 4; i++) {
            motors[_axis[i]] = lengths[i] - zero_length[i];
        }

        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            if (!is_cord_axis(axis)) {
                motors[axis] = cartesian[axis];
            }
        }
        return true;
    }

    bool QuadPlotter::cartesian_to_motors(float* target, plan_line_data_t* pl_data, float* position) {
        auto n_axis = Axes::_numberAxis;

        // Total distance in cartesian space.
        float total_cartesian_distance = vector_distance(position, target, n_axis);
        if (total_cartesian_distance == 0) {
            // In the unlikely event that the target is the same as the current
            // position, we still need to send the target to the motors,
            // because the motor positions may not match the cartesian position
            // below. Sending target directly used to send the machine to a
            // bogus out-of-bounds position for a repeated move with the same
            // cartesian target.
            float motors[MAX_N_AXIS];
            transform_cartesian_to_motors(motors, target);
            return mc_move_motors(motors, pl_data);
        }

        // Keep the original cartesian feed rate so that the feed rate can be
        // scaled for each segment.
        float cartesian_feed_rate = pl_data->feed_rate;

        float xydist = vector_distance(target, position, 2);
        uint32_t segment_count = xydist / _segment_length;
        if (segment_count < 1) {
            segment_count = 1;
        }
        float cartesian_segment_length = total_cartesian_distance / segment_count;

        // Calc length of each cartesian segment - the same for all segments
        float cartesian_segment_components[MAX_N_AXIS];
        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            cartesian_segment_components[axis] = (target[axis] - position[axis]) / segment_count;
        }

        float cartesian_segment_end[MAX_N_AXIS];
        copyAxes(cartesian_segment_end, position);

        // Calculate desired cartesian feedrate distance ratio. Same for each
        // segment so calculate it once.
        for (uint32_t segment = 1; segment <= segment_count; segment++) {
            if (sys.abort()) {
                return true;
            }

            // calculate the cartesian end point of the next segment
            for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
                cartesian_segment_end[axis] += cartesian_segment_components[axis];
            }

            // Convert cartesian space coords to cord lengths (raw, per cord
            // axis) - needed for the feedrate ratio of this segment.
            float lengths[4];
            xy_to_lengths(cartesian_segment_end[X_AXIS], cartesian_segment_end[Y_AXIS], lengths);
            float motor_segment_end[MAX_N_AXIS];
            for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
                motor_segment_end[axis] = cartesian_segment_end[axis];
            }
            for (int i = 0; i < 4; i++) {
                motor_segment_end[_axis[i]] = lengths[i];
            }

            // Scale the feedrate by the ratio of the cord-space travel of this
            // segment to the cartesian travel of this segment.
            if (!pl_data->motion.rapidMotion) {
                float motor_segment_length = vector_distance(last_motor_segment_end, motor_segment_end, n_axis);
                pl_data->feed_rate         = cartesian_feed_rate * motor_segment_length / cartesian_segment_length;
            }

            // Remember the last cord lengths so the length can be computed the
            // next time.
            copyAxes(last_motor_segment_end, motor_segment_end);

            // Initiate motor movement with converted feedrate and converted
            // position.
            // Note that the left cord motors run backward.
            float cables[MAX_N_AXIS];
            transform_cartesian_to_motors(cables, cartesian_segment_end);
            if (!mc_move_motors(cables, pl_data)) {
                return false;
            }
        }
        return true;
    }

    void QuadPlotter::xy_to_lengths(float x, float y, float lengths[4]) const {
        for (int i = 0; i < 4; i++) {
            lengths[i] = hypot_f(_anchor_x[i] - x, _anchor_y[i] - y);
        }
    }

    void QuadPlotter::lengths_to_xy(const float lengths[4], float& x, float& y) const {
        // Circle-circle intersection: the head is at distance lengths[i] from
        // anchor i. The position is taken from the two RIGID anchors
        // (_forward0, _forward1); the mirror-image branch is resolved with the
        // remaining (usually spring-loaded) cord lengths.
        float p0x = _anchor_x[_forward0], p0y = _anchor_y[_forward0];
        float p1x = _anchor_x[_forward1], p1y = _anchor_y[_forward1];
        float dx  = p1x - p0x, dy = p1y - p0y;
        float d   = hypot_f(dx, dy);
        if (d < 0.001f) {  // degenerate pair; cannot happen after validate()
            x = p0x;
            y = p0y;
            return;
        }

        float r0 = lengths[_forward0], r1 = lengths[_forward1];
        float r02 = r0 * r0, r12 = r1 * r1, d2 = d * d;

        // a = distance from P0 along the P0->P1 line to the radical line
        // (where the two circles cross it).  Not clamped to the anchor
        // segment: a legitimately falls outside [0, d] when the head is
        // beyond an anchor along the anchor line, and clamping it would break
        // forward kinematics for those positions.
        float a = (r02 - r12 + d2) / (2.0f * d);

        float h2 = r02 - a * a;
        float h  = (h2 > 0.0f) ? sqrtf(h2) : 0.0f;  // clamp: tangent point if inconsistent

        float ux = dx / d, uy = dy / d;  // unit vector P0 -> P1
        float px = p0x + a * ux, py = p0y + a * uy;
        float c0x = px + h * uy, c0y = py - h * ux;  // candidate A
        float c1x = px - h * uy, c1y = py + h * ux;  // candidate B

        // The two intersections are mirror images across the anchor line.
        // Pick the candidate whose distances to the remaining anchors best
        // match their measured cord lengths (exact for a consistent machine;
        // best-effort when the spring pair drifts).
        float err0 = 0.0f, err1 = 0.0f;
        for (int i = 0; i < 4; i++) {
            if (i == _forward0 || i == _forward1) {
                continue;
            }
            float d0 = hypot_f(_anchor_x[i] - c0x, _anchor_y[i] - c0y) - lengths[i];
            float d1 = hypot_f(_anchor_x[i] - c1x, _anchor_y[i] - c1y) - lengths[i];
            err0 += d0 * d0;
            err1 += d1 * d1;
        }
        if (err0 <= err1) {
            x = c0x;
            y = c0y;
        } else {
            x = c1x;
            y = c1y;
        }
    }

    void QuadPlotter::motors_to_cartesian(float* cartesian, float* motors, axis_t n_axis) {
        // Recover the head position: the two RIGID cords fix it up to a mirror
        // branch, the remaining (usually spring-loaded) cord lengths resolve
        // the branch.
        float lengths[4];
        for (int i = 0; i < 4; i++) {
            lengths[i] = motors[_axis[i]] + zero_length[i];
        }

        float absolute_x, absolute_y;
        lengths_to_xy(lengths, absolute_x, absolute_y);

        cartesian[X_AXIS] = absolute_x;
        cartesian[Y_AXIS] = absolute_y;
        for (axis_t axis = Z_AXIS; axis < n_axis; axis++) {
            cartesian[axis] = motors[axis];
        }
    }

    bool QuadPlotter::canHome(AxisMask axisMask) {
        log_error("Homing is not supported on this kinematics, please use manual homing.");
        return false;
    }

    // QuadPlotter Kinematic registration
    KinematicsFactory::InstanceBuilder<QuadPlotter> registration("QuadPlotter");
}
