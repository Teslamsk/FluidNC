#include "XMachine.h"

#include "Machine/MachineConfig.h"
#include "Limit.h"

#include <cmath>

namespace Kinematics {
    void XMachine::group(Configuration::HandlerBase& handler) {
        // A tool head suspended by four cords: two cords from above (a
        // standard WallPlotter pair) and two cords from below (a mirrored
        // WallPlotter pair). Each cord is driven by one machine axis, measured
        // as cord length rather than a cartesian coordinate.
        //
        // The bottom pair is the mirror of the top pair: when the top pair
        // lowers the head (cords pay out), the bottom pair raises it (cords
        // wind in), and left/right pulling is the same for both pairs.

        // @config left_top_axis
        // @default 0
        // @tuning typical
        // Which machine axis index drives the top-left cord's length.
        handler.item("left_top_axis", _left_top_axis);

        // @config left_top_anchor_x
        // @default -100
        // @tuning per-machine
        // X position of the top-left cord's fixed anchor point (center of the
        // motor drum), in the cartesian frame.
        handler.item("left_top_anchor_x", _left_top_anchor_x);

        // @config left_top_anchor_y
        // @default 100
        // @tuning per-machine
        // Y position of the top-left cord's fixed anchor point. Must match
        // right_top_anchor_y for the two top anchors to sit on one horizontal.
        handler.item("left_top_anchor_y", _left_top_anchor_y);

        // @config right_top_axis
        // @default 1
        // @tuning typical
        // Which machine axis index drives the top-right cord's length.
        handler.item("right_top_axis", _right_top_axis);

        // @config right_top_anchor_x
        // @default 100
        // @tuning per-machine
        // X position of the top-right cord's fixed anchor point.
        handler.item("right_top_anchor_x", _right_top_anchor_x);

        // @config right_top_anchor_y
        // @default 100
        // @tuning per-machine
        // Y position of the top-right cord's fixed anchor point.
        handler.item("right_top_anchor_y", _right_top_anchor_y);

        // @config left_bottom_axis
        // @default 3
        // @tuning typical
        // Which machine axis index drives the bottom-left cord's length.
        handler.item("left_bottom_axis", _left_bottom_axis);

        // @config left_bottom_anchor_x
        // @default -100
        // @tuning per-machine
        // X position of the bottom-left cord's fixed anchor point (center of
        // the motor drum), in the cartesian frame.
        handler.item("left_bottom_anchor_x", _left_bottom_anchor_x);

        // @config left_bottom_anchor_y
        // @default -100
        // @tuning per-machine
        // Y position of the bottom-left cord's fixed anchor point. Must match
        // right_bottom_anchor_y for the two bottom anchors to sit on one
        // horizontal.
        handler.item("left_bottom_anchor_y", _left_bottom_anchor_y);

        // @config right_bottom_axis
        // @default 4
        // @tuning typical
        // Which machine axis index drives the bottom-right cord's length.
        handler.item("right_bottom_axis", _right_bottom_axis);

        // @config right_bottom_anchor_x
        // @default 100
        // @tuning per-machine
        // X position of the bottom-right cord's fixed anchor point.
        handler.item("right_bottom_anchor_x", _right_bottom_anchor_x);

        // @config right_bottom_anchor_y
        // @default -100
        // @tuning per-machine
        // Y position of the bottom-right cord's fixed anchor point.
        handler.item("right_bottom_anchor_y", _right_bottom_anchor_y);

        // @config segment_length
        // @default 10
        // @tuning typical
        // Maximum length of the small linear segments a cartesian move is broken into
        // before being converted to cord lengths (the cord-length transform is nonlinear).
        handler.item("segment_length", _segment_length);
    }

    bool XMachine::is_cord_axis(axis_t axis) const {
        return axis == _left_top_axis || axis == _right_top_axis || axis == _left_bottom_axis || axis == _right_bottom_axis;
    }

    void XMachine::validate() {
        int32_t axes[4] = { _left_top_axis, _right_top_axis, _left_bottom_axis, _right_bottom_axis };
        const char* names[4] = { "left_top_axis", "right_top_axis", "left_bottom_axis", "right_bottom_axis" };
        for (int i = 0; i < 4; i++) {
            if (axes[i] < 0 || axes[i] >= MAX_N_AXIS) {
                log_config_error(names[i] << " must be in range 0.." << (MAX_N_AXIS - 1));
            }
            for (int j = i + 1; j < 4; j++) {
                if (axes[i] == axes[j]) {
                    log_config_error(names[i] << " and " << names[j] << " must be different axes");
                }
            }
        }

        if (fabsf(_left_top_anchor_y - _right_top_anchor_y) > 0.001f) {
            log_config_error("left_top_anchor_y and right_top_anchor_y must match (top anchors on one horizontal)");
        }
        if (fabsf(_left_bottom_anchor_y - _right_bottom_anchor_y) > 0.001f) {
            log_config_error("left_bottom_anchor_y and right_bottom_anchor_y must match (bottom anchors on one horizontal)");
        }
        if (_left_top_anchor_x >= _right_top_anchor_x) {
            log_config_error("left_top_anchor_x must be less than right_top_anchor_x");
        }
        if (_left_bottom_anchor_x >= _right_bottom_anchor_x) {
            log_config_error("left_bottom_anchor_x must be less than right_bottom_anchor_x");
        }
        if (_left_top_anchor_y <= _left_bottom_anchor_y) {
            log_config_error("top anchors must be above bottom anchors (left_top_anchor_y > left_bottom_anchor_y)");
        }
    }

    void XMachine::init() {
        log_info("Kinematic system: " << name());

        // We assume the machine starts at cartesian (0, 0, 0).
        // The motors assume they start from (0, 0, 0).
        // So we need to derive the zero lengths to satisfy the kinematic equations.
        float top_left, top_right, bottom_left, bottom_right;
        xy_to_lengths(0, 0, top_left, top_right, bottom_left, bottom_right);
        zero_top_left     = top_left;
        zero_top_right    = top_right;
        zero_bottom_left  = bottom_left;
        zero_bottom_right = bottom_right;

        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            if (axis == _left_top_axis) {
                last_motor_segment_end[axis] = zero_top_left;
            } else if (axis == _right_top_axis) {
                last_motor_segment_end[axis] = zero_top_right;
            } else if (axis == _left_bottom_axis) {
                last_motor_segment_end[axis] = zero_bottom_left;
            } else if (axis == _right_bottom_axis) {
                last_motor_segment_end[axis] = zero_bottom_right;
            } else {
                last_motor_segment_end[axis] = 0.0;
            }
        }

        init_position();
    }

    // Initialize the machine position
    void XMachine::init_position() {
        // Same as cartesian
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

    bool XMachine::canHome(AxisMask axisMask) {
        log_error("This kinematic system cannot home");
        return false;
    }

    /*
      Map the four geometric cord lengths to motor positions.

      Same mapping as the standard WallPlotter for each pair: the left cord
      motor runs backward, the right cord motor forward. The bottom pair uses
      the identical mapping with its own (mirrored) anchors, which makes it
      behave as a mirror of the top pair: a downward head move pays out the
      top cords while winding in the bottom cords, while a left/right move
      affects both pairs the same way.
    */
    void XMachine::xy_to_lengths(float x, float y, float& top_left, float& top_right, float& bottom_left, float& bottom_right) {
        // Compute the hypotenuse of each triangle.

        float dx = _left_top_anchor_x - x;
        float dy = _left_top_anchor_y - y;
        top_left = hypot_f(dx, dy);

        dx = _right_top_anchor_x - x;
        dy = _right_top_anchor_y - y;
        top_right = hypot_f(dx, dy);

        dx = _left_bottom_anchor_x - x;
        dy = _left_bottom_anchor_y - y;
        bottom_left = hypot_f(dx, dy);

        dx = _right_bottom_anchor_x - x;
        dy = _right_bottom_anchor_y - y;
        bottom_right = hypot_f(dx, dy);
    }

    /*
    Kinematic equations (top pair, standard WallPlotter)

    See http://paulbourke.net/geometry/circlesphere/

    First calculate the distance d between the center of the circles. d = ||P1 - P0||.

    If d > r0 + r1 then there are no solutions, the circles are separate.
    If d < |r0 - r1| then there are no solutions because one circle is contained within the other.
    If d = 0 and r0 = r1 then the circles are coincident and there are an infinite number of solutions.
    Considering the two triangles P0P2P3 and P1P2P3 we can write
    a2 + h2 = r02 and b2 + h2 = r12
    Using d = a + b we can solve for a,

    a = (r02 - r12 + d2 ) / (2 d)
    It can be readily shown that this reduces to r0 when the two circles touch at one point, ie: d = r0 ± r1

    Solve for h by substituting a into the first equation, h2 = r02 - a2

    h = sqrt(r02 - a2)
    */
    void XMachine::lengths_to_xy(float left_length, float right_length, float& x, float& y) {
        float distance  = _right_top_anchor_x - _left_top_anchor_x;
        float distance2 = distance * distance;

        // The lengths are the radii of the circles to intersect.
        float left_radius  = left_length;
        float left_radius2 = left_radius * left_radius;

        float right_radius  = right_length;
        float right_radius2 = right_radius * right_radius;

        // Compute a and h.
        float a  = (left_radius2 - right_radius2 + distance2) / (2 * distance);
        float a2 = a * a;
        float h  = sqrtf(left_radius2 - a2);

        // Translate to absolute coordinates.
        x = _left_top_anchor_x + a;
        y = _left_top_anchor_y - h;  // flip
    }

    bool XMachine::transform_cartesian_to_motors(float* motors, float* cartesian) {
        float top_left, top_right, bottom_left, bottom_right;
        xy_to_lengths(cartesian[X_AXIS], cartesian[Y_AXIS], top_left, top_right, bottom_left, bottom_right);

        motors[_left_top_axis]  = 0 - (top_left - zero_top_left);
        motors[_right_top_axis] = 0 + (top_right - zero_top_right);
        motors[_left_bottom_axis]  = 0 - (bottom_left - zero_bottom_left);
        motors[_right_bottom_axis] = 0 + (bottom_right - zero_bottom_right);

        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            if (!is_cord_axis(axis)) {
                motors[axis] = cartesian[axis];
            }
        }
        return true;
    }

    /*
      cartesian_to_motors() converts from cartesian coordinates to motor space.

      All linear motions pass through cartesian_to_motors() to be planned as mc_move_motors operations.

      Parameters:
        target = an n_axis array of target positions (where the move is supposed to go)
        pl_data = planner data (see the definition of this type to see what it is)
        position = an n_axis array of where the machine is starting from for this move
    */
    bool XMachine::cartesian_to_motors(float* target, plan_line_data_t* pl_data, float* position) {
        auto n_axis = Axes::_numberAxis;

        float total_cartesian_distance = vector_distance(position, target, n_axis);
        if (total_cartesian_distance == 0) {
            // target is in cartesian space; mc_move_motors() expects motor (cable-length)
            // space, so it must go through the same transform used by the segmented path
            // below. Sending target directly used to send the machine to a bogus
            // out-of-bounds position for a repeated move with the same cartesian target.
            float motors[MAX_N_AXIS];
            transform_cartesian_to_motors(motors, target);
            return mc_move_motors(motors, pl_data);
        }

        float cartesian_feed_rate = pl_data->feed_rate;

        // calculate the total X,Y axis move distance
        // Other linear axes are the same in both coord systems, so they do not undergo conversion
        float xydist = vector_distance(target, position, 2);  // Only compute distance for both axes. X and Y
        // Segment our G1 and G0 moves based on yaml file. If we choose a small enough _segment_length we can hide the nonlinearity
        uint32_t segment_count = xydist / _segment_length;
        if (segment_count < 1) {  // Make sure there is at least one segment, even if there is no movement
            // We need to do this to make sure other things like S and M codes get updated properly by
            // the planner even if there is no movement??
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

        // Calculate desired cartesian feedrate distance ratio. Same for each seg.
        for (uint32_t segment = 1; segment <= segment_count; segment++) {
            if (sys.abort()) {
                return true;
            }
            // calculate the cartesian end point of the next segment
            for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
                cartesian_segment_end[axis] += cartesian_segment_components[axis];
            }

            // Convert cartesian space coords to cord lengths (raw, per cord axis)
            float motor_segment_end[MAX_N_AXIS];
            float top_left, top_right, bottom_left, bottom_right;
            xy_to_lengths(cartesian_segment_end[X_AXIS], cartesian_segment_end[Y_AXIS], top_left, top_right, bottom_left, bottom_right);
            motor_segment_end[_left_top_axis]     = top_left;
            motor_segment_end[_right_top_axis]    = top_right;
            motor_segment_end[_left_bottom_axis]  = bottom_left;
            motor_segment_end[_right_bottom_axis] = bottom_right;
            for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
                if (!is_cord_axis(axis)) {
                    motor_segment_end[axis] = cartesian_segment_end[axis];
                }
            }

            // Adjust feedrate by the ratio of the segment lengths in motor and cartesian spaces,
            // accounting for all axes (sign of the motor transform does not affect the distance)
            if (!pl_data->motion.rapidMotion) {  // Rapid motions ignore feedrate. Don't convert.
                                                 // T=D/V, Tcart=Tmotor, Dcart/Vcart=Dmotor/Vmotor
                                                 // Vmotor = Dmotor*(Vcart/Dcart)
                float motor_segment_length = vector_distance(last_motor_segment_end, motor_segment_end, n_axis);
                pl_data->feed_rate         = cartesian_feed_rate * motor_segment_length / cartesian_segment_length;
            }

            // Remember the last cord lengths so the length can be computed the next time
            copyAxes(last_motor_segment_end, motor_segment_end);

            // Initiate motor movement with converted feedrate and converted position
            // mc_move_motors() returns false if a jog is cancelled.
            // In that case we stop sending segments to the planner.
            // Note that the left cord motors run backward.
            float cables[MAX_N_AXIS];
            transform_cartesian_to_motors(cables, cartesian_segment_end);
            if (!mc_move_motors(cables, pl_data)) {
                // TODO fixup last segment state?? What is position state when jog is cancelled?
                return false;
            }
        }
        return true;
    }

    /*
      The status command uses motors_to_cartesian() to convert
      your motor positions to cartesian X,Y,Z... coordinates.

      The top pair is a standard WallPlotter, so the head position is
      recovered from it (the bottom pair is redundant for a four-cord head
      and only needs to stay consistent with it).
    */
    void XMachine::motors_to_cartesian(float* cartesian, float* motors, axis_t n_axis) {
        // The motors start at zero, but effectively at zero_left, so we need to correct for the computation.
        // Note that the left cord motors run backward.
        float top_left  = (0 - motors[_left_top_axis]) + zero_top_left;
        float top_right = (0 + motors[_right_top_axis]) + zero_top_right;

        float absolute_x, absolute_y;
        lengths_to_xy(top_left, top_right, absolute_x, absolute_y);

        cartesian[X_AXIS] = absolute_x;
        cartesian[Y_AXIS] = absolute_y;
        for (axis_t axis = Z_AXIS; axis < n_axis; axis++) {
            cartesian[axis] = motors[axis];
        }
        // Now we have numbers that if fed back into the system should produce the same values.
    }

    bool XMachine::kinematics_homing(AxisMask& axisMask) {
        return false;  // kinematics does not do the homing for catesian systems
    }

    // Configuration registration
    namespace {
        KinematicsFactory::InstanceBuilder<XMachine> registration("XMachine");
    }
}
