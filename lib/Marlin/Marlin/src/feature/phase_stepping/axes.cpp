#include "axes.hpp"
#include "phase_stepping.hpp"
#include <array>
#include <cmath>
#include <module/planner.h>
#include <config_store/store_instance.hpp>

struct AxisMotorParams {
    int steps_per_rev = 0;
    float pos_to_phase = 0;
    float pos_to_steps = 0;
    float pos_to_msteps = 0;
    float mm_to_rev = 0;
    float rev_to_mm = 0;
    int phase_per_ustep = 0;

    static AxisMotorParams make_for_motor(int steps_per_rev, float steps_per_unit, int microsteps) {
        return {
            .steps_per_rev = steps_per_rev,
            .pos_to_phase = 256 * steps_per_unit / microsteps,
            .pos_to_steps = steps_per_unit,
            .pos_to_msteps = steps_per_unit / PLANNER_STEPS_MULTIPLIER,
            .mm_to_rev = 1.f / (steps_per_rev * float(microsteps) / steps_per_unit),
            .rev_to_mm = steps_per_rev * float(microsteps) / steps_per_unit,
            .phase_per_ustep = 256 / microsteps
        };
    };

    constexpr bool operator==(const AxisMotorParams &) const = default;
};

using AxisMotorParamsArray = std::array<AxisMotorParams, phase_stepping::opts::SUPPORTED_AXIS_COUNT>;

static AxisMotorParamsArray axis_motor_params;

// Built from the planner settings (not the config store), so that M92 overrides reach the motors
static AxisMotorParamsArray compute_axis_motor_params() {
    const auto &steps_per_mm = planner.settings.axis_steps_per_mm;
    const int xy_steps_per_rev = get_has_400step_xy_motors() ? 400 : 200;

    AxisMotorParamsArray params;
    params[0] = AxisMotorParams::make_for_motor(xy_steps_per_rev, std::abs(steps_per_mm[X_AXIS]), get_microsteps_x());
    params[1] = AxisMotorParams::make_for_motor(xy_steps_per_rev, std::abs(steps_per_mm[Y_AXIS]), get_microsteps_y());
    if constexpr (phase_stepping::opts::SUPPORTED_AXIS_COUNT > 2) {
        params[2] = AxisMotorParams::make_for_motor(200, std::abs(steps_per_mm[Z_AXIS]), get_microsteps_z());
    }
    if constexpr (phase_stepping::opts::SUPPORTED_AXIS_COUNT > 3) {
        params[3] = AxisMotorParams::make_for_motor(200, std::abs(steps_per_mm[E_AXIS]), get_microsteps_e());
    }
    return params;
}

void phase_stepping::initialize_axis_motor_params() {
    axis_motor_params = compute_axis_motor_params();
}

void phase_stepping::refresh_axis_motor_params() {
    const AxisMotorParamsArray new_params = compute_axis_motor_params();
    if (new_params == axis_motor_params) {
        return;
    }

    if (!is_initialized()) {
        axis_motor_params = new_params;
        return;
    }

    // While enabled, the phase stepping ISR derives the motor phase from the position through these
    // parameters, so changing them under it would make the motors jump. Re-enabling realigns the phase.
    EnsureDisabled phstep_guard;
    axis_motor_params = new_params;
}

int phase_stepping::get_motor_steps(AxisEnum axis) {
    return axis_motor_params[static_cast<int>(axis)].steps_per_rev;
}

int32_t phase_stepping::pos_to_phase(AxisEnum axis, float position) {
    return normalize_motor_phase(static_cast<int>(position * axis_motor_params[axis].pos_to_phase));
}

float phase_stepping::phase_to_pos(AxisEnum axis, int32_t phase) {
    return phase / axis_motor_params[axis].pos_to_phase;
}

int32_t phase_stepping::pos_to_steps(AxisEnum axis, float position) {
    return static_cast<int32_t>(position * axis_motor_params[static_cast<int>(axis)].pos_to_steps);
}

int32_t phase_stepping::pos_to_msteps(AxisEnum axis, float position) {
    return static_cast<int32_t>(position * axis_motor_params[static_cast<int>(axis)].pos_to_msteps);
}

float phase_stepping::mm_to_rev(AxisEnum axis, float mm) {
    return mm * axis_motor_params[static_cast<int>(axis)].mm_to_rev;
}

float phase_stepping::rev_to_mm(AxisEnum axis, float revs) {
    return revs * axis_motor_params[static_cast<int>(axis)].rev_to_mm;
}

int phase_stepping::phase_per_ustep(AxisEnum axis) {
    return axis_motor_params[static_cast<int>(axis)].phase_per_ustep;
}
