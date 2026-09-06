#include "ayex/transition.hpp"

#include <cmath>

namespace ayex {

std::string flight_mode_name(FlightMode mode) {
    switch (mode) {
        case FlightMode::Disarmed: return "DISARMED";
        case FlightMode::Hover: return "HOVER";
        case FlightMode::TransitionForward: return "TRANSITION_FWD";
        case FlightMode::FixedWing: return "FIXED_WING";
        case FlightMode::TransitionBack: return "TRANSITION_BACK";
        case FlightMode::Land: return "LAND";
        case FlightMode::Abort: return "ABORT";
    }
    return "UNKNOWN";
}

std::string abort_reason_name(AbortReason reason) {
    switch (reason) {
        case AbortReason::None: return "NONE";
        case AbortReason::Manual: return "MANUAL";
        case AbortReason::AirspeedInvalid: return "AIRSPEED_INVALID";
        case AbortReason::AirspeedStale: return "AIRSPEED_STALE";
        case AbortReason::TransitionTimeout: return "TRANSITION_TIMEOUT";
        case AbortReason::AltitudeLoss: return "ALTITUDE_LOSS";
        case AbortReason::ExcessiveAttitude: return "EXCESSIVE_ATTITUDE";
    }
    return "UNKNOWN";
}

std::string transition_event_kind_name(TransitionEventKind kind) {
    switch (kind) {
        case TransitionEventKind::None: return "NONE";
        case TransitionEventKind::ModeChanged: return "MODE_CHANGED";
        case TransitionEventKind::CommandRejected: return "COMMAND_REJECTED";
        case TransitionEventKind::AbortTriggered: return "ABORT_TRIGGERED";
    }
    return "UNKNOWN";
}

TransitionManager::TransitionManager(TransitionParameters parameters)
    : parameters_(parameters), commanded_tilt_rad_(parameters.hover_tilt_rad) {}

void TransitionManager::reset() {
    mode_ = FlightMode::Disarmed;
    abort_reason_ = AbortReason::None;
    commanded_tilt_rad_ = parameters_.hover_tilt_rad;
    total_time_s_ = 0.0;
    mode_elapsed_s_ = 0.0;
    transition_entry_altitude_m_ = 0.0;
    completion_dwell_s_ = 0.0;
    filtered_airspeed_m_s_ = 0.0;
    airspeed_filter_initialized_ = false;
    land_after_back_transition_ = false;
}

double TransitionManager::move_toward(double current, double target, double max_delta) {
    if (max_delta <= 0.0) return current;
    if (current < target) return std::min(current + max_delta, target);
    return std::max(current - max_delta, target);
}

double TransitionManager::smoothstep(double value) {
    const double x = clamp(value, 0.0, 1.0);
    return x*x*(3.0 - 2.0*x);
}

double TransitionManager::normalized_forward_airspeed(double airspeed_m_s) const {
    const double span = std::max(
        1e-6,
        parameters_.forward_airspeed_complete_m_s - parameters_.forward_airspeed_start_m_s);
    return clamp((airspeed_m_s - parameters_.forward_airspeed_start_m_s)/span, 0.0, 1.0);
}

double TransitionManager::normalized_back_airspeed(double airspeed_m_s) const {
    const double span = std::max(
        1e-6,
        parameters_.back_airspeed_start_m_s - parameters_.back_airspeed_complete_m_s);
    return clamp((airspeed_m_s - parameters_.back_airspeed_complete_m_s)/span, 0.0, 1.0);
}

bool TransitionManager::airspeed_healthy(const AirspeedSample& sample) const {
    return sample.valid && std::isfinite(sample.true_airspeed_m_s) &&
           sample.true_airspeed_m_s >= 0.0 && std::isfinite(sample.age_s) &&
           sample.age_s >= 0.0 && sample.age_s <= parameters_.airspeed_max_age_s;
}

void TransitionManager::begin_mode(
    FlightMode next,
    const TransitionInput& input,
    TransitionEventKind kind,
    AbortReason reason,
    TransitionOutput& output) {
    const FlightMode previous = mode_;
    mode_ = next;
    mode_elapsed_s_ = 0.0;
    completion_dwell_s_ = 0.0;
    transition_entry_altitude_m_ = input.altitude_m;
    if (next != FlightMode::Abort) abort_reason_ = AbortReason::None;
    output.event = {kind, previous, next, reason, total_time_s_};
}

void TransitionManager::trigger_abort(
    AbortReason reason,
    const TransitionInput& input,
    TransitionOutput& output) {
    abort_reason_ = reason;
    land_after_back_transition_ = false;
    begin_mode(FlightMode::Abort, input, TransitionEventKind::AbortTriggered, reason, output);
    abort_reason_ = reason;
}

bool TransitionManager::transition_safety_failed(
    const TransitionInput& input,
    TransitionOutput& output) {
    if (std::abs(input.roll_rad) > parameters_.max_roll_rad ||
        std::abs(input.pitch_rad) > parameters_.max_pitch_rad) {
        trigger_abort(AbortReason::ExcessiveAttitude, input, output);
        return true;
    }
    // If a transition starts above the commanded altitude, returning toward
    // the target is not a dangerous "altitude loss". Anchor the protection to
    // the lower of entry altitude and commanded altitude when a valid target
    // is available. This preserves the loss guard without false-aborting on a
    // benign descent from an earlier overshoot.
    const double altitude_reference = input.target_altitude_m > 0.0
        ? std::min(transition_entry_altitude_m_, input.target_altitude_m)
        : transition_entry_altitude_m_;
    if (input.altitude_m < altitude_reference - parameters_.max_transition_altitude_loss_m) {
        trigger_abort(AbortReason::AltitudeLoss, input, output);
        return true;
    }
    if (mode_elapsed_s_ > parameters_.airspeed_grace_s) {
        if (!input.airspeed.valid || !std::isfinite(input.airspeed.true_airspeed_m_s) ||
            input.airspeed.true_airspeed_m_s < 0.0) {
            trigger_abort(AbortReason::AirspeedInvalid, input, output);
            return true;
        }
        if (!std::isfinite(input.airspeed.age_s) || input.airspeed.age_s < 0.0 ||
            input.airspeed.age_s > parameters_.airspeed_max_age_s) {
            trigger_abort(AbortReason::AirspeedStale, input, output);
            return true;
        }
    }
    const double transition_timeout_s = mode_ == FlightMode::TransitionBack
        ? parameters_.max_back_transition_time_s
        : parameters_.max_transition_time_s;
    if (mode_elapsed_s_ > transition_timeout_s) {
        trigger_abort(AbortReason::TransitionTimeout, input, output);
        return true;
    }
    return false;
}

void TransitionManager::fill_authority(
    const TransitionInput& input,
    TransitionOutput& output) const {
    switch (mode_) {
        case FlightMode::FixedWing:
            output.transition_progress = 1.0;
            output.fixed_wing_authority = 1.0;
            output.hover_authority = 0.0;
            break;
        case FlightMode::TransitionForward: {
            const double p = normalized_forward_airspeed(filtered_airspeed_m_s_);
            output.transition_progress = p;
            output.fixed_wing_authority = smoothstep(p);
            output.hover_authority = 1.0 - output.fixed_wing_authority;
            break;
        }
        case FlightMode::TransitionBack: {
            const double p = normalized_back_airspeed(filtered_airspeed_m_s_);
            output.transition_progress = p;
            output.fixed_wing_authority = smoothstep(p);
            output.hover_authority = 1.0 - output.fixed_wing_authority;
            break;
        }
        case FlightMode::Abort: {
            // Retain aerodynamic authority while the aircraft still has
            // appreciable speed or forward nacelle angle. Rotor authority is
            // scheduled independently by HybridFlightController.
            const double speed_span = std::max(
                1e-6,
                parameters_.abort_speed_release_complete_m_s -
                    parameters_.abort_speed_release_start_m_s);
            double recovery_speed = filtered_airspeed_m_s_;
            if (input.ground_speed_valid &&
                std::isfinite(input.forward_ground_speed_m_s)) {
                recovery_speed = std::max(
                    recovery_speed,
                    std::max(0.0, input.forward_ground_speed_m_s));
            }
            const double speed_fraction = smoothstep(
                (recovery_speed - parameters_.abort_speed_release_start_m_s)/speed_span);
            const double tilt_span = std::max(
                1e-6,
                parameters_.fixed_wing_tilt_rad - parameters_.hover_tilt_rad);
            const double tilt_fraction = smoothstep(
                (commanded_tilt_rad_ - parameters_.hover_tilt_rad)/tilt_span);
            output.transition_progress = std::max(speed_fraction, tilt_fraction);
            output.fixed_wing_authority = output.transition_progress;
            output.hover_authority = 1.0 - output.transition_progress;
            break;
        }
        case FlightMode::Hover:
        case FlightMode::Land:
        case FlightMode::Disarmed:
            output.transition_progress = 0.0;
            output.fixed_wing_authority = 0.0;
            output.hover_authority = 1.0;
            break;
    }
}

TransitionOutput TransitionManager::update(const TransitionInput& input, double dt_seconds) {
    TransitionOutput output{};
    const double dt = std::max(0.0, dt_seconds);
    total_time_s_ += dt;
    mode_elapsed_s_ += dt;

    if (airspeed_healthy(input.airspeed)) {
        if (!airspeed_filter_initialized_) {
            filtered_airspeed_m_s_ = input.airspeed.true_airspeed_m_s;
            airspeed_filter_initialized_ = true;
        } else {
            const double tau = std::max(1e-6, parameters_.airspeed_filter_time_constant_s);
            const double alpha = 1.0 - std::exp(-dt/tau);
            filtered_airspeed_m_s_ +=
                alpha*(input.airspeed.true_airspeed_m_s - filtered_airspeed_m_s_);
        }
    }

    if (input.command == FlightCommand::Disarm) {
        const FlightMode previous = mode_;
        mode_ = FlightMode::Disarmed;
        abort_reason_ = AbortReason::None;
        commanded_tilt_rad_ = parameters_.hover_tilt_rad;
        mode_elapsed_s_ = 0.0;
        completion_dwell_s_ = 0.0;
        land_after_back_transition_ = false;
        output.command_accepted = true;
        if (previous != FlightMode::Disarmed) {
            output.event = {
                TransitionEventKind::ModeChanged,
                previous,
                FlightMode::Disarmed,
                AbortReason::None,
                total_time_s_};
        }
    } else if (input.command == FlightCommand::Abort && mode_ != FlightMode::Disarmed) {
        trigger_abort(AbortReason::Manual, input, output);
        output.command_accepted = true;
    } else {
        switch (mode_) {
            case FlightMode::Disarmed:
                commanded_tilt_rad_ = parameters_.hover_tilt_rad;
                if (input.command == FlightCommand::Arm) {
                    begin_mode(
                        FlightMode::Hover,
                        input,
                        TransitionEventKind::ModeChanged,
                        AbortReason::None,
                        output);
                    output.command_accepted = true;
                }
                break;

            case FlightMode::Hover:
                commanded_tilt_rad_ = move_toward(
                    commanded_tilt_rad_,
                    parameters_.hover_tilt_rad,
                    parameters_.abort_tilt_rate_rad_s*dt);
                if (input.command == FlightCommand::TransitionForward) {
                    if (input.altitude_m < parameters_.min_forward_altitude_m ||
                        !airspeed_healthy(input.airspeed)) {
                        output.event = {
                            TransitionEventKind::CommandRejected,
                            FlightMode::Hover,
                            FlightMode::Hover,
                            AbortReason::None,
                            total_time_s_};
                    } else {
                        begin_mode(
                            FlightMode::TransitionForward,
                            input,
                            TransitionEventKind::ModeChanged,
                            AbortReason::None,
                            output);
                        output.command_accepted = true;
                    }
                } else if (input.command == FlightCommand::Land) {
                    begin_mode(
                        FlightMode::Land,
                        input,
                        TransitionEventKind::ModeChanged,
                        AbortReason::None,
                        output);
                    output.command_accepted = true;
                }
                break;

            case FlightMode::TransitionForward: {
                if (transition_safety_failed(input, output)) break;

                const double probe_fraction = clamp(
                    mode_elapsed_s_/std::max(1e-6, parameters_.probe_ramp_s), 0.0, 1.0);
                const double probe_target = parameters_.hover_tilt_rad +
                    probe_fraction*(parameters_.probe_tilt_rad - parameters_.hover_tilt_rad);
                const double open_loop_fraction = clamp(
                    mode_elapsed_s_/std::max(1e-6, parameters_.forward_open_loop_ramp_s),
                    0.0,
                    1.0);
                const double open_loop_target = parameters_.hover_tilt_rad +
                    open_loop_fraction*(parameters_.forward_open_loop_tilt_rad -
                                        parameters_.hover_tilt_rad);
                const double airspeed_fraction =
                    normalized_forward_airspeed(filtered_airspeed_m_s_);
                const double airspeed_target = parameters_.probe_tilt_rad +
                    airspeed_fraction*(parameters_.fixed_wing_tilt_rad - parameters_.probe_tilt_rad);
                const double target = std::max(
                    probe_target,
                    std::max(open_loop_target, airspeed_target));
                commanded_tilt_rad_ = move_toward(
                    commanded_tilt_rad_, target, parameters_.forward_tilt_rate_rad_s*dt);

                const bool complete =
                    filtered_airspeed_m_s_ >= parameters_.forward_airspeed_complete_m_s &&
                    std::abs(commanded_tilt_rad_ - parameters_.fixed_wing_tilt_rad) <=
                        parameters_.tilt_completion_tolerance_rad;
                completion_dwell_s_ = complete ? completion_dwell_s_ + dt : 0.0;
                if (completion_dwell_s_ >= parameters_.completion_dwell_s) {
                    commanded_tilt_rad_ = parameters_.fixed_wing_tilt_rad;
                    begin_mode(
                        FlightMode::FixedWing,
                        input,
                        TransitionEventKind::ModeChanged,
                        AbortReason::None,
                        output);
                }
                break;
            }

            case FlightMode::FixedWing:
                commanded_tilt_rad_ = parameters_.fixed_wing_tilt_rad;
                if (input.command == FlightCommand::TransitionBack ||
                    input.command == FlightCommand::Land) {
                    land_after_back_transition_ = input.command == FlightCommand::Land;
                    begin_mode(
                        FlightMode::TransitionBack,
                        input,
                        TransitionEventKind::ModeChanged,
                        AbortReason::None,
                        output);
                    output.command_accepted = true;
                }
                break;

            case FlightMode::TransitionBack: {
                if (transition_safety_failed(input, output)) break;

                const double open_loop_fraction = clamp(
                    1.0 - mode_elapsed_s_/std::max(1e-6, parameters_.back_open_loop_ramp_s),
                    0.0,
                    1.0);
                const double airspeed_fraction =
                    normalized_back_airspeed(filtered_airspeed_m_s_);
                const double minimum_for_airspeed = 0.08*airspeed_fraction;
                const double target_fraction = std::max(open_loop_fraction, minimum_for_airspeed);
                const double target = parameters_.hover_tilt_rad +
                    target_fraction*(parameters_.fixed_wing_tilt_rad - parameters_.hover_tilt_rad);
                commanded_tilt_rad_ = move_toward(
                    commanded_tilt_rad_, target, parameters_.back_tilt_rate_rad_s*dt);

                const bool speed_complete = input.ground_speed_valid
                    ? (input.forward_ground_speed_m_s <=
                           parameters_.back_ground_speed_complete_m_s &&
                       filtered_airspeed_m_s_ <=
                           parameters_.back_surface_release_airspeed_m_s)
                    : (filtered_airspeed_m_s_ <=
                           parameters_.back_airspeed_complete_m_s);
                const bool complete = speed_complete &&
                    std::abs(commanded_tilt_rad_ - parameters_.hover_tilt_rad) <=
                        parameters_.tilt_completion_tolerance_rad;
                completion_dwell_s_ = complete ? completion_dwell_s_ + dt : 0.0;
                if (completion_dwell_s_ >= parameters_.completion_dwell_s) {
                    commanded_tilt_rad_ = parameters_.hover_tilt_rad;
                    const FlightMode next = land_after_back_transition_
                        ? FlightMode::Land
                        : FlightMode::Hover;
                    land_after_back_transition_ = false;
                    begin_mode(
                        next,
                        input,
                        TransitionEventKind::ModeChanged,
                        AbortReason::None,
                        output);
                }
                break;
            }

            case FlightMode::Land:
                commanded_tilt_rad_ = move_toward(
                    commanded_tilt_rad_,
                    parameters_.hover_tilt_rad,
                    parameters_.abort_tilt_rate_rad_s*dt);
                break;

            case FlightMode::Abort: {
                double recovery_speed = filtered_airspeed_m_s_;
                bool recovery_speed_valid = airspeed_healthy(input.airspeed);
                if (input.ground_speed_valid &&
                    std::isfinite(input.forward_ground_speed_m_s) &&
                    input.forward_ground_speed_m_s >= 0.0) {
                    const double forward_ground_speed =
                        std::max(0.0, input.forward_ground_speed_m_s);
                    recovery_speed = recovery_speed_valid
                        ? std::max(recovery_speed, forward_ground_speed)
                        : forward_ground_speed;
                    recovery_speed_valid = true;
                }

                double speed_fraction = 0.0;
                if (recovery_speed_valid) {
                    const double span = std::max(
                        1e-6,
                        parameters_.abort_speed_release_complete_m_s -
                            parameters_.abort_speed_release_start_m_s);
                    speed_fraction = smoothstep(
                        (recovery_speed - parameters_.abort_speed_release_start_m_s)/span);
                } else if (mode_elapsed_s_ <= parameters_.abort_invalid_airdata_hold_s) {
                    speed_fraction = 1.0;
                } else {
                    const double decay = std::max(
                        1e-6, parameters_.abort_invalid_airdata_decay_s);
                    speed_fraction = clamp(
                        1.0 - (mode_elapsed_s_ - parameters_.abort_invalid_airdata_hold_s)/decay,
                        0.0,
                        1.0);
                }

                const double recovery_target = parameters_.hover_tilt_rad +
                    speed_fraction*(parameters_.abort_high_speed_tilt_rad -
                                    parameters_.hover_tilt_rad);
                commanded_tilt_rad_ = move_toward(
                    commanded_tilt_rad_,
                    recovery_target,
                    parameters_.abort_tilt_rate_rad_s*dt);
                if (input.command == FlightCommand::ResetAbort &&
                    std::abs(commanded_tilt_rad_ - parameters_.hover_tilt_rad) <=
                        parameters_.tilt_completion_tolerance_rad &&
                    std::abs(input.roll_rad) <= 0.5*parameters_.max_roll_rad &&
                    std::abs(input.pitch_rad) <= 0.5*parameters_.max_pitch_rad) {
                    abort_reason_ = AbortReason::None;
                    begin_mode(
                        FlightMode::Hover,
                        input,
                        TransitionEventKind::ModeChanged,
                        AbortReason::None,
                        output);
                    output.command_accepted = true;
                }
                break;
            }
        }
    }

    output.mode = mode_;
    output.abort_reason = abort_reason_;
    output.commanded_tilt_rad = commanded_tilt_rad_;
    fill_authority(input, output);
    return output;
}

}  // namespace ayex
