#pragma once

#include "ayex/flightos.hpp"

#include <string>

namespace ayex {

enum class FlightMode {
    Disarmed,
    Hover,
    TransitionForward,
    FixedWing,
    TransitionBack,
    Land,
    Abort,
};

[[nodiscard]] std::string flight_mode_name(FlightMode mode);

enum class FlightCommand {
    None,
    Arm,
    Disarm,
    TransitionForward,
    TransitionBack,
    Land,
    Abort,
    ResetAbort,
};

enum class AbortReason {
    None,
    Manual,
    AirspeedInvalid,
    AirspeedStale,
    TransitionTimeout,
    AltitudeLoss,
    ExcessiveAttitude,
};

[[nodiscard]] std::string abort_reason_name(AbortReason reason);

enum class TransitionEventKind {
    None,
    ModeChanged,
    CommandRejected,
    AbortTriggered,
};

[[nodiscard]] std::string transition_event_kind_name(TransitionEventKind kind);

struct AirspeedSample {
    double true_airspeed_m_s{0.0};
    bool valid{true};
    double age_s{0.0};
};

struct TransitionParameters {
    double hover_tilt_rad{0.0};
    double fixed_wing_tilt_rad{90.0*kDegToRad};
    double probe_tilt_rad{18.0*kDegToRad};
    double probe_ramp_s{1.2};
    double forward_open_loop_tilt_rad{38.0*kDegToRad};
    double forward_open_loop_ramp_s{3.5};
    double forward_tilt_rate_rad_s{28.0*kDegToRad};
    double back_tilt_rate_rad_s{38.0*kDegToRad};
    double abort_tilt_rate_rad_s{55.0*kDegToRad};
    // A high-speed abort must not snap the nacelles upright and discard
    // aerodynamic control. The recovery scheduler keeps a forward component
    // until air/ground speed has decayed, then hands authority to hover.
    double abort_high_speed_tilt_rad{20.0*kDegToRad};
    double abort_speed_release_start_m_s{3.0};
    double abort_speed_release_complete_m_s{9.0};
    double abort_invalid_airdata_hold_s{0.40};
    double abort_invalid_airdata_decay_s{3.0};

    double forward_airspeed_start_m_s{2.0};
    double forward_airspeed_complete_m_s{9.3};
    double back_airspeed_start_m_s{12.5};
    double back_airspeed_complete_m_s{3.0};
    // Once nacelles are vertical and airspeed is below the surface-release
    // threshold, hand control to the full hover brake loop. Requiring the
    // transition-limited 7-degree brake to reach near-zero groundspeed can
    // deadlock a heavy vehicle in wind; 5 m/s remains inside the bounded
    // 18-degree hover-braking envelope.
    double back_ground_speed_complete_m_s{5.0};
    double back_surface_release_airspeed_m_s{7.0};
    double completion_dwell_s{0.35};
    double tilt_completion_tolerance_rad{2.0*kDegToRad};

    double min_forward_altitude_m{5.0};
    double max_transition_altitude_loss_m{2.0};
    double max_transition_time_s{16.0};
    // Reverse conversion includes an intentional deceleration phase. Strong
    // crosswind and actuator dispersion can keep it safe but slower than the
    // forward conversion, so it has its own bounded timeout.
    double max_back_transition_time_s{24.0};
    double max_roll_rad{45.0*kDegToRad};
    double max_pitch_rad{35.0*kDegToRad};

    double airspeed_grace_s{0.45};
    double airspeed_max_age_s{0.30};
    double airspeed_filter_time_constant_s{0.18};
    double back_open_loop_ramp_s{4.5};
};

struct TransitionInput {
    FlightCommand command{FlightCommand::None};
    AirspeedSample airspeed{};
    double altitude_m{0.0};
    double target_altitude_m{0.0};
    // Total horizontal speed is retained for station-keeping diagnostics.
    // Conversion scheduling uses the non-negative magnitude of the velocity
    // component along the captured aircraft heading so lateral drift cannot
    // masquerade as wing-supporting forward motion.
    double horizontal_ground_speed_m_s{0.0};
    double forward_ground_speed_m_s{0.0};
    bool ground_speed_valid{false};
    double roll_rad{0.0};
    double pitch_rad{0.0};
};

struct TransitionEvent {
    TransitionEventKind kind{TransitionEventKind::None};
    FlightMode from{FlightMode::Disarmed};
    FlightMode to{FlightMode::Disarmed};
    AbortReason abort_reason{AbortReason::None};
    double time_s{0.0};
};

struct TransitionOutput {
    FlightMode mode{FlightMode::Disarmed};
    AbortReason abort_reason{AbortReason::None};
    double commanded_tilt_rad{0.0};
    double transition_progress{0.0};
    double hover_authority{1.0};
    double fixed_wing_authority{0.0};
    bool command_accepted{false};
    TransitionEvent event{};
};

class TransitionManager {
public:
    explicit TransitionManager(TransitionParameters parameters = {});

    void reset();
    [[nodiscard]] TransitionOutput update(const TransitionInput& input, double dt_seconds);

    [[nodiscard]] FlightMode mode() const { return mode_; }
    [[nodiscard]] AbortReason abort_reason() const { return abort_reason_; }
    [[nodiscard]] double commanded_tilt_rad() const { return commanded_tilt_rad_; }
    [[nodiscard]] double elapsed_time_s() const { return total_time_s_; }

private:
    [[nodiscard]] static double move_toward(double current, double target, double max_delta);
    [[nodiscard]] static double smoothstep(double value);
    [[nodiscard]] double normalized_forward_airspeed(double airspeed_m_s) const;
    [[nodiscard]] double normalized_back_airspeed(double airspeed_m_s) const;
    [[nodiscard]] bool airspeed_healthy(const AirspeedSample& sample) const;

    void begin_mode(FlightMode next, const TransitionInput& input, TransitionEventKind kind,
                    AbortReason reason, TransitionOutput& output);
    void trigger_abort(AbortReason reason, const TransitionInput& input, TransitionOutput& output);
    [[nodiscard]] bool transition_safety_failed(
        const TransitionInput& input, TransitionOutput& output);
    void fill_authority(const TransitionInput& input, TransitionOutput& output) const;

    TransitionParameters parameters_{};
    FlightMode mode_{FlightMode::Disarmed};
    AbortReason abort_reason_{AbortReason::None};
    double commanded_tilt_rad_{0.0};
    double total_time_s_{0.0};
    double mode_elapsed_s_{0.0};
    double transition_entry_altitude_m_{0.0};
    double completion_dwell_s_{0.0};
    double filtered_airspeed_m_s_{0.0};
    bool airspeed_filter_initialized_{false};
    bool land_after_back_transition_{false};
};

}  // namespace ayex
