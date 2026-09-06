#include "ayex/transition.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

int failures = 0;

void expect_true(bool condition, const std::string& message) {
    if (!condition) {
        ++failures;
        std::cerr << "FAIL: " << message << '\n';
    }
}

void expect_near(double actual, double expected, double tolerance, const std::string& message) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
        ++failures;
        std::cerr << "FAIL: " << message << " actual=" << actual
                  << " expected=" << expected << " tolerance=" << tolerance << '\n';
    }
}

ayex::TransitionInput nominal_input() {
    ayex::TransitionInput input{};
    input.altitude_m = 12.0;
    input.airspeed = {0.0, true, 0.0};
    return input;
}

ayex::TransitionOutput arm(ayex::TransitionManager& manager, double dt = 0.02) {
    auto input = nominal_input();
    input.command = ayex::FlightCommand::Arm;
    return manager.update(input, dt);
}

void test_arm_disarm_and_rejection() {
    ayex::TransitionManager manager{};
    const auto armed = arm(manager);
    expect_true(armed.mode == ayex::FlightMode::Hover, "arm enters hover");
    expect_true(armed.command_accepted, "arm accepted");

    auto low = nominal_input();
    low.altitude_m = 2.0;
    low.command = ayex::FlightCommand::TransitionForward;
    const auto rejected = manager.update(low, 0.02);
    expect_true(rejected.mode == ayex::FlightMode::Hover, "low-altitude forward remains hover");
    expect_true(!rejected.command_accepted, "low-altitude forward rejected");
    expect_true(rejected.event.kind == ayex::TransitionEventKind::CommandRejected,
                "low-altitude rejection event");

    auto disarm = nominal_input();
    disarm.command = ayex::FlightCommand::Disarm;
    const auto disarmed = manager.update(disarm, 0.02);
    expect_true(disarmed.mode == ayex::FlightMode::Disarmed, "disarm enters disarmed");
    expect_near(disarmed.commanded_tilt_rad, 0.0, 1e-12, "disarm returns hover tilt");
}

void test_nominal_full_cycle() {
    ayex::TransitionManager manager{};
    arm(manager);

    auto input = nominal_input();
    input.command = ayex::FlightCommand::TransitionForward;
    auto output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::TransitionForward, "forward command enters transition");

    constexpr double dt = 0.02;
    bool saw_fixed_wing = false;
    double previous_tilt = output.commanded_tilt_rad;
    for (int i = 0; i < 500; ++i) {
        const double t = static_cast<double>(i)*dt;
        input.command = ayex::FlightCommand::None;
        input.airspeed.true_airspeed_m_s = std::min(12.0, 2.2*t);
        output = manager.update(input, dt);
        expect_true(output.commanded_tilt_rad + 1e-12 >= previous_tilt,
                    "forward tilt is monotonic");
        expect_true(output.hover_authority >= 0.0 && output.hover_authority <= 1.0,
                    "hover authority bounded");
        expect_true(output.fixed_wing_authority >= 0.0 && output.fixed_wing_authority <= 1.0,
                    "fixed-wing authority bounded");
        expect_near(output.hover_authority + output.fixed_wing_authority, 1.0, 1e-12,
                    "control authorities sum to one");
        previous_tilt = output.commanded_tilt_rad;
        if (output.mode == ayex::FlightMode::FixedWing) {
            saw_fixed_wing = true;
            break;
        }
    }
    expect_true(saw_fixed_wing, "nominal forward transition reaches fixed-wing");
    expect_near(output.commanded_tilt_rad, 90.0*ayex::kDegToRad, 1e-12,
                "fixed-wing tilt is 90 degrees");

    input.command = ayex::FlightCommand::TransitionBack;
    output = manager.update(input, dt);
    expect_true(output.mode == ayex::FlightMode::TransitionBack,
                "back command enters reverse transition");

    bool returned_hover = false;
    previous_tilt = output.commanded_tilt_rad;
    for (int i = 0; i < 500; ++i) {
        const double t = static_cast<double>(i)*dt;
        input.command = ayex::FlightCommand::None;
        input.airspeed.true_airspeed_m_s = std::max(0.0, 12.0 - 2.4*t);
        output = manager.update(input, dt);
        expect_true(output.commanded_tilt_rad <= previous_tilt + 1e-12,
                    "back-transition tilt is monotonic");
        previous_tilt = output.commanded_tilt_rad;
        if (output.mode == ayex::FlightMode::Hover) {
            returned_hover = true;
            break;
        }
    }
    expect_true(returned_hover, "nominal reverse transition returns hover");
    expect_true(output.abort_reason == ayex::AbortReason::None, "nominal cycle has no abort");
}

void enter_forward(ayex::TransitionManager& manager) {
    arm(manager);
    auto input = nominal_input();
    input.command = ayex::FlightCommand::TransitionForward;
    const auto output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::TransitionForward,
                "test setup enters forward transition");
}

void test_airspeed_invalid_abort() {
    ayex::TransitionManager manager{};
    enter_forward(manager);
    auto input = nominal_input();
    input.airspeed.valid = false;
    ayex::TransitionOutput output{};
    for (int i = 0; i < 40; ++i) output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Abort, "invalid airspeed triggers abort");
    expect_true(output.abort_reason == ayex::AbortReason::AirspeedInvalid,
                "invalid airspeed reason latched");
    expect_true(output.event.kind == ayex::TransitionEventKind::AbortTriggered ||
                manager.abort_reason() == ayex::AbortReason::AirspeedInvalid,
                "invalid airspeed emits abort event");
}

void test_airspeed_stale_abort() {
    ayex::TransitionManager manager{};
    enter_forward(manager);
    auto input = nominal_input();
    input.airspeed.age_s = 0.5;
    ayex::TransitionOutput output{};
    for (int i = 0; i < 40; ++i) output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Abort, "stale airspeed triggers abort");
    expect_true(output.abort_reason == ayex::AbortReason::AirspeedStale,
                "stale airspeed reason latched");
}

void test_altitude_and_attitude_abort() {
    {
        ayex::TransitionManager manager{};
        enter_forward(manager);
        auto input = nominal_input();
        input.altitude_m = 9.8;
        const auto output = manager.update(input, 0.02);
        expect_true(output.mode == ayex::FlightMode::Abort, "altitude loss triggers abort");
        expect_true(output.abort_reason == ayex::AbortReason::AltitudeLoss,
                    "altitude loss reason");
    }
    {
        ayex::TransitionManager manager{};
        enter_forward(manager);
        auto input = nominal_input();
        input.roll_rad = 50.0*ayex::kDegToRad;
        const auto output = manager.update(input, 0.02);
        expect_true(output.mode == ayex::FlightMode::Abort, "excess roll triggers abort");
        expect_true(output.abort_reason == ayex::AbortReason::ExcessiveAttitude,
                    "excess attitude reason");
    }
}

void test_timeout_abort() {
    ayex::TransitionParameters parameters{};
    parameters.max_transition_time_s = 1.0;
    parameters.airspeed_grace_s = 2.0;
    ayex::TransitionManager manager(parameters);
    enter_forward(manager);
    auto input = nominal_input();
    ayex::TransitionOutput output{};
    for (int i = 0; i < 70; ++i) output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Abort, "transition timeout triggers abort");
    expect_true(output.abort_reason == ayex::AbortReason::TransitionTimeout,
                "timeout reason latched");
}

void test_reverse_transition_has_independent_timeout() {
    ayex::TransitionParameters parameters{};
    parameters.max_transition_time_s = 8.0;
    parameters.max_back_transition_time_s = 1.0;
    parameters.airspeed_grace_s = 3.0;
    ayex::TransitionManager manager(parameters);

    auto input = nominal_input();
    input.command = ayex::FlightCommand::Arm;
    auto output = manager.update(input, 0.02);
    input.command = ayex::FlightCommand::TransitionForward;
    output = manager.update(input, 0.02);
    input.command = ayex::FlightCommand::None;
    input.airspeed.true_airspeed_m_s = 12.0;
    for (int i = 0; i < 300 && output.mode != ayex::FlightMode::FixedWing; ++i) {
        output = manager.update(input, 0.02);
    }
    expect_true(output.mode == ayex::FlightMode::FixedWing,
                "reverse-timeout setup reaches fixed-wing");

    input.command = ayex::FlightCommand::TransitionBack;
    output = manager.update(input, 0.02);
    input.command = ayex::FlightCommand::None;
    // Keep the reverse conversion deliberately incomplete. It must abort at
    // its one-second dedicated deadline rather than inheriting the much longer
    // eight-second forward timeout.
    for (int i = 0; i < 40; ++i) output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::TransitionBack,
                "reverse conversion remains active before its own timeout");
    for (int i = 0; i < 20; ++i) output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Abort,
                "reverse conversion aborts at its dedicated timeout");
    expect_true(output.abort_reason == ayex::AbortReason::TransitionTimeout,
                "reverse timeout preserves transition-timeout reason");
}

void test_altitude_guard_uses_commanded_reference_below_entry_overshoot() {
    ayex::TransitionManager manager{};
    auto input = nominal_input();
    input.altitude_m = 14.0;
    input.target_altitude_m = 12.0;
    input.command = ayex::FlightCommand::Arm;
    auto output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Hover,
                "altitude-reference setup arms in hover");

    input.command = ayex::FlightCommand::TransitionForward;
    output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::TransitionForward,
                "altitude-reference setup enters transition");

    // Descending from a 14 m overshoot toward the 12 m command must not be
    // interpreted as a dangerous two-metre loss from transition entry.
    input.command = ayex::FlightCommand::None;
    input.altitude_m = 11.9;
    output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::TransitionForward,
                "benign descent toward commanded altitude does not false-abort");

    input.altitude_m = 9.9;
    output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Abort,
                "real loss below commanded-altitude guard still aborts");
    expect_true(output.abort_reason == ayex::AbortReason::AltitudeLoss,
                "real loss preserves altitude-loss reason");
}


void test_abort_recovery_keeps_forward_tilt_at_speed() {
    ayex::TransitionManager manager{};
    auto input = nominal_input();
    input.command = ayex::FlightCommand::Arm;
    auto output = manager.update(input, 0.02);
    input.command = ayex::FlightCommand::TransitionForward;
    output = manager.update(input, 0.02);
    input.command = ayex::FlightCommand::None;
    input.airspeed.true_airspeed_m_s = 12.0;
    input.horizontal_ground_speed_m_s = 12.0;
    input.forward_ground_speed_m_s = 12.0;
    input.ground_speed_valid = true;
    for (int i = 0; i < 260; ++i) output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::FixedWing,
                "abort-recovery setup reaches fixed-wing");

    input.command = ayex::FlightCommand::Abort;
    output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Abort,
                "manual high-speed abort enters abort");
    expect_true(output.commanded_tilt_rad > 80.0*ayex::kDegToRad,
                "high-speed abort rate-limits the initial nacelle recovery");
    input.command = ayex::FlightCommand::None;
    for (int i = 0; i < 100; ++i) output = manager.update(input, 0.02);
    expect_true(output.commanded_tilt_rad > 15.0*ayex::kDegToRad &&
                output.commanded_tilt_rad < 25.0*ayex::kDegToRad,
                "high-speed abort converges to a bounded forward vector");
    expect_true(output.fixed_wing_authority > 0.80,
                "high-speed abort retains aerodynamic authority");

    input.airspeed.true_airspeed_m_s = 1.0;
    // A strong lateral drift must not be treated as forward wing-supporting
    // speed during the abort hand-off.
    input.horizontal_ground_speed_m_s = 12.0;
    input.forward_ground_speed_m_s = 1.0;
    for (int i = 0; i < 260; ++i) output = manager.update(input, 0.02);
    expect_true(output.commanded_tilt_rad < 3.0*ayex::kDegToRad,
                "low-speed abort returns nacelles to hover");
    expect_true(output.hover_authority > 0.95,
                "low-speed abort returns transition authority to hover");
}

void test_back_transition_ignores_lateral_drift() {
    ayex::TransitionManager manager{};
    auto input = nominal_input();
    input.command = ayex::FlightCommand::Arm;
    auto output = manager.update(input, 0.02);

    input.command = ayex::FlightCommand::TransitionForward;
    output = manager.update(input, 0.02);
    input.command = ayex::FlightCommand::None;
    input.airspeed.true_airspeed_m_s = 12.0;
    input.ground_speed_valid = true;
    input.horizontal_ground_speed_m_s = 12.0;
    input.forward_ground_speed_m_s = 12.0;
    for (int i = 0; i < 300 && output.mode != ayex::FlightMode::FixedWing; ++i) {
        output = manager.update(input, 0.02);
    }
    expect_true(output.mode == ayex::FlightMode::FixedWing,
                "lateral-drift regression setup reaches fixed-wing");

    input.command = ayex::FlightCommand::TransitionBack;
    output = manager.update(input, 0.02);
    input.command = ayex::FlightCommand::None;
    input.airspeed.true_airspeed_m_s = 1.0;
    // Eight metres per second of lateral drift remains visible to the hover
    // controller, but only 0.5 m/s is aligned with the aircraft heading.
    input.horizontal_ground_speed_m_s = 8.0;
    input.forward_ground_speed_m_s = 0.5;
    for (int i = 0; i < 450 && output.mode == ayex::FlightMode::TransitionBack; ++i) {
        output = manager.update(input, 0.02);
    }
    expect_true(output.mode == ayex::FlightMode::Hover,
                "lateral drift does not block reverse-transition completion");
    expect_true(output.abort_reason == ayex::AbortReason::None,
                "lateral drift does not cause a transition timeout");
}

void test_manual_abort_and_reset() {
    ayex::TransitionManager manager{};
    enter_forward(manager);
    auto input = nominal_input();
    input.command = ayex::FlightCommand::Abort;
    auto output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Abort, "manual abort enters abort");
    expect_true(output.abort_reason == ayex::AbortReason::Manual, "manual abort reason");

    input.command = ayex::FlightCommand::None;
    for (int i = 0; i < 100; ++i) output = manager.update(input, 0.02);
    input.command = ayex::FlightCommand::ResetAbort;
    output = manager.update(input, 0.02);
    expect_true(output.mode == ayex::FlightMode::Hover, "reset abort returns hover");
    expect_true(output.abort_reason == ayex::AbortReason::None, "reset clears abort reason");
}

}  // namespace

int main() {
    test_arm_disarm_and_rejection();
    test_nominal_full_cycle();
    test_airspeed_invalid_abort();
    test_airspeed_stale_abort();
    test_altitude_and_attitude_abort();
    test_timeout_abort();
    test_reverse_transition_has_independent_timeout();
    test_altitude_guard_uses_commanded_reference_below_entry_overshoot();
    test_abort_recovery_keeps_forward_tilt_at_speed();
    test_back_transition_ignores_lateral_drift();
    test_manual_abort_and_reset();

    if (failures == 0) {
        std::cout << "All AYEX transition tests passed.\n";
        return EXIT_SUCCESS;
    }
    std::cerr << failures << " assertion(s) failed.\n";
    return EXIT_FAILURE;
}
