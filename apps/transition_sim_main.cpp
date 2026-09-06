#include "ayex/transition.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

enum class DemoScenario { Nominal, AirspeedLoss, AltitudeLoss, Timeout };

DemoScenario parse_demo_scenario(const std::string& value) {
    if (value == "nominal") return DemoScenario::Nominal;
    if (value == "airspeed_loss") return DemoScenario::AirspeedLoss;
    if (value == "altitude_loss") return DemoScenario::AltitudeLoss;
    if (value == "timeout") return DemoScenario::Timeout;
    throw std::invalid_argument("Unknown transition demo scenario: " + value);
}

std::string demo_scenario_name(DemoScenario scenario) {
    switch (scenario) {
        case DemoScenario::Nominal: return "nominal";
        case DemoScenario::AirspeedLoss: return "airspeed_loss";
        case DemoScenario::AltitudeLoss: return "altitude_loss";
        case DemoScenario::Timeout: return "timeout";
    }
    return "unknown";
}

struct Cli {
    DemoScenario scenario{DemoScenario::Nominal};
    double duration_s{25.0};
    double dt_s{0.01};
    std::filesystem::path csv_path{};
};

Cli parse_cli(int argc, char** argv) {
    Cli cli{};
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&](const std::string& flag) -> std::string {
            if (i + 1 >= argc) throw std::invalid_argument("Missing value after " + flag);
            return argv[++i];
        };
        if (arg == "--scenario") cli.scenario = parse_demo_scenario(value(arg));
        else if (arg == "--duration") cli.duration_s = std::stod(value(arg));
        else if (arg == "--dt") cli.dt_s = std::stod(value(arg));
        else if (arg == "--csv") cli.csv_path = value(arg);
        else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: " << argv[0]
                      << " [--scenario nominal|airspeed_loss|altitude_loss|timeout]"
                      << " [--duration S] [--dt S] [--csv PATH]\n";
            std::exit(0);
        } else {
            throw std::invalid_argument("Unknown argument: " + arg);
        }
    }
    return cli;
}

double move_toward(double current, double target, double max_delta) {
    if (current < target) return std::min(current + max_delta, target);
    return std::max(current - max_delta, target);
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Cli cli = parse_cli(argc, argv);
        ayex::TransitionParameters parameters{};
        if (cli.scenario == DemoScenario::Timeout) parameters.max_transition_time_s = 4.0;
        ayex::TransitionManager manager(parameters);

        std::ofstream csv;
        if (!cli.csv_path.empty()) {
            if (!cli.csv_path.parent_path().empty()) {
                std::filesystem::create_directories(cli.csv_path.parent_path());
            }
            csv.open(cli.csv_path);
            if (!csv) throw std::runtime_error("Could not open CSV: " + cli.csv_path.string());
            csv << "time_s,mode,airspeed_m_s,airspeed_valid,altitude_m,tilt_command_deg,"
                   "tilt_actual_deg,hover_authority,fixed_wing_authority,event,abort_reason\n";
            csv << std::fixed << std::setprecision(7);
        }

        constexpr double target_altitude_m = 12.0;
        double altitude_m = target_altitude_m;
        double vertical_velocity_m_s = 0.0;
        double airspeed_m_s = 0.0;
        double actual_tilt_rad = 0.0;
        double fixed_wing_entered_at_s = -1.0;
        bool requested_forward = false;
        bool requested_back = false;
        bool completed_cycle = false;
        ayex::TransitionOutput output{};

        const auto steps = static_cast<int>(std::ceil(cli.duration_s/cli.dt_s));
        for (int step = 0; step < steps; ++step) {
            const double time_s = static_cast<double>(step)*cli.dt_s;
            ayex::TransitionInput input{};
            input.altitude_m = altitude_m;
            input.airspeed = {airspeed_m_s, true, 0.0};

            if (step == 0) input.command = ayex::FlightCommand::Arm;
            if (!requested_forward && time_s >= 1.0) {
                input.command = ayex::FlightCommand::TransitionForward;
                requested_forward = true;
            }
            if (output.mode == ayex::FlightMode::FixedWing && fixed_wing_entered_at_s < 0.0) {
                fixed_wing_entered_at_s = time_s;
            }
            if (!requested_back && fixed_wing_entered_at_s > 0.0 &&
                time_s - fixed_wing_entered_at_s >= 3.0) {
                input.command = ayex::FlightCommand::TransitionBack;
                requested_back = true;
            }

            if (cli.scenario == DemoScenario::AirspeedLoss &&
                output.mode == ayex::FlightMode::TransitionForward && time_s >= 2.4) {
                input.airspeed.valid = false;
            }
            if (cli.scenario == DemoScenario::AltitudeLoss &&
                output.mode == ayex::FlightMode::TransitionForward && time_s >= 2.4) {
                altitude_m = 9.4;
                input.altitude_m = altitude_m;
            }

            output = manager.update(input, cli.dt_s);
            actual_tilt_rad = move_toward(
                actual_tilt_rad,
                output.commanded_tilt_rad,
                60.0*ayex::kDegToRad*cli.dt_s);

            double target_speed = 0.0;
            if (output.mode == ayex::FlightMode::TransitionForward ||
                output.mode == ayex::FlightMode::FixedWing) {
                target_speed = 13.5*std::sin(actual_tilt_rad);
            } else if (output.mode == ayex::FlightMode::TransitionBack) {
                target_speed = 7.0*std::sin(actual_tilt_rad);
            }
            if (cli.scenario == DemoScenario::Timeout) target_speed = 0.0;
            const double speed_tau_s = output.mode == ayex::FlightMode::TransitionBack ? 0.75 : 1.10;
            airspeed_m_s += (target_speed - airspeed_m_s)*cli.dt_s/speed_tau_s;
            airspeed_m_s = std::max(0.0, airspeed_m_s);

            if (cli.scenario != DemoScenario::AltitudeLoss || time_s < 2.4) {
                const double support_penalty =
                    0.35*std::sin(ayex::clamp(actual_tilt_rad, 0.0, 0.5*ayex::kPi));
                const double altitude_acceleration =
                    3.2*(target_altitude_m - altitude_m) - 2.4*vertical_velocity_m_s -
                    support_penalty*(1.0 - output.fixed_wing_authority);
                vertical_velocity_m_s += altitude_acceleration*cli.dt_s;
                altitude_m += vertical_velocity_m_s*cli.dt_s;
            }

            if (csv && step % 2 == 0) {
                csv << time_s << ',' << ayex::flight_mode_name(output.mode) << ','
                    << airspeed_m_s << ',' << input.airspeed.valid << ',' << altitude_m << ','
                    << output.commanded_tilt_rad*ayex::kRadToDeg << ','
                    << actual_tilt_rad*ayex::kRadToDeg << ','
                    << output.hover_authority << ',' << output.fixed_wing_authority << ','
                    << ayex::transition_event_kind_name(output.event.kind) << ','
                    << ayex::abort_reason_name(output.abort_reason) << '\n';
            }

            if (requested_back && output.mode == ayex::FlightMode::Hover) {
                completed_cycle = true;
                break;
            }
            if (output.mode == ayex::FlightMode::Abort) break;
        }

        const bool expected_abort = cli.scenario != DemoScenario::Nominal;
        const bool passed = expected_abort
            ? output.mode == ayex::FlightMode::Abort
            : completed_cycle && output.mode == ayex::FlightMode::Hover;

        std::cout << std::boolalpha << std::fixed << std::setprecision(3)
                  << "AYEX transition scheduler simulation\n"
                  << "scenario: " << demo_scenario_name(cli.scenario) << '\n'
                  << "passed: " << passed << '\n'
                  << "final mode: " << ayex::flight_mode_name(output.mode) << '\n'
                  << "abort reason: " << ayex::abort_reason_name(output.abort_reason) << '\n'
                  << "final airspeed [m/s]: " << airspeed_m_s << '\n'
                  << "final altitude [m]: " << altitude_m << '\n'
                  << "final tilt [deg]: " << actual_tilt_rad*ayex::kRadToDeg << '\n';
        return passed ? EXIT_SUCCESS : EXIT_FAILURE;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
