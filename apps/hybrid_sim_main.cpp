#include "ayex/hybrid.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

struct Cli {
    ayex::HybridScenario scenario{ayex::HybridScenario::Nominal};
    ayex::HybridMissionOptions options{};
    std::filesystem::path summary_json{};
};

void usage(const char* program) {
    std::cout
        << "Usage: " << program << " [options]\n"
        << "  --scenario nominal|crosswind|motor_degradation|airspeed_failure|combined\n"
        << "  --duration SECONDS\n"
        << "  --dt SECONDS\n"
        << "  --seed INTEGER\n"
        << "  --csv PATH\n"
        << "  --summary-json PATH\n"
        << "  --randomize\n";
}

Cli parse_cli(int argc, char** argv) {
    Cli cli{};
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&](const std::string& flag) -> std::string {
            if (i + 1 >= argc) throw std::invalid_argument("Missing value after " + flag);
            return argv[++i];
        };
        if (arg == "--scenario") cli.scenario = ayex::parse_hybrid_scenario(value(arg));
        else if (arg == "--duration") cli.options.simulation.duration_seconds = std::stod(value(arg));
        else if (arg == "--dt") cli.options.simulation.dt_seconds = std::stod(value(arg));
        else if (arg == "--seed") cli.options.simulation.seed = std::stoull(value(arg));
        else if (arg == "--csv") cli.options.csv_path = value(arg);
        else if (arg == "--summary-json") cli.summary_json = value(arg);
        else if (arg == "--randomize") cli.options.randomize_model = true;
        else if (arg == "--help" || arg == "-h") {
            usage(argv[0]);
            std::exit(0);
        } else {
            throw std::invalid_argument("Unknown argument: " + arg);
        }
    }
    return cli;
}

void write_json(
    const std::filesystem::path& path,
    ayex::HybridScenario scenario,
    const ayex::HybridMissionMetrics& metrics) {
    if (path.empty()) return;
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out) throw std::runtime_error("Could not write JSON: " + path.string());
    out << std::fixed << std::setprecision(8) << std::boolalpha
        << "{\n"
        << "  \"scenario\": \"" << ayex::hybrid_scenario_name(scenario) << "\",\n"
        << "  \"seed\": " << metrics.seed << ",\n"
        << "  \"finite\": " << metrics.finite << ",\n"
        << "  \"safe\": " << metrics.safe << ",\n"
        << "  \"reached_fixed_wing\": " << metrics.reached_fixed_wing << ",\n"
        << "  \"returned_to_hover\": " << metrics.returned_to_hover << ",\n"
        << "  \"aborted\": " << metrics.aborted << ",\n"
        << "  \"abort_recovery_complete\": " << metrics.abort_recovery_complete << ",\n"
        << "  \"abort_reason\": \"" << ayex::abort_reason_name(metrics.abort_reason) << "\",\n"
        << "  \"abort_trigger_time_s\": " << metrics.abort_trigger_time_s << ",\n"
        << "  \"fixed_wing_entry_time_s\": " << metrics.fixed_wing_entry_time_s << ",\n"
        << "  \"hover_return_time_s\": " << metrics.hover_return_time_s << ",\n"
        << "  \"min_altitude_m\": " << metrics.min_altitude_m << ",\n"
        << "  \"max_altitude_m\": " << metrics.max_altitude_m << ",\n"
        << "  \"max_abs_roll_deg\": " << metrics.max_abs_roll_deg << ",\n"
        << "  \"max_abs_pitch_deg\": " << metrics.max_abs_pitch_deg << ",\n"
        << "  \"max_airspeed_m_s\": " << metrics.max_airspeed_m_s << ",\n"
        << "  \"min_fixed_wing_airspeed_m_s\": " << metrics.min_fixed_wing_airspeed_m_s << ",\n"
        << "  \"final_altitude_m\": " << metrics.final_altitude_m << ",\n"
        << "  \"final_airspeed_m_s\": " << metrics.final_airspeed_m_s << ",\n"
        << "  \"final_horizontal_speed_m_s\": " << metrics.final_horizontal_speed_m_s << ",\n"
        << "  \"final_commanded_tilt_deg\": " << metrics.final_commanded_tilt_deg << ",\n"
        << "  \"final_max_actual_tilt_deg\": " << metrics.final_max_actual_tilt_deg << ",\n"
        << "  \"final_roll_deg\": " << metrics.final_roll_deg << ",\n"
        << "  \"final_pitch_deg\": " << metrics.final_pitch_deg << ",\n"
        << "  \"final_mode\": \"" << ayex::flight_mode_name(metrics.final_mode) << "\"\n"
        << "}\n";
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Cli cli = parse_cli(argc, argv);
        const ayex::HybridMissionMetrics metrics =
            ayex::run_hybrid_mission(cli.scenario, cli.options);
        write_json(cli.summary_json, cli.scenario, metrics);

        const bool passed = ayex::hybrid_mission_passed(
            cli.scenario,
            metrics,
            cli.options.simulation.target_altitude_m);

        std::cout << std::fixed << std::setprecision(4) << std::boolalpha
                  << "AYEX VTOL hybrid physics simulation\n"
                  << "scenario: " << ayex::hybrid_scenario_name(cli.scenario) << '\n'
                  << "passed: " << passed << '\n'
                  << "finite / safe: " << metrics.finite << " / " << metrics.safe << '\n'
                  << "fixed-wing reached: " << metrics.reached_fixed_wing
                  << " at " << metrics.fixed_wing_entry_time_s << " s\n"
                  << "hover returned: " << metrics.returned_to_hover
                  << " at " << metrics.hover_return_time_s << " s\n"
                  << "aborted: " << metrics.aborted
                  << " (" << ayex::abort_reason_name(metrics.abort_reason) << ")\n"
                  << "abort recovered: " << metrics.abort_recovery_complete << '\n'
                  << "altitude min/max [m]: " << metrics.min_altitude_m
                  << " / " << metrics.max_altitude_m << '\n'
                  << "max |roll| / |pitch| [deg]: " << metrics.max_abs_roll_deg
                  << " / " << metrics.max_abs_pitch_deg << '\n'
                  << "max airspeed [m/s]: " << metrics.max_airspeed_m_s << '\n'
                  << "min fixed-wing airspeed [m/s]: "
                  << metrics.min_fixed_wing_airspeed_m_s << '\n'
                  << "final mode: " << ayex::flight_mode_name(metrics.final_mode) << '\n'
                  << "final altitude / airspeed: " << metrics.final_altitude_m
                  << " m / " << metrics.final_airspeed_m_s << " m/s\n"
                  << "final horizontal speed: "
                  << metrics.final_horizontal_speed_m_s << " m/s\n"
                  << "final commanded / actual tilt: "
                  << metrics.final_commanded_tilt_deg << " / "
                  << metrics.final_max_actual_tilt_deg << " deg\n";
        return passed ? EXIT_SUCCESS : EXIT_FAILURE;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
