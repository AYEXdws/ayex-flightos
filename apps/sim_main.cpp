#include "ayex/flightos.hpp"

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {

struct Cli {
    ayex::Scenario scenario{ayex::Scenario::Nominal};
    ayex::ScenarioRunOptions run{};
    std::filesystem::path summary_json{};
};

void usage(const char* program) {
    std::cout
        << "Usage: " << program << " [options]\n"
        << "  --scenario nominal|gust|motor_mismatch|combined\n"
        << "  --duration SECONDS\n"
        << "  --dt SECONDS\n"
        << "  --seed INTEGER\n"
        << "  --csv PATH\n"
        << "  --summary-json PATH\n"
        << "  --randomize   Randomize physical/sensor parameters for Monte Carlo\n";
}

Cli parse_cli(int argc, char** argv) {
    Cli cli{};
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&](const std::string& flag) -> std::string {
            if (i + 1 >= argc) throw std::invalid_argument("Missing value after " + flag);
            return argv[++i];
        };
        if (arg == "--scenario") cli.scenario = ayex::parse_scenario(value(arg));
        else if (arg == "--duration") cli.run.simulation.duration_seconds = std::stod(value(arg));
        else if (arg == "--dt") cli.run.simulation.dt_seconds = std::stod(value(arg));
        else if (arg == "--seed") cli.run.simulation.seed = std::stoull(value(arg));
        else if (arg == "--csv") cli.run.csv_path = value(arg);
        else if (arg == "--summary-json") cli.summary_json = value(arg);
        else if (arg == "--randomize") cli.run.randomize_model = true;
        else if (arg == "--help" || arg == "-h") { usage(argv[0]); std::exit(0); }
        else throw std::invalid_argument("Unknown argument: " + arg);
    }
    return cli;
}

void write_json(
    const std::filesystem::path& path,
    ayex::Scenario scenario,
    const ayex::SimulationMetrics& m) {
    if (path.empty()) return;
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out) throw std::runtime_error("Could not write JSON: " + path.string());
    out << std::fixed << std::setprecision(8) << std::boolalpha
        << "{\n"
        << "  \"scenario\": \"" << ayex::scenario_name(scenario) << "\",\n"
        << "  \"seed\": " << m.seed << ",\n"
        << "  \"finite\": " << m.finite << ",\n"
        << "  \"safe\": " << m.safe << ",\n"
        << "  \"final_roll_deg\": " << m.final_roll_deg << ",\n"
        << "  \"final_pitch_deg\": " << m.final_pitch_deg << ",\n"
        << "  \"final_yaw_deg\": " << m.final_yaw_deg << ",\n"
        << "  \"final_altitude_m\": " << m.final_altitude_m << ",\n"
        << "  \"final_altitude_error_m\": " << m.final_altitude_error_m << ",\n"
        << "  \"attitude_rms_deg\": " << m.attitude_rms_deg << ",\n"
        << "  \"altitude_rms_m\": " << m.altitude_rms_m << ",\n"
        << "  \"max_abs_roll_deg\": " << m.max_abs_roll_deg << ",\n"
        << "  \"max_abs_pitch_deg\": " << m.max_abs_pitch_deg << "\n"
        << "}\n";
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Cli cli = parse_cli(argc, argv);
        const ayex::SimulationMetrics m = ayex::run_scenario(cli.scenario, cli.run);
        write_json(cli.summary_json, cli.scenario, m);
        std::cout << std::fixed << std::setprecision(4) << std::boolalpha
                  << "AYEX VTOL FlightOS v0.1\n"
                  << "scenario: " << ayex::scenario_name(cli.scenario) << '\n'
                  << "seed: " << m.seed << '\n'
                  << "finite: " << m.finite << '\n'
                  << "safe: " << m.safe << '\n'
                  << "final attitude [deg]: roll=" << m.final_roll_deg
                  << " pitch=" << m.final_pitch_deg
                  << " yaw=" << m.final_yaw_deg << '\n'
                  << "final altitude [m]: " << m.final_altitude_m
                  << " (error " << m.final_altitude_error_m << ")\n"
                  << "settled attitude RMS [deg]: " << m.attitude_rms_deg << '\n'
                  << "settled altitude RMS [m]: " << m.altitude_rms_m << '\n'
                  << "max |roll| / |pitch| [deg]: " << m.max_abs_roll_deg
                  << " / " << m.max_abs_pitch_deg << '\n';
        return m.finite ? 0 : 2;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        usage(argv[0]);
        return 1;
    }
}
