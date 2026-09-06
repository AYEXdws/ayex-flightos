#include "ayex/hybrid.hpp"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct Cli {
    ayex::HybridScenario scenario{ayex::HybridScenario::Combined};
    std::uint64_t count{500};
    std::uint64_t seed_base{1000};
    double duration_s{45.0};
    std::filesystem::path csv_path{};
    std::filesystem::path summary_json{};
};

void usage(const char* program) {
    std::cout
        << "Usage: " << program << " [options]\n"
        << "  --scenario nominal|crosswind|motor_degradation|airspeed_failure|combined\n"
        << "  --count INTEGER\n"
        << "  --seed-base INTEGER\n"
        << "  --duration SECONDS\n"
        << "  --csv PATH\n"
        << "  --summary-json PATH\n";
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
        else if (arg == "--count") cli.count = std::stoull(value(arg));
        else if (arg == "--seed-base") cli.seed_base = std::stoull(value(arg));
        else if (arg == "--duration") cli.duration_s = std::stod(value(arg));
        else if (arg == "--csv") cli.csv_path = value(arg);
        else if (arg == "--summary-json") cli.summary_json = value(arg);
        else if (arg == "--help" || arg == "-h") {
            usage(argv[0]);
            std::exit(0);
        } else {
            throw std::invalid_argument("Unknown argument: " + arg);
        }
    }
    if (cli.count == 0U) throw std::invalid_argument("count must be positive");
    return cli;
}

double percentile(std::vector<double> values, double quantile) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const double position = quantile*static_cast<double>(values.size() - 1U);
    const auto low = static_cast<std::size_t>(position);
    const auto high = std::min(low + 1U, values.size() - 1U);
    const double fraction = position - static_cast<double>(low);
    return values[low] + fraction*(values[high] - values[low]);
}

void ensure_parent(const std::filesystem::path& path) {
    if (!path.empty() && !path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path());
    }
}

struct Aggregate {
    std::uint64_t passed{0};
    std::uint64_t finite{0};
    std::uint64_t safe{0};
    std::uint64_t aborted{0};
    std::vector<std::uint64_t> failed_seeds{};
    std::vector<double> max_roll{};
    std::vector<double> max_pitch{};
    std::vector<double> min_altitude{};
    std::vector<double> max_altitude{};
    std::vector<double> final_horizontal_speed{};
    std::vector<double> final_altitude_error{};
    std::vector<double> fixed_wing_entry{};
    std::vector<double> hover_return{};
    std::vector<double> min_fixed_wing_speed{};
};

}  // namespace

int main(int argc, char** argv) {
    try {
        const Cli cli = parse_cli(argc, argv);
        std::ofstream csv;
        if (!cli.csv_path.empty()) {
            ensure_parent(cli.csv_path);
            csv.open(cli.csv_path);
            if (!csv) throw std::runtime_error("Could not write CSV: " + cli.csv_path.string());
            csv << "seed,passed,finite,safe,reached_fixed_wing,returned_to_hover,aborted,"
                   "abort_reason,abort_recovery_complete,min_altitude_m,max_altitude_m,"
                   "max_abs_roll_deg,max_abs_pitch_deg,max_airspeed_m_s,"
                   "min_fixed_wing_airspeed_m_s,final_altitude_m,final_altitude_error_m,"
                   "final_horizontal_speed_m_s,fixed_wing_entry_time_s,hover_return_time_s\n";
            csv << std::fixed << std::setprecision(8) << std::boolalpha;
        }

        Aggregate aggregate{};
        for (std::uint64_t index = 0; index < cli.count; ++index) {
            ayex::HybridMissionOptions options{};
            options.simulation.duration_seconds = cli.duration_s;
            options.simulation.seed = cli.seed_base + index;
            options.randomize_model = true;
            const ayex::HybridMissionMetrics result =
                ayex::run_hybrid_mission(cli.scenario, options);
            const bool passed = ayex::hybrid_mission_passed(
                cli.scenario,
                result,
                options.simulation.target_altitude_m);

            aggregate.passed += passed ? 1U : 0U;
            aggregate.finite += result.finite ? 1U : 0U;
            aggregate.safe += result.safe ? 1U : 0U;
            aggregate.aborted += result.aborted ? 1U : 0U;
            if (!passed && aggregate.failed_seeds.size() < 50U) {
                aggregate.failed_seeds.push_back(result.seed);
            }
            aggregate.max_roll.push_back(result.max_abs_roll_deg);
            aggregate.max_pitch.push_back(result.max_abs_pitch_deg);
            aggregate.min_altitude.push_back(result.min_altitude_m);
            aggregate.max_altitude.push_back(result.max_altitude_m);
            aggregate.final_horizontal_speed.push_back(result.final_horizontal_speed_m_s);
            aggregate.final_altitude_error.push_back(
                std::abs(result.final_altitude_m - options.simulation.target_altitude_m));
            if (result.fixed_wing_entry_time_s >= 0.0) {
                aggregate.fixed_wing_entry.push_back(result.fixed_wing_entry_time_s);
            }
            if (result.hover_return_time_s >= 0.0) {
                aggregate.hover_return.push_back(result.hover_return_time_s);
            }
            if (result.reached_fixed_wing) {
                aggregate.min_fixed_wing_speed.push_back(result.min_fixed_wing_airspeed_m_s);
            }

            if (csv) {
                csv << result.seed << ',' << passed << ',' << result.finite << ','
                    << result.safe << ',' << result.reached_fixed_wing << ','
                    << result.returned_to_hover << ',' << result.aborted << ','
                    << ayex::abort_reason_name(result.abort_reason) << ','
                    << result.abort_recovery_complete << ',' << result.min_altitude_m << ','
                    << result.max_altitude_m << ',' << result.max_abs_roll_deg << ','
                    << result.max_abs_pitch_deg << ',' << result.max_airspeed_m_s << ','
                    << result.min_fixed_wing_airspeed_m_s << ',' << result.final_altitude_m << ','
                    << std::abs(result.final_altitude_m - options.simulation.target_altitude_m) << ','
                    << result.final_horizontal_speed_m_s << ','
                    << result.fixed_wing_entry_time_s << ',' << result.hover_return_time_s << '\n';
            }
        }

        const double pass_rate = static_cast<double>(aggregate.passed)/
            static_cast<double>(cli.count);
        if (!cli.summary_json.empty()) {
            ensure_parent(cli.summary_json);
            std::ofstream json(cli.summary_json);
            if (!json) {
                throw std::runtime_error(
                    "Could not write summary JSON: " + cli.summary_json.string());
            }
            json << std::fixed << std::setprecision(8)
                 << "{\n"
                 << "  \"scenario\": \"" << ayex::hybrid_scenario_name(cli.scenario) << "\",\n"
                 << "  \"count\": " << cli.count << ",\n"
                 << "  \"seed_base\": " << cli.seed_base << ",\n"
                 << "  \"passed\": " << aggregate.passed << ",\n"
                 << "  \"pass_rate\": " << pass_rate << ",\n"
                 << "  \"finite\": " << aggregate.finite << ",\n"
                 << "  \"safe\": " << aggregate.safe << ",\n"
                 << "  \"aborted\": " << aggregate.aborted << ",\n"
                 << "  \"max_abs_roll_deg_p95\": " << percentile(aggregate.max_roll, 0.95) << ",\n"
                 << "  \"max_abs_roll_deg_p99\": " << percentile(aggregate.max_roll, 0.99) << ",\n"
                 << "  \"max_abs_pitch_deg_p95\": " << percentile(aggregate.max_pitch, 0.95) << ",\n"
                 << "  \"max_abs_pitch_deg_p99\": " << percentile(aggregate.max_pitch, 0.99) << ",\n"
                 << "  \"min_altitude_m_p01\": " << percentile(aggregate.min_altitude, 0.01) << ",\n"
                 << "  \"max_altitude_m_p99\": " << percentile(aggregate.max_altitude, 0.99) << ",\n"
                 << "  \"final_horizontal_speed_m_s_p95\": "
                 << percentile(aggregate.final_horizontal_speed, 0.95) << ",\n"
                 << "  \"final_horizontal_speed_m_s_p99\": "
                 << percentile(aggregate.final_horizontal_speed, 0.99) << ",\n"
                 << "  \"final_altitude_error_m_p95\": "
                 << percentile(aggregate.final_altitude_error, 0.95) << ",\n"
                 << "  \"fixed_wing_entry_time_s_p95\": "
                 << percentile(aggregate.fixed_wing_entry, 0.95) << ",\n"
                 << "  \"hover_return_time_s_p95\": "
                 << percentile(aggregate.hover_return, 0.95) << ",\n"
                 << "  \"min_fixed_wing_airspeed_m_s_p01\": "
                 << percentile(aggregate.min_fixed_wing_speed, 0.01) << ",\n"
                 << "  \"failed_seeds\": [";
            for (std::size_t i = 0; i < aggregate.failed_seeds.size(); ++i) {
                if (i != 0U) json << ", ";
                json << aggregate.failed_seeds[i];
            }
            json << "]\n}\n";
        }

        std::cout << std::fixed << std::setprecision(4)
                  << "AYEX hybrid Monte Carlo\n"
                  << "scenario: " << ayex::hybrid_scenario_name(cli.scenario) << '\n'
                  << "passed: " << aggregate.passed << " / " << cli.count
                  << " (" << 100.0*pass_rate << "%)\n"
                  << "finite / safe: " << aggregate.finite << " / "
                  << aggregate.safe << '\n'
                  << "roll p95/p99 [deg]: " << percentile(aggregate.max_roll, 0.95)
                  << " / " << percentile(aggregate.max_roll, 0.99) << '\n'
                  << "pitch p95/p99 [deg]: " << percentile(aggregate.max_pitch, 0.95)
                  << " / " << percentile(aggregate.max_pitch, 0.99) << '\n'
                  << "final horizontal speed p95/p99 [m/s]: "
                  << percentile(aggregate.final_horizontal_speed, 0.95) << " / "
                  << percentile(aggregate.final_horizontal_speed, 0.99) << '\n';
        return aggregate.passed == cli.count ? EXIT_SUCCESS : EXIT_FAILURE;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
