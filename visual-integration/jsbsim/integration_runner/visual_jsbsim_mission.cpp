#include <JSBSim/FGFDMExec.h>
#include <JSBSim/models/FGMassBalance.h>
#include <JSBSim/math/FGMatrix33.h>
#include <JSBSim/simgear/misc/sg_path.hxx>

#include "ayex/flight_bridge_c.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 1.0 / kDeg;
constexpr double kFtToM = 0.3048;
constexpr double kNToLbf = 0.22480894387096;
constexpr double kNmToLbfFt = 0.7375621492772656;
constexpr double kG = 9.80665;
constexpr double kPostRecoverySettleS = 20.0;
constexpr double kStabilityWindowS = 2.0;

struct Options {
  std::string models_dir;
  std::string scenario{"nominal"};
  std::string csv_path;
  std::string json_path;
  double duration_s{75.0};
  double dt_s{0.002};
  std::uint64_t seed{42};
  bool sensor_noise{true};
  bool randomize{false};
};

struct PlantVariation {
  double mass_kg{1.20};
  double inertia_x_kg_m2{0.050};
  double inertia_y_kg_m2{0.064};
  double inertia_z_kg_m2{0.096};
  double rotor_arm_m{0.40};
  double rotor_height_m{0.08};
  double aero_scale{1.0};
  double motor_tau_s{0.052};
  double tilt_tau_s{0.085};
  double tilt_rate_rad_s{360.0*kDeg};
  double surface_tau_s{0.070};
  double surface_rate_rad_s{430.0*kDeg};
  double left_efficiency{1.0};
  double right_efficiency{1.0};
  double wind_north_m_s{0.0};
  double wind_east_m_s{0.0};
  double initial_roll_deg{0.0};
  double initial_pitch_deg{0.0};
  double initial_yaw_deg{0.0};
  double disturbance_scale{1.0};
  std::array<double,3> gyro_bias_rad_s{{0.10*kDeg,-0.08*kDeg,0.07*kDeg}};
  std::array<double,3> calibrated_gyro_bias_rad_s{{0.10*kDeg,-0.08*kDeg,0.07*kDeg}};
  std::array<double,3> accel_bias_m_s2{{0.012,-0.010,0.015}};
};

struct Actuators {
  double left_thrust_n{0.0};
  double right_thrust_n{0.0};
  double left_tilt_rad{0.0};
  double right_tilt_rad{0.0};
  double aileron_rad{0.0};
  double elevator_rad{0.0};
  double rudder_rad{0.0};
};

struct Row {
  double time_s{};
  std::uint32_t mode{};
  std::uint32_t abort_reason{};
  double truth_roll_deg{};
  double truth_pitch_deg{};
  double truth_yaw_deg{};
  double est_roll_deg{};
  double est_pitch_deg{};
  double est_yaw_deg{};
  double p_deg_s{};
  double q_deg_s{};
  double r_deg_s{};
  double altitude_m{};
  double vertical_velocity_m_s{};
  double airspeed_m_s{};
  double ground_speed_m_s{};
  double velocity_x_m_s{};
  double velocity_y_m_s{};
  double velocity_z_m_s{};
  double alpha_deg{};
  double beta_deg{};
  double left_thrust_n{};
  double right_thrust_n{};
  double left_tilt_deg{};
  double right_tilt_deg{};
  double aileron_deg{};
  double elevator_deg{};
  double rudder_deg{};
  double cmd_left_thrust_n{};
  double cmd_right_thrust_n{};
  double cmd_left_tilt_deg{};
  double cmd_right_tilt_deg{};
  double cmd_aileron_deg{};
  double cmd_elevator_deg{};
  double cmd_rudder_deg{};
  double rotor_hover_authority{};
  double surface_authority{};
  double commanded_base_tilt_deg{};
  double hover_roll_target_deg{};
  double hover_pitch_target_deg{};
  double fixed_wing_pitch_target_deg{};
  int airspeed_valid{};
};

[[nodiscard]] double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

[[nodiscard]] double first_order_rate(double current, double target, double tau,
                                      double max_rate, double dt) {
  const double filtered = tau <= 1e-9 ? target : current + (1.0 - std::exp(-dt / tau)) * (target - current);
  return current + clamp(filtered - current, -max_rate * dt, max_rate * dt);
}

void update_actuators(Actuators& a, const AyexBridgeOutputV2& o,
                      const PlantVariation& v, double dt) {
  a.left_thrust_n = first_order_rate(a.left_thrust_n, clamp(o.left_thrust_n, 0.0, 14.0), v.motor_tau_s, 1e9, dt);
  a.right_thrust_n = first_order_rate(a.right_thrust_n, clamp(o.right_thrust_n, 0.0, 14.0), v.motor_tau_s, 1e9, dt);
  a.left_tilt_rad = first_order_rate(a.left_tilt_rad, clamp(o.left_tilt_rad, -28*kDeg, 95*kDeg), v.tilt_tau_s, v.tilt_rate_rad_s, dt);
  a.right_tilt_rad = first_order_rate(a.right_tilt_rad, clamp(o.right_tilt_rad, -28*kDeg, 95*kDeg), v.tilt_tau_s, v.tilt_rate_rad_s, dt);
  a.aileron_rad = first_order_rate(a.aileron_rad, clamp(o.aileron_rad, -24*kDeg, 24*kDeg), v.surface_tau_s, v.surface_rate_rad_s, dt);
  a.elevator_rad = first_order_rate(a.elevator_rad, clamp(o.elevator_rad, -22*kDeg, 22*kDeg), v.surface_tau_s, v.surface_rate_rad_s, dt);
  a.rudder_rad = first_order_rate(a.rudder_rad, clamp(o.rudder_rad, -24*kDeg, 24*kDeg), v.surface_tau_s, v.surface_rate_rad_s, dt);
  if (std::abs(a.aileron_rad) < 1e-12) a.aileron_rad = 0.0;
  if (std::abs(a.elevator_rad) < 1e-12) a.elevator_rad = 0.0;
  if (std::abs(a.rudder_rad) < 1e-12) a.rudder_rad = 0.0;
}

void set_rotor(JSBSim::FGFDMExec& fdm, const char* name, double thrust_n,
               double tilt_rad, double efficiency) {
  const std::string base = std::string("external_reactions/") + name;
  fdm.SetPropertyValue(base + "/x", std::sin(tilt_rad));
  fdm.SetPropertyValue(base + "/y", 0.0);
  fdm.SetPropertyValue(base + "/z", -std::cos(tilt_rad));
  fdm.SetPropertyValue(base + "/magnitude", std::max(0.0, thrust_n * efficiency) * kNToLbf);
}

void set_disturbance(JSBSim::FGFDMExec& fdm, const std::array<double,3>& torque_flu_nm) {
  // FlightOS FLU -> JSBSim FRD: [Mx, My, Mz] -> [Mx, -My, -Mz].
  fdm.SetPropertyValue("external_reactions/roll_disturbance/magnitude-lbsft", torque_flu_nm[0] * kNmToLbfFt);
  fdm.SetPropertyValue("external_reactions/pitch_disturbance/magnitude-lbsft", -torque_flu_nm[1] * kNmToLbfFt);
  fdm.SetPropertyValue("external_reactions/yaw_disturbance/magnitude-lbsft", -torque_flu_nm[2] * kNmToLbfFt);
}

[[nodiscard]] const char* mode_name(std::uint32_t mode) {
  switch(mode) {
    case 0: return "DISARMED"; case 1: return "HOVER"; case 2: return "TRANSITION_FORWARD";
    case 3: return "FIXED_WING"; case 4: return "TRANSITION_BACK"; case 5: return "LAND";
    case 6: return "ABORT"; default: return "UNKNOWN";
  }
}

[[nodiscard]] const char* abort_name(std::uint32_t reason) {
  switch(reason) {
    case 0: return "NONE"; case 1: return "MANUAL"; case 2: return "AIRSPEED_INVALID";
    case 3: return "AIRSPEED_STALE"; case 4: return "TRANSITION_TIMEOUT";
    case 5: return "ALTITUDE_LOSS"; case 6: return "EXCESSIVE_ATTITUDE"; default: return "UNKNOWN";
  }
}

[[nodiscard]] bool finite_row(const Row& r) {
  const double* begin = &r.time_s;
  // All doubles are contiguous only until the first integer field, so test explicitly below.
  (void)begin;
  const std::array<double,38> vals{{
    r.time_s,r.truth_roll_deg,r.truth_pitch_deg,r.truth_yaw_deg,r.est_roll_deg,r.est_pitch_deg,r.est_yaw_deg,
    r.p_deg_s,r.q_deg_s,r.r_deg_s,r.altitude_m,r.vertical_velocity_m_s,r.airspeed_m_s,r.ground_speed_m_s,
    r.velocity_x_m_s,r.velocity_y_m_s,r.velocity_z_m_s,r.alpha_deg,r.beta_deg,r.left_thrust_n,r.right_thrust_n,
    r.left_tilt_deg,r.right_tilt_deg,r.aileron_deg,r.elevator_deg,r.rudder_deg,r.cmd_left_thrust_n,
    r.cmd_right_thrust_n,r.cmd_left_tilt_deg,r.cmd_right_tilt_deg,r.cmd_aileron_deg,r.cmd_elevator_deg,
    r.cmd_rudder_deg,r.rotor_hover_authority,r.surface_authority,r.commanded_base_tilt_deg,
    r.hover_roll_target_deg,r.hover_pitch_target_deg
  }};
  if (!std::all_of(vals.begin(), vals.end(), [](double v){return std::isfinite(v);})) return false;
  return std::isfinite(r.fixed_wing_pitch_target_deg);
}

void write_csv(const std::string& path, const std::vector<Row>& rows) {
  if (path.empty()) return;
  std::ofstream f(path);
  if (!f) throw std::runtime_error("cannot open CSV: " + path);
  f << "time_s,mode,abort_reason,truth_roll_deg,truth_pitch_deg,truth_yaw_deg,estimated_roll_deg,estimated_pitch_deg,estimated_yaw_deg,body_rate_p_deg_s,body_rate_q_deg_s,body_rate_r_deg_s,altitude_m,vertical_velocity_m_s,airspeed_m_s,ground_speed_m_s,velocity_x_m_s,velocity_y_m_s,velocity_z_m_s,alpha_deg,beta_deg,left_thrust_n,right_thrust_n,left_tilt_deg,right_tilt_deg,aileron_deg,elevator_deg,rudder_deg,command_left_thrust_n,command_right_thrust_n,command_left_tilt_deg,command_right_tilt_deg,command_aileron_deg,command_elevator_deg,command_rudder_deg,rotor_hover_authority,surface_authority,commanded_base_tilt_deg,hover_roll_target_deg,hover_pitch_target_deg,fixed_wing_pitch_target_deg,airspeed_valid\n";
  f << std::setprecision(12);
  for (const auto& r : rows) {
    f << r.time_s << ',' << mode_name(r.mode) << ',' << abort_name(r.abort_reason) << ','
      << r.truth_roll_deg << ',' << r.truth_pitch_deg << ',' << r.truth_yaw_deg << ','
      << r.est_roll_deg << ',' << r.est_pitch_deg << ',' << r.est_yaw_deg << ','
      << r.p_deg_s << ',' << r.q_deg_s << ',' << r.r_deg_s << ','
      << r.altitude_m << ',' << r.vertical_velocity_m_s << ',' << r.airspeed_m_s << ',' << r.ground_speed_m_s << ','
      << r.velocity_x_m_s << ',' << r.velocity_y_m_s << ',' << r.velocity_z_m_s << ','
      << r.alpha_deg << ',' << r.beta_deg << ',' << r.left_thrust_n << ',' << r.right_thrust_n << ','
      << r.left_tilt_deg << ',' << r.right_tilt_deg << ',' << r.aileron_deg << ',' << r.elevator_deg << ',' << r.rudder_deg << ','
      << r.cmd_left_thrust_n << ',' << r.cmd_right_thrust_n << ',' << r.cmd_left_tilt_deg << ',' << r.cmd_right_tilt_deg << ','
      << r.cmd_aileron_deg << ',' << r.cmd_elevator_deg << ',' << r.cmd_rudder_deg << ','
      << r.rotor_hover_authority << ',' << r.surface_authority << ',' << r.commanded_base_tilt_deg << ','
      << r.hover_roll_target_deg << ',' << r.hover_pitch_target_deg << ',' << r.fixed_wing_pitch_target_deg << ','
      << r.airspeed_valid << '\n';
  }
}

Options parse(int argc, char** argv) {
  Options o;
  for (int i=1; i<argc; ++i) {
    const std::string a=argv[i];
    auto value=[&](){ if(++i>=argc) throw std::runtime_error("missing value for "+a); return std::string(argv[i]); };
    if(a=="--models") o.models_dir=value();
    else if(a=="--scenario") o.scenario=value();
    else if(a=="--csv") o.csv_path=value();
    else if(a=="--json") o.json_path=value();
    else if(a=="--duration") o.duration_s=std::stod(value());
    else if(a=="--dt") o.dt_s=std::stod(value());
    else if(a=="--seed") o.seed=std::stoull(value());
    else if(a=="--no-noise") o.sensor_noise=false;
    else if(a=="--randomize") o.randomize=true;
    else if(a=="--help") {
      std::cout << "usage: jsbsim_closed_loop --models DIR --scenario nominal|crosswind|combined|airspeed_loss|high_speed_abort [--csv P] [--json P] [--seed N] [--duration S] [--dt S] [--no-noise] [--randomize]\n";
      std::exit(0);
    } else throw std::runtime_error("unknown argument: "+a);
  }
  if(o.models_dir.empty()) throw std::runtime_error("--models is required");
  const std::vector<std::string> allowed{"nominal","crosswind","combined","airspeed_loss","high_speed_abort"};
  if(std::find(allowed.begin(),allowed.end(),o.scenario)==allowed.end()) throw std::runtime_error("invalid scenario");
  if(!(o.dt_s>0 && o.dt_s<=0.02 && o.duration_s>0)) throw std::runtime_error("invalid duration/dt");
  return o;
}

PlantVariation make_variation(const Options& opt) {
  PlantVariation v;
  if (opt.scenario == "crosswind") v.wind_east_m_s = -4.0;
  if (opt.scenario == "combined" || opt.scenario == "high_speed_abort") {
    v.wind_north_m_s = 1.5;
    v.wind_east_m_s = -4.5;
    v.left_efficiency = 0.88;
  }
  if (!opt.randomize) return v;

  std::mt19937_64 rng(opt.seed + 991u);
  auto uniform = [&](double lo, double hi) {
    return std::uniform_real_distribution<double>(lo, hi)(rng);
  };
  auto scale = [&](double value, double spread) {
    return value * uniform(1.0 - spread, 1.0 + spread);
  };
  v.mass_kg = scale(v.mass_kg, 0.06);
  v.inertia_x_kg_m2 = scale(v.inertia_x_kg_m2, 0.10);
  v.inertia_y_kg_m2 = scale(v.inertia_y_kg_m2, 0.10);
  v.inertia_z_kg_m2 = scale(v.inertia_z_kg_m2, 0.10);
  v.rotor_arm_m = scale(v.rotor_arm_m, 0.025);
  v.rotor_height_m = scale(v.rotor_height_m, 0.08);
  v.aero_scale = uniform(0.90, 1.10);
  v.motor_tau_s = scale(v.motor_tau_s, 0.18);
  v.tilt_tau_s = scale(v.tilt_tau_s, 0.18);
  v.tilt_rate_rad_s = scale(v.tilt_rate_rad_s, 0.10);
  v.surface_tau_s = scale(v.surface_tau_s, 0.18);
  v.surface_rate_rad_s = scale(v.surface_rate_rad_s, 0.10);
  v.initial_roll_deg = uniform(-2.0, 2.0);
  v.initial_pitch_deg = uniform(-2.0, 2.0);
  v.initial_yaw_deg = uniform(-5.0, 5.0);
  v.disturbance_scale = uniform(0.80, 1.25);

  if (opt.scenario == "nominal" || opt.scenario == "airspeed_loss") {
    v.wind_north_m_s += uniform(-0.5, 0.5);
    v.wind_east_m_s += uniform(-0.5, 0.5);
  } else {
    v.wind_north_m_s = scale(v.wind_north_m_s, 0.15);
    v.wind_east_m_s = scale(v.wind_east_m_s, 0.15);
  }
  if (opt.scenario == "combined" || opt.scenario == "high_speed_abort") {
    v.left_efficiency = uniform(0.84, 0.92);
  } else {
    v.left_efficiency = uniform(0.97, 1.02);
  }
  v.right_efficiency = uniform(0.98, 1.02);
  for (std::size_t i = 0; i < 3; ++i) {
    v.gyro_bias_rad_s[i] *= uniform(0.80, 1.20);
    // Leave a small residual calibration error instead of revealing the exact bias.
    v.calibrated_gyro_bias_rad_s[i] = v.gyro_bias_rad_s[i] + uniform(-0.018, 0.018) * kDeg;
    v.accel_bias_m_s2[i] *= uniform(0.80, 1.20);
  }
  return v;
}

std::string escape_json(const std::string& s) {
  std::string out; out.reserve(s.size()+8);
  for(char c:s){ if(c=='\\'||c=='\"'){out.push_back('\\');out.push_back(c);} else if(c=='\n')out+="\\n"; else out.push_back(c); }
  return out;
}

} // namespace

int main(int argc, char** argv) {
  try {
    const Options opt=parse(argc,argv);
    const PlantVariation variation = make_variation(opt);
    JSBSim::FGFDMExec fdm;
    fdm.SetDebugLevel(0);
    fdm.Setdt(opt.dt_s);
    fdm.SetAircraftPath(SGPath(opt.models_dir));
    fdm.SetPropertyValue("ayex/cmd/aileron",0.0);
    fdm.SetPropertyValue("ayex/cmd/elevator",0.0);
    fdm.SetPropertyValue("ayex/cmd/rudder",0.0);
    fdm.SetPropertyValue("ayex/aero_gate",0.0);
    fdm.SetPropertyValue("ayex/aero_scale",variation.aero_scale);
    if(!fdm.LoadModel("AYEX_Tiltrotor")) throw std::runtime_error("JSBSim LoadModel failed");
    // JSBSim internal mass units are lb and slug-ft^2.
    fdm.GetMassBalance()->SetEmptyWeight(variation.mass_kg * kG * kNToLbf);
    fdm.GetMassBalance()->SetAircraftBaseInertias(JSBSim::FGMatrix33(
      variation.inertia_x_kg_m2 * kNmToLbfFt, 0.0, 0.0,
      0.0, variation.inertia_y_kg_m2 * kNmToLbfFt, 0.0,
      0.0, 0.0, variation.inertia_z_kg_m2 * kNmToLbfFt));
    // Start on the landing contact instead of spawning in mid-air.
    fdm.SetPropertyValue("ic/h-sl-ft",1.0/kFtToM);
    fdm.SetPropertyValue("ic/terrain-elevation-ft",0.0);
    fdm.SetPropertyValue("ic/phi-deg",variation.initial_roll_deg);
    fdm.SetPropertyValue("ic/theta-deg",-variation.initial_pitch_deg);
    fdm.SetPropertyValue("ic/psi-true-deg",-variation.initial_yaw_deg);
    fdm.SetPropertyValue("ic/u-fps",0.0); fdm.SetPropertyValue("ic/v-fps",0.0); fdm.SetPropertyValue("ic/w-fps",0.0);
    fdm.SetPropertyValue("ic/p-rad_sec",0.0); fdm.SetPropertyValue("ic/q-rad_sec",0.0); fdm.SetPropertyValue("ic/r-rad_sec",0.0);
    if(!fdm.RunIC()) throw std::runtime_error("JSBSim RunIC failed");
    fdm.SetHoldDown(true);
    constexpr double kMToIn = 39.37007874015748;
    fdm.SetPropertyValue("external_reactions/left_rotor/location-y-in", -variation.rotor_arm_m * kMToIn);
    fdm.SetPropertyValue("external_reactions/right_rotor/location-y-in", variation.rotor_arm_m * kMToIn);
    fdm.SetPropertyValue("external_reactions/left_rotor/location-z-in", variation.rotor_height_m * kMToIn);
    fdm.SetPropertyValue("external_reactions/right_rotor/location-z-in", variation.rotor_height_m * kMToIn);

    fdm.SetPropertyValue("atmosphere/wind-north-fps",variation.wind_north_m_s/kFtToM);
    fdm.SetPropertyValue("atmosphere/wind-east-fps",variation.wind_east_m_s/kFtToM);
    fdm.SetPropertyValue("atmosphere/wind-down-fps",0.0);

    AyexFlightBridgeHandle bridge=ayex_flight_bridge_create();
    if(!bridge) throw std::runtime_error("FlightOS bridge create failed");
    struct Guard { AyexFlightBridgeHandle h; ~Guard(){ayex_flight_bridge_destroy(h);} } guard{bridge};
    if(ayex_flight_bridge_set_target_altitude(bridge,12.0)!=AYEX_BRIDGE_OK) throw std::runtime_error("set altitude failed");
    const auto& gyro_bias = variation.gyro_bias_rad_s;
    const auto& calibrated_gyro_bias = variation.calibrated_gyro_bias_rad_s;
    if(ayex_flight_bridge_set_gyro_bias(bridge,calibrated_gyro_bias[0],calibrated_gyro_bias[1],calibrated_gyro_bias[2])!=AYEX_BRIDGE_OK) throw std::runtime_error("set gyro bias failed");

    std::mt19937_64 rng(opt.seed);
    std::normal_distribution<double> unit(0.0,1.0);
    const auto& accel_bias = variation.accel_bias_m_s2;
    auto noise=[&](double sigma){return opt.sensor_noise?sigma*unit(rng):0.0;};

    Actuators act;
    AyexBridgeOutputV2 output{}; output.struct_size=sizeof(output);
    std::vector<Row> rows; rows.reserve(static_cast<std::size_t>(opt.duration_s/opt.dt_s/5+4));
    bool forward_requested=false, back_requested=false, abort_requested=false;
    double fixed_entry=-1.0, hover_return=-1.0, abort_time=-1.0, land_entry=-1.0;
    std::string numerical_failure;

    const int steps=static_cast<int>(opt.duration_s/opt.dt_s);
    for(int i=0;i<steps;++i){
      const double t=i*opt.dt_s;
      const bool airspeed_valid=!(opt.scenario=="airspeed_loss" && t>=4.0);

      const double p_j=fdm.GetPropertyValue("velocities/p-rad_sec");
      const double q_j=fdm.GetPropertyValue("velocities/q-rad_sec");
      const double r_j=fdm.GetPropertyValue("velocities/r-rad_sec");
      // JSBSim a-pilot is proper acceleration in FRD. FlightOS is FLU.
      double ax_j=fdm.GetPropertyValue("accelerations/a-pilot-x-ft_sec2")*kFtToM;
      double ay_j=fdm.GetPropertyValue("accelerations/a-pilot-y-ft_sec2")*kFtToM;
      double az_j=fdm.GetPropertyValue("accelerations/a-pilot-z-ft_sec2")*kFtToM;
      if(t<0.4 || std::hypot(ax_j,std::hypot(ay_j,az_j))<0.5){ax_j=0; ay_j=0; az_j=-kG;}
      const double altitude=fdm.GetPropertyValue("position/h-sl-ft")*kFtToM;
      const double v_north=fdm.GetPropertyValue("velocities/v-north-fps")*kFtToM;
      const double v_east=fdm.GetPropertyValue("velocities/v-east-fps")*kFtToM;
      const double v_down=fdm.GetPropertyValue("velocities/v-down-fps")*kFtToM;
      const double vtrue=std::max(0.0,fdm.GetPropertyValue("velocities/u-aero-fps")*kFtToM);

      AyexBridgeInputV2 input{}; input.struct_size=sizeof(input);
      input.dt_seconds=opt.dt_s;
      input.gyro_x_rad_s=p_j+gyro_bias[0]+noise(0.055*kDeg);
      input.gyro_y_rad_s=-q_j+gyro_bias[1]+noise(0.055*kDeg);
      input.gyro_z_rad_s=-r_j+gyro_bias[2]+noise(0.055*kDeg);
      input.accel_x_m_s2=ax_j+accel_bias[0]+noise(0.035);
      input.accel_y_m_s2=-ay_j+accel_bias[1]+noise(0.035);
      input.accel_z_m_s2=-az_j+accel_bias[2]+noise(0.035);
      input.altitude_m=altitude+noise(0.010);
      input.vertical_velocity_m_s=-v_down+noise(0.018);
      input.true_airspeed_m_s=std::max(0.0,vtrue+0.025+noise(0.050));
      input.airspeed_valid=airspeed_valid?1:0;
      input.airspeed_age_s=0.0;
      input.navigation_velocity_x_m_s=v_north+0.010+noise(0.040);
      input.navigation_velocity_y_m_s=-v_east-0.009+noise(0.040);
      input.navigation_velocity_z_m_s=-v_down+0.004+noise(0.020);
      input.navigation_valid=1; input.navigation_age_s=0.0;

      std::uint32_t request=AYEX_REQUEST_NONE;
      if(output.mode==0) request=AYEX_REQUEST_ARM;
      else if(!forward_requested && t>=13.0 && altitude>=10.5 && output.mode==1){request=AYEX_REQUEST_TRANSITION_FORWARD; forward_requested=true;}
      if(output.mode==3 && fixed_entry<0.0) fixed_entry=t;
      if(fixed_entry>=0.0){
        if(opt.scenario=="high_speed_abort" && !abort_requested && t>=fixed_entry+1.8){request=AYEX_REQUEST_ABORT;abort_requested=true;}
        else if(opt.scenario!="airspeed_loss" && opt.scenario!="high_speed_abort" && !back_requested && t>=fixed_entry+8.0){request=AYEX_REQUEST_TRANSITION_BACK;back_requested=true;}
      }
      input.request=request;
      output={}; output.struct_size=sizeof(output);
      const auto result=ayex_flight_bridge_step(bridge,&input,&output);
      if(result!=AYEX_BRIDGE_OK){numerical_failure="FlightOS bridge result="+std::to_string(result);break;}
      if(output.mode==6 && abort_time<0.0) abort_time=t;
      if(fixed_entry>=0.0 && back_requested && output.mode==1 && hover_return<0.0) hover_return=t;
      if(output.mode==5 && land_entry<0.0) land_entry=t;

      update_actuators(act,output,variation,opt.dt_s);
      set_rotor(fdm,"left_rotor",act.left_thrust_n,act.left_tilt_rad,variation.left_efficiency);
      set_rotor(fdm,"right_rotor",act.right_thrust_n,act.right_tilt_rad,variation.right_efficiency);
      // The JSBSim coefficients are defined against FlightOS-native radians.
      fdm.SetPropertyValue("ayex/cmd/aileron",act.aileron_rad);
      fdm.SetPropertyValue("ayex/cmd/elevator",act.elevator_rad);
      fdm.SetPropertyValue("ayex/cmd/rudder",act.rudder_rad);
      // This reduced-order wing model is valid only for forward flow over the wing.
      // Reverse/near-zero axial flow is handled by rotor control and body drag, as in
      // the independently written Python plant.
      const double body_u_m_s = fdm.GetPropertyValue("velocities/u-aero-fps") * kFtToM;
      fdm.SetPropertyValue("ayex/aero_gate", body_u_m_s > 0.08 ? 1.0 : 0.0);
      fdm.SetPropertyValue("ayex/aero_scale", variation.aero_scale);
      if(t>=0.4 && fdm.GetHoldDown()) fdm.SetHoldDown(false);
      std::array<double,3> torque{{0,0,0}};
      if((opt.scenario=="combined"||opt.scenario=="high_speed_abort") && t>=9.0 && t<9.25) torque={{0.10*variation.disturbance_scale,-0.065*variation.disturbance_scale,0.035*variation.disturbance_scale}};
      set_disturbance(fdm,torque);
      if(!fdm.Run()){numerical_failure="JSBSim Run returned false";break;}

      const double phi=fdm.GetPropertyValue("attitude/phi-rad");
      const double theta=fdm.GetPropertyValue("attitude/theta-rad");
      const double psi=fdm.GetPropertyValue("attitude/psi-rad");
      const double vn=fdm.GetPropertyValue("velocities/v-north-fps")*kFtToM;
      const double ve=fdm.GetPropertyValue("velocities/v-east-fps")*kFtToM;
      const double vd=fdm.GetPropertyValue("velocities/v-down-fps")*kFtToM;
      if(i%5==0){
        Row row{}; row.time_s=t; row.mode=output.mode; row.abort_reason=output.abort_reason;
        row.truth_roll_deg=phi*kRadToDeg; row.truth_pitch_deg=-theta*kRadToDeg; row.truth_yaw_deg=-psi*kRadToDeg;
        row.est_roll_deg=output.estimated_roll_rad*kRadToDeg; row.est_pitch_deg=output.estimated_pitch_rad*kRadToDeg; row.est_yaw_deg=output.estimated_yaw_rad*kRadToDeg;
        row.p_deg_s=p_j*kRadToDeg; row.q_deg_s=-q_j*kRadToDeg; row.r_deg_s=-r_j*kRadToDeg;
        row.altitude_m=fdm.GetPropertyValue("position/h-sl-ft")*kFtToM; row.vertical_velocity_m_s=-vd;
        row.airspeed_m_s=std::max(0.0,fdm.GetPropertyValue("velocities/u-aero-fps")*kFtToM); row.ground_speed_m_s=std::hypot(vn,ve);
        row.velocity_x_m_s=vn; row.velocity_y_m_s=-ve; row.velocity_z_m_s=-vd;
        row.alpha_deg=fdm.GetPropertyValue("aero/alpha-rad")*kRadToDeg; row.beta_deg=-fdm.GetPropertyValue("aero/beta-rad")*kRadToDeg;
        row.left_thrust_n=act.left_thrust_n*variation.left_efficiency; row.right_thrust_n=act.right_thrust_n*variation.right_efficiency;
        row.left_tilt_deg=act.left_tilt_rad*kRadToDeg; row.right_tilt_deg=act.right_tilt_rad*kRadToDeg;
        row.aileron_deg=act.aileron_rad*kRadToDeg; row.elevator_deg=act.elevator_rad*kRadToDeg; row.rudder_deg=act.rudder_rad*kRadToDeg;
        row.cmd_left_thrust_n=output.left_thrust_n; row.cmd_right_thrust_n=output.right_thrust_n;
        row.cmd_left_tilt_deg=output.left_tilt_rad*kRadToDeg; row.cmd_right_tilt_deg=output.right_tilt_rad*kRadToDeg;
        row.cmd_aileron_deg=output.aileron_rad*kRadToDeg; row.cmd_elevator_deg=output.elevator_rad*kRadToDeg; row.cmd_rudder_deg=output.rudder_rad*kRadToDeg;
        row.rotor_hover_authority=output.rotor_hover_authority; row.surface_authority=output.surface_authority;
        row.commanded_base_tilt_deg=output.commanded_base_tilt_rad*kRadToDeg;
        row.hover_roll_target_deg=output.hover_roll_target_rad*kRadToDeg; row.hover_pitch_target_deg=output.hover_pitch_target_rad*kRadToDeg;
        row.fixed_wing_pitch_target_deg=output.fixed_wing_pitch_target_rad*kRadToDeg; row.airspeed_valid=airspeed_valid?1:0;
        if(!finite_row(row)){numerical_failure="non-finite telemetry"; rows.push_back(row); break;}
        rows.push_back(row);
      }
      if(std::hypot(vn,std::hypot(ve,vd))>120.0 || std::hypot(p_j,std::hypot(q_j,r_j))>80.0){numerical_failure="divergence guard";break;}
      if(hover_return>=0.0 && t>=hover_return+kPostRecoverySettleS) break;
    }
    if(rows.empty()) throw std::runtime_error("no telemetry rows: "+numerical_failure);

    double min_alt=std::numeric_limits<double>::infinity(), max_alt=-min_alt, max_roll=0,max_pitch=0,max_air=0,max_ground=0;
    bool finite=numerical_failure.empty();
    for(const auto&r:rows){finite=finite&&finite_row(r);min_alt=std::min(min_alt,r.altitude_m);max_alt=std::max(max_alt,r.altitude_m);max_roll=std::max(max_roll,std::abs(r.truth_roll_deg));max_pitch=std::max(max_pitch,std::abs(r.truth_pitch_deg));max_air=std::max(max_air,r.airspeed_m_s);max_ground=std::max(max_ground,r.ground_speed_m_s);}
    const Row& final=rows.back();
    const bool aborted=abort_time>=0.0;
    const bool mission_complete=fixed_entry>=0.0&&hover_return>=0.0;

    // A VTOL holding position in wind is expected to settle at a non-zero
    // attitude. Evaluate the final state against the commanded hover attitude
    // over a time window instead of demanding an arbitrary zero-degree pose.
    const double settle_start_s=std::max(0.0,final.time_s-kStabilityWindowS);
    double settle_speed_sum=0.0;
    double settle_roll_error_sq_sum=0.0;
    double settle_pitch_error_sq_sum=0.0;
    double settle_body_rate_sq_sum=0.0;
    double settle_vertical_speed_sq_sum=0.0;
    double settle_max_body_rate=0.0;
    double settle_min_altitude=std::numeric_limits<double>::infinity();
    double settle_max_base_tilt=0.0;
    double settle_max_actual_tilt=0.0;
    std::size_t settle_count=0;
    for(const auto& r:rows){
      if(r.time_s+1e-12<settle_start_s) continue;
      const double roll_error=r.truth_roll_deg-r.hover_roll_target_deg;
      const double pitch_error=r.truth_pitch_deg-r.hover_pitch_target_deg;
      const double body_rate=std::hypot(r.p_deg_s,std::hypot(r.q_deg_s,r.r_deg_s));
      settle_speed_sum+=r.ground_speed_m_s;
      settle_roll_error_sq_sum+=roll_error*roll_error;
      settle_pitch_error_sq_sum+=pitch_error*pitch_error;
      settle_body_rate_sq_sum+=body_rate*body_rate;
      settle_vertical_speed_sq_sum+=r.vertical_velocity_m_s*r.vertical_velocity_m_s;
      settle_max_body_rate=std::max(settle_max_body_rate,body_rate);
      settle_min_altitude=std::min(settle_min_altitude,r.altitude_m);
      settle_max_base_tilt=std::max(settle_max_base_tilt,std::abs(r.commanded_base_tilt_deg));
      settle_max_actual_tilt=std::max(settle_max_actual_tilt,
        std::max(std::abs(r.left_tilt_deg),std::abs(r.right_tilt_deg)));
      ++settle_count;
    }
    const double settle_mean_ground_speed=settle_count>0
      ? settle_speed_sum/static_cast<double>(settle_count)
      : std::numeric_limits<double>::infinity();
    const double settle_roll_tracking_rms=settle_count>0
      ? std::sqrt(settle_roll_error_sq_sum/static_cast<double>(settle_count))
      : std::numeric_limits<double>::infinity();
    const double settle_pitch_tracking_rms=settle_count>0
      ? std::sqrt(settle_pitch_error_sq_sum/static_cast<double>(settle_count))
      : std::numeric_limits<double>::infinity();
    const double settle_body_rate_rms=settle_count>0
      ? std::sqrt(settle_body_rate_sq_sum/static_cast<double>(settle_count))
      : std::numeric_limits<double>::infinity();
    const double settle_vertical_speed_rms=settle_count>0
      ? std::sqrt(settle_vertical_speed_sq_sum/static_cast<double>(settle_count))
      : std::numeric_limits<double>::infinity();
    const double final_body_rate=std::hypot(final.p_deg_s,std::hypot(final.q_deg_s,final.r_deg_s));
    const bool stable_final=settle_count>0&&
      settle_mean_ground_speed<1.2&&final.ground_speed_m_s<1.4&&
      // Raw Euler roll/pitch setpoint errors are diagnostics only: when yaw
      // differs from the captured heading, Euler components are not a valid
      // attitude-distance metric. Final acceptance therefore uses observable
      // kinematic settling, altitude and actuator authority.
      settle_body_rate_rms<3.0&&settle_max_body_rate<8.0&&final_body_rate<4.0&&
      settle_vertical_speed_rms<0.5&&std::abs(final.vertical_velocity_m_s)<0.5&&
      settle_min_altitude>5.0&&
      settle_max_base_tilt<3.0&&settle_max_actual_tilt<18.0&&
      std::abs(final.truth_roll_deg)<25.0&&std::abs(final.truth_pitch_deg)<25.0;
    const bool legacy_envelope=finite&&min_alt>3.0&&max_roll<65.0&&max_pitch<50.0;
    const bool expected_abort=opt.scenario=="airspeed_loss"
      ? (aborted&&final.abort_reason==2U)
      : opt.scenario=="high_speed_abort"
        ? (aborted&&final.abort_reason==1U)
        : !aborted;
    const bool visual_envelope=finite&&min_alt>0.45&&max_roll<65.0&&max_pitch<50.0;
    const bool accepted=visual_envelope&&mission_complete&&expected_abort&&stable_final;

    write_csv(opt.csv_path,rows);
    std::ostringstream js; js<<std::boolalpha<<std::setprecision(12);
    js<<"{\n"
      <<"  \"plant\": \"official_jsbsim_1.3.2.dev1_build_1926\",\n"
      <<"  \"controller\": \"exact_cpp_flightos_via_c_abi\",\n"
      <<"  \"scenario\": \""<<escape_json(opt.scenario)<<"\",\n"
      <<"  \"seed\": "<<opt.seed<<",\n"
      <<"  \"sensor_noise\": "<<opt.sensor_noise<<",\n"
      <<"  \"randomized\": "<<opt.randomize<<",\n"
      <<"  \"accepted\": "<<accepted<<",\n"
      <<"  \"finite\": "<<finite<<",\n"
      <<"  \"visual_envelope\": "<<visual_envelope<<",\n"
      <<"  \"legacy_min_altitude_above_3m\": "<<legacy_envelope<<",\n"
      <<"  \"mission_complete\": "<<mission_complete<<",\n"
      <<"  \"fixed_wing_entry_time_s\": "<<(fixed_entry<0? -1:fixed_entry)<<",\n"
      <<"  \"hover_return_time_s\": "<<(hover_return<0? -1:hover_return)<<",\n"
      <<"  \"land_entry_time_s\": "<<(land_entry<0? -1:land_entry)<<",\n"
      <<"  \"aborted\": "<<aborted<<",\n"
      <<"  \"abort_time_s\": "<<(abort_time<0? -1:abort_time)<<",\n"
      <<"  \"abort_reason\": \""<<abort_name(final.abort_reason)<<"\",\n"
      <<"  \"stable_final\": "<<stable_final<<",\n"
      <<"  \"numerical_failure\": \""<<escape_json(numerical_failure)<<"\",\n"
      <<"  \"min_altitude_m\": "<<min_alt<<",\n"
      <<"  \"max_altitude_m\": "<<max_alt<<",\n"
      <<"  \"max_abs_roll_deg\": "<<max_roll<<",\n"
      <<"  \"max_abs_pitch_deg\": "<<max_pitch<<",\n"
      <<"  \"max_airspeed_m_s\": "<<max_air<<",\n"
      <<"  \"max_ground_speed_m_s\": "<<max_ground<<",\n"
      <<"  \"settle_window_s\": "<<kStabilityWindowS<<",\n"
      <<"  \"settle_mean_ground_speed_m_s\": "<<settle_mean_ground_speed<<",\n"
      <<"  \"settle_roll_tracking_rms_deg\": "<<settle_roll_tracking_rms<<",\n"
      <<"  \"settle_pitch_tracking_rms_deg\": "<<settle_pitch_tracking_rms<<",\n"
      <<"  \"settle_body_rate_rms_deg_s\": "<<settle_body_rate_rms<<",\n"
      <<"  \"settle_vertical_speed_rms_m_s\": "<<settle_vertical_speed_rms<<",\n"
      <<"  \"settle_max_body_rate_deg_s\": "<<settle_max_body_rate<<",\n"
      <<"  \"settle_min_altitude_m\": "<<settle_min_altitude<<",\n"
      <<"  \"settle_max_base_tilt_deg\": "<<settle_max_base_tilt<<",\n"
      <<"  \"settle_max_actual_tilt_deg\": "<<settle_max_actual_tilt<<",\n"
      <<"  \"parameters\": {\"mass_kg\": "<<variation.mass_kg<<", \"ixx_kg_m2\": "<<variation.inertia_x_kg_m2<<", \"iyy_kg_m2\": "<<variation.inertia_y_kg_m2<<", \"izz_kg_m2\": "<<variation.inertia_z_kg_m2<<", \"rotor_arm_m\": "<<variation.rotor_arm_m<<", \"rotor_height_m\": "<<variation.rotor_height_m<<", \"aero_scale\": "<<variation.aero_scale<<", \"motor_tau_s\": "<<variation.motor_tau_s<<", \"tilt_tau_s\": "<<variation.tilt_tau_s<<", \"surface_tau_s\": "<<variation.surface_tau_s<<", \"left_efficiency\": "<<variation.left_efficiency<<", \"right_efficiency\": "<<variation.right_efficiency<<", \"wind_north_m_s\": "<<variation.wind_north_m_s<<", \"wind_east_m_s\": "<<variation.wind_east_m_s<<", \"initial_roll_deg\": "<<variation.initial_roll_deg<<", \"initial_pitch_deg\": "<<variation.initial_pitch_deg<<", \"initial_yaw_deg\": "<<variation.initial_yaw_deg<<", \"disturbance_scale\": "<<variation.disturbance_scale<<"},\n"
      <<"  \"final\": {\"time_s\": "<<final.time_s<<", \"mode\": \""<<mode_name(final.mode)<<"\", \"altitude_m\": "<<final.altitude_m<<", \"ground_speed_m_s\": "<<final.ground_speed_m_s<<", \"roll_deg\": "<<final.truth_roll_deg<<", \"pitch_deg\": "<<final.truth_pitch_deg<<", \"hover_roll_target_deg\": "<<final.hover_roll_target_deg<<", \"hover_pitch_target_deg\": "<<final.hover_pitch_target_deg<<", \"body_rate_deg_s\": "<<std::hypot(final.p_deg_s,std::hypot(final.q_deg_s,final.r_deg_s))<<", \"left_tilt_deg\": "<<final.left_tilt_deg<<", \"right_tilt_deg\": "<<final.right_tilt_deg<<"}\n"
      <<"}\n";
    if(!opt.json_path.empty()){std::ofstream jf(opt.json_path);if(!jf)throw std::runtime_error("cannot open JSON");jf<<js.str();}
    std::cout<<js.str();
    return accepted?0:2;
  } catch(const std::exception& e){std::cerr<<"error: "<<e.what()<<"\n";return 1;}
}
