#include "ayex/hybrid.hpp"

#include <algorithm>
#include <cmath>

namespace ayex {
namespace {

[[nodiscard]] Vec3 component_multiply(const Vec3& a, const Vec3& b) {
    return {a.x*b.x, a.y*b.y, a.z*b.z};
}

[[nodiscard]] Vec3 inertia_multiply(const Vec3& inertia, const Vec3& value) {
    return component_multiply(inertia, value);
}

[[nodiscard]] Vec3 inertia_inverse_multiply(const Vec3& inertia, const Vec3& value) {
    return {value.x/inertia.x, value.y/inertia.y, value.z/inertia.z};
}

[[nodiscard]] double signed_lift_coefficient(
    const AerodynamicParameters& aero,
    double alpha_rad) {
    const double linear = aero.lift_coefficient_zero +
        aero.lift_curve_slope_per_rad*alpha_rad;
    if (std::abs(alpha_rad) <= aero.stall_angle_rad) {
        return clamp(linear, -aero.max_lift_coefficient, aero.max_lift_coefficient);
    }

    const double sign = linear >= 0.0 ? 1.0 : -1.0;
    const double excess = std::abs(alpha_rad) - aero.stall_angle_rad;
    const double decay_span = std::max(1e-6, 35.0*kDegToRad - aero.stall_angle_rad);
    const double decay = clamp(excess/decay_span, 0.0, 1.0);
    const double fraction = 1.0 - decay*(1.0 - aero.post_stall_lift_fraction);
    return sign*aero.max_lift_coefficient*fraction;
}

}  // namespace

void HybridTiltrotorSim::reset(const VehicleState& initial_state) {
    state_ = initial_state;
    state_.attitude_body_to_world.normalize_in_place();
    actuators_ = {};
    air_data_ = {};
    faults_ = {};
}

double HybridTiltrotorSim::first_order(
    double current,
    double target,
    double tau,
    double dt) {
    if (dt <= 0.0) return current;
    if (tau <= 1e-9) return target;
    return current + (1.0 - std::exp(-dt/tau))*(target-current);
}

double HybridTiltrotorSim::tilt_step(
    double current,
    double target,
    bool stuck,
    double dt) const {
    if (stuck || dt <= 0.0) return current;
    target = clamp(
        target,
        parameters_.min_physical_tilt_rad,
        parameters_.max_physical_tilt_rad);
    const double filtered = first_order(
        current, target, parameters_.body.servo_time_constant_s, dt);
    const double max_delta = parameters_.body.max_servo_rate_rad_s*dt;
    return current + clamp(filtered-current, -max_delta, max_delta);
}

double HybridTiltrotorSim::surface_step(
    double current,
    double target,
    double limit,
    double dt) const {
    target = clamp(target, -limit, limit);
    const double filtered = first_order(
        current, target, parameters_.surface_time_constant_s, dt);
    const double max_delta = parameters_.max_surface_rate_rad_s*dt;
    return current + clamp(filtered-current, -max_delta, max_delta);
}

void HybridTiltrotorSim::calculate_aerodynamics(
    const EnvironmentInput& environment,
    Vec3& force_body_n,
    Vec3& torque_body_n_m) {
    const auto& aero = parameters_.aero;
    const Vec3 velocity_body =
        state_.attitude_body_to_world.inverse_rotate(state_.velocity_world_m_s);
    const Vec3 wind_body =
        state_.attitude_body_to_world.inverse_rotate(environment.wind_velocity_world_m_s);
    const Vec3 relative_air_body = velocity_body - wind_body;
    const double speed = relative_air_body.norm();

    air_data_ = {};
    air_data_.true_airspeed_m_s = speed;
    if (speed < 0.35 || relative_air_body.x < 0.10) return;

    const double alpha = std::atan2(-relative_air_body.z, relative_air_body.x) +
        aero.wing_incidence_rad;
    const double beta = std::asin(clamp(relative_air_body.y/speed, -1.0, 1.0));
    const double dynamic_pressure = 0.5*aero.air_density_kg_m3*speed*speed;
    const double cl = signed_lift_coefficient(aero, alpha);
    const double cd = aero.drag_coefficient_zero + aero.induced_drag_factor*cl*cl;
    const double lift = dynamic_pressure*aero.wing_area_m2*cl;
    const double drag = dynamic_pressure*aero.wing_area_m2*cd;

    const Vec3 drag_direction = -relative_air_body.normalized();
    const Vec3 lift_direction = Vec3{-relative_air_body.z, 0.0, relative_air_body.x}.normalized();
    const Vec3 side_force{
        0.0,
        -dynamic_pressure*aero.wing_area_m2*aero.side_force_beta_per_rad*beta,
        0.0};
    force_body_n += lift*lift_direction + drag*drag_direction + side_force;

    const double safe_speed = std::max(2.0, speed);
    const double p_hat = state_.angular_velocity_body_rad_s.x*aero.wing_span_m/(2.0*safe_speed);
    const double q_hat = state_.angular_velocity_body_rad_s.y*aero.mean_chord_m/(2.0*safe_speed);
    const double r_hat = state_.angular_velocity_body_rad_s.z*aero.wing_span_m/(2.0*safe_speed);

    const double roll_coefficient =
        aero.roll_beta_per_rad*beta +
        aero.roll_rate_derivative*p_hat +
        aero.roll_aileron_per_rad*actuators_.surfaces.aileron_rad;
    const double pitch_base_coefficient =
        aero.pitch_moment_zero +
        aero.pitch_alpha_per_rad*alpha +
        aero.pitch_rate_derivative*q_hat;
    const double forward_rotor_thrust = std::max(
        0.0,
        actuators_.left_thrust_n*std::sin(actuators_.left_tilt_rad) +
        actuators_.right_thrust_n*std::sin(actuators_.right_tilt_rad));
    const double elevator_dynamic_pressure = dynamic_pressure +
        aero.elevator_propwash_pa_per_forward_thrust_n*forward_rotor_thrust;
    const double yaw_coefficient =
        aero.yaw_beta_per_rad*beta +
        aero.yaw_rate_derivative*r_hat +
        aero.yaw_rudder_per_rad*actuators_.surfaces.rudder_rad;

    torque_body_n_m += {
        dynamic_pressure*aero.wing_area_m2*aero.wing_span_m*roll_coefficient,
        dynamic_pressure*aero.wing_area_m2*aero.mean_chord_m*pitch_base_coefficient +
            elevator_dynamic_pressure*aero.wing_area_m2*aero.mean_chord_m*
                aero.pitch_elevator_per_rad*actuators_.surfaces.elevator_rad,
        dynamic_pressure*aero.wing_area_m2*aero.wing_span_m*yaw_coefficient,
    };

    air_data_.angle_of_attack_rad = alpha;
    air_data_.sideslip_rad = beta;
    air_data_.dynamic_pressure_pa = dynamic_pressure;
    air_data_.lift_n = lift;
    air_data_.drag_n = drag;
    air_data_.lift_coefficient = cl;
    air_data_.drag_coefficient = cd;
}

void HybridTiltrotorSim::step(
    const HybridActuatorCommand& command,
    const EnvironmentInput& environment,
    double dt_seconds) {
    if (dt_seconds <= 0.0) return;

    actuators_.left_thrust_n = first_order(
        actuators_.left_thrust_n,
        clamp(command.left_thrust_n, 0.0, parameters_.body.max_thrust_per_motor_n),
        parameters_.body.motor_time_constant_s,
        dt_seconds);
    actuators_.right_thrust_n = first_order(
        actuators_.right_thrust_n,
        clamp(command.right_thrust_n, 0.0, parameters_.body.max_thrust_per_motor_n),
        parameters_.body.motor_time_constant_s,
        dt_seconds);
    actuators_.left_tilt_rad = tilt_step(
        actuators_.left_tilt_rad,
        command.left_tilt_rad,
        faults_.left_servo_stuck,
        dt_seconds);
    actuators_.right_tilt_rad = tilt_step(
        actuators_.right_tilt_rad,
        command.right_tilt_rad,
        faults_.right_servo_stuck,
        dt_seconds);
    actuators_.surfaces.aileron_rad = surface_step(
        actuators_.surfaces.aileron_rad,
        command.surfaces.aileron_rad,
        parameters_.max_aileron_rad,
        dt_seconds);
    actuators_.surfaces.elevator_rad = surface_step(
        actuators_.surfaces.elevator_rad,
        command.surfaces.elevator_rad,
        parameters_.max_elevator_rad,
        dt_seconds);
    actuators_.surfaces.rudder_rad = surface_step(
        actuators_.surfaces.rudder_rad,
        command.surfaces.rudder_rad,
        parameters_.max_rudder_rad,
        dt_seconds);

    const double left_thrust = actuators_.left_thrust_n*
        clamp(faults_.left_motor_efficiency, 0.0, 1.2);
    const double right_thrust = actuators_.right_thrust_n*
        clamp(faults_.right_motor_efficiency, 0.0, 1.2);
    const Vec3 left_force{
        left_thrust*std::sin(actuators_.left_tilt_rad),
        0.0,
        left_thrust*std::cos(actuators_.left_tilt_rad)};
    const Vec3 right_force{
        right_thrust*std::sin(actuators_.right_tilt_rad),
        0.0,
        right_thrust*std::cos(actuators_.right_tilt_rad)};
    const Vec3 left_position{
        0.0,
        parameters_.body.rotor_arm_m,
        parameters_.body.rotor_height_above_cg_m};
    const Vec3 right_position{
        0.0,
        -parameters_.body.rotor_arm_m,
        parameters_.body.rotor_height_above_cg_m};

    Vec3 force_body = left_force + right_force;
    Vec3 torque_body =
        Vec3::cross(left_position, left_force) +
        Vec3::cross(right_position, right_force);
    calculate_aerodynamics(environment, force_body, torque_body);

    const Vec3 velocity_body =
        state_.attitude_body_to_world.inverse_rotate(state_.velocity_world_m_s);
    const Vec3 wind_body =
        state_.attitude_body_to_world.inverse_rotate(environment.wind_velocity_world_m_s);
    const Vec3 relative_air_body = velocity_body - wind_body;
    force_body -= component_multiply(
        parameters_.body.linear_drag_body_n_per_m_s,
        relative_air_body);
    torque_body -= component_multiply(
        parameters_.body.angular_damping_n_m_per_rad_s,
        state_.angular_velocity_body_rad_s);
    torque_body += environment.external_torque_body_n_m;

    const Vec3 angular_momentum = inertia_multiply(
        parameters_.body.inertia_kg_m2,
        state_.angular_velocity_body_rad_s);
    const Vec3 gyroscopic = Vec3::cross(
        state_.angular_velocity_body_rad_s,
        angular_momentum);
    const Vec3 angular_acceleration = inertia_inverse_multiply(
        parameters_.body.inertia_kg_m2,
        torque_body - gyroscopic);
    state_.angular_velocity_body_rad_s += angular_acceleration*dt_seconds;
    state_.attitude_body_to_world.integrate_body_rate(
        state_.angular_velocity_body_rad_s,
        dt_seconds);

    const Vec3 force_world =
        state_.attitude_body_to_world.rotate(force_body) +
        environment.external_force_world_n;
    state_.linear_acceleration_world_m_s2 =
        force_world/parameters_.body.mass_kg + Vec3{0.0, 0.0, -kGravity};
    state_.velocity_world_m_s += state_.linear_acceleration_world_m_s2*dt_seconds;
    state_.position_world_m += state_.velocity_world_m_s*dt_seconds;

    if (state_.position_world_m.z < 0.0) {
        state_.position_world_m.z = 0.0;
        state_.velocity_world_m_s.z = std::max(0.0, state_.velocity_world_m_s.z);
    }
}

AirspeedSample VirtualAirspeedSensor::sample(
    const AirDataState& air_data,
    bool valid,
    double age_s) {
    const double measurement = std::max(
        0.0,
        air_data.true_airspeed_m_s + parameters_.bias_m_s +
            parameters_.noise_std_m_s*normal_(random_));
    return {measurement, valid, age_s};
}

NavigationSample VirtualNavigationSensor::sample(
    const VehicleState& state,
    bool valid,
    double age_s) {
    const Vec3& velocity = state.velocity_world_m_s;
    return {
        {
            velocity.x + parameters_.velocity_bias_m_s.x +
                parameters_.horizontal_velocity_noise_std_m_s*normal_(random_),
            velocity.y + parameters_.velocity_bias_m_s.y +
                parameters_.horizontal_velocity_noise_std_m_s*normal_(random_),
            velocity.z + parameters_.velocity_bias_m_s.z +
                parameters_.vertical_velocity_noise_std_m_s*normal_(random_),
        },
        valid,
        age_s,
    };
}

void FixedWingController::reset() {
    airspeed_integral_m_ = 0.0;
}

FixedWingControlOutput FixedWingController::update(
    double target_altitude_m,
    double target_airspeed_m_s,
    const Quaternion& estimated_attitude,
    const ImuSample& imu,
    const AltitudeSample& altitude,
    const AirspeedSample& airspeed,
    double dt_seconds,
    double integration_scale) {
    const double dt = std::max(0.0, dt_seconds);
    const Vec3 euler = estimated_attitude.to_euler();
    const double altitude_error = target_altitude_m - altitude.altitude_m;
    const double pitch_target = clamp(
        -parameters_.altitude_to_pitch_rad_per_m*altitude_error +
            parameters_.vertical_velocity_to_pitch_rad_per_m_s*altitude.vertical_velocity_m_s,
        -parameters_.max_pitch_target_rad,
        parameters_.max_pitch_target_rad);

    FixedWingControlOutput output{};
    output.pitch_target_rad = pitch_target;
    output.surfaces.aileron_rad = clamp(
        parameters_.roll_kp*(-euler.x) -
            parameters_.roll_rate_kd_s*imu.gyro_rad_s.x,
        -vehicle_.max_aileron_rad,
        vehicle_.max_aileron_rad);
    output.surfaces.elevator_rad = clamp(
        parameters_.pitch_kp*(pitch_target - euler.y) -
            parameters_.pitch_rate_kd_s*imu.gyro_rad_s.y,
        -vehicle_.max_elevator_rad,
        vehicle_.max_elevator_rad);
    output.surfaces.rudder_rad = clamp(
        -parameters_.yaw_rate_kd_s*imu.gyro_rad_s.z,
        -vehicle_.max_rudder_rad,
        vehicle_.max_rudder_rad);

    const double measured_airspeed = airspeed.valid && std::isfinite(airspeed.true_airspeed_m_s)
        ? std::max(0.0, airspeed.true_airspeed_m_s)
        : 0.0;
    const double speed_error = target_airspeed_m_s - measured_airspeed;
    airspeed_integral_m_ +=
        clamp(integration_scale, 0.0, 1.0)*speed_error*dt;
    airspeed_integral_m_ = clamp(
        airspeed_integral_m_,
        -parameters_.airspeed_integral_limit_m,
        parameters_.airspeed_integral_limit_m);
    const double total_thrust = clamp(
        parameters_.base_total_thrust_n +
            parameters_.airspeed_kp_n_per_m_s*speed_error +
            parameters_.airspeed_ki_n_per_m*airspeed_integral_m_,
        0.0,
        2.0*vehicle_.body.max_thrust_per_motor_n);
    output.thrust_per_motor_n = 0.5*total_thrust;
    return output;
}

HybridFlightController::HybridFlightController(
    HybridVehicleParameters vehicle,
    ControllerParameters hover_controller,
    FixedWingControllerParameters fixed_wing_controller,
    TransitionParameters transition,
    HybridControllerParameters parameters)
    : vehicle_(vehicle),
      parameters_(parameters),
      hover_controller_(vehicle.body, hover_controller),
      fixed_wing_controller_(vehicle, fixed_wing_controller),
      transition_manager_(transition) {}

void HybridFlightController::reset() {
    hover_controller_.reset();
    fixed_wing_controller_.reset();
    transition_manager_.reset();
    hover_velocity_integral_world_m_ = {};
    previous_mode_ = FlightMode::Disarmed;
    vertical_mode_elapsed_s_ = 0.0;
    hover_heading_target_rad_ = 0.0;
    hover_heading_initialized_ = false;
    abort_hover_integrators_reset_ = false;
}

HybridControlOutput HybridFlightController::update(
    FlightCommand command,
    const Quaternion& estimated_attitude,
    const ImuSample& imu,
    const AltitudeSample& altitude,
    const AirspeedSample& airspeed,
    const NavigationSample& navigation,
    double dt_seconds) {
    HybridControlOutput output{};
    const Vec3 euler = estimated_attitude.to_euler();
    const bool navigation_usable = navigation.valid &&
        navigation.age_s <= parameters_.max_navigation_age_s &&
        std::isfinite(navigation.velocity_world_m_s.x) &&
        std::isfinite(navigation.velocity_world_m_s.y);

    if (command == FlightCommand::Arm &&
        transition_manager_.mode() == FlightMode::Disarmed) {
        hover_heading_target_rad_ = euler.z;
        hover_heading_initialized_ = true;
    }

    const double navigation_yaw_reference = hover_heading_initialized_
        ? hover_heading_target_rad_
        : euler.z;
    const double navigation_cosine_yaw = std::cos(navigation_yaw_reference);
    const double navigation_sine_yaw = std::sin(navigation_yaw_reference);
    const double velocity_forward_m_s = navigation_usable
        ? navigation_cosine_yaw*navigation.velocity_world_m_s.x +
              navigation_sine_yaw*navigation.velocity_world_m_s.y
        : 0.0;
    const double velocity_left_m_s = navigation_usable
        ? -navigation_sine_yaw*navigation.velocity_world_m_s.x +
              navigation_cosine_yaw*navigation.velocity_world_m_s.y
        : 0.0;

    TransitionInput transition_input{};
    transition_input.command = command;
    transition_input.airspeed = airspeed;
    transition_input.altitude_m = altitude.altitude_m;
    transition_input.target_altitude_m = parameters_.target_altitude_m;
    transition_input.ground_speed_valid = navigation_usable;
    transition_input.horizontal_ground_speed_m_s = navigation_usable
        ? std::hypot(
              navigation.velocity_world_m_s.x,
              navigation.velocity_world_m_s.y)
        : 0.0;
    transition_input.forward_ground_speed_m_s = navigation_usable
        ? std::abs(velocity_forward_m_s)
        : 0.0;
    transition_input.roll_rad = euler.x;
    transition_input.pitch_rad = euler.y;
    output.transition = transition_manager_.update(transition_input, dt_seconds);

    const FlightMode current_mode = output.transition.mode;
    if (current_mode != previous_mode_) {
        const FlightMode old_mode = previous_mode_;
        // Conversion and cruise use aerodynamic control; stale hover trim must
        // not leak into the next vertical-flight phase. Back-transition and
        // abort start a fresh low-speed trim estimate.
        if (current_mode == FlightMode::Disarmed ||
            current_mode == FlightMode::TransitionForward ||
            current_mode == FlightMode::FixedWing ||
            current_mode == FlightMode::TransitionBack ||
            current_mode == FlightMode::Abort) {
            hover_velocity_integral_world_m_ = {};
        }
        abort_hover_integrators_reset_ = false;

        // A controller that had no authority must not return with a stale
        // integrator. In particular, running the hover loop throughout cruise
        // used to wind its pitch integrator against commands that were never
        // applied. Reset at the two vertical-flight recovery entries. The
        // fixed-wing speed integrator is also restarted whenever its target
        // changes discontinuously from cruise to deceleration.
        if (current_mode == FlightMode::TransitionBack ||
            current_mode == FlightMode::Abort) {
            hover_controller_.reset();
            fixed_wing_controller_.reset();
        } else if (current_mode == FlightMode::TransitionForward) {
            fixed_wing_controller_.reset();
        } else if (current_mode == FlightMode::Disarmed) {
            hover_controller_.reset();
            fixed_wing_controller_.reset();
        } else if (current_mode == FlightMode::Hover &&
                   (old_mode == FlightMode::Disarmed ||
                    old_mode == FlightMode::TransitionBack)) {
            // Transition-back can temporarily saturate the nacelle allocator
            // while aerodynamic and rotor authority overlap. Start the final
            // pure-hover phase with clean rate/altitude integrators instead of
            // carrying that conversion transient into station keeping.
            hover_controller_.reset();
        }
        previous_mode_ = current_mode;
        vertical_mode_elapsed_s_ = 0.0;
    } else {
        vertical_mode_elapsed_s_ += std::max(0.0, dt_seconds);
    }

    const double base_tilt = output.transition.commanded_tilt_rad;
    output.rotor_hover_authority = output.transition.hover_authority;
    output.surface_authority = output.transition.fixed_wing_authority;
    if (output.transition.mode == FlightMode::Abort) {
        const double vertical_fraction = clamp(std::abs(std::cos(base_tilt)), 0.0, 1.0);
        const double speed_span = std::max(
            1e-6,
            parameters_.abort_surface_speed_full_m_s -
                parameters_.abort_surface_speed_start_m_s);
        const double measured_speed = airspeed.valid &&
            std::isfinite(airspeed.true_airspeed_m_s)
            ? std::max(0.0, airspeed.true_airspeed_m_s)
            : (navigation_usable
                ? transition_input.forward_ground_speed_m_s
                : 0.0);
        const double speed_fraction = clamp(
            (measured_speed - parameters_.abort_surface_speed_start_m_s)/speed_span,
            0.0,
            1.0);
        const double smooth_speed = speed_fraction*speed_fraction*(3.0 - 2.0*speed_fraction);
        const double forward_fraction = clamp(std::abs(std::sin(base_tilt)), 0.0, 1.0);
        output.surface_authority = std::max(smooth_speed, forward_fraction);
        // Rotor and surface authority intentionally overlap. At 45 degrees,
        // rotors still carry the vertical load while surfaces damp the fast
        // airframe; at low speed/upright tilt the hand-off becomes pure hover.
        output.rotor_hover_authority = std::max(
            vertical_fraction,
            1.0 - output.surface_authority);

        // Abort is intentionally latched, so there is no mode edge when the
        // recovery scheduler finally reaches pure hover. Conversion may have
        // saturated the rotor loop while surfaces were still active. Clear
        // that transient exactly once at the aerodynamic->hover hand-off.
        const bool pure_hover_recovery =
            std::abs(base_tilt) <= 3.0*kDegToRad &&
            output.surface_authority <= 0.20 &&
            output.rotor_hover_authority >= 0.95;
        if (pure_hover_recovery && !abort_hover_integrators_reset_) {
            hover_controller_.reset();
            fixed_wing_controller_.reset();
            abort_hover_integrators_reset_ = true;
            vertical_mode_elapsed_s_ = 0.0;
        }
    }

    const double dt = std::max(0.0, dt_seconds);
    const double horizontal_speed = navigation_usable
        ? std::hypot(
              navigation.velocity_world_m_s.x,
              navigation.velocity_world_m_s.y)
        : 0.0;
    const bool abort_integrator_mode =
        output.transition.mode == FlightMode::Abort &&
        vertical_mode_elapsed_s_ >= parameters_.abort_velocity_integral_delay_s;
    const bool settled_hover_integrator_mode =
        (output.transition.mode == FlightMode::Hover ||
         output.transition.mode == FlightMode::Land) &&
        vertical_mode_elapsed_s_ >= parameters_.hover_velocity_integral_delay_s;
    const bool hover_integrator_mode =
        abort_integrator_mode || settled_hover_integrator_mode;
    const double integrator_speed_limit = abort_integrator_mode
        ? parameters_.abort_velocity_integral_enable_speed_m_s
        : parameters_.hover_velocity_integral_enable_speed_m_s;
    const bool integrate_hover_velocity = navigation_usable &&
        hover_integrator_mode && horizontal_speed <= integrator_speed_limit;
    if (integrate_hover_velocity) {
        hover_velocity_integral_world_m_.x +=
            navigation.velocity_world_m_s.x*dt;
        hover_velocity_integral_world_m_.y +=
            navigation.velocity_world_m_s.y*dt;
        const double limit = parameters_.hover_velocity_integral_limit_m;
        hover_velocity_integral_world_m_.x = clamp(
            hover_velocity_integral_world_m_.x, -limit, limit);
        hover_velocity_integral_world_m_.y = clamp(
            hover_velocity_integral_world_m_.y, -limit, limit);
    } else if (!hover_integrator_mode || !navigation_usable) {
        const double decay = std::exp(
            -parameters_.hover_velocity_integral_leak_per_s*dt);
        hover_velocity_integral_world_m_.x *= decay;
        hover_velocity_integral_world_m_.y *= decay;
    }

    AttitudeSetpoint hover_setpoint{};
    if ((output.transition.mode == FlightMode::Hover ||
         output.transition.mode == FlightMode::TransitionBack ||
         output.transition.mode == FlightMode::Land ||
         output.transition.mode == FlightMode::Abort) &&
        navigation_usable) {
        // Convert horizontal world velocity into the captured-heading frame.
        // FLU signs: positive pitch tilts thrust forward; positive roll tilts
        // thrust right. Therefore forward velocity asks for negative pitch,
        // while leftward velocity asks for positive roll.
        const double integral_forward_m =
            navigation_cosine_yaw*hover_velocity_integral_world_m_.x +
            navigation_sine_yaw*hover_velocity_integral_world_m_.y;
        const double integral_left_m =
            -navigation_sine_yaw*hover_velocity_integral_world_m_.x +
            navigation_cosine_yaw*hover_velocity_integral_world_m_.y;
        output.hover_roll_target_rad = clamp(
            parameters_.hover_velocity_to_tilt_rad_per_m_s*velocity_left_m_s +
                parameters_.hover_velocity_integral_to_tilt_rad_per_m*integral_left_m,
            -parameters_.max_hover_brake_tilt_rad,
            parameters_.max_hover_brake_tilt_rad);
        output.hover_pitch_target_rad = clamp(
            -(parameters_.hover_velocity_to_tilt_rad_per_m_s*velocity_forward_m_s +
              parameters_.hover_velocity_integral_to_tilt_rad_per_m*integral_forward_m),
            -parameters_.max_hover_brake_tilt_rad,
            parameters_.max_hover_brake_tilt_rad);
        if (output.transition.mode == FlightMode::TransitionBack) {
            const double authority = output.transition.hover_authority;
            output.hover_roll_target_rad = clamp(
                authority*output.hover_roll_target_rad,
                -parameters_.max_transition_brake_tilt_rad,
                parameters_.max_transition_brake_tilt_rad);
            output.hover_pitch_target_rad = clamp(
                authority*output.hover_pitch_target_rad,
                -parameters_.max_transition_brake_tilt_rad,
                parameters_.max_transition_brake_tilt_rad);
        } else if (output.transition.mode == FlightMode::Abort) {
            // The actual scaling is completed after abort authority is
            // calculated below. Keep the requested braking bounded here.
            output.hover_roll_target_rad = clamp(
                output.rotor_hover_authority*output.hover_roll_target_rad,
                -parameters_.max_abort_brake_tilt_rad,
                parameters_.max_abort_brake_tilt_rad);
            output.hover_pitch_target_rad = clamp(
                output.rotor_hover_authority*output.hover_pitch_target_rad,
                -parameters_.max_abort_brake_tilt_rad,
                parameters_.max_abort_brake_tilt_rad);
        }
    }
    hover_setpoint.attitude_body_to_world = Quaternion::from_euler(
        output.hover_roll_target_rad,
        output.hover_pitch_target_rad,
        hover_heading_initialized_ ? hover_heading_target_rad_ : euler.z);
    hover_setpoint.altitude_m = parameters_.target_altitude_m;
    const double hover_integrator_scale =
        output.transition.mode == FlightMode::Disarmed ||
        output.transition.mode == FlightMode::FixedWing
        ? 0.0
        : clamp(output.rotor_hover_authority, 0.0, 1.0);
    output.hover = hover_controller_.update(
        hover_setpoint,
        estimated_attitude,
        imu,
        altitude,
        dt_seconds,
        hover_integrator_scale);

    double fixed_wing_target_speed = parameters_.cruise_airspeed_m_s;
    if (output.transition.mode == FlightMode::TransitionBack ||
        output.transition.mode == FlightMode::Abort) {
        // Back-transition and abort recovery are explicit deceleration phases.
        // Keeping the cruise-speed setpoint would make propulsion fight the
        // nacelle/surface recovery scheduler.
        fixed_wing_target_speed = 1.5;
    }
    output.fixed_wing = fixed_wing_controller_.update(
        parameters_.target_altitude_m,
        fixed_wing_target_speed,
        estimated_attitude,
        imu,
        altitude,
        airspeed,
        dt_seconds,
        (output.transition.mode == FlightMode::TransitionForward ||
         output.transition.mode == FlightMode::FixedWing ||
         output.transition.mode == FlightMode::TransitionBack ||
         output.transition.mode == FlightMode::Abort)
            ? clamp(std::max(
                  output.transition.fixed_wing_authority,
                  output.surface_authority), 0.0, 1.0)
            : 0.0);

    if (output.transition.mode == FlightMode::Disarmed) {
        output.actuators = {};
        return output;
    }

    const double hover_weight = clamp(output.rotor_hover_authority, 0.0, 1.0);
    const double fixed_thrust_weight = 1.0 - hover_weight;
    const double surface_weight = clamp(output.surface_authority, 0.0, 1.0);
    const double cosine = std::max(
        1.0/parameters_.abort_max_cosine_compensation,
        std::abs(std::cos(base_tilt)));
    const double hover_compensation = 1.0/cosine;

    output.actuators.left_thrust_n = clamp(
        hover_weight*output.hover.actuators.left_thrust_n*hover_compensation +
            fixed_thrust_weight*output.fixed_wing.thrust_per_motor_n,
        0.0,
        vehicle_.body.max_thrust_per_motor_n);
    output.actuators.right_thrust_n = clamp(
        hover_weight*output.hover.actuators.right_thrust_n*hover_compensation +
            fixed_thrust_weight*output.fixed_wing.thrust_per_motor_n,
        0.0,
        vehicle_.body.max_thrust_per_motor_n);
    output.actuators.left_tilt_rad = clamp(
        base_tilt + hover_weight*output.hover.actuators.left_tilt_rad,
        vehicle_.min_physical_tilt_rad,
        vehicle_.max_physical_tilt_rad);
    output.actuators.right_tilt_rad = clamp(
        base_tilt + hover_weight*output.hover.actuators.right_tilt_rad,
        vehicle_.min_physical_tilt_rad,
        vehicle_.max_physical_tilt_rad);
    output.actuators.surfaces.aileron_rad =
        surface_weight*output.fixed_wing.surfaces.aileron_rad;

    double elevator_feedforward_rad = 0.0;
    if (output.transition.mode == FlightMode::TransitionForward ||
        output.transition.mode == FlightMode::FixedWing ||
        output.transition.mode == FlightMode::TransitionBack ||
        output.transition.mode == FlightMode::Abort) {
        const double scheduled_forward_force_n = std::max(
            0.0,
            (output.actuators.left_thrust_n + output.actuators.right_thrust_n)*
                std::sin(base_tilt));
        const double rotor_pitch_moment_n_m =
            vehicle_.body.rotor_height_above_cg_m*scheduled_forward_force_n;
        const double free_stream_pressure_pa =
            0.5*vehicle_.aero.air_density_kg_m3*
            airspeed.true_airspeed_m_s*airspeed.true_airspeed_m_s;
        const double elevator_pressure_pa = free_stream_pressure_pa +
            vehicle_.aero.elevator_propwash_pa_per_forward_thrust_n*
                scheduled_forward_force_n;
        const double elevator_effectiveness =
            elevator_pressure_pa*vehicle_.aero.wing_area_m2*
            vehicle_.aero.mean_chord_m*vehicle_.aero.pitch_elevator_per_rad;
        if (elevator_effectiveness > 1e-6) {
            elevator_feedforward_rad = clamp(
                -rotor_pitch_moment_n_m/elevator_effectiveness,
                -vehicle_.max_elevator_rad,
                vehicle_.max_elevator_rad);
        }
    }
    output.actuators.surfaces.elevator_rad = clamp(
        surface_weight*output.fixed_wing.surfaces.elevator_rad +
            elevator_feedforward_rad,
        -vehicle_.max_elevator_rad,
        vehicle_.max_elevator_rad);
    output.actuators.surfaces.rudder_rad =
        surface_weight*output.fixed_wing.surfaces.rudder_rad;
    return output;
}

}  // namespace ayex
