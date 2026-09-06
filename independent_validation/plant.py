"""Independent Python 6-DoF tilt-rotor plant.

This intentionally does not call AYEX's C++ physics classes. FlightOS sees only
virtual sensor samples through the C ABI. The plant uses a separate parameter
set, lookup-table aerodynamics, actuator dynamics and quaternion integrator.
It is a cross-checking model, not a certification model or JSBSim replacement.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
import numpy as np

G = 9.80665
DEG = math.pi / 180.0


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def q_normalize(q):
    n = float(np.linalg.norm(q))
    return q / n if n > 1e-12 else np.array([1.0, 0.0, 0.0, 0.0])


def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw*bw - ax*bx - ay*by - az*bz,
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
    ])


def q_to_matrix(q):
    w, x, y, z = q_normalize(q)
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def q_integrate(q, omega, dt):
    # Midpoint-compatible exponential update; separate from the C++ integrator.
    angle = float(np.linalg.norm(omega))*dt
    if angle < 1e-12:
        dq = np.array([1.0, 0.5*omega[0]*dt, 0.5*omega[1]*dt, 0.5*omega[2]*dt])
    else:
        axis = omega / float(np.linalg.norm(omega))
        half = 0.5*angle
        dq = np.concatenate(([math.cos(half)], axis*math.sin(half)))
    return q_normalize(q_mul(q, dq))


def q_to_euler(q):
    w, x, y, z = q_normalize(q)
    roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    sinp = clamp(2*(w*y - z*x), -1.0, 1.0)
    pitch = math.asin(sinp)
    yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return np.array([roll, pitch, yaw])


@dataclass(frozen=True)
class PlantParameters:
    mass_kg: float = 1.20
    inertia_x: float = 0.050
    inertia_y: float = 0.064
    inertia_z: float = 0.096
    rotor_arm_m: float = 0.40
    rotor_height_m: float = 0.080
    max_thrust_n: float = 14.0
    motor_tau_s: float = 0.052
    tilt_tau_s: float = 0.085
    tilt_rate_rad_s: float = 360.0*DEG
    surface_tau_s: float = 0.070
    surface_rate_rad_s: float = 430.0*DEG
    wing_area_m2: float = 0.255
    wing_span_m: float = 0.92
    chord_m: float = 0.28
    wing_incidence_rad: float = 2.5*DEG
    rho_kg_m3: float = 1.225
    cd0: float = 0.052
    induced_drag: float = 0.082
    side_beta: float = 0.62
    roll_beta: float = -0.10
    roll_p: float = -0.52
    roll_aileron: float = 0.66
    pitch_zero: float = -0.030
    pitch_alpha: float = 0.66
    pitch_q: float = -4.6
    pitch_elevator: float = 0.84
    yaw_beta: float = 0.12
    yaw_r: float = -0.34
    yaw_rudder: float = 0.38
    linear_drag: tuple = (0.16, 0.22, 0.28)
    angular_damping: tuple = (0.020, 0.028, 0.036)

    def randomized(self, rng: np.random.Generator):
        def scale(value, spread):
            return float(value*rng.uniform(1.0-spread, 1.0+spread))
        return replace(
            self,
            mass_kg=scale(self.mass_kg, 0.06),
            inertia_x=scale(self.inertia_x, 0.10),
            inertia_y=scale(self.inertia_y, 0.10),
            inertia_z=scale(self.inertia_z, 0.10),
            rotor_arm_m=scale(self.rotor_arm_m, 0.025),
            rotor_height_m=scale(self.rotor_height_m, 0.08),
            motor_tau_s=scale(self.motor_tau_s, 0.18),
            tilt_tau_s=scale(self.tilt_tau_s, 0.18),
            wing_area_m2=scale(self.wing_area_m2, 0.07),
            pitch_alpha=scale(self.pitch_alpha, 0.12),
            pitch_elevator=scale(self.pitch_elevator, 0.12),
            roll_aileron=scale(self.roll_aileron, 0.12),
        )


class IndependentTiltrotorPlant:
    def __init__(self, parameters=None, seed=42, altitude_m=12.0):
        self.p = parameters or PlantParameters()
        self.rng = np.random.default_rng(seed)
        self.position = np.array([0.0, 0.0, float(altitude_m)])
        self.velocity = np.zeros(3)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.omega = np.zeros(3)
        self.act = np.zeros(7)  # L/R thrust, L/R tilt, aileron/elevator/rudder
        self.last_specific_force = np.array([0.0, 0.0, G])
        self.last_airspeed = 0.0
        self.last_axial_airspeed = 0.0
        self.last_alpha = 0.0
        self.last_beta = 0.0
        self.last_qbar = 0.0
        self.last_force_body = np.zeros(3)
        self.left_efficiency = 1.0
        self.right_efficiency = 1.0
        self.wind_world = np.zeros(3)
        self.external_torque = np.zeros(3)
        self.gyro_bias = np.array([0.10, -0.08, 0.07])*DEG
        self.accel_bias = np.array([0.012, -0.010, 0.015])

    @property
    def inertia(self):
        return np.array([self.p.inertia_x, self.p.inertia_y, self.p.inertia_z])

    def _first_order_rate(self, current, target, tau, rate, dt):
        filtered = target if tau <= 1e-9 else current + (1-math.exp(-dt/tau))*(target-current)
        return current + clamp(filtered-current, -rate*dt, rate*dt)

    def _cl_lookup(self, alpha):
        points = np.array([
            [-0.45, -0.30], [-0.30, -0.75], [-0.20, -0.62],
            [0.00, 0.10], [0.12, 0.78], [0.22, 1.16],
            [0.32, 0.92], [0.45, 0.35],
        ])
        return float(np.interp(alpha, points[:, 0], points[:, 1]))

    def _actuator_step(self, command, dt):
        p = self.p
        self.act[0] = self._first_order_rate(
            self.act[0], clamp(command[0], 0.0, p.max_thrust_n), p.motor_tau_s, 1e9, dt)
        self.act[1] = self._first_order_rate(
            self.act[1], clamp(command[1], 0.0, p.max_thrust_n), p.motor_tau_s, 1e9, dt)
        self.act[2] = self._first_order_rate(
            self.act[2], clamp(command[2], -28*DEG, 95*DEG), p.tilt_tau_s, p.tilt_rate_rad_s, dt)
        self.act[3] = self._first_order_rate(
            self.act[3], clamp(command[3], -28*DEG, 95*DEG), p.tilt_tau_s, p.tilt_rate_rad_s, dt)
        for idx, limit in ((4, 24*DEG), (5, 22*DEG), (6, 24*DEG)):
            self.act[idx] = self._first_order_rate(
                self.act[idx], clamp(command[idx], -limit, limit),
                p.surface_tau_s, p.surface_rate_rad_s, dt)

        # A real actuator has finite encoder resolution and static friction;
        # values many orders below that resolution are exactly zero. Flushing
        # them also prevents long validation batches from spending most of
        # their time in slow denormal floating-point arithmetic after surfaces
        # have been released for several seconds.
        self.act[np.abs(self.act) < 1e-12] = 0.0

    def _forces_and_moments(self):
        p = self.p
        R = q_to_matrix(self.q)
        rel_body = R.T @ (self.velocity - self.wind_world)
        speed = float(np.linalg.norm(rel_body))
        self.last_airspeed = speed
        # A nose-mounted pitot tube measures the axial component used to build
        # wing lift, not the magnitude of a crosswind vector. Feeding total
        # relative speed to the transition manager can falsely signal that the
        # wing is carrying the aircraft during strong sideslip.
        self.last_axial_airspeed = max(0.0, float(rel_body[0]))
        force = np.zeros(3)
        moment = np.zeros(3)

        rotor_positions = (
            np.array([0.0, p.rotor_arm_m, p.rotor_height_m]),
            np.array([0.0, -p.rotor_arm_m, p.rotor_height_m]),
        )
        for thrust, tilt, efficiency, r in (
            (self.act[0], self.act[2], self.left_efficiency, rotor_positions[0]),
            (self.act[1], self.act[3], self.right_efficiency, rotor_positions[1]),
        ):
            f = efficiency*thrust*np.array([math.sin(tilt), 0.0, math.cos(tilt)])
            force += f
            moment += np.cross(r, f)

        self.last_alpha = 0.0
        self.last_beta = 0.0
        self.last_qbar = 0.0
        if speed > 0.35 and rel_body[0] > 0.08:
            alpha = math.atan2(-rel_body[2], rel_body[0]) + p.wing_incidence_rad
            beta = math.asin(clamp(rel_body[1]/speed, -1.0, 1.0))
            qbar = 0.5*p.rho_kg_m3*speed*speed
            cl = self._cl_lookup(alpha)
            cd = p.cd0 + p.induced_drag*cl*cl
            lift = qbar*p.wing_area_m2*cl
            drag = qbar*p.wing_area_m2*cd
            drag_dir = -rel_body/speed
            lift_dir = np.array([-rel_body[2], 0.0, rel_body[0]])
            ln = float(np.linalg.norm(lift_dir))
            if ln > 1e-9:
                lift_dir /= ln
            force += lift*lift_dir + drag*drag_dir
            force[1] += -qbar*p.wing_area_m2*p.side_beta*beta

            safe_speed = max(2.0, speed)
            phat = self.omega[0]*p.wing_span_m/(2*safe_speed)
            qhat = self.omega[1]*p.chord_m/(2*safe_speed)
            rhat = self.omega[2]*p.wing_span_m/(2*safe_speed)
            cl_roll = p.roll_beta*beta + p.roll_p*phat + p.roll_aileron*self.act[4]
            cm_pitch = (
                p.pitch_zero + p.pitch_alpha*alpha + p.pitch_q*qhat +
                p.pitch_elevator*self.act[5]
            )
            cn_yaw = p.yaw_beta*beta + p.yaw_r*rhat + p.yaw_rudder*self.act[6]
            moment += np.array([
                qbar*p.wing_area_m2*p.wing_span_m*cl_roll,
                qbar*p.wing_area_m2*p.chord_m*cm_pitch,
                qbar*p.wing_area_m2*p.wing_span_m*cn_yaw,
            ])
            self.last_alpha, self.last_beta, self.last_qbar = alpha, beta, qbar

        drag_coeff = np.array(p.linear_drag)
        force += -drag_coeff*rel_body*np.maximum(1.0, np.abs(rel_body)*0.15)
        moment += -np.array(p.angular_damping)*self.omega
        moment += self.external_torque
        self.last_force_body = force.copy()
        return force, moment

    def step(self, command, dt):
        self._actuator_step(np.asarray(command, dtype=float), dt)
        force_body, moment_body = self._forces_and_moments()
        I = self.inertia
        omega_dot = (moment_body - np.cross(self.omega, I*self.omega))/I
        # Semi-implicit angular integration and exponential quaternion update.
        self.omega += omega_dot*dt
        self.q = q_integrate(self.q, self.omega, dt)

        R = q_to_matrix(self.q)
        non_gravity_force_world = R @ force_body
        accel_world = non_gravity_force_world/self.p.mass_kg + np.array([0.0, 0.0, -G])
        self.velocity += accel_world*dt
        self.position += self.velocity*dt
        if self.position[2] < 0.0:
            self.position[2] = 0.0
            self.velocity[2] = max(0.0, self.velocity[2])
        self.last_specific_force = R.T @ (accel_world - np.array([0.0, 0.0, -G]))

    def sensor_sample(self, dt, airspeed_valid=True, navigation_valid=True):
        gyro = self.omega + self.gyro_bias + self.rng.normal(0.0, 0.055*DEG, 3)
        accel = self.last_specific_force + self.accel_bias + self.rng.normal(0.0, 0.035, 3)
        altitude = self.position[2] + self.rng.normal(0.0, 0.010)
        vz = self.velocity[2] + self.rng.normal(0.0, 0.018)
        airspeed = max(0.0, self.last_axial_airspeed + 0.025 + self.rng.normal(0.0, 0.050))
        nav = self.velocity + np.array([0.010, -0.009, 0.004]) + self.rng.normal(
            0.0, [0.040, 0.040, 0.020]
        )
        return {
            "dt_s": dt,
            "gyro_rad_s": gyro,
            "specific_force_m_s2": accel,
            "altitude_m": altitude,
            "vertical_velocity_m_s": vz,
            "airspeed_m_s": airspeed,
            "airspeed_valid": airspeed_valid,
            "airspeed_age_s": 0.0,
            "navigation_velocity_m_s": nav,
            "navigation_valid": navigation_valid,
            "navigation_age_s": 0.0,
        }
