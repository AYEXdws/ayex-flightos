# Validation record

Date: 2026-08-27  
Host: Apple Silicon (`arm64`), macOS 26.6.2  
FlightGear app: 2024.1.7
Gazebo Harmonic: 8.15.0 (`gz-sim8`), GUI 8.4.0

## Passed locally

```text
Bridge unit tests                         5/5 PASS
FGNetFDM version                          24 PASS
FGNetFDM packet size                    408 B PASS
Mission modes                             5/5 PASS
FlightOS tilt convention                  PASS
FlightGear XML parse                      PASS
JSBSim output XML parse                   PASS
Gazebo SDF/XML parse                      PASS
Named animated AC3D objects             11/11 PASS
Python syntax compilation                 PASS
Gazebo server startup / 100 iterations    PASS
Gazebo actuator subscribers               8/8 PASS
```

## Runtime status

- FlightGear 2024.1.7 was installed from the Homebrew cask.
- The matching 2024.1.7 data package was downloaded and loaded successfully.
- The custom `AYEX-Tilt` aircraft loaded from this package; FlightGear reported `Aircraft/AYEX-Tilt/Models/AYEX-Tilt.xml` as the active model.
- The external-FDM UDP port (`5500`) and property TCP port (`5501`) both opened.
- The complete 48-second smoke mission ran and sent `2,881` live telemetry frames. The observed phase log was `TAKEOFF → TRANSITION_FORWARD → FIXED_WING/CRUISE → TRANSITION_BACK → HOVER/LAND`.
- A live visual check confirmed the corrected AC3D/FlightGear axis mapping, forward nacelle rotation, paired propeller geometry, and separate control surfaces.
- The original v0.5.3 package was downloaded from its ChatGPT file card and every entry passed `RELEASE_MANIFEST_SHA256.txt`.
- The untouched FlightOS source built natively on Apple Silicon and its release suite passed `6/6`.
- Official JSBSim commit `9a0b0282` built natively as `1.3.2.dev1`, matching the original validation environment.
- The original `jsbsim_closed_loop` adapter linked against the exact FlightOS C ABI and accepted the nominal seed-42 mission: fixed-wing entry `7.296 s`, hover return `22.326 s`, minimum altitude `10.655 m`, no abort, no numerical failure.
- FlightGear received `4,233` frames from that real telemetry. Observed modes: `HOVER → TRANSITION_FORWARD → FIXED_WING → TRANSITION_BACK → HOVER`.
- The real v0.5.3 replay was visually rechecked over the bundled Keflavik scenery with a three-quarter chase camera. The aircraft stayed in the correct horizontal body frame; both nacelles were observed vertical in hover and forward in fixed-wing flight. Evidence: `docs/flightgear-polished-v053.jpeg` and `docs/v053-nominal-summary.json`.
- A second integration-only mission started at `1.000 m`, physically climbed to the `12 m` target, entered fixed-wing at `18.284 s`, returned to hover at `36.276 s`, and settled at `11.997 m`. It remained finite, did not abort, reached `13.568 m/s`, and passed the visual-flight acceptance gate. Evidence: `docs/v053-physical-mission-summary.json`, `docs/v053-physical-mission-telemetry.csv.gz`, and `docs/flightgear-verified-physics-fixed-wing.png`.
- The default `run_visual_demo.sh` now plays that verified physical telemetry with a close external view. The previous hand-authored animation remains available only as `run_animation_smoke.sh`.
- Gazebo Harmonic was installed natively from the OSRF Homebrew tap and ran on Apple Silicon as `gz-sim8 8.15.0`.
- The SDF world completed a bounded 100-iteration server run. The Physics, UserCommands, SceneBroadcaster, eight joint controllers, and JointStatePublisher loaded without missing-plugin errors.
- Gazebo Transport was bound to `127.0.0.1` to avoid the inactive macOS `bridge0` interface. Both asynchronous and blocking pose services became discoverable; the blocking service returned in approximately 3 ms.
- All eight consumers subscribed to `/model/ayex_tilt/actuators`: two nacelle positions, two propeller velocities, two ailerons, elevator, and rudder.
- The complete visual smoke mission sent `414` presentation frames with zero command failures and logged all five phases: `TAKEOFF → TRANSITION_FORWARD → FIXED_WING/CRUISE → TRANSITION_BACK → HOVER/LAND`.
- The packaged original v0.5.3 telemetry sent `398` Gazebo presentation frames at 10 Hz with zero command failures. Observed states were `HOVER → TRANSITION_FORWARD → FIXED_WING → TRANSITION_BACK → HOVER`.
- Runtime joint-state evidence reached `1.570796 rad` on both nacelles, `400 rad/s` and `-400 rad/s` on the propellers, and the commanded aileron, elevator, and rudder positions.
- The separately launched macOS GUI connected to the world and its own screenshot service captured `docs/gazebo-v053.png`. The frame shows the model airborne with both nacelles in the forward-flight position.

## What the visual smoke source proves

The smoke source exercises packet transport, geographic pose updates, mission-mode transitions, nacelle angles, paired propeller geometry, and primary control-surface properties.

The standalone smoke mission does not prove JSBSim dynamics or FlightOS control performance. The separate original-v0.5.3 run above supplies the corresponding SIL acceptance evidence; neither result proves real-aircraft safety.

The verified physical mission intentionally ends in hover. With the unmodified v0.5.3 C ABI, changing target altitude rebuilds and resets the controller, while the `LAND` request does not command descent. The original JSBSim model also has only one central ground-contact point. A controlled touchdown is therefore outside this integration-only change and is not claimed.
