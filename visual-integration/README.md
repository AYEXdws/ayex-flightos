> **Kanıt sınırı:** Bu rehberdeki “physical mission” ifadesi JSBSim yazılım fizik modelini anlatır. Paketli CSV gösterimi bir replay işlemidir; gerçek kart veya gerçek uçuş kanıtı değildir. Eski test sayıları tarihsel kayıttır. Kaynak deponun ana rehberi: [AYEX FlightOS](../README.md).

# AYEX VTOL FlightOS v0.5.3 — Visual Integration

This package adds visualization adapters only. It does **not** modify or replace the FlightOS controller, estimator, state machine, allocator, JSBSim aircraft definition, or acceptance thresholds.

## What is included

- FlightGear 2024.1-compatible custom AYEX aircraft
- Faceted graphite/cyan airframe with canopy, swept wings, tail and orange nacelles
- Independently animated left/right nacelles (`0° = vertical`, `90° = forward`)
- Paired propeller geometry carried by the animated nacelles
- Aileron, elevator, and rudder animations
- FlightGear `FGNetFDM v24` UDP bridge at 60 Hz
- FlightGear property/telnet bridge for AYEX-only animation properties
- Exact v0.5.3 JSBSim CSV adapter with unit/sign conversion and position integration
- Direct JSBSim `FLIGHTGEAR` output directive
- Gazebo Harmonic SDF 1.9 model, joint controllers, world, and telemetry bridge
- Apple Silicon setup/run/verification scripts

## Source integrity boundary

The original package was downloaded from the referenced ChatGPT conversation to `~/Downloads/AYEX_VTOL_FlightOS_v0.5.3`. Every file passed its included `RELEASE_MANIFEST_SHA256.txt`. The source was built out-of-tree and the original FlightOS controller, estimator, state machine, allocator, JSBSim aircraft definition, and acceptance thresholds were not edited.

The included `--demo` mission is retained only as an animation smoke test. The default visual runner now replays a separately verified, physically simulated JSBSim mission driven by the exact v0.5.3 FlightOS C ABI.

## Architecture

```text
Existing v0.5.3 FlightOS + JSBSim process (unchanged)
                  │
                  │ exact JSBSim telemetry CSV
                  ▼
       telemetry_to_flightgear.py
          ├── FGNetFDM v24 / UDP 5500 ──► position + attitude
          └── property socket / TCP 5501 ─► nacelles + surfaces + RPM
                                                    │
                                                    ▼
                                               FlightGear
```

If the existing JSBSim adapter exposes its `FGFDMExec`, `jsbsim/flightgear_output.xml` can be loaded directly so JSBSim itself sends pose packets. The property bridge can then be used only for AYEX-specific nacelle and mode properties.

## 1. Install on Apple Silicon Mac

```bash
cd /path/to/ayex-vtol-visual-integration
./scripts/install_macos.sh --download-data --with-jsbsim
```

FlightGear 2024.1 separates the app from its approximately 1.9 GB `fgdata` package. The command above downloads the exact `2024.1.7` data package. If you already extracted it elsewhere, point the runner to it:

```bash
export FG_ROOT_PATH=/absolute/path/to/FlightGear-2024.1.7-data
```

Official download page: <https://www.flightgear.org/download/data/>

To install Gazebo Harmonic too:

```bash
./scripts/install_macos.sh --with-gazebo
```

Gazebo lists macOS and ARM as best-effort platforms. On macOS its server and GUI must be launched as separate processes; the supplied runners handle that automatically. They also force Gazebo Transport to `127.0.0.1`, avoiding inactive bridge interfaces sometimes selected on Macs.

## 2. Run the verified physical mission

En kolay yol: Finder'da `AYEX_UCUSU_BASLAT.command` dosyasına çift tıklayın. FlightGear açılır ve doğrulanmış uçuş otomatik başlar.

Terminal alternatifi:

```bash
export FG_ROOT_PATH=/absolute/path/to/FlightGear-2024.1.7-data
./scripts/run_visual_demo.sh
```

The 56-second sequence is:

```text
PHYSICAL CLIMB (1 m → 12 m)
→ TRANSITION_FORWARD
→ FIXED_WING/CRUISE
→ TRANSITION_BACK
→ STABLE HOVER
```

Use `./scripts/run_visual_demo.sh 2` for 2× replay speed. The runner uses a close three-quarter chase camera so the nacelle and control-surface motion remains visible. Press `v` in FlightGear at any time to cycle to Tower or Fly-By views.

This run is not the old hand-authored animation: it is the recorded output of official JSBSim `1.3.2.dev1` build 1926 with the exact v0.5.3 C++ controller through its public C ABI. Seed 42 passed the integration acceptance gate with finite state, no abort, fixed-wing entry at `18.284 s`, hover return at `36.276 s`, and stable final hover at `11.997 m`.

Verified physical fixed-wing frame (right nacelle horizontal; the left nacelle is hidden by the fuselage from this camera angle):

![Verified v0.5.3 FlightOS and JSBSim fixed-wing flight](docs/flightgear-verified-physics-fixed-wing.png)

The legacy kinematic animation test is still available for model debugging only:

```bash
./scripts/run_animation_smoke.sh
```

On the first macOS launch, FlightGear may still show its launcher. Select **AYEX dual tilt-rotor VTOL**, choose **Keflavik (BIKF)**, and click **Fly**; the script waits for the simulation port and then starts the mission. The bundled 2024.1.7 Iceland scenery provides the runway, taxiways, airport buildings, and terrain without TerraSync. Later runs retain the selection.

Verified standalone transition-frame preview:

![AYEX VTOL in FlightGear during forward transition](docs/flightgear-transition.jpeg)

## 3. Rebuild and run the original v0.5.3 acceptance mission

The source card is now downloaded. The following commands build it out-of-tree, run the original nominal JSBSim acceptance mission, and replay its exact telemetry to FlightGear in real time:

```bash
./scripts/build_v053_macos.sh "$HOME/Downloads/AYEX_VTOL_FlightOS_v0.5.3"
./scripts/run_v053_nominal.sh "$HOME/Downloads/AYEX_VTOL_FlightOS_v0.5.3"
```

The acceptance simulation itself runs faster than wall-clock time. After it returns successfully, `run_live_v053.sh` displays the resulting real FlightOS/JSBSim telemetry at wall-clock speed. Set `VISUAL_SPEED=2` for 2× playback.

Verified real-v0.5.3 forward-transition frame over Keflavik:

![Original v0.5.3 FlightOS and JSBSim telemetry in the polished AYEX FlightGear model](docs/flightgear-polished-v053.jpeg)

### Accepted telemetry columns

The bridge accepts aliases so it can sit outside the controller. Primary names are:

```text
time_s
lat_deg, lon_deg               or north_m, east_m
alt_m, agl_m
roll_deg, pitch_deg, yaw_deg
p_deg_s, q_deg_s, r_deg_s
vn_m_s, ve_m_s, vd_m_s
airspeed_m_s
tilt_left_deg, tilt_right_deg
motor_left, motor_right        normalized 0..1
aileron, elevator, rudder      normalized -1..1
mode
```

The exact v0.5.3 headers (`truth_*`, `body_rate_*`, `velocity_*`, thrust in newtons, and control surfaces in degrees) are recognized and converted without changing the source controller.

See `ALIASES` in `tools/telemetry_to_flightgear.py` for all accepted historical spellings.

## 4. Direct JSBSim socket output

JSBSim can natively generate the same FlightGear binary packets. Load this directive from the existing adapter after the v0.5.3 aircraft model is loaded:

```text
jsbsim/flightgear_output.xml
```

Equivalent JSBSim XML:

```xml
<output name="127.0.0.1"
        type="FLIGHTGEAR"
        port="5500"
        protocol="UDP"
        rate="60"/>
```

FlightGear is started with:

```text
--fdm=null --native-fdm=socket,in,60,,5500,udp
```

This preserves the 500 Hz controller/physics loop; visualization is downsampled independently to 60 Hz.

## 5. Gazebo Harmonic

Run the complete 48-second visual mission:

```bash
./scripts/run_gazebo_demo.sh
```

Run the packaged, accepted v0.5.3 FlightOS/JSBSim telemetry instead:

```bash
./scripts/run_gazebo_v053.sh
```

Both commands start the Gazebo server, wait until the pose service is ready, open the GUI separately, and then stream pose plus one shared eight-actuator message. Use `VISUAL_SPEED=4 ./scripts/run_gazebo_v053.sh` for a 4x replay. The packaged `.csv.gz` is read directly.

The Gazebo model has separate links/joints for:

- left/right nacelles;
- left/right propellers;
- left/right ailerons;
- elevator;
- rudder.

It is intentionally a visualization/robotics model, not a replacement for JSBSim aerodynamics. JSBSim remains the validated flight-physics layer; Gazebo adds ground contact, sensors, environments, and later robotics experiments.

Verified Gazebo fixed-wing frame from the original v0.5.3 replay adapter:

![AYEX VTOL in Gazebo Harmonic with the nacelles in forward-flight position](docs/gazebo-v053.png)

## Verification

```bash
./scripts/verify.sh
```

Checks include:

- `FGNetFDM` packet version and exact 408-byte layout;
- all five visual mission states;
- FlightOS nacelle convention;
- uncompressed and packaged gzip telemetry readers;
- XML/SDF parsing;
- presence of every named animated AC3D object.

Logs and transient telemetry are written under `out/`.

## Safety and evidence boundary

This package is for SIL visualization. A visually successful run does not validate real-flight safety, STM32 timing, real sensors, motor/ESC/servo behavior, airframe structure, battery behavior, or flightworthiness.

### Honest landing limitation

The unmodified v0.5.3 public bridge cannot change target altitude during flight without rebuilding and resetting the controller. Its `LAND` request only puts the nacelles into hover orientation; it does not command a descent. The supplied JSBSim aircraft also has only one centre ground-contact point, which cannot support a stable vehicle on the ground. For those reasons this package does **not** label the final hover as a landing and does not fake ground contact. A real controlled descent and touchdown require a later FlightOS API/controller revision plus a multi-point landing-gear model.
