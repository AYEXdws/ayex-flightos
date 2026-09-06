# AYEX FlightOS — JSBSim Adapter

Bu dizin, versioned C ABI üzerinden **aynı C++ FlightOS çekirdeğini** JSBSim uçuş dinamiği plantine bağlar.

## İçerik

- `jsbsim_closed_loop.cpp`: deterministic/parameter-randomized closed-loop runner
- `run_monte_carlo.py`: timeout ve ayrı JSON kanıt dosyalarıyla batch runner
- `models/AYEX_Tiltrotor/`: JSBSim araç tanımı
- `scripts/build_runner.sh`: FlightOS shared library + JSBSim static library bağlantısı

## Derleme

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
export JSBSIM_ROOT=/path/to/jsbsim/prefix
AYEX_BUILD_DIR="$PWD/build" ./jsbsim_validation/scripts/build_runner.sh
```

`JSBSIM_ROOT`, `include/JSBSim` ve `lib/libJSBSim.a` içermelidir.

## Kanıt sınırı

Bu adaptör SIL içindir. JSBSim’de başarı, gerçek aktüatör, sensör, yapı veya uçuş güvenliğini doğrulamaz.
