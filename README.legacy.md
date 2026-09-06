> Tarihsel çalışma rehberi. Güncel depo kapsamı ve kanıt sınırı için [README.md](README.md) dosyasını okuyun. Eski çıktı yolları veya test sayıları bu kaynak aktarımının yeniden doğrulanmış sonucu değildir.

# AYEX VTOL FlightOS v0.5.3

İki motorlu, iki bağımsız tilt mekanizmalı mini VTOL için **donanımdan bağımsız C++17 uçuş kontrol çekirdeği, versioned C ABI ve üç ayrı Software-in-the-Loop fizik uygulamasıyla doğrulama ortamı**.

Hazır bir autopilot kullanılmaz. Quaternion matematiği, tutum kestirimi, hover ve sabit-kanat kontrolü, bicopter kuvvet-moment dağıtımı, airspeed tabanlı transition yöneticisi, rotor–uçuş yüzeyi otorite karışımı, arıza yönetimi ve test altyapısı projeye aittir.

> **Kanıt sınırı:** v0.5.3, tanımlanan SIL alanındaki yazılım kapılarını geçmiştir. STM32 HIL, gerçek sensör/aktüatör, iron-bird ve gerçek uçuş tamamlanmadığı için gerçek hava aracının uçuşa elverişli olduğu iddia edilmez.

## Doğrulanan mimari

```text
                    Aynı AYEX FlightOS C++ çekirdeği
                                  │
                ┌─────────────────┼─────────────────┐
                ▼                 ▼                 ▼
       Custom C++ 6-DoF   Independent Python 6-DoF   JSBSim
                │                 │                 │
                └──── sanal sensör / aktüatör ─────┘
```

- 500 Hz donanımdan bağımsız FlightCore
- Quaternion estimator ve dinamik ivme düzeltme kapısı
- Açı → body-rate → PID → bicopter allocator
- `DISARMED`, `HOVER`, `TRANSITION_FWD`, `FIXED_WING`, `TRANSITION_BACK`, `LAND`, `ABORT`
- Kanat lift/drag/stall ile aileron/elevator/rudder modeli
- Airspeed PI ve fixed-wing roll/pitch/yaw-rate kontrolü
- Hover velocity hold ve rüzgâr trim integrali
- Yüksek hızlı abort sırasında yüzey–rotor otorite devri
- Versioned C ABI ile aynı FlightOS çekirdeğinin harici plantlere bağlanması
- Deterministik ve randomize regresyonlar
- AddressSanitizer + UndefinedBehaviorSanitizer

## v0.5.3 doğrulama özeti

| Katman | Sonuç |
|---|---:|
| Release CTest | **6/6** |
| ASan + UBSan CTest | **4/4** |
| Custom C++ deterministik | **5/5** |
| Custom C++ randomize | **1.000/1.000** |
| Independent Python deterministik | **5/5** |
| Independent Python randomize | **25/25** |
| JSBSim deterministik | **5/5** |
| JSBSim randomize | **500/500** |
| **Toplam deterministik** | **15/15** |
| **Toplam randomize** | **1.525/1.525** |

JSBSim randomize grupları: nominal, crosswind, combined, airspeed loss ve high-speed manual abort; her grupta 100 koşu.

Ayrıntılar:

- `docs/RESULTS_V0_5_3.md`
- `out/v0.5.3/final/VALIDATION_SUMMARY.json`
- `out/v0.5.3/final/MODEL_DIFFERENCE_BUDGET.md`

## v0.5.3’te giderilen son sorunlar

1. Monte Carlo runner artık her uçuşun dosyaya yazılan JSON sonucunu doğru okur; stdout/stderr taşması ve kilitlenen alt süreçler timeout ile yönetilir.
2. Son kararlılık, yaw’dan etkilenebilen ham Euler farkıyla değil yer hızı, gövde açısal hızı, dikey hız, irtifa ve nacelle konumuyla ölçülür.
3. Ağır/rüzgârlı geri geçişte tam hover frenlemesine devri geciktiren eşik düzeltildi.
4. Yüksek hızlı abort için hover frenleme otoritesi, fiziksel 25° allocator sınırının altında kalacak biçimde 20°’ye çıkarıldı.
5. Python/C++ ABI testi artık sabit `build/` yolu yerine CMake’in ürettiği gerçek shared-library yolunu kullanır; kaynak ağaç dışı clean build doğrulandı.

## Derleme ve test

macOS:

```bash
xcode-select --install
brew install cmake ninja python

cd AYEX_VTOL_FlightOS_v0.5.3
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Linux/macOS varsayılan generator:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Custom C++ modelde tek uçuş

```bash
./build/ayex_hybrid_sim \
  --scenario combined \
  --duration 45 \
  --dt 0.002 \
  --seed 42 \
  --csv out/combined.csv \
  --summary-json out/combined.json
```

Custom senaryolar:

```text
nominal
crosswind
motor_degradation
airspeed_failure
combined
```

## Bağımsız Python 6-DoF model

Linux shared library örneği:

```bash
python3 independent_validation/run_closed_loop.py \
  --library build/libayex_flight_bridge.so \
  --scenario high_speed_abort \
  --seed 42 \
  --duration 65 \
  --csv out/high_speed_abort.csv \
  --json out/high_speed_abort.json
```

macOS’ta kütüphane adı `libayex_flight_bridge.dylib` olur.

## JSBSim kapısını yeniden üretme

Önce JSBSim’i ayrı bir prefix’e derleyip `JSBSIM_ROOT` değişkenini; `include/JSBSim` ve `lib/libJSBSim.a` içeren dizine ayarlayın.

```bash
export JSBSIM_ROOT=/path/to/jsbsim/prefix
export AYEX_BUILD_DIR="$PWD/build"
./jsbsim_validation/scripts/build_runner.sh
```

Deterministik örnek:

```bash
./jsbsim_validation/jsbsim_closed_loop \
  --models jsbsim_validation/models \
  --scenario combined \
  --seed 42 \
  --duration 65 \
  --csv out/jsbsim_combined.csv \
  --json out/jsbsim_combined.json
```

Randomize batch:

```bash
python3 jsbsim_validation/run_monte_carlo.py \
  --runner jsbsim_validation/jsbsim_closed_loop \
  --models jsbsim_validation/models \
  --library-dir build \
  --count-per-scenario 100 \
  --workers 8 \
  --duration 65 \
  --runner-timeout 5 \
  --runs-csv out/jsbsim_runs.csv \
  --summary-json out/jsbsim_summary.json
```

Temiz build + deterministik JSBSim + 500 koşuluk kampanya:

```bash
JSBSIM_ROOT=/path/to/jsbsim/prefix ./scripts/run_validation_v0_5_3.sh
```

## Sonraki zorunlu kapı

```text
Üçlü SIL doğrulama             ✓
STM32 HAL + 500 Hz scheduler   sıradaki
Gerçek kartla HIL              sıradaki
Iron-bird / thrust stand       sonra
Tethered hover                 daha sonra
Gerçek transition             en son
```

## Belgeler

- `docs/ARCHITECTURE.md`
- `docs/VALIDATION_PLAN.md`
- `docs/RESULTS_V0_5_3.md`
- `docs/ROADMAP.md`
- `docs/SAFETY.md`
