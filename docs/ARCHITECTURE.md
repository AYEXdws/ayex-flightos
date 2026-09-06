# AYEX VTOL FlightOS v0.5.3 — Mimari

## 1. Koordinat sistemi

Çekirdekte sağ elli **FLU** kullanılır:

- `+X`: ileri
- `+Y`: sol
- `+Z`: yukarı

Dünya eksenleri arm anındaki gövde heading’iyle ilişkilendirilir. Sensör adapteri gerçek IMU montaj eksenini FLU’ya dönüştürür.

## 2. Bicopter geometrisi ve allocator

```text
                    +Y / SOL
                       ↑
      sol rotor ●──────┼──────● sağ rotor
               y=+a    │      y=-a
                       │
                      CG ─────→ +X / İLERİ
                       ↑ +Z
```

Rotor kuvveti:

```text
Fx = T sin(tilt)
Fz = T cos(tilt)
```

Allocator:

```text
FzL + FzR       = collective
 a(FzL - FzR)   = roll torque
 h(FxL + FxR)   = pitch torque
 a(FxR - FxL)   = yaw torque
```

Sanal kuvvet/moment isteği thrust ve iki bağımsız nacelle açısına dönüştürülür; fiziksel limitlerden geçirilir.

## 3. Donanımdan ve fizik motorundan ayrım

```text
Custom C++ plant ─┐
Python 6-DoF plant├─ virtual sensors ─► C ABI ─► FlightOS
JSBSim adapter  ──┤                              │
STM32 HIL host  ──┘                              ▼
                                  motor/nacelle/surface commands
```

C ABI:

- version sorgusu
- input/output struct-size doğrulaması
- nonfinite input reddi
- arm/transition/back/abort komutları
- IMU, altitude, airspeed ve navigation girdileri
- motor/nacelle/surface ve authority telemetrisi

Aynı kontrol kodu hem iç simülatörde hem bağımsız plantte çalışır.

## 4. Estimator

### 4.1 Quaternion propagation

Gyro bias çıkarılır; body rate quaternion üzerinde entegre edilir.

### 4.2 Accelerometer correction gate

İvmeölçer özgül kuvvet ölçer. Transition’daki ileri ivme yerçekimi eğimi değildir. Bu yüzden C ABI ve custom model aynı politika kullanır:

- yalnız düşük airspeed,
- düşük horizontal ground speed,
- hover/disarmed düşük dinamik durum

varsa gravity correction uygulanır. Diğer modlarda gyro propagation baskındır.

### 4.3 Heading referansı

Arm sırasında hover heading yakalanır. Navigation velocity dünya ekseninden bu heading’e göre forward/left bileşenlerine çevrilir. Hover quaternion setpoint’i de **aynı heading referansını** kullanır; yaw sapmasında iki çerçevenin ayrışması engellenir.

## 5. Transition ve safety manager

```text
DISARMED → HOVER → TRANSITION_FWD → FIXED_WING
              ▲                         │
              └── TRANSITION_BACK ◄─────┘

Her aktif mod ── fault/manual ──► ABORT
```

Kontroller:

- airspeed invalid/stale
- transition timeout
- roll/pitch limit
- gerçek irtifa kaybı
- manuel abort

Abort reason latch edilir.

## 6. Rotor/surface authority

Normal conversion:

```text
lambda = smoothstep((V - Vstart)/(Vend - Vstart))
rotor authority   = 1 - lambda
surface authority = lambda
```

### Yüksek hızlı abort

Abort, yüzeyleri bir anda sıfırlamaz. Airspeed ve base nacelle tilt üzerinden:

- aerodynamic surface authority korunur,
- rotor vertical authority eşzamanlı yükselir,
- iki otorite recovery boyunca bindirilir,
- araç yavaşladıkça nacelle schedule hover’a döner.

Böylece 90° fixed-wing durumundan 0° hover’a geçişte kontrol boşluğu oluşmaz.

## 7. Hover controller ve integrator lifecycle

```text
attitude quaternion error
→ body-rate target
→ roll/pitch/yaw rate PID
→ torque + altitude collective
→ allocator
```

Navigation velocity:

```text
world velocity
→ captured-heading forward/left
→ P + bounded I wind trim
→ roll/pitch braking setpoint
```

### Authority gate

Pasif bir controller’ın integral biriktirmesi yasaktır:

- rate/altitude integral scale, rotor hover authority ile ölçeklenir,
- fixed-wing airspeed integral scale, fixed/surface authority ile ölçeklenir,
- transition-back girişinde hover ve deceleration integralleri temizlenir,
- saf hover’a dönüşte conversion saturation kalıntısı temizlenir,
- latched abort içinde high-speed→pure-hover hand-off’ta tek seferlik reset yapılır.

Bu politika, inactive-loop windup ve mode-transfer salınımını önler.

## 8. Fixed-wing controller

- roll: level target + rate damping
- pitch: altitude error + vertical velocity
- yaw: yaw-rate damping
- thrust: airspeed PI
- surfaces: aileron/elevator/rudder dynamics
- rotor forward-force pitch momenti için elevator feed-forward

Back-transition ve abort’ta target airspeed cruise’dan düşük deceleration hedefe çekilir.

## 9. Aerodinamik model katmanları

### Custom C++ model

- analytic lift/drag/stall
- aerodynamic moments
- propwash-assisted elevator
- body drag

### Bağımsız Python model

- ayrı kütle/inertia/geometry
- lookup-table `CL(alpha)`
- ayrı drag/moment katsayıları
- ayrı quaternion integrator
- ayrı actuator response
- ayrı sensor/noise üretimi

Bağımsız plant, C++ fizik sınıfını çağırmaz; yalnız shared-library FlightOS’u kullanır.

### JSBSim modeli

- araç kütlesi, ataletleri, kanat ve aerodinamik katsayıları JSBSim XML/FDM katmanında tanımlanır,
- C++ adapter sanal IMU/barometre/airspeed/navigation üretir,
- FlightOS motor, nacelle ve uçuş yüzeyi komutlarını C ABI üzerinden geri verir,
- deterministik görevler ve ayrı süreçlerde randomize Monte Carlo koşuları çalıştırılır.

JSBSim katmanı, custom C++ ve independent Python plantlerinin yörüngesini kopyalamaz; görev sonucu ve kritik zarf metrikleri üzerinden bağımsız hakemdir.

## 10. Sayısal hijyen

- struct-size ve finite input guard
- quaternion normalization
- divergence guard
- actuator limits/rate limits
- çok küçük bağımsız-plant actuator state’lerini sıfıra flush
- Release warnings
- ASan/UBSan

## 11. Değişmeyen çekirdek / değişen adapter

Değişmeyen:

```text
Quaternion math
AttitudeEstimator
FlightController
ControlAllocator
TransitionManager
FixedWingController
HybridFlightController
Safety/abort logic
```

Değişen:

```text
Virtual sensors ↔ real drivers
Physics plant   ↔ DShot/PWM/servo HAL
Host loop       ↔ STM32 scheduler
```
