# AYEX VTOL FlightOS — Yol Haritası

## v0.1 — Hover çekirdeği — tamamlandı

- [x] quaternion/vector matematiği
- [x] sanal IMU ve irtifa sensörü
- [x] attitude estimator
- [x] rate/attitude/altitude control
- [x] bicopter allocator
- [x] 6-DoF hover simülasyonu
- [x] gust, motor mismatch ve randomized regresyon

## v0.2 — Transition ve güvenlik çekirdeği — tamamlandı

- [x] uçuş modları ve event telemetrisi
- [x] airspeed invalid/stale kontrolü
- [x] forward/back timeout
- [x] tilt scheduler
- [x] rotor/surface authority blend
- [x] altitude-loss ve attitude abortları
- [x] deterministic state-machine testleri

## v0.3 — Kanat ve sabit-kanat kontrolü — tamamlandı

- [x] wing lift/drag/stall
- [x] angle of attack ve sideslip
- [x] aileron/elevator/rudder
- [x] fixed-wing roll/pitch/yaw-rate controller
- [x] airspeed PI ve altitude-to-pitch
- [x] propwash elevator feed-forward

## v0.4 — Tam transition custom SIL — tamamlandı

- [x] hover → fixed-wing → hover tam çevrim
- [x] crosswind transition
- [x] motor degradation
- [x] angular impulse
- [x] airspeed-loss abort
- [x] pre-arm gyro calibration
- [x] navigation velocity hold
- [x] geniş randomize regresyon seti

## v0.5.2 — C ABI ve bağımsız 6-DoF — tamamlandı

- [x] exact C++ FlightOS için versioned C ABI
- [x] Python `ctypes` bridge ve layout testi
- [x] C++ fizik sınıflarını kullanmayan ayrı Python 6-DoF plant
- [x] estimator dynamic-acceleration kapısı
- [x] captured-heading frame consistency
- [x] PID integrator authority gating
- [x] yüksek hızlı abort surface/rotor overlap recovery
- [x] Custom 1.000/1.000 randomize koşu
- [x] Independent Python 25/25 randomize koşu

## v0.5.3 — Final JSBSim çapraz doğrulaması — tamamlandı

- [x] aynı C++ FlightOS shared library’sini JSBSim adaptörüne bağlama
- [x] nominal tam çevrim
- [x] crosswind tam çevrim
- [x] motor degradation + wind + impulse combined
- [x] airspeed invalid abort
- [x] high-speed manual abort
- [x] kinematik son-kararlılık ölçütleri
- [x] subprocess timeout ve ayrı kanıt dosyaları
- [x] custom/Python/JSBSim model-fark bütçesi
- [x] JSBSim 500/500 randomize batch
- [x] Release 6/6 ve ASan/UBSan 4/4
- [x] üç modelde toplam 1.525/1.525 randomize doğrulama

## v0.6 — Navigation, görev ve Gazebo 3D

- [ ] GPS/optical-flow/ToF adapterleri
- [ ] position controller
- [ ] waypoint ve mission state machine
- [ ] Gazebo görsel model
- [ ] çarpışma ve zemin teması
- [ ] kamera/marker/dock senaryoları

Gazebo temel uçuş dinamiğinin kanıtı değil; çevre etkileşimi ve sensör görselleştirmesidir.

## v0.7 — STM32 portu ve HIL — sıradaki zorunlu kapı

- [ ] HAL interface
- [ ] fixed-rate 500 Hz scheduler
- [ ] monotonic timestamp/ring-buffer
- [ ] SPI/I²C/UART/DMA sürücüleri
- [ ] DShot/PWM/servo output
- [ ] watchdog/brownout/stale-data
- [ ] host ↔ MCU HIL protokolü
- [ ] loop jitter, CPU, stack ve deadline raporu
- [ ] host-SIL ve MCU-HIL sonuç eşliği

## v0.8 — Iron-bird

- [ ] gerçek güç dağıtımı
- [ ] gerçek IMU/airspeed/barometre
- [ ] gerçek ESC/motor/servo
- [ ] fiziksel kill switch
- [ ] pervanesiz direction/sign testleri
- [ ] korumalı thrust stand
- [ ] tilt endurance rig

## v1.0 — Kontrollü prototip uçuşu

- [ ] tethered hover
- [ ] free hover
- [ ] fixed-wing locked test
- [ ] yüksek ve boş alanda kontrollü forward transition
- [ ] kontrollü back transition
- [ ] emergency abort demonstrasyonu
