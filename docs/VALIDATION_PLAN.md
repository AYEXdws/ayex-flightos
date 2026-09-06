# AYEX VTOL FlightOS v0.5.3 — Doğrulama Planı

## 1. Amaç ve kanıt sınırı

Amaç, “bir kez simülasyonda uçtu” göstermek değil; aynı FlightOS çekirdeğinin matematik, durum geçişi, model farkı, sensör arızası ve parametre varyasyonları karşısında tekrarlanabilir kanıt üretmesidir.

SIL sonucu gerçek uçuşa elverişlilik değildir. STM32 HIL, iron-bird ve fiziksel testler tamamlanmadan gerçek uçuş güvenliği iddia edilmez.

## 2. Katman A — Birim, ABI ve sanitizer testleri

Release kabulü:

- vector/quaternion dönüşümleri
- attitude initialization ve gyro bias subtraction
- PID limitleri ve integrator-authority gate
- bicopter allocator kuvvet/moment işaretleri
- hover heading frame consistency
- transition ve abort durum geçişleri
- C ABI struct layout ve ilk closed-loop step
- bağımsız plant sayısal hijyeni

Kabul sonucu:

- Release CTest: **6/6**
- ASan/UBSan CTest: **4/4**

## 3. Katman B — Custom C++ 6-DoF

Deterministik senaryolar:

1. nominal
2. crosswind
3. motor degradation
4. airspeed failure
5. combined

Kabul sonucu: **5/5**.

Randomize edilenler: kütle, atalet, rotor geometrisi, aktüatör gecikmesi, aerodinamik katsayılar, motor verimi, sensör bias/noise ve başlangıç tutumu.

Randomize kabul sonucu: **1.000/1.000**.

## 4. Katman C — Independent Python 6-DoF

Bu plant C++ fizik sınıflarını çağırmaz. Ayrı atalet, aerodinamik, aktüatör ve integrator uygulaması kullanır; FlightOS’a yalnız C ABI üzerinden bağlanır.

Senaryolar:

1. nominal full cycle
2. crosswind full cycle
3. combined stress
4. airspeed loss
5. high-speed manual abort

Kabul sonucu:

- deterministik: **5/5**
- randomize: **25/25**

## 5. Katman D — JSBSim çapraz doğrulaması

FlightOS, JSBSim plantine aynı C ABI sensör/aktüatör sözleşmesiyle bağlanır.

Deterministik kabul:

- finite kalma
- güvenlik zarfında kalma
- normal görevlerde fixed-wing erişimi ve hover’a dönüş
- arıza görevlerinde doğru abort nedeni
- minimum irtifa sınırı
- final yer hızı ve dikey hızın sönmesi
- gövde açısal hızının settle penceresinde sönmesi
- nacelle’lerin hover konumuna dönmesi

Kinematik final-kararlılık kapısı:

- settle penceresi: 2 s
- görev/abort sonrası değerlendirme: en fazla 20 s
- ortalama yer hızı `<1,2 m/s`
- final yer hızı `<1,4 m/s`
- body-rate RMS `<3°/s`
- body-rate maksimum `<8°/s`
- final body rate `<4°/s`
- dikey hız RMS ve final mutlak değer `<0,5 m/s`
- minimum irtifa `>5 m`
- base tilt `<3°`, gerçek nacelle recovery açısı `<18°`
- final mutlak roll/pitch `<25°`

Sonuç:

- deterministik: **5/5**
- randomize: **500/500**
- her senaryoda 100 koşu

## 6. Model-fark bütçesi

Üç plantin birebir aynı yörüngeyi üretmesi beklenmez. Karşılaştırılan kritik metrikler:

- fixed-wing giriş zamanı
- hover dönüş zamanı
- minimum irtifa
- maksimum mutlak roll/pitch
- final yer hızı
- doğru görev veya abort sonucu

Gözlenen farklar `out/v0.5.3/final/MODEL_DIFFERENCE_BUDGET.md` içinde raporlanır. Bu farklar sertifikasyon toleransı değildir; HIL ve fiziksel testler için regresyon tabanıdır.

## 7. Toplam v0.5.3 kabulü

| Kanıt | Sonuç |
|---|---:|
| Deterministik, üç model | **15/15** |
| Randomize, üç model | **1.525/1.525** |
| Release + sanitizer testleri | **10/10** |

## 8. Sıradaki kapı — STM32 HIL

```text
Physics host ── timestamped IMU/baro/airspeed/nav ──► STM32 FlightOS
Physics host ◄──── motor/nacelle/surface commands ─── STM32 FlightOS
```

Doğrulanacaklar:

- gerçek 500 Hz scheduler deadline/jitter
- sensor timestamp ve stale handling
- SPI/I²C/UART/DMA
- DShot/PWM/servo outputs
- watchdog/brownout
- NaN/nonfinite rejection
- CPU, stack ve memory budget
- host-SIL ile firmware sonuç eşliği

## 9. Iron-bird ve fiziksel test

- pervanesiz motor/servo/surface sign testleri
- mekanik stop ve endurance
- korumalı thrust stand
- güç hattı/brownout/EMI/titreşim
- kill switch
- tethered hover
- fixed-wing locked test

## 10. Modellerin kapsamadığı etkiler

- gerçek thrust–RPM–current haritası
- batarya sag ve ESC termali
- servo backlash ve rulman boşluğu
- aeroelasticity ve kanat esnemesi
- karmaşık propwash/gövde etkileşimi
- titreşim/IMU aliasing
- manyetik parazit
- ground effect
- stall hysteresis
- yapısal yük ve yorulma

Bu etkiler ölçülmeden “gerçek uçuş doğrulandı” denmez.
