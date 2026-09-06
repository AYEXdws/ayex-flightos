# AYEX VTOL FlightOS

İki motorlu, iki bağımsız tilt mekanizmalı mini VTOL için donanımdan bağımsız **C++17 uçuş kontrol çekirdeği** ve yazılım simülasyon ortamı. Bu özel depo v0.5.3 çekirdeğini, Python/JSBSim bağlantılarını ve ayrı `visual-integration/` dizinindeki FlightGear/Gazebo görselleştirme araçlarını birlikte korur.

## Neler içerir?

- Tutum kestirimi, hover ve sabit kanat kontrolü, kuvvet/moment dağıtımı ve geçiş durum makinesi.
- Harici fizik ortamlarına bağlanan sürümlü C ABI.
- C++ simülatörü, bağımsız Python fizik modeli, JSBSim araç tanımı ve regresyon kontrolleri.
- FlightGear UDP `FGNetFDM v24` köprüsü, tilt/yüzey animasyonları ve Gazebo SDF modeli.

Görsel uzantı kontrol çekirdeğini değiştirmez. Kayıtlı telemetrinin tekrar oynatılması, yazılımda kapalı çevrim simülasyon, fiziksel HIL ve gerçek uçuş farklı kanıt düzeyleridir. Bu depo gerçek hava aracının uçuşa elverişliliğini veya fiziksel uçuş kabulünü belgeleyen bir ürün değildir.

## Derleme ve test

CMake 3.20+, C++17 derleyicisi ve Python 3 kullanın:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
```

Testler kontrol, geçiş, hibrit davranış, ABI yerleşimi ve bağımsız fizik modeli sözleşmelerini denetler. Grafik üretimi ve daha geniş kampanyalar için `tools/requirements.txt`, `scripts/` ve ilgili alt dizin README'leri bulunur. JSBSim kitaplığı ayrı bağımlılıktır; depoya kopyalanmamıştır.

## FlightGear ve Gazebo

```bash
cd visual-integration
./scripts/verify.sh
```

Bu kontrol görsel modelin XML/SDF dosyalarını, animasyon düğümlerini ve telemetri dönüşüm testlerini doğrular; FlightGear penceresi veya donanım açmaz.

FlightGear kurulumu ve harici veri paketi hazır olduğunda:

```bash
export FG_ROOT_PATH=/absolute/path/to/FlightGear-data
./scripts/run_visual_demo.sh
```

Varsayılan gösterim, paketli **yazılım simülasyonu telemetrisini** tekrar oynatır. Eski dosyalardaki `physical-mission` ve `verified physical` adları JSBSim fizik modeline işaret eder; gerçek araç uçuşu değildir. `run_v053_nominal.sh`, ayrı JSBSim derlemesiyle yeni nominal telemetri üretir. Kaynak yolu artık varsayılan olarak bu deponun köküne bakar; komutun ilk argümanıyla değiştirilebilir.

[Görsel uzantı rehberi](visual-integration/README.md) ve [çekirdeğin ayrıntılı geçmiş rehberi](README.legacy.md) kurulum, senaryo ve protokol ayrıntılarını içerir. FlightGear verileri ve üçüncü taraf uygulamalar büyük harici bağımlılıklardır; kurulum scriptleri bunları indirebilir.

## Kaynak ve geçmiş

v0.5.3 kanonik paketin kontrol kaynakları korunmuştur. Ayrı çalışma kopyasının yazılmış kaynakları kanonik paketle aynıydı; farklı olan derleme çıktıları tekrar eklenmedi. Eski `out/` kampanyaları, bağımlılıklar ve release manifesti bu yeni kaynak kopyasına alınmadı. Küçük paketli telemetri fixture'ları görsel gösterimin çalışması için tutulur. [SOURCE_IMPORT.md](SOURCE_IMPORT.md) kontrolleri ve aktarım sınırını kaydeder. Mevcut [LICENSE](LICENSE) dosyası korunur.
