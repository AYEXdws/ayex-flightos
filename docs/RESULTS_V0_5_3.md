# AYEX VTOL FlightOS v0.5.3 — Sonuç Raporu

## Sonuç

**v0.5.3 için tanımlanan üçlü SIL çapraz doğrulama kapısı geçti.** Aynı C++ FlightOS çekirdeği; custom C++ 6-DoF modelde, bağımsız Python 6-DoF modelde ve JSBSim’de doğru görev/abort sonucunu verdi.

| Katman | Sonuç |
|---|---:|
| Release CTest | 6/6 |
| ASan + UBSan CTest | 4/4 |
| Custom C++ deterministik | 5/5 |
| Custom C++ randomize | 1.000/1.000 |
| Independent Python deterministik | 5/5 |
| Independent Python randomize | 25/25 |
| JSBSim deterministik | 5/5 |
| JSBSim randomize | 500/500 |
| **Toplam deterministik** | **15/15** |
| **Toplam randomize** | **1.525/1.525** |

## v0.5.3’te giderilen son problemler

1. **Monte Carlo sonuç okuma hatası:** Batch runner, JSON’u stdout’ta beklerken simülatör dosyaya yazıyordu; başarılı uçuşlar geçersiz sayılıyordu. Her koşu için ayrı JSON dosyası, timeout ve kontrollü stdout/stderr yönetimi eklendi.
2. **Yanlış son-kararlılık metriği:** Yaw referansı farklıyken ham Euler bileşenlerini sıfıra göre kıyaslamak fiziksel olarak yanlış sonuç üretiyordu. Kabul kapısı artık yer hızı, gövde açısal hızı, dikey hız, irtifa ve nacelle konumuyla ölçülüyor.
3. **Ağır/rüzgârlı back-transition deadlock’u:** Rotorlar yeterince dikeyleşmiş ve airspeed düşmüşken durum makinesi tam hover frenlemesine geçmekte gecikebiliyordu. Handoff eşiği 5 m/s yapıldı ve 20 saniyelik toparlanma penceresiyle ölçüldü.
4. **Yüksek hızlı abort frenleme otoritesi:** Yaklaşık %16 motor verim kaybı ve rüzgâr altında 18° hover frenleme eğimi yetersizdi. Yazılım zarfı, fiziksel 25° allocator limitini aşmadan 20°’ye çıkarıldı; integral limiti buna göre 18 m yapıldı.
5. **Out-of-source ABI testi:** Python bridge testi sabit kaynak-içi `build/` yoluna bağlıydı. CMake’in verdiği `$<TARGET_FILE:ayex_flight_bridge>` yolu doğrudan kullanılarak temiz klasörde 6/6 test doğrulandı.

## JSBSim deterministik sonuçları

| Senaryo | Kabul | Min. irtifa | Peak roll | Peak pitch | Son yer hızı | Sonuç |
|---|---:|---:|---:|---:|---:|---|
| Nominal tam çevrim | Geçti | 10.634 m | 0.41° | 13.43° | 0.033 m/s | Tam çevrim |
| Çapraz rüzgâr | Geçti | 10.611 m | 12.42° | 12.47° | 0.130 m/s | Tam çevrim |
| Birleşik stres | Geçti | 10.530 m | 13.93° | 14.74° | 0.737 m/s | Tam çevrim |
| Airspeed kaybı | Geçti | 11.878 m | 0.41° | 12.80° | 0.018 m/s | Abort: AIRSPEED_INVALID |
| Yüksek hızlı abort | Geçti | 11.391 m | 22.76° | 22.81° | 0.139 m/s | Abort: MANUAL |

## JSBSim 500 randomize uçuş

| Senaryo | Geçen | Min. irtifa (en düşük) | Roll p95 | Pitch p95 | Son hız p95 |
|---|---:|---:|---:|---:|---:|
| Nominal tam çevrim | 100/100 | 9.167 m | 5.28° | 14.72° | 0.692 m/s |
| Çapraz rüzgâr | 100/100 | 8.935 m | 15.45° | 14.12° | 0.225 m/s |
| Birleşik stres | 100/100 | 8.984 m | 18.82° | 18.29° | 0.884 m/s |
| Airspeed kaybı | 100/100 | 11.748 m | 4.09° | 15.01° | 0.055 m/s |
| Yüksek hızlı abort | 100/100 | 10.650 m | 25.45° | 24.44° | 0.650 m/s |

## Kanıtın sınırı

Bu sonuçlar **simülasyon alanındaki yazılım doğrulamasıdır**. Şunları doğrulamaz:

- gerçek STM32 scheduler zamanlaması, DMA ve sürücü davranışı,
- gerçek IMU titreşimi/aliasing ve elektromanyetik parazit,
- motor–ESC–pervane thrust haritası, batarya sag ve termal sınırlar,
- servo backlash, rulman boşluğu, kanat esnemesi ve yapısal yükler,
- gerçek uçuş emniyeti veya uçuşa elverişlilik.

Bu nedenle sonraki zorunlu kapı **STM32 HAL + 500 Hz scheduler + HIL**’dir. Motorlu serbest uçuşa bu kapıdan önce geçilmemelidir.

## Kanıt dosyaları

- `out/v0.5.3/final/VALIDATION_SUMMARY.json`
- `out/v0.5.3/final/MODEL_DIFFERENCE_BUDGET.json`
- `out/v0.5.3/final/logs/release_ctest.txt`
- `out/v0.5.3/final/logs/sanitizer_ctest.txt`
- `out/v0.5.3/final/jsbsim/monte_carlo_500/summary.json`
- `out/v0.5.3/final/jsbsim/monte_carlo_500/runs.csv`
