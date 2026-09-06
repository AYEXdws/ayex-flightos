# AYEX VTOL FlightOS v0.5.3 — Release Notes

## Ana değişiklikler

- Final FlightOS çekirdeğinin JSBSim closed-loop adaptörüne bağlanması
- Nominal, crosswind, combined, airspeed-loss ve high-speed-abort senaryoları
- JSBSim batch runner dosya-JSON, subprocess I/O ve timeout düzeltmeleri
- Son-kararlılık için kinematik kabul ölçütleri
- Geri geçişte 5 m/s tam-hover frenleme handoff’u
- Back-transition değerlendirmesi için 20 saniyelik settle penceresi
- Hover ve abort frenleme eğiminin 20° yazılım zarfına çıkarılması
- Hover velocity integral limitinin 18 m yapılması
- Üç model arasında model-fark bütçesi
- CMake out-of-source build için taşınabilir Python/C++ ABI test yolu
- JSBSim 500 koşuluk randomize kampanya
- Custom ve independent plantlerde tam regresyon tekrarları

## Doğrulama

- Release CTest: **6/6**
- ASan/UBSan CTest: **4/4**
- Custom deterministik: **5/5**
- Custom randomize: **1.000/1.000**
- Independent deterministik: **5/5**
- Independent randomize: **25/25**
- JSBSim deterministik: **5/5**
- JSBSim randomize: **500/500**
- Toplam deterministik: **15/15**
- Toplam randomize: **1.525/1.525**

## Kullanılan JSBSim kanıt ortamı

Doğrulama artefaktlarında bildirilen plant: `official_jsbsim_1.3.2.dev1_build_1926_commit_9a0b0282`.

## Önemli sınır

v0.5.3 yalnız tanımlanan SIL modelleri ve parametre aralıklarında doğrulanmıştır. STM32 HIL, gerçek IMU/airspeed/barometre, ESC/motor/servo, batarya, mekanik yapı, EMI/titreşim ve gerçek uçuş doğrulanmamıştır.
