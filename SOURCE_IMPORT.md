# Kaynak aktarımı · 6 Eylül 2026

Bu depo mevcut yerel kaynakların seçilmiş bir anlık kopyası olarak hazırlandı. İlk görünürlük **private** olarak belirlenmiştir. Asıl çalışma klasörüne, onun Git geçmişine veya çalışma durumuna müdahale edilmedi. Kopya içindeki README ve taşınabilirlik düzenlemeleri bu yeni başlangıca aittir; eski yerel Git geçmişi bu anlık kopyanın parçası değildir.

## Kaynak kökeni

- `AYEX_VTOL_FlightOS_v0.5.3`
- `ayex-vtol-visual-integration`

## Kapsam

Yazılmış kaynaklar, testler, yapılandırma örnekleri ve gerekli paketli varlıklar korundu. Gerçek `.env`, `secrets.h`, yerel veritabanı, runtime/oturum dosyaları, bağımlılıklar, derleme/uygulama paketleri ve kişisel IDE ayarları alınmadı. Model klasörleri topluca dışlanmadı; kullanılan araç/model kaynakları korundu.

## Bu hazırlıkta çalıştırılan kontroller

- **cmake_build**: passed, AppleClang 21, C++17
- **ctest**: 6/6 passed
- **visual_bridge_tests**: 6/6 passed
- **visual_assets**: 6 XML/SDF files and 11 AC3D named objects validated
- **physical_flight**: not performed

Python/JSON/XML belgeleri uygun sözdizimi okuyucularıyla kontrol edildi. Seçilmiş metinlerde anahtar, token, özel anahtar ve sabit kimlik bilgisi kalıpları tarandı; eşleşen gerçek değerler raporlara yazılmadı. Örnek ve çalışma zamanı üretilen alanlar ayrıca gözden geçirildi. Bu sınırlı kontrol, her tür olası gizli bilginin yokluğunu kanıtlayan kapsamlı bir güvenlik denetimi değildir.

Bu kaynak aktarımı fiziksel donanım, gerçek uçuş veya uygulama mağazası kabulü sağlamaz. Ana README'deki açık doğrulama aşamaları geçerlidir.
