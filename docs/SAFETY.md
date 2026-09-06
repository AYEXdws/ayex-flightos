# Gerçek Donanım Güvenlik Sınırları

v0.5.3 yazılımı tam transition SIL kapısını geçmiş olsa da gerçek pervaneli araçta serbest uçuş için hazır değildir.

Gerçek motor dönmeden önce zorunlu kapılar:

1. Üçlü SIL ve JSBSim v0.5.3 kanıt paketinin checksum’u korunur ve regresyon tabanı olarak sabitlenir.
2. STM32 scheduler/HAL portu HIL'de doğrulanır.
3. Motor sırası ve bütün kontrol işaretleri pervanesiz test edilir.
4. Tilt servo yönü, mekanik stopları ve rate limitleri pervanesiz doğrulanır.
5. Aileron/elevator/rudder yönleri fiziksel jig üzerinde doğrulanır.
6. ARM yalnız sensörler valid, throttle güvenli ve fiziksel kill switch hazırken mümkündür.
7. Loop deadline, IMU stale/NaN, airspeed stale, brownout ve haberleşme kaybı ayrı HIL testlerinden geçer.
8. Batarya, kablo, konnektör, ESC ve güç dağıtımı akım/ısı testinden geçer.
9. İlk thrust ölçümü korumalı sehpa üzerinde yapılır.
10. Tilt mekanizması yük altında endurance testinden geçer.
11. İlk hover tether ile ve geniş, boş, mevzuata uygun alanda yapılır.
12. Fixed-wing locked uçuş, transition'dan önce ayrı doğrulanır.
13. Transition testi yeterli irtifa, bağımsız gözlemci ve anlık abort/kill prosedürüyle yapılır.

## Abort ve kill switch ayrımı

FlightOS `ABORT`, havadaki aracı kontrollü olarak nacelle-up hover durumuna döndürmeye çalışır. Donanımsal `KILL`, kontrolsüz tehlikede motor gücünü fiziksel olarak kesen ayrı son savunma katmanıdır. Yazılımsal abort hiçbir zaman fiziksel kill switch'in yerini tutmaz.

## Fiziksel riskler

Pervane, LiPo batarya ve yüksek akım sistemi ciddi kesilme, göz yaralanması, yangın ve yapı hasarı riski taşır. Simülasyon başarısı mekanik veya elektrik güvenliğini kanıtlamaz.
