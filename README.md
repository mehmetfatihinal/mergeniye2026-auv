# mergeniye2026-auv

MERGENİYE otonom su altı aracı (AUV) için STM32F103C / ALACAKART tabanlı C++ gömülü yazılımı. Derinlik (MS5837 basınç sensörü) ve yönelim kontrolü için PID algoritması çalıştırır, motorları sürer ve seri port üzerinden 10 Hz telemetri akışı sağlar.

## Dosyalar

- `MERGENIYE.ino` — Ana döngü, zamanlayıcılar ve sensör/komut koordinasyonu
- `setupAyarla.ino` — Donanım ve başlangıç ayarları
- `derinlikAyarla.ino` — Basınç sensörü üzerinden derinlik ölçümü
- `pidAyarla.ino`, `pidGuncelle.ino` — PID parametreleri ve kontrol hesabı
- `motorAyarla.ino` — İtki motoru (PWM) sürüş fonksiyonları
- `komutIsleme.ino` — Gelen seri komutların ayrıştırılması
- `ekrandaGoster.ino` — 10 Hz arayüz telemetrisi çıktısı
- `ALACAKART_Lib.zip` — Gerekli kütüphane paketi
- `MERGENIYE.ino.generic_stm32f103c.bin` — Derlenmiş ikili (firmware) dosyası

## Kurulum

1. `ALACAKART_Lib.zip` arşivini Arduino IDE kütüphane klasörüne ekle.
2. `MERGENIYE.ino` dosyasını açıp STM32F103C kartını seçerek derle ve yükle.
