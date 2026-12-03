# ROB-17 — Gezgin Robot için Web Kontrol Arayüzü ve Gecikme Bütçesi

Kayseri Üniversitesi | Bilgisayar Mühendisliği | Robotik projesi

## Amaç
ESP32 tabanlı iki tekerlekli gezgin robotun tarayıcı üzerinden kontrol edilmesi, engellerin algılanması, bağlantı kesildiğinde güvenli durması ve komut gecikmelerinin incelenmesi.

## Donanım ve yazılım
ESP32, TB6612FNG motor sürücüsü, iki DC motor, HC-SR04, kırmızı ve yeşil LED, Arduino IDE, C++, HTML/CSS/JavaScript, WebSocket, Python, pytest ve SQLite.

| Bağlantı | ESP32 GPIO |
|---|---:|
| HC-SR04 TRIG / ECHO | 26 / 27 |
| Yeşil / kırmızı LED | 18 / 17 |
| PWMA / AIN1 / AIN2 | 25 / 32 / 33 |
| STBY | 23 |
| PWMB / BIN1 / BIN2 | 19 / 21 / 22 |

HC-SR04 ECHO hattında 3,3 V seviyesine uygun gerilim bölücü kullanılmalıdır. Motor ve kontrol devrelerinin GND bağlantıları ortak olmalıdır.

## Kurulum ve çalıştırma
1. Arduino IDE'de ESP32 kart desteğini ve `WebSockets` (Links2004) kütüphanesini kurun. LittleFS alanı içeren uygun bir flash bölüm düzeni seçin.
2. `01_Kaynak_Kod/Robot_V9_4_Ag_Deneyleri/Robot_V9_4_Ag_Deneyleri.ino` dosyasını açın.
3. `WIFI_ADI` ve `WIFI_SIFRE` değişkenlerini kendi yerel ağınıza göre yalnızca yerel kopyada düzenleyin. Gerçek ağ bilgilerini depoya yüklemeyin.
4. ESP32 kartını ve seri portu seçerek kodu yükleyin. Seri monitörü 115200 baud hızında açın.
5. ESP32 ile aynı ağa bağlı bilgisayarın tarayıcısına seri monitörde bildirilen IP adresini girin. İlk motor testini tekerlekler havadayken gerçekleştirin.

HTTP arayüzü 80, WebSocket bağlantısı 81 numaralı portu kullanır. `/durum` durum verilerini, `/gunluk.csv` ESP32 komut günlüğünü sunar.

## Kontrol ve güvenlik
- Tarayıcıdan yön ve durma komutları (F/B/L/R/S).
- 20 cm engel eşiği ve geçersiz mesafe ölçümünde güvenli davranış.
- 200 ms heartbeat ve 500 ms watchdog eşiği.
- LittleFS üzerinde komut günlüğü, CSV dışa aktarımı ve SQLite analizi.
- Uygulama düzeyinde gecikme ve paket düşürme benzetimi; gerçek Wi-Fi paket kaybı ölçümü değildir.

## Python testleri
Python 3.14.0 ve pytest 9.2.0 ile teslim klasöründe 26 test başarılı olmuştur. Testler Python kontrol modeli, kayıt, analiz ve aktarım modüllerini doğrular; ESP32 firmware'inin veya fiziksel robotun doğrudan testi değildir.

```bash
cd 02_Python_Testleri
python -m pip install pytest
python -m pytest -v
```

## Ölçüm sonuçları
Dört yazılımsal gecikme deneyinde toplam 800 geçerli örnek alınmıştır. Mekanik tepki 120 FPS video üzerinden 30 tekrar ile incelenmiştir.

| Ölçüt | Medyan (ms) | P95 (ms) |
|---|---:|---:|
| Yazılımsal gecikme (deney 1) | 16,48 | 99,94 |
| Mekanik tepki (30 tekrar) | 8,33 | 16,67 |
| Uçtan uca birleşim tahmini | 26,76 | 115,46 |

Mekanik ölçümlerin 25'i bir kare, 5'i iki kare sürmüştür. Ölçüm çözünürlüğü 8,33 ms'dir. Uçtan uca değerler bağımsızlık varsayımı altında birleştirilmiş tahminlerdir; doğrudan fiziksel ölçüm değildir. P95 için en yakın sıra yöntemi kullanılmıştır.

Güvenli durma gösteriminde sekme kapatma, Wi-Fi kesintisi ve sunucu döngüsü durması senaryoları uygulanmıştır. Sunucu döngüsü deneylerinde elektriksel kesme süreleri 468 ve 373 ms olarak kaydedilmiştir. Fiziksel tam durma süreleri henüz kesinleştirilmemiştir.

## Depo yapısı

| Klasör | İçerik |
|---|---|
| `01_Kaynak_Kod` | V9.4 ESP32 firmware ve gömülü web arayüzü |
| `02_Python_Testleri` | Python modülleri, testler ve test sonucu görüntüsü |
| `03_Veritabani` | SQLite veritabanı, aktarım kodu ve örnek SQL sorguları |
| `04_Olcum_Verileri` | Ham CSV ölçümleri ve komut kayıtları |
| `05_Grafikler` | Gecikme grafikleri ve istatistik CSV dosyaları |
| `06_Videolar` | Güvenli durma ve mekanik ölçüm videoları |
| `07_Rapor` | Final raporu (hazırlanacak) |

SQLite verilerini incelemek için `03_Veritabani/rob17_final_gunlugu.sqlite3` dosyasını bir SQLite istemcisinde açıp `ornek_sorgular.sql` dosyasındaki sorguları çalıştırabilirsiniz.

## Proje durumu
Mevcut firmware, Python testleri, komut günlüğü, SQLite, gecikme ölçümleri ve grafikleri hazırdır. Kablosuz besleme, parkur deneyleri (60 sürüş), parkur grafikleri, doğrudan uçtan uca doğrulama, fiziksel güvenli durma süreleri, genel gösterim videosu ve final raporu henüz tamamlanmamıştır.
