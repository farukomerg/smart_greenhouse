# 🌱 Yapay Zekâ Destekli Akıllı Sera

ESP32 üzerinde çalışan, serayı izleyen ve fan ile su pompasını kendi kararlarıyla yöneten otonom mikroiklim kontrol sistemi.

![Kart](https://img.shields.io/badge/kart-ESP32--WROOM--32-E7352C)
![Dil](https://img.shields.io/badge/dil-Arduino%20C%2B%2B-00979D)
![Yapay zekâ](https://img.shields.io/badge/yapay%20zek%C3%A2-TinyML-6A5ACD)
![Panel](https://img.shields.io/badge/panel-Blynk-23C48E)

Sistem sıcaklığı, hava nemini, basıncı, toprak nemini ve su seviyesini ölçer. Önceden eğitilmiş bir zaman serisi modeli önümüzdeki 4,5 saati tahmin eder, küçük bir sinir ağı da fan hızına, fan süresine ve sulama süresine karar verir. **İki model de doğrudan ESP32 üzerinde çalışır.** Bulut sunucusu gerekmez, internet kesilse bile sera çalışmaya devam eder.

![Blynk kontrol paneli](docs/blynk-panel.png)

## Özellikler

- **Kart üzerinde yapay zekâ:** 146.505 parametreli TinyCast modeli, yaklaşık 110 KB çalışma belleğiyle
- **Öngörülü kontrol:** yalnızca şu anki değere değil, 1 ve 4 saat sonrasına da bakar
- **Bağımsız PWM kontrolü:** fan ve pompa TB6612FNG ile ayrı ayrı sürülür
- **Uzaktan izleme:** Blynk ile canlı değerler, hedef ayarları, elle kontrol ve telefon bildirimleri
- **Güvenlik kuralları:** boş depo, etkisiz sulama ve günlük su sınırı denetimi

## Nasıl çalışır?

```mermaid
flowchart LR
    S["Sensörler"] --> H["8 günlük geçmiş"]
    H --> T["TinyCast<br/>tahmin"]
    S --> K["Karar ağı<br/>467 parametre"]
    T --> K
    K --> G["Güvenlik<br/>kuralları"]
    G --> M["TB6612FNG"]
    M --> F["Fan"]
    M --> P["Pompa"]
    S --> B["Blynk"]
    T --> B
    B -->|"hedefler, elle kontrol"| K
```

## Donanım

<img src="docs/kart.jpg" alt="ESP32, sensörler ve motor sürücü delikli plaket üzerinde" width="560">

| Parça | Görevi |
|---|---|
| ESP32 DevKit (ESP32-WROOM-32) | Kontrol, yapay zekâ, Wi-Fi |
| DHT11 | Hava nemi (BMP280 yoksa sıcaklık da) |
| BMP280 veya BME280 | Basınç ve sıcaklık (BME280 nemi de ölçer) |
| LM393 toprak nem sensörü | Toprak nemi |
| HW-038 | Su deposu seviyesi |
| TB6612FNG | Fan ve pompa sürücüsü |
| 5 V fan ve mini dalgıç pompa | Havalandırma ve sulama |

### Bağlantılar

| Modül pini | Bağlantı |
|---|---|
| DHT11 DATA | GPIO4 (3,3 V'a 10 kΩ) |
| BMP280 SDA / SCL | GPIO21 / GPIO22 |
| BMP280 CSB / SDO | 3,3 V / GND |
| Toprak sensörü **AO** | GPIO34 |
| HW-038 S | GPIO35 |
| TB6612 STBY | GPIO26 (GND'ye 10 kΩ) |
| TB6612 AIN1 (fan) / BIN1 (pompa) | GPIO27 / GPIO25 |
| TB6612 AIN2, BIN2 | GND |
| TB6612 PWMA, PWMB, VCC | 3,3 V |
| TB6612 VM | Harici 5 V |

> [!WARNING]
> Harici 5 V yalnızca **VM** pinine gider. USB takılıyken ESP32'nin 5V/VIN pinine bağlamayın. Bütün GND'ler ortak olmalıdır. Modülleri takmadan önce yönlerini kontrol edin; ters takılan modül bozulabilir.

## Kurulum

1. **ESP32 desteği:** Arduino IDE'de *Boards Manager* içinden **esp32 by Espressif Systems** paketini kurun (3.3.13 ve 4.0.0 ile derlendi).
2. **Kütüphaneler:** *Library Manager* içinden şunları bağımlılıklarıyla birlikte kurun:
   - Blynk
   - DHT sensor library
   - Adafruit BME280 Library
   - Adafruit BMP280 Library
3. **Yapay zekâ modeli:** `2_get_ai_model.bat` dosyasını çalıştırın ya da şu komutu kullanın:
   ```bash
   python tools/get_tinycast.py
   ```
   Bu adım `SmartGreenhouse/tinycast_weights.h` dosyasını oluşturur. Dosya yoksa sistem TinyCast yerine basit eğilim hesabı kullanır.
4. **Ayarlar:** `SmartGreenhouse/config.example.h` dosyasını aynı klasöre `config.h` adıyla kopyalayın. Wi-Fi ve Blynk bilgilerinizi yazın.
5. **Donanım testi:** `HardwareTest` programını yükleyin, Serial Monitor'ü 115200 baud ile açın:

   | Komut | Ne yapar? |
   |---|---|
   | `s` | Sensörleri okur (kalibrasyon için) |
   | `i` | I2C cihazlarını arar |
   | `w` | Kablo bağlantılarını denetler |
   | `a` | Bütün analog pinleri gösterir |
   | `f` / `p` | Fanı / pompayı çalıştırır (pompa suyun içinde olmalı) |

6. **Kalibrasyon:** Kuru ve ıslak toprak ile dolu depo değerlerini `config.h` içine yazın. Pompa gücünü `PUMP_POWER_PCT` ile pompanıza göre ayarlayın (bu projede %34).
7. **Yükleme:** `SmartGreenhouse` programını **ESP32 Dev Module** ve **Huge APP (3MB No OTA/1MB SPIFFS)** ayarlarıyla yükleyin.

### Çalışma modları

| Mod | `DEMO_MODE` | `PRESENTATION_MODE` | Açıklama |
|---|---|---|---|
| Normal | 0 | 0 | Gerçek sensörler. TinyCast bir günlük veriden sonra başlar |
| Sunum | 0 | 1 | Gerçek sensörler ve motorlar, **örnek** geçmiş veri, 30 saniyede bir karar |
| Demo | 1 | 0 | Yalnızca ESP32 yeterlidir. Değerler **yapaydır**, motorlar kapalıdır |

<details>
<summary><b>Blynk veri akışları (16 adet)</b></summary>

| Pin | Ad | Tür | Aralık | Varsayılan | Bileşen |
|---|---|---|---|---|---|
| V0 | Temperature | Double | 0–60 °C | | Gösterge |
| V1 | Humidity | Integer | 0–100 % | | Gösterge |
| V2 | Air Pressure | Double | 500–1100 hPa | | Etiket |
| V3 | Soil Moisture | Integer | 0–100 % | | Gösterge |
| V4 | Water Level | Integer | 0–100 % | | Gösterge |
| V5 | Fan Speed | Integer | 0–100 % | | Gösterge |
| V6 | Pump Today | Double | 0–100 s | | Etiket |
| V7 | Temperature in 1h | Double | 0–60 °C | | Etiket |
| V8 | Soil in 4h | Integer | 0–100 % | | Etiket |
| V9 | Status | String | | | Etiket |
| V10 | Automatic | Integer | 0–1 | 1 | Anahtar |
| V11 | Manual Fan | Integer | 0–100 % | 0 | Kaydırıcı |
| V12 | Water Now | Integer | 0–1 | 0 | Anahtar |
| V13 | Target Temperature | Double | 5–40 °C | 24 | Kaydırıcı |
| V14 | Target Soil Moisture | Integer | 10–90 % | 55 | Kaydırıcı |
| V15 | Live | Integer | 0–1 | 0 | Anahtar |

**Water Now** açılınca pompa en fazla 5 saniye çalışır, kapatılınca hemen durur.

Telefon bildirimleri için olay kodları: `low_water` ve `pump_fault`.

Mesaj kotasını korumak için değerler normalde 6 dakikada bir gönderilir. **Live** açıkken 10 dakika boyunca 5 saniyede bir güncellenir.

</details>

## Yapay zekâ

### 1. Tahmin: TinyCast

[TinyCast](https://github.com/raws-labs/tinycast), daha önce görmediği zaman serilerini ek eğitim olmadan tahmin eden, önceden eğitilmiş bir temel modeldir. Büyük modeller ESP32'ye sığmadığı için seçildi:

| Model | Parametre | ESP32'ye sığar mı? |
|---|---|---|
| Google TimesFM-3 | 330 milyon | ❌ |
| NVIDIA Kumo Forecast | ~340 milyon | ❌ |
| Amazon Chronos-2 Small | 28 milyon | ❌ |
| IBM Tiny Time Mixers | 1 milyondan başlıyor | ❌ Pratik değil |
| **TinyCast** | **0,147 milyon** | ✅ |

Modelin yayımlanan mikrodenetleyici sürümü yaklaşık 731 KB RAM ister. Bu projedeki `tinycast.h`, geçmişi adım adım işleyip sıkıştırarak ihtiyacı yaklaşık **110 KB**'a indirir.

Benzetilmiş sera verisinde, 8 günlük geçmişle sonraki 4,5 saatin ortalama hatası:

| | TinyCast | "Hiçbir şey değişmez" varsayımı |
|---|---|---|
| Sıcaklık | **0,6 °C** | 1,9 °C |
| Hava nemi | **%1,9** | %5,5 |
| Toprak nemi | **%0,6** | %1,8 |

### 2. Karar: küçük sinir ağı

467 parametreli ağ; ölçümleri, hedefleri ve tahminleri alıp fan hızı, fan süresi ve pompa süresi üretir. **Benzetilmiş bir sera** üzerinde eğitildi. Kendi seranıza uyarlamak için `tools/train_controller.py` içindeki `GREENHOUSE` değerlerini değiştirip çalıştırın:

```bash
pip install numpy
python tools/train_controller.py
```

## Güvenlik kuralları

Bu kurallar her zaman yapay zekâdan önce gelir:

- Su seviyesi %15'in altındaysa pompa çalışmaz.
- Otomatik sulama tek seferde en fazla 8 saniye, günde toplam 90 saniyedir. Normal modda sulamalar arasında 10 dakika beklenir.
- Üç sulama toprağı ıslatmazsa pompa kilitlenir (çıkmış prob veya tıkalı hortum).
- Pompayı ayrı bir donanım zamanlayıcısı durdurur; sensör veya Wi-Fi takılsa bile pompa açık kalmaz.

## Test durumu

| Test | Sonuç |
|---|---|
| Sensörler, fan ve pompa, gerçek devrede | ✅ |
| TinyCast tahmini ve fan kararı, gerçek ESP32'de | ✅ |
| Blynk bağlantısı, gerçek ESP32'de | ✅ |
| Çıkmış prob, boş depo ve eksik termometre senaryoları | ✅ Emülatörde |
| Gerçek serada uzun süreli tahmin doğruluğu | ⏳ Henüz ölçülmedi |

## Proje yapısı

```
├── SmartGreenhouse/          Ana program
│   ├── SmartGreenhouse.ino
│   ├── config.example.h      Ayar şablonu (config.h olarak kopyalayın)
│   ├── controller_model.h    Karar ağı
│   └── tinycast.h            TinyCast'in ESP32 sürümü
├── HardwareTest/             Donanım testi ve kalibrasyon
├── tools/
│   ├── get_tinycast.py       Model ağırlıklarını indirir ve dönüştürür
│   └── train_controller.py   Karar ağını eğitir
└── 2_get_ai_model.bat        Windows için model indirme kısayolu
```

## Teşekkür

Tahmin modeli: [raws-labs/tinycast](https://github.com/raws-labs/tinycast), Apache-2.0 ([makale](https://arxiv.org/abs/2608.15767)).
