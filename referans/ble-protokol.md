# Robot ↔ Telefon BLE Protokolü (v1)

İlgili: Salih (bağlantı), Yağız (mod, eğim), Yiğit (pil, şarj).
Değişiklik olursa sürüm numarası artar, uygulama ve firmware birlikte güncellenir.

## Bağlantı

| | |
|---|---|
| Rol | Robot ESP32 = GATT server (peripheral), telefon = client |
| Reklam adı | `CDTP-ROBOT` |
| Servis UUID | `4c1d0001-7a5e-4c8b-9e10-cd7b20261040` |
| Telemetri karakteristiği | `4c1d0002-7a5e-4c8b-9e10-cd7b20261040` · notify · 16 bayt |
| Komut karakteristiği | `4c1d0003-7a5e-4c8b-9e10-cd7b20261040` · write · 1–2 bayt |
| Gönderim sıklığı | 1 Hz (her 1000 ms bir paket) |
| Kopma sınırı | 2 s paket gelmezse uygulama "kopma" sayar. Testte 2 s'yi geçen kopma = kaldı |

Robot reklamda servis UUID'sini yayınlamalı, telefon bu UUID ile tarıyor.

## Telemetri paketi (robot → telefon)

Little-endian, toplam 16 bayt.

| Bayt | Tip | Alan | Birim / not |
|---|---|---|---|
| 0 | u8 | version | `1` |
| 1 | u8 | flags | bit0 şarj oluyor · bit1 kutu sensörü var · bit2 kutu yerinde |
| 2–3 | u16 | seq | her pakette +1, 65535'ten sonra 0 |
| 4–7 | u32 | t_ms | robot açıldığından beri ms |
| 8–9 | i16 | tilt | eğim × 100 (−3,25° → −325). 0 = dik |
| 10–11 | u16 | battery_mv | pil gerilimi, mV |
| 12 | u8 | battery_pct | 0–100 |
| 13 | u8 | mode | aşağıdaki tablo |
| 14 | u8 | last_cmd | son alınan komutun op kodu |
| 15 | u8 | reserved | `0` |

Kutu sensörü yoksa bit1 = 0 gönderin, uygulama kutu durumunu "sensör yok" olarak yazar.

### mode

| Kod | Ad | Anlamı |
|---|---|---|
| 0 | IDLE | motorlar kapalı |
| 1 | BALANCE | yerinde dengede |
| 2 | DRIVE | eldiven komutuyla hareket |
| 3 | DOCKING | istasyona otonom yanaşma |
| 4 | CHARGING | istasyonda, şarj başladı |
| 5 | FALLEN | düştü / denge kayboldu |

Uygulama `FALLEN` gelirse veya |eğim| ≥ 45° olursa testi "düşme" ile bitirir.

### Örnek

seq 513, t 123456 ms, eğim −3,25°, 11870 mV, %76, DOCKING, şarj var, kutu sensörü var ama kutu yok, son komut 2:

```
01 03 01 02 40 e2 01 00 bb fe 5e 2e 4c 03 02 00
```

## Komutlar (telefon → robot)

| Op | Bayt | Anlamı |
|---|---|---|
| `0x01` | `01 <görev>` | görev seçildi. `<görev>` ASCII: `A` `B` `C` `E` |
| `0x02` | `02` | Testi Başlat |
| `0x03` | `03` | Testi Bitir |
| `0x10` | `10` | ping |

Robot komutları yalnız kayıt için kullanabilir. Hareket komutu telefondan gitmez (şartname 5.1).

## Açık sorular

- [ ] Salih: BLE kütüphanesi (Arduino BLE / NimBLE) ve MTU
- [ ] Yağız: mod geçişleri bu 6 durumla yeterli mi
- [ ] Yiğit: şarj bilgisi CHG/STAT pininden mi okunacak, pil yüzdesi nasıl hesaplanacak
- [ ] Kutu sensörü olacak mı (mikro anahtar / IR)
