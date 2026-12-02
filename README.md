# Silo ESP Clean — Firmware ESP32 Silo + Conveyor PID + LCD I2C + UART2

Firmware bersih khusus ESP32 untuk sistem **Silo Raw Material & Smart Conveyor**:
- Monitoring lingkungan silo (`DHT22` suhu & kelembapan, `MQ-2` gas) + kontrol otomatis/manual Kipas (`Relay`) & Ventilasi atap (`Servo SG90`).
- Kendali posisi conveyor berbasis **PID + anti-stall** (`HC-SR04` + motor `L298N`), berhenti presisi di titik kamera (`20.5 cm`).
- Handshake **UART2 115200 bps** ke Raspberry Pi 3 (`SCAN_REQ`, `SCAN_VALID`, `SCAN_INVALID`, `ITEM_CLEARED`, `TELEM`, serta kontrol aktuator dari web).
- Indikator lokal: **LCD I2C 16x2**, **LED Hijau/Merah**, dan **Servo Rejector SG90**.

## Library Arduino IDE

- `ESP32Servo`
- `DHT sensor library` (+ `Adafruit Unified Sensor`)
- `LiquidCrystal_I2C`

## Pinout ESP32

| Komponen | Pin ESP32 | Catatan |
|---|---|---|
| Motor L298N (`ENA`, `IN1`, `IN2`) | `25`, `26`, `27` | PWM + rem dinamis |
| Relay Kipas (NC / active-low) | `19` | Relay OFF = kipas ON |
| Servo Ventilasi Silo | `18` | `0°` tutup / `90°` buka |
| Servo Rejector Barang Invalid | `23` | Standby `0°`, hentak `90°` (`450 ms`) → `0°` |
| HC-SR04 (`TRIG`, `ECHO`) | `16`, `17` | Setpoint kamera `20.5 cm` |
| DHT22 | `4` | Suhu & kelembapan |
| MQ-2 Gas | `34` | ADC 12-bit (`ADC_11db`) + EMA |
| LCD I2C 16x2 (`SDA`, `SCL`) | `21`, `22` | Auto-deteksi alamat `0x27` / `0x3F` |
| UART2 ke Raspberry Pi (`RX2`, `TX2`) | `32`, `33` | `D33 → Raspi Pin 10`, `D32 ← Raspi Pin 8`, `GND ↔ Pin 6` |
| LED Hijau (Valid) / LED Merah (Invalid) | `13`, `14` | Via resistor 220–330 Ω ke GND |

## Upload

Buka `esp32_silo_raspi/esp32_silo_raspi.ino` di Arduino IDE, pilih board **ESP32 Dev Module**, lalu upload.
