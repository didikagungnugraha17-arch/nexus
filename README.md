# 🤖 NEXUS — Real-Time IoT Teleoperated Rover & Cloud Telemetry System

Repositori ini berisi kode sumber *firmware* dan antarmuka kontrol berbasis web (**MECH-OS**) untuk proyek robotika IoT pada tantangan **Garuda Operation** (Mata Kuliah Internet of Things, Teknik Elektro UMRAH).

## 📂 Struktur Repositori

* **`Program Robot Dashboard `** — *Firmware* utama berbasis **Dual-Core ESP32 (FreeRTOS)** yang menangani kendali motor L298N, mekanisme *gripper* 2-DOF dengan *active holding torque*, komunikasi MQTT (QoS 0), pelaporan misi otomatis ke Firebase, pembacaan suhu non-kontak (MLX90614), RTC DS3231, tampilan OLED, serta *data logging* ke MicroSD.
* **`Program Esp cam`** — *Firmware* streaming video *real-time* berbasis **ESP32-CAM** (720p HD) dengan kontrol *flash* dan pengaturan kualitas gambar untuk pemantauan visual arena secara langsung.
* **`index.html`** — Antarmuka **MECH-OS Web Dashboard** untuk kendali gerak robot, pengaturan torsi capit, pemantauan telemetri sensor secara *real-time*, *live camera feed* dengan fitur *zoom*, serta akses pengunduhan log CSV dari MicroSD.

## ⚙️ Arsitektur & Fitur Utama

* **Dual-Core Processing (FreeRTOS):** Memisahkan eksekusi PWM motor & servo frekuensi tinggi (Core 1) dari komunikasi jaringan WiFi/MQTT/HTTP (Core 0) untuk menghilangkan *lag* saat operasi jarak jauh.
* **Low-Latency Control & Telemetry:** Menggunakan broker **EMQX MQTT (QoS 0)** dengan *watchdog failsafe* otomatis (1,8 detik) dan autentikasi token perintah.
* **Automated Hotspot & Mission Reporting:** Mendeteksi titik panas ($\ge 45^\circ\text{C}$) melalui sensor inframerah MLX90614 dan mengirimkan status misi secara otomatis ke **Firebase Realtime Database**.
* **Onboard Data Logging & Local Web Server:** Menyimpan riwayat pembacaan sensor ke kartu MicroSD dalam format `.csv` yang dapat dilihat maupun diunduh langsung melalui *web server* lokal ESP32 (Port 8080).

## 🛠️ Komponen Perangkat Keras

* **Mikrokontroler:** ESP32 DevKit & ESP32-CAM (AI-Thinker)
* **Aktuator:** Driver Motor L298N, 4x DC Gearbox Motor, 2x Servo (Lengan & Capit)
* **Sensor & Modul:** MLX90614 (IR Temperature), DS3231 (RTC), OLED SSD1306 (I2C), Modul MicroSD (SPI)
* **Daya:** Baterai Li-ion 18650 dengan *Step-Down Buck Converter* terpisah

---
*Dikembangkan untuk proyek praktikum & kompetisi Garuda Operation — Teknik Elektro, Universitas Maritim Raja Ali Haji (UMRAH).*
