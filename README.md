# 🚨🤖 ESP32 Smart Accident Detection & Emergency Alert System

### 🛡️ An IoT-Based Road Safety and Emergency Notification Project

An ESP32-based accident detection and emergency alert system designed to detect sudden impacts and notify emergency contacts using **SMS, Telegram, GPS location, and an automatic phone call**.

The system integrates an MPU6050 motion sensor, NEO-6M GPS module, MQ-3 alcohol sensor, SIM800L GSM module, and a 1.3-inch OLED display to provide accident monitoring and emergency communication features.

🌍 **Project Focus:** Road Safety | Embedded Systems | IoT | GPS Tracking | Emergency Communication

---

## ✨ Features

- 🚨 **Accident Detection** — Uses the MPU6050 accelerometer and gyroscope to monitor sudden motion and impact conditions.
- 📍 **GPS Location Tracking** — Uses the NEO-6M GPS module to obtain location coordinates.
- 📩 **Emergency SMS Alerts** — Sends accident notifications to two configurable phone numbers through the SIM800L.
- 📞 **Automatic Emergency Call** — Calls the second configured contact after the SMS procedure.
- 🤖 **Telegram Notifications** — Sends accident information through a Telegram bot over Wi-Fi.
- 📄 **Accident Report File** — Generates a downloadable `.txt` accident report and sends it through Telegram.
- 🍷 **MQ-3 Alcohol Sensor** — Monitors the digital output of the alcohol sensor.
- 🔊 **Buzzer Alert** — Provides an audible alert.
- 📟 **1.3-inch OLED Display** — Displays system status, GPS information, accident status, and communication details.
- 👆 **Touch-Based Menu** — Uses a TTP223 touch sensor to navigate OLED pages.
- 🔋 **Battery Monitoring** — Measures battery voltage and estimates battery percentage.
- ☀️ **Optional Solar Voltage Monitoring** — Supports solar-panel voltage sensing when enabled in the code.
- 📶 **GSM Network Monitoring** — Checks SIM800L signal strength and network registration.
- ⚡ **Non-Blocking Tasks** — Handles Telegram communication separately so network operations can run without unnecessarily blocking the main monitoring loop.

---

## 🧰 Hardware Components

| Component | Purpose |
|---|---|
| ESP32 DevKit / ESP32-WROOM | Main controller |
| MPU6050 | Acceleration and angular-motion sensing |
| NEO-6M GPS | Location and speed information |
| SIM800L GSM/GPRS | SMS alerts, network status, and emergency calls |
| MQ-3 Alcohol Sensor | Alcohol-related sensor input |
| 1.3-inch SH1106 OLED | System status display |
| TTP223 Touch Sensor | OLED menu navigation |
| Active Buzzer | Audible warning |
| 2S 18650 Battery Pack | Portable power source |
| Resistors and Capacitor | Battery-voltage measurement circuit |
| Optional Solar Panel | Solar voltage monitoring |

*Note: The MQ-3 sensor is not a certified breathalyser, and the system is an educational prototype rather than a certified vehicle safety device.*

---

## 🔌 Pin Connections

### 1. ESP32 and MPU6050

| MPU6050 Pin | ESP32 Pin |
|---|---|
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| VCC | Suitable supply for your module |
| GND | GND |

I²C address configured in the code: `0x68`

### 2. ESP32 and NEO-6M GPS

| GPS Pin | ESP32 Pin |
|---|---|
| TX | GPIO 32 |
| RX | GPIO 33 |
| VCC | According to module specifications |
| GND | GND |

GPS baud rate: `9600`

### 3. ESP32 and SIM800L

| SIM800L Pin | ESP32 Pin |
|---|---|
| TXD | GPIO 26 |
| RXD | GPIO 27 |
| GND | Common GND |

UART baud rate: `9600`

⚠️ **Power warning:** The SIM800L requires a suitable supply capable of handling its high current peaks. Do not power it directly from an ESP32 GPIO or assume that the ESP32 3.3 V pin can supply it. Verify the module's voltage requirements and use appropriate logic-level interfacing where needed.

### 4. MQ-3 Alcohol Sensor

| MQ-3 Pin | ESP32 Pin |
|---|---|
| DO | GPIO 35 |
| VCC | According to module specifications |
| GND | GND |

The firmware treats the digital output as **active LOW** and ignores the sensor during its first 30 seconds of warm-up.

### 5. OLED Display — SH1106, 128 × 64

| OLED Pin | ESP32 Pin |
|---|---|
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| VCC | Suitable supply for your module |
| GND | GND |

OLED I²C address: `0x3C`

The OLED shares the I²C bus with the MPU6050.

### 6. Touch Sensor and Buzzer

| Component | ESP32 Pin |
|---|---|
| TTP223 OUT | GPIO 34 |
| Active buzzer signal | GPIO 25 |

### 7. Battery and Optional Solar Sensing

| Signal | ESP32 Pin |
|---|---|
| Battery voltage divider output | GPIO 36 (VP) |
| Optional solar voltage divider output | GPIO 39 (VN) |

The battery measurement circuit uses a voltage divider with a 100 kΩ upper resistor and a 33 kΩ lower resistor, with a 100 nF capacitor across the lower resistor.

The optional solar measurement circuit uses 330 kΩ and 47 kΩ resistors, with a 100 nF capacitor across the lower resistor.

⚠️ Never connect a 2S battery pack or solar panel directly to an ESP32 ADC pin. Verify the maximum possible voltage, divider ratios, and ADC input limits before connecting the circuit.

---

## ⚙️ How the System Works

1. 🔄 The ESP32 initializes the motion sensor, GPS, GSM module, OLED, and other configured hardware.
2. 📡 The GPS receiver provides location and speed information when a valid fix is available.
3. 📉 The MPU6050 continuously provides motion data used by the accident-detection logic.
4. 🍷 The MQ-3 digital output is monitored after the configured warm-up period.
5. 🚨 When the firmware confirms an accident, it captures relevant event information, including available GPS position and speed.
6. 📩 The system processes emergency SMS notifications for configured contacts using the SIM800L.
7. 📞 The firmware attempts an emergency call to the second contact after the SMS procedure.
8. 🤖 If Wi-Fi and Telegram settings are configured, the system queues a Telegram alert and a downloadable text report.
9. 📟 The OLED shows system status, GPS details, sensor readings, GSM information, accident information, and battery information.

**Important:** The system depends on sensor readings and configured detection thresholds. GPS reception, GSM coverage, network availability, power stability, and sensor calibration can affect its operation.

---

## 📟 OLED Touch Menu

The TTP223 sensor provides the following navigation:

- 🏠 HOME — Main system status
- 📍 GPS — GPS fix and location information
- 📶 WIFI/TG — Wi-Fi and Telegram status
- 🌀 MPU6050 — Motion and accident-detection status
- 🍷 MQ-3 — Alcohol sensor status
- 📡 SIM800L — GSM status and network information
- 🚨 ACCIDENT — Accident and alert status
- 🔋 BATTERY — Battery monitoring information

**Controls:**
- Short touch: Move to the next page.
- Long press: Return to the HOME page.
- Automatic timeout: Return to HOME after 20 seconds without touch input.

---

## 📩 Emergency Notification Details

### SMS and Voice Call

The SIM800L handles SMS notifications and the emergency call workflow.

Configure the recipient numbers in the user configuration section of the Arduino sketch.

The firmware tracks SMS results and can retry messages that are confirmed as failed. Messages with an unknown final result are not automatically retried.

The emergency call is directed to the second configured SMS contact. The firmware includes a ring timeout and attempts to hang up approximately 10 seconds after detecting that the call has connected.

### Telegram Alert

When configured, the ESP32 connects to a 2.4 GHz Wi-Fi network and uses the Telegram Bot API to send the alert.

The notification can include configured driver and vehicle information, GPS coordinates when available, speed at impact when valid, and other event details.

A downloadable accident report is also generated as a `.txt` file.

If Wi-Fi, the bot token, or the chat ID remains a placeholder, Telegram is disabled while the other system functions can continue operating.

---

## 💻 Software Requirements

- Arduino IDE
- ESP32 board support package
- TinyGPSPlus library by Mikal Hart
- U8g2 library by olikraus

The sketch uses ESP32 core facilities including `WiFi`, `WiFiClientSecure`, `Wire`, and `HardwareSerial`.

Telegram communication is implemented directly through the Telegram Bot API, so a separate Telegram Arduino library is not required.

**Target configuration:** ESP32 DevKit / ESP32-WROOM with Arduino ESP32 Core 3.x.

---

## 🚀 Installation and Setup

### Step 1 — Install Arduino IDE

Install Arduino IDE and configure ESP32 board support.

### Step 2 — Install Required Libraries

Open **Tools → Manage Libraries** and install:

- `TinyGPSPlus`
- `U8g2`

### Step 3 — Open the Project

Open the `.ino` file in Arduino IDE.

### Step 4 — Configure Your Credentials

Find the `USER CONFIGURATION` section and replace the placeholders with your own values.

```cpp
#define WIFI_SSID      "YOUR_WIFI_SSID"
#define WIFI_PASSWORD  "YOUR_WIFI_PASSWORD"
#define BOT_TOKEN      "YOUR_BOT_TOKEN"
#define CHAT_ID        "YOUR_CHAT_ID"

#define SMS_NUMBER_1   "YOUR_FIRST_PHONE_NUMBER"
#define SMS_NUMBER_2   "YOUR_SECOND_PHONE_NUMBER"
```

Also update the driver, vehicle, and guardian details if you want them included in the notifications.

Use the international phone-number format supported by your GSM network. Keep private details out of public repositories.

### Step 5 — Configure the Telegram Bot

1. Create a Telegram bot using the official `@BotFather` account.
2. Obtain the bot token.
3. Find your Telegram user or group chat ID.
4. Start a conversation with your bot, or configure the intended group appropriately.
5. Enter the token and chat ID in the sketch.
6. Connect the ESP32 to a compatible 2.4 GHz Wi-Fi network.

Never commit a real bot token, Wi-Fi password, or private phone number to a public GitHub repository.

### Step 6 — Connect the Hardware

Follow the pin tables above. Check the common ground, supply voltages, UART connections, I²C wiring, and voltage-divider connections before powering the system.

### Step 7 — Upload the Sketch

Select the appropriate ESP32 board and serial port, then upload the code.

Open Serial Monitor at **115200 baud** to inspect initialization messages and system status.

### Step 8 — Test Before Use

Test each module independently, then test the complete system in a controlled environment.

Do not depend on this prototype as the sole means of accident detection or emergency communication.

---

## 🔐 Privacy and Security

Before publishing the project:

- Replace all credentials with placeholders.
- Remove private phone numbers and personal information.
- Regenerate any Telegram bot token that has been exposed.
- Keep Wi-Fi credentials and Telegram configuration in a private configuration file where practical.
- Do not publish private accident reports or GPS coordinates.
- Review the TLS configuration before deployment.

The current sketch leaves `TELEGRAM_ROOT_CA_PEM` empty by default. In this configuration, TLS encryption is used, but the server certificate is not verified. Configure certificate verification for stronger connection security.

---

## ⚠️ Limitations and Safety Notes

- This is an educational prototype, not a certified automotive safety system.
- Accident detection can produce false positives or miss an actual accident.
- GPS may be unavailable indoors, in tunnels, or in areas with poor satellite visibility.
- SMS and voice calls require a working SIM, network coverage, and an appropriate power supply.
- Telegram alerts require working Wi-Fi and valid bot configuration.
- The MQ-3 is a gas/alcohol-sensitive sensor and cannot establish a person's blood alcohol concentration.
- Battery percentage is an estimate and should be calibrated against the actual battery pack.
- A software alert system cannot replace a dedicated emergency button or a certified vehicle safety device.

---

## 🔮 Future Improvements

- 📱 Companion mobile application
- 🗺️ Map-based accident tracking
- ☁️ Cloud-based event history
- 🔋 Improved battery calibration and power management
- 🧪 Adjustable and validated accident-detection thresholds
- 🔒 Verified TLS and secure credential storage
- 🧰 Dedicated hardware emergency-stop and power protection
- 📊 Accident event logging and sensor-data visualization

---

## 🎯 Applications

- 🎓 School and college science exhibitions
- 🤖 Embedded systems and IoT learning
- 🚗 Road-safety research prototypes
- 📍 GPS tracking demonstrations
- 📡 GSM and Telegram notification experiments

---

## 👨‍💻 Author

**Sudhev A**

Electronics Engineering | Embedded Systems | Arduino | ESP32 | IoT | Robotics

🔗 GitHub: [@sudhev2309-rgb](https://github.com/sudhev2309-rgb)

---

## ⭐ Support

If you find this project useful for learning or experimentation, consider giving the repository a ⭐ on GitHub.

**Built with curiosity, electronics, and a passion for safer roads.** 🚀🛡️
