# Smart Remote Patient Monitoring System

ESP32 remote patient monitoring system built with FreeRTOS, MQTT and Adafruit IO, simulated in Wokwi.

## Live links
- Wokwi simulation: https://wokwi.com/projects/483652673751838721
- Medical Staff Dashboard: https://io.adafruit.com/Medical_account/dashboards/medica-staff-dashboard
- Facility Dashboard: https://io.adafruit.com/Facility_account/dashboards/facility-dashboard

## Features
1. **Multi-sensor FreeRTOS design:** separate tasks for vitals, blood pressure, environment, alerts, button, control, MQTT and display, with priority-based scheduling. Queues, a semaphore and mutexes share data safely, and a 15 s watchdog restarts the system if a task hangs.
2. **Dual-role dashboards:** the Medical account shows heart rate, SpO2, body temperature and blood pressure. The Facility account shows room temperature, oxygen level and AQI. Each has alert and summary feeds, and averages are published every 2 minutes.
3. **Medication dosage control:** a 0-100 mg/hr slider. The dose rises by at most 10 every 2 s, and doses above 80 need the CONFIRM button within 20 s. Critical levels trigger the red LED and buzzer.
4. **Bed elevation control:** the servo moves smoothly between 0 and 90 degrees. Presets: Sleeping 10, Breathing 45, Emergency 90. The bed also moves automatically when SpO2 is low.
5. **Adaptive sampling rate:** slider from 5 to 60 s. Setting 0 selects AUTO mode (5 s when vitals are abnormal, 30 s when stable).
6. **Offline detection and sync:** states ONLINE, DEGRADED and OFFLINE. Wi-Fi and MQTT failures have different buzzer patterns. Readings are buffered while offline and synced after reconnecting.

## Hardware (simulated)
ESP32, SSD1306 OLED, DHT22, servo motor, buzzer, red and green LEDs, potentiometers, confirm button and a network test button.

## How to run
1. Open the Wokwi link above.
2. Create your own Adafruit IO feeds and put your usernames and keys in `sketch.ino`.
3. Click Start and use the dashboard controls.

## Screenshots
![Medical dashboard](01-medical-dashboard.png)
![Facility dashboard](02-facility-dashboard-sync.png)
![Medical alert](03-medical-alert.png)
![Facility alert](04-facility-alert.png)
![Medical summary](05a-medical-summary-avg.png)
![Facility summary](05b-facility-summary-avg.png)
![Wokwi circuit](06-wokwi-circuit.png)
![OLED normal](07-oled-normal.png)
![Dose confirmation](08-oled-confirm-dose.png)
![Bed at 45 degrees](09-bed-45-degrees.png)
![30 s sampling](10a-sampling-30s.png)
![5 s sampling](10b-sampling-5s.png)
![Offline](11-oled-offline.png)
![Degraded](12-oled-degraded.png)
![Watchdog restart](14-watchdog-restart.png)

## Limitations
- The offline buffer is in RAM, holds 120 readings per account and is lost on reboot.
- Adafruit IO limits the data rate, so not every sample is uploaded.
- - Demo video and files: https://drive.google.com/drive/folders/1lGcAIigNcDEik9Npk98of3hO0_jttAoY?usp=sharing
