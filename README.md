# smart-remote-patient-monitor
ESP32 remote patient monitoring system with FreeRTOS, MQTT and Adafruit IO
# Smart Remote Patient Monitoring System

ESP32 remote patient monitoring system built with FreeRTOS, MQTT and Adafruit IO, simulated in Wokwi.

## Live links
- Wokwi simulation: https://wokwi.com/projects/483652673751838721
- Medical Staff Dashboard: https://io.adafruit.com/Medical_account/dashboards/medica-staff-dashboard?kiosk=true
- Facility Dashboard: https://io.adafruit.com/Facility_account/dashboards/facility-dashboard?kiosk=true

## Features
1. **Multi-sensor FreeRTOS design:** separate tasks for vitals, blood pressure, environment, alerts, button, control, MQTT and display, with priority-based scheduling. Queues, a semaphore and mutexes share data safely, and a 15 s watchdog restarts the system if a task hangs.
2. **Dual-role dashboards:** the Medical account shows heart rate, SpO2, body temperature and blood pressure. The Facility account shows room temperature, oxygen level and AQI. Each has alert and summary feeds, and averages are published every 2 minutes.
3. **Medication dosage control:** a 0-100 mg/hr slider. The dose rises by at most 10 every 2 s, and doses above 80 need the CONFIRM button within 20 s. Critical levels trigger the red LED and buzzer.
4. **Bed elevation control:** the servo moves smoothly between 0 and 90 degrees. Presets: Sleeping 10, Breathing 45, Emergency 90. The bed also moves automatically when SpO2 is low.
5. **Adaptive sampling rate:** slider from 5 to 60 s. Setting 0 selects AUTO mode (5 s when vitals are abnormal, 30 s when stable).
6. **Offline detection and sync:** states ONLINE, DEGRADED and OFFLINE with different buzzer patterns. Readings are buffered in a queue while offline and synced after reconnecting, using exponential backoff.

## Hardware (simulated)
ESP32, SSD1306 OLED, DHT22, servo motor, buzzer, red and green LEDs, potentiometers for vitals, confirm button and a network test button.

## How to run
1. Open the Wokwi link above.
2. Create your own Adafruit IO feeds and replace `MED_KEY` and `FAC_KEY` in `sketch.ino` with your own keys.
3. Click Start and use the dashboard controls.

## Screenshots
![Medical dashboard](01-medical-dashboard.png)
![Facility dashboard](02-facility-dashboard..png)
![OLED](03-oled..png)
![Serial normal](04-serial-normal..png)
![Dose confirm](05-dose-confirm.png)
![Offline buffer](06-offline-buffer.png)
![Watchdog](07-watchdog.png)

## Limitations
- The offline buffer is in RAM, holds 120 readings per account and is lost on reboot.
- Adafruit IO's free tier limits uploads to one every 10 seconds.
