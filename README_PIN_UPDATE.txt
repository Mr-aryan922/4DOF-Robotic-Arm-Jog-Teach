ARM PHASE 1 — PIN MAP UPDATE

Updated for ESP32-WROOM-32 DevKit (38-pin), using the pin plan confirmed in chat.

J1 STEP=25, DIR=26, ENA=27
J2 STEP=13, DIR=14, ENA=23

J1 LOW switch=32, HIGH switch=33
J2 LOW switch=4, HIGH switch=17

PCA9685 SDA=18, SCL=19
Future FlySky iBUS RX reserved=16 (not configured/used by this firmware yet)

IMPORTANT:
- This update changes pin definitions only. It does not validate the electrical wiring.
- GPIO 18/19 were reported by the user as working with the same PCA9685.
- GPIO 4 and 17 are proposed for the J2 limit switches; verify the actual board pin labels and wiring.
- Keep motor and servo power disconnected while uploading and checking startup.
- Do not run HOME/JOG or servo commands until limit-switch operation, TB6600 input interface,
  servo voltage/current, driver enable polarity, and a hardware emergency stop have been checked.
- Firmware positions are commanded/open-loop estimates, not encoder feedback.
- This firmware has not been physically validated.
