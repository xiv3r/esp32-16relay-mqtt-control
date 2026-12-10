## 1. What You Need

- ESP32 development board (any standard ESP32 with WiFi)
- 16-channel relay module (or 16 individual relays)
- 5V power supply for the relay module
- USB cable for flashing
- A computer with `arduino-cli` installed
- A phone, tablet, or computer with a web browser

---

## 2. Flash the Firmware

Open a terminal and run these commands one by one:

```
arduino-cli core install esp32:esp32
```

```
arduino-cli compile --fqbn esp32:esp32:esp32 .
```

```
arduino-cli upload --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 .
```

> On Windows the port looks like `COM3`, on macOS like `/dev/cu.usbserial-0001`. Replace the port in the last command to match yours.

After upload the board reboots automatically.

## 2.1 16 Channel Relay GPIO PIN connections
```
2x8CH  |  ESP32 38P
VCC _____ 5V
IN8 _____ GPIO23  Relay 1
IN7 _____ GPIO32  Relay 2
IN6 _____ GPIO33  Relay 3
IN5 _____ GPIO25  Relay 4
IN4 _____ GPIO26  Relay 5
IN3 _____ GPIO27  Relay 6
IN2 _____ GPIO14  Relay 7
IN1 _____ GPIO13  Relay 8
GND _____ GND

VCC _____ 5V
IN1 _____ GPIO1   Relay 9  (TX)
IN2 _____ GPIO3   Relay 10 (RX)
IN3 _____ GPIO19  Relay 11
IN4 _____ GPIO18  Relay 12
IN5 _____ GPIO5   Relay 13
IN6 _____ GPIO4   Relay 14
IN7 _____ GPIO2   Relay 15
IN8 _____ GPIO15  Relay 16
GND _____ GND
```

---

## 3. First Connection (Access Point Mode)

On first boot the board creates its own WiFi network.

1. On your phone or computer, open WiFi settings.
2. Connect to the network named **`ESP32_16CH_RELAY`**.
3. Enter the password **`12345678`**.
4. A captive portal page may open by itself. If it does not, open a browser and go to:

```
http://192.168.4.1
```

You are now on the dashboard.

---

## 4. Dashboard Page

The dashboard shows live device information:

- **Uptime** — how long the board has been running
- **Free Heap** — available memory
- **WiFi Mode** — Station, Access Point, or both
- **Station IP** — the IP address on your home network (if connected)
- **Signal** — WiFi strength in dBm
- **MQTT** — broker connection status
- **Active Relays** — how many relays are currently ON
- **Hostname** — the device name on your network

Below the cards is a **Relay Overview** grid with a toggle switch for every channel. Tap a switch to turn that relay ON or OFF instantly.

---

## 5. Relay Control Page

Open **Relay Control** from the left menu.

- Each relay has a card with its number, name, GPIO pin, and current state.
- Tap **ON** to turn that relay on.
- Tap **OFF** to turn that relay off.
- Use **All ON** or **All OFF** at the top to switch every channel at once.
- **Double tap the relay name** to open a rename dialog. Type a new name (up to 23 characters) and press **Save**.

Names are saved permanently and also published to MQTT.

---

## 6. Relay Settings Page

Open **Relay Settings** from the left menu.

- The table lists all 16 channels with their name, current GPIO, and test buttons.
- **HIGH** and **LOW** buttons let you manually drive that channel for testing.
- The **GPIO** dropdown lets you reassign a channel to a different pin.
  - Only the allowed pins are listed: 23, 32, 33, 25, 26, 27, 14, 13, 1, 3, 19, 18, 5, 4, 2, 15.
  - A pin already used by another relay cannot be selected.
  - GPIO0 is reserved for the BOOT button and never appears.
- **Restore Default GPIO Map** puts every channel back to its factory pin.

Changes take effect immediately and are saved to flash.

---

## 7. WiFi Station Page

Open **WiFi Station** from the left menu.

1. Set **Station Enabled** to **Enabled** to join your home WiFi.
2. Set a **Hostname** (letters, digits, and hyphens only). This is how the device appears on your network.
3. Tap **Scan Networks** to see nearby WiFi networks. Tap any result to fill in the SSID field.
4. Enter the **SSID** and **Password** of your home WiFi.
5. Tap **Save Station Settings**.

After a short delay the board reconnects. The dashboard shows the new Station IP when connected.

> You can reach the device at `http://<hostname>.local` or at the IP address shown on the dashboard.

---

## 8. WiFi Access Point Page

Open **WiFi Access Point** from the left menu.

- **Access Point Enabled** — turn the board's own hotspot on or off.
- **AP SSID** — the network name (default `ESP32_16CH_RELAY`).
- **AP Password** — at least 8 characters, or leave empty for an open network (default `12345678`).
- **Channel** — WiFi channel 1 to 13 (default 6).
- **Hidden** — hide the network from scans.

Tap **Save Access Point Settings** to apply.

> The Access Point always uses the address `192.168.4.1`. Every web request on the AP is redirected there, so the captive portal works on phones and laptops.

---

## 9. MQTT Settings Page

Open **MQTT Settings** from the left menu.

Fill in:

- **MQTT Enabled** — turn MQTT support on
- **Broker Host** — IP address or hostname of your MQTT broker (for example `192.168.1.10`)
- **Broker Port** — usually `1883`
- **Username** and **Password** — if your broker requires them
- **Client ID** — unique name for this device on the broker
- **Base Topic** — the topic prefix (default `esp32relay`)
- **Keep Alive Seconds** — heartbeat interval, 10 to 3600
- **Retain State** — keep the last state on the broker so new subscribers see it immediately

Tap **Save MQTT Settings**.

### MQTT Topics

Assuming base topic `esp32relay`:

| Topic | Direction | Payload |
|---|---|---|
| `esp32relay/availability` | Device publishes | `online` / `offline` |
| `esp32relay/relay/0/state` | Device publishes | `ON` / `OFF` |
| `esp32relay/relay/0/name` | Device publishes | The relay name |
| `esp32relay/relay/0/set` | You publish | `ON`, `OFF`, `TOGGLE`, `STATUS` |
| `esp32relay/cmd` | You publish | `0:ON`, `all:OFF`, `3:TOGGLE` |

Relay numbers run from `0` to `15`.

Examples:

```
mosquitto_pub -h 192.168.1.10 -t esp32relay/relay/5/set -m ON
```

```
mosquitto_pub -h 192.168.1.10 -t esp32relay/cmd -m all:OFF
```

---

## 10. System Page

Open **System** from the left menu.

- **Firmware**, **Uptime**, **Free Heap**, and **Config Revision** give a snapshot of the device.
- **Restore Relay State After Reboot** — when enabled, the state of every relay is remembered and restored on power up. The state is written to flash at most once per hour to protect the flash memory.
- **Reboot Device** — restarts the board with the current settings.
- **Factory Reset** — erases every setting, restores defaults, and reboots.

---

## 11. Factory Reset With the BOOT Button

At any time, without a browser:

1. Locate the **BOOT** button on your ESP32 board (usually labelled BOOT or IO0).
2. **Press and hold for 5 seconds**.
3. Release.

The device erases all settings, restores factory defaults (`ESP32_16CH_RELAY` / `12345678` access point), and reboots.

---

## 12. Mobile and Desktop Use

The web interface works the same on both:

- **Desktop** — the left sidebar is always visible.
- **Mobile** — tap the ☰ button at the top left to open the settings menu. Tap outside the menu to close it.

All pages are reachable from the same left side menu on both layouts.

---

## 13. Quick Troubleshooting

**Cannot see the `ESP32_16CH_RELAY` network**
- Press the reset button on the board once.
- Make sure the Access Point is enabled on the Access Point page.

**Connected to AP but no page opens**
- Type `http://192.168.4.1` directly in the browser.
- Turn off mobile data on your phone while using the portal.

**Cannot reach the device after joining home WiFi**
- Look at the **Station IP** on the dashboard and use that address.
- Check that the hostname contains only letters, digits, and hyphens.

**Relays do nothing**
- Check relay module power. The relay coils need their own 5V supply.
- Verify the GPIO assignment on the Relay Settings page.
- Test with the **HIGH** and **LOW** buttons on the Relay Settings page.

**MQTT not connecting**
- Confirm the broker host, port, username, and password.
- Check that the board is connected to WiFi in Station mode.
- Open the MQTT page and confirm the fields are saved; the dashboard shows MQTT status live.

**Forgot the settings**
- Hold the BOOT button for 5 seconds to reset to factory defaults.

---

## 14. Default Values Reference

| Setting | Default |
|---|---|
| Access Point SSID | `ESP32_16CH_RELAY` |
| Access Point password | `12345678` |
| Access Point IP | `192.168.4.1` |
| Hostname | `esp32-relay` |
| MQTT base topic | `esp32relay` |
| MQTT port | `1883` |
| MQTT keep alive | `60` seconds |
| Relay GPIOs | 23, 32, 33, 25, 26, 27, 14, 13, 1, 3, 19, 18, 5, 4, 2, 15 |
| Relay names | `Relay 1` … `Relay 16` |

---
