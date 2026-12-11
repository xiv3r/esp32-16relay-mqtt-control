## 1. Enabling MQTT

1. Open the web UI and go to **MQTT Settings**.
2. Set **MQTT Enabled** = `Enabled`.
3. Fill in:
   - **Broker Host** — IP address (e.g. `192.168.1.10`) or hostname. DNS lookup is supported.
   - **Broker Port** — default `1883`.
   - **Username / Password** — optional; leave empty for anonymous brokers.
   - **Client ID** — unique per device (default derived from MAC: `esp32relay-XXXXXX`).
   - **Base Topic** — default `esp32relay`. Trailing slashes are stripped automatically.
   - **Keep Alive** — `10`–`3600` seconds (default `60`).
   - **Retain State** — `Yes` to publish state/name with the MQTT retain flag.
4. Click **Save MQTT Settings**. The device reconnects automatically.

> MQTT requires a working WiFi station connection. If the station link drops, the client disconnects and retries with backoff (2 s → 30 s max) once WiFi returns.

---

## 2. Topic Map

With the default base topic `esp32relay`:

| Direction | Topic | Payload | Purpose |
|---|---|---|---|
| Device → Broker | `esp32relay/availability` | `online` / `offline` | Last-Will + connection status (retained) |
| Device → Broker | `esp32relay/relay/N/state` | `ON` / `OFF` | State of channel N (0–15), retained if enabled |
| Device → Broker | `esp32relay/relay/N/name` | text | Channel name, retained if enabled |
| Broker → Device | `esp32relay/relay/N/set` | `ON`, `OFF`, `TOGGLE`, `STATUS`, `1`, `0`, `TRUE`, `FALSE`, `OPEN`, `CLOSE` | Control channel N |
| Broker → Device | `esp32relay/relay/all/set` | same as above | Control all 16 channels |
| Broker → Device | `esp32relay/cmd` | `N:ACTION` or `all:ACTION` | Compact command form |

`N` is `0`–`15`. `all` (or `255`) targets every channel.

### Availability / Last Will

On connect the device publishes `online` to `esp32relay/availability` (retained). The broker is configured with a Last-Will of `offline` on the same topic, so a dropped connection is reflected immediately. Subscribe to this topic to know when the device is reachable.

### Startup behavior

Once CONNACK and SUBACK succeed, the device publishes:
- `availability` = `online`
- `relay/0/state` … `relay/15/state`
- `relay/0/name` … `relay/15/name`

---

## 3. Control Commands

### 3.1 Per-channel topic

Publish to `esp32relay/relay/5/set`:

| Payload | Effect |
|---|---|
| `ON`, `1`, `TRUE`, `OPEN` | Energize relay 5 |
| `OFF`, `0`, `FALSE`, `CLOSE` | De-energize relay 5 |
| `TOGGLE` | Flip relay 5 |
| `STATUS` | Re-publish `relay/5/state` |

All payload comparisons are **case-insensitive**.

### 3.2 Broadcast topic

Publish to `esp32relay/relay/all/set` with any of the above payloads to apply to all 16 channels (e.g. `TOGGLE` flips every relay).

### 3.3 Compact command topic

Publish to `esp32relay/cmd`:

```
<channel>:<ACTION>
```

Examples:
- `7:ON` — turn relay 7 on
- `all:OFF` — turn all relays off
- `3:TOGGLE`
- `all:STATUS` — republish all states

Channel token must be `all` or a number `0`–`15`. Action follows the same accepted keywords as above. Unknown actions are ignored silently.

### 3.4 State feedback

Every successful state change (including no-op re-assertions) republishes `<base>/relay/N/state` with `ON` or `OFF`. Retained publishing is controlled by the **Retain State** setting, which lets a new subscriber immediately receive the latest state.

---

## 4. Typical Broker Workflows

### 4.1 Home Assistant (MQTT switch)

```yaml
mqtt:
  switch:
    - name: "Relay 1"
      state_topic: "esp32relay/relay/0/state"
      command_topic: "esp32relay/relay/0/set"
      payload_on: "ON"
      payload_off: "OFF"
      availability_topic: "esp32relay/availability"
      payload_available: "online"
      payload_not_available: "offline"
      retain: true
```

### 4.2 Node-RED / generic client

- Subscribe: `esp32relay/relay/+/state`, `esp32relay/availability`
- Publish: `esp32relay/relay/3/set` → `TOGGLE`

### 4.3 CLI test with mosquitto

```bash
# watch all relay states
mosquitto_sub -h 192.168.1.10 -t 'esp32relay/relay/+/state' -v

# turn relay 0 on
mosquitto_pub -h 192.168.1.10 -t 'esp32relay/relay/0/set' -m 'ON'

# flip all relays
mosquitto_pub -h 192.168.1.10 -t 'esp32relay/relay/all/set' -m 'TOGGLE'

# compact form
mosquitto_pub -h 192.168.1.10 -t 'esp32relay/cmd' -m 'all:OFF'
```

---

## 5. Behavior Notes & Limits

- **QoS 0 only.** The firmware implements a minimal MQTT 3.1.1 client: CONNECT, SUBSCRIBE, PUBLISH (in/out), PINGREQ. Incoming QoS 1/2 publishes are accepted but not acknowledged, so use QoS 0 when publishing to the device.
- **No TLS.** Only plain TCP (`1883`) is supported.
- **Incoming payload size** is capped at 80 bytes; topic names at 127 bytes. Longer payloads are truncated.
- **Subscription filters** are `BASE/relay/+/set` and `BASE/cmd`. Wildcards deeper than one level are not matched.
- **Retained messages** from the broker are delivered as normal PUBLISH packets; the device processes them like any other command (e.g. a retained `ON` on `relay/0/set` will re-apply on reconnect — design your retained command topics accordingly, or avoid retaining commands).
- **Last Will** is always `offline` on `BASE/availability`, retained.
- **Reconnect**: exponential backoff starting at 2 s, capped at 30 s. Backoff resets to 2 s on a successful CONNACK. The client also drops and retries if no packet is received for `3 × keepalive` or the keepalive ping is unanswered.
- **Keepalive pings** are sent every `keepalive / 2` (minimum 15 s interval).
- **Name changes** via the web UI are published immediately to `BASE/relay/N/name` (retained if enabled).
- **Polarity changes** (Active High/Low) turn all relays OFF first, then republish all states.

---

## 6. Troubleshooting

| Symptom | Check |
|---|---|
| `MQTT Offline` pill in UI | Broker host/port, station WiFi connected, credentials |
| Commands ignored | Topic must exactly match `BASE/relay/N/set` or `BASE/cmd`; payload must be a supported keyword |
| No retained state on subscribe | Enable **Retain State** in MQTT Settings |
| Connection drops repeatedly | Broker keepalive too short vs. network latency; increase **Keep Alive** |
| `offline` retained after reboot | Normal — cleared when device reconnects and publishes `online` |
| Wrong channel numbering | Channels are zero-indexed in MQTT (`relay/0` = Relay 1 on the UI) |

---

## 7. Quick Reference Card

```
BASE = esp32relay                       (configurable)

SUBSCRIBE (device → you):
  BASE/availability                     online | offline
  BASE/relay/0..15/state                ON | OFF
  BASE/relay/0..15/name                 <text>

PUBLISH (you → device):
  BASE/relay/N/set                      ON OFF TOGGLE STATUS
  BASE/relay/all/set                    ON OFF TOGGLE STATUS
  BASE/cmd                              N:ACTION | all:ACTION

ACTIONS (case-insensitive):
  ON  = 1 = TRUE  = OPEN
  OFF = 0 = FALSE = CLOSE
  TOGGLE
  STATUS
```
