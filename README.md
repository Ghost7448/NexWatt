# NexWatt — Smart Room Energy Management

Live dashboard for the NexWatt room unit (ESP32, Wokwi), Team 302217.

The dashboard is static: no server, no database, no accounts. It reads the room
over MQTT on WebSocket and publishes control commands back on a second topic.

## The link

| | |
|---|---|
| Broker (dashboard, WSS) | `wss://broker.hivemq.com:8884/mqtt` |
| Broker (sketch, TCP) | `broker.hivemq.com:1883` |
| Telemetry topic | `nexwatt/302217/telemetry` |
| Command topic | `nexwatt/302217/command` |
| Status topic | `nexwatt/302217/status` |
| Payload | one JSON document per second |

Both sides must use the same broker and the same two topics. The dashboard can
change them on **Settings → System** without touching the code; the sketch has
them at the top, under `MQTT link`.

## Run it

Open `index.html`, or serve the folder:

```
python3 -m http.server 8000
```

Nothing is invented. With no telemetry the page shows Unknown everywhere and a
strip naming the topic; values are never filled in to look alive. Freshness
follows the cadence actually observed: the link goes stale after
max(4 s, 2.5 x the median gap between documents), capped at 30 s, and the
readings clear after max(15 s, 2.5 x that window), capped at 90 s. A simulator
running at a fraction of real time therefore stays connected, while a stream
that really stops still goes stale and then offline. The age shown is always the
true age of the last document.

## The device

`sketch/nexwatt.ino` is the Wokwi sketch: PIR on GPIO27, presence test input on
GPIO32, fault input on GPIO33, lux on GPIO34, power on GPIO35, DS18B20 on
GPIO26, servo on GPIO13, IR LED on GPIO4, status LED on GPIO2.

Paste it into the Wokwi project, add the **PubSubClient** library, and start the
simulation. Wokwi's network is `Wokwi-GUEST` and takes no password; on real
hardware only `WIFI_SSID` and `WIFI_PASS` change.

### The connect path, as run in the simulator

The simulator has normal internet access on its default (Public) gateway; the
Private Wokwi IoT Gateway is a paid feature and is not needed. Two details of
the MQTT connect were needed to get it publishing:

- `WiFi.begin(ssid, pass, 6)` pins the channel, which skips a slow scan.
- The broker hostname is resolved with `WiFi.hostByName()` and the IP is handed
  to `mqtt.setServer()`. With the hostname string, PubSubClient's own resolve
  did not complete inside the simulator; with the resolved IP it connects.

`mqtt.setBufferSize(1400)` must run before `mqtt.connect()` and the socket
timeout is set to 8 s. The MQTT client id is `nexwatt-302217-esp32` plus a
random number drawn at boot: Wokwi gives every simulation the same default WiFi
MAC, so an id built from the chip would be identical in every run and two
simulations would disconnect each other. The serial monitor from a working run:

```
[00:00:09.095] MQTT wifi=3 ip=10.10.0.2 dns=18.195.105.41 heap=228512
[00:00:09.500] MQTT ip 10.10.0.2 -> connected to broker.hivemq.com, publishing on nexwatt/302217/telemetry
```

`wifi=3` is `WL_CONNECTED`. The same simulator reached the broker's TCP port
before any sketch code was involved: `TCP broker.hivemq.com:1883 -> CONNECTED
in 961 ms`.

The sketch publishes the same JSON line it already printed on the serial port,
and it listens on the command topic:

```json
{"device":"light","action":"off"}
{"device":"ac","action":"on"}
{"device":"mode","action":"manual"}
```

Those run through the same functions the serial commands use, so the automation,
the health model and the logs behave exactly as they do locally.

## What the dashboard shows

- **Overview** — room state, the four main readings, both devices, alerts.
- **Room Monitoring** — how PIR and mmWave combine into one occupancy decision,
  sensor health table, temperature history.
- **Device Control** — requested and confirmed state kept apart; a command is
  only "confirmed" when the device's own telemetry says so.
- **Energy Analytics** — voltage, current, power, energy, and a trend built from
  the documents received since the page was opened.
- **Activity Log** — occupancy, control, connection and system events.
- **Settings** — dark/light/system themes, eight accents, English and Arabic
  (full RTL), broker and topic settings, the firmware's thresholds, diagnostics.
- **Help Center** — how the link works and what to check when it goes quiet.

## Notes

- Themes and link settings persist in `localStorage`.
- Animation respects `prefers-reduced-motion`, and there is an in-app switch.
- The broker is public: anyone who knows the topic can read it and publish to
  it. For anything beyond coursework, use a private broker with credentials.
- The charts hold two hours of samples in memory. A reload starts a new buffer.

## If the page stays Offline

The page then shows Offline and the strip names the topic, which is the honest
reading: no data arrived. Check the device side first: the serial monitor should
print the two `MQTT` lines above. If it does not, the sketch has not reached the
broker and no dashboard setting will fix that.

If the sketch is publishing and the page is still offline, the network in front
of the browser is most likely blocking outbound WebSocket on the broker's port
(campus WiFi in particular does this) even when ordinary web traffic works.

Two ways out, neither of which needs a code change:

1. Change the broker on **Settings → System**. Any broker that offers MQTT over
   WebSocket works, for example `wss://broker.emqx.io:8084/mqtt` or
   `wss://mqtt.eclipseprojects.io:443/mqtt`. Use the same host in the sketch and
   change the topic there too.
2. Or try another network. The public HiveMQ broker listens on 8884 for WebSocket.

The public brokers are shared and unauthenticated: anyone who knows the topic
can read it and publish to it. For anything beyond coursework, run a broker with
credentials.
