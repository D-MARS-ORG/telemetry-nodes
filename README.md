# telemetry-nodes

Firmware for the ESP32 sensor nodes of the [D-MARS](https://www.d-mars.org) habitat, a simulated Mars base. Each node measures the climate and air quality around it and sends the readings over MQTT.

```
telemetry-nodes (ESP32)  →  telemetry-base-station (MQTT)  →  Firebase  →  openmct-dmars (dashboard)
```

See [telemetry-base-station](https://github.com/D-MARS-ORG/telemetry-base-station) for the receiving side, and the [live demo](https://d-mars-org.github.io/openmct-dmars/) for mission data in the dashboard.

## Nodes

| Folder | Sensors | Measurements |
|---|---|---|
| `telemetry_mqtt_node_v1_client` | BME280, SGP30 | Temperature, humidity, pressure, approximate altitude, TVOC, eCO2, raw H2, raw ethanol |
| `telemetry_mqtt_temperature_client` | Analog temperature sensor on pin 32 | Temperature |

Both send about every 30 seconds, and restart after 5 failed connections to the broker.

## Message format

One message per measurement, on the topic `D-MARS/telemetry`:

```json
{
  "location": "Laboratory",
  "node_id": "417fa14f-c213-4255-92a4-49d766ede1de",
  "data_type": "Temperature",
  "measurement_unit": "Celsius",
  "value": 20.2
}
```

## Set up a node

1. In the Arduino IDE, install ESP32 board support and the `PubSubClient` library. The v1 node also needs `Adafruit BME280`, `Adafruit SGP30` and `Adafruit Unified Sensor`.
2. At the top of the sketch, set the WiFi name and password, `MQTT_CLIENT_NAME`, `LOCATION` and the node IDs. The v1 node uses one UUID per measurement. Don't commit the real values.
3. In the sketch, set `my_broker` and the port to match your base station. The default is `192.168.1.10:9999`.
4. Upload it, then open the serial monitor at 115200 baud to check the readings.

## Good to know

- eCO2 is an estimate that the SGP30 calculates from other gases. It is not a direct CO2 measurement.
- The v1 node sends raw H2 and ethanol labelled `ppm`, but they are raw sensor signals, not concentrations.
