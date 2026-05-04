# HoloOcean AcousticBeaconSensor Message Types

This note targets HoloOcean 2.2.x, verified locally with HoloOcean 2.2.2. The API documentation for `AcousticBeaconSensor` and `send_acoustic_message()` is here:

- HoloOcean 2.2.2 Acoustic Beacon: <https://byu-holoocean.github.io/holoocean-docs/v2.2.2/sensors/sensors/acoustic-beacon-sensor.html>
- HoloOcean 2.2.2 sensor API: <https://byu-holoocean.github.io/holoocean-docs/v2.2.2/holoocean/sensors.html#holoocean.sensors.AcousticBeaconSensor>
- HoloOcean 2.2.2 environment API: <https://byu-holoocean.github.io/holoocean-docs/v2.2.2/holoocean/environments.html#holoocean.environments.HoloOceanEnvironment.send_acoustic_message>

Use `env.send_acoustic_message(id_from, id_to, msg_type, msg_data)` to transmit between `AcousticBeaconSensor` instances. The `msg_data` payload can be any Python object; for reproducible demos in this repository, use a JSON string.

Important: `MSG_RESP`, `MSG_RESPU`, and `MSG_RESPX` are response messages. Do not send `MSG_RESPX` as the first packet when measuring a request/response exchange. Send `MSG_REQX` and wait for the associated `MSG_RESPX`.

The measured delay between sending `MSG_REQX` and receiving `MSG_RESPX` is a measured message delay or round-trip response delay. It can include acoustic propagation delay, simulator tick discretization, internal message scheduling, response handling, and Python-side parsing.

## Message Table

| Type | Kind | Represents | Returned sensor data | Geometry returned | Typical use |
|---|---|---|---|---|---|
| `OWAY` | One-way | Simple one-way acoustic payload. | `["OWAY", from_sensor, payload]` | None | Send data when no acknowledgement or geometry is needed. |
| `OWAYU` | One-way | One-way payload with bearing from receiver to transmitter. | `["OWAYU", from_sensor, payload, azimuth, elevation]` | Azimuth, elevation | Send data and estimate bearing without a response. |
| `MSG_REQ` | Request | Request packet that automatically triggers `MSG_RESP`. | `["MSG_REQ", from_sensor, payload]` at the receiver | None | Basic request/response timing without geometry. |
| `MSG_RESP` | Response | Response associated with `MSG_REQ`. | `["MSG_RESP", from_sensor, payload]` at the original requester | None | Acknowledge `MSG_REQ`. In HoloOcean 2.2.2's implementation, the automatic response payload is `None`. |
| `MSG_REQU` | Request | Request packet that automatically triggers `MSG_RESPU`; receiver also gets bearing. | `["MSG_REQU", from_sensor, payload, azimuth, elevation]` | Azimuth, elevation | Request/response when the receiver needs bearing to the requester. |
| `MSG_RESPU` | Response | Response associated with `MSG_REQU`; requester gets bearing and range. | `["MSG_RESPU", from_sensor, payload, azimuth, elevation, range]` | Azimuth, elevation, range | Request/response ranging when depth is not needed. |
| `MSG_REQX` | Request | Extended request packet that automatically triggers `MSG_RESPX`; receiver gets bearing and depth. | `["MSG_REQX", from_sensor, payload, azimuth, elevation, depth]` | Azimuth, elevation, depth | Extended acoustic request when the receiver should see bearing/depth and the requester should receive extended response geometry. |
| `MSG_RESPX` | Response | Extended response associated with `MSG_REQX`; requester gets bearing, range, and depth. | `["MSG_RESPX", from_sensor, payload, azimuth, elevation, range, depth]` | Azimuth, elevation, range, depth | Main choice for cooperative ranging demos and logging range/depth fields at the requester. |

## Configuration Notes

`AcousticBeaconSensor` supports these configuration values:

- `id`: explicit beacon ID. For two vehicles, use IDs `0` and `1`.
- `CheckVisible`: if true, line-of-sight visibility is checked before delivery.
- `MaxDistance`: maximum acoustic communication distance in meters.
- `DistanceSigma` or `DistanceCov`: scalar noise setting applied to the distance check.

When `MaxDistance` is exceeded or visibility fails, the expected script-side behavior is no matching response before the request timeout. Log this as a timeout rather than as a decoded `MSG_RESPX`.
