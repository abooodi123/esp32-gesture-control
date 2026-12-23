# ESP32 Gesture Control over MQTT

Control a room with hand gestures. A small wearable streams its motion to a gateway, a neural network on the gateway recognizes the gesture, and the matching command goes out over MQTT.

**Built with:** C++ (Arduino), FreeRTOS, Edge Impulse, MQTT over TLS, UDP, ESP32-S3, ESP32-C3

<img src="docs/demo.webp" width="420" alt="A hand gesture made with the wearable on the wrist, then the room controller LED turning red, followed by a second gesture that turns it yellow">

*Two gestures and the LED color each one sets, in real time and without cuts between a gesture and its light. The room controller is seen over a video call. Recorded with an earlier version of the code. [Watch the video](docs/demo.mp4) (no sound).*

![Motion goes from the wearable to the gateway over UDP, and commands go to the room controller over MQTT](docs/overview.svg)

| Gesture | MQTT topic | Room controller LED |
|---|---|---|
| `toggle_light` | `home/room1/toggle_light` | White |
| `tv_toggle` | `home/room1/tv_toggle` | Blue |
| `extra` | `home/room1/extra` | Yellow |
| `emergency` | `home/room1/emergency` | Red |

The room controller is a prototype: it shows each command as an LED color instead of switching real appliances.

## Design

- **UDP for motion, MQTT for commands.** A lost motion sample does not matter, but a delayed one does, so the wearable uses UDP. Commands are rare and go through a broker.
- **Rolling window.** The gateway keeps the latest samples in a circular buffer and runs the model on it every 2 seconds.
- **Two cores.** On the gateway, core 0 handles the network while core 1 runs the model. Recognized gestures return to core 0 through a queue, so only one task uses the MQTT client.
- **Fewer false triggers.** A gesture counts only after two matching predictions in a row with at least 70% confidence, and it is sent once.

## The model

The gesture model was trained in Edge Impulse and runs entirely on the gateway. It looks at a window of about 3.5 seconds of motion (211 samples of linear acceleration and rotation rate on three axes each) and picks one of five labels: the four gestures above, or `idle`. Wavelet features are extracted from the window first, so the network itself stays at about 7 KB.

## Code

| Folder | Runs on | Libraries |
|---|---|---|
| [`wearable`](wearable) | CodeCell (ESP32-C3) | CodeCell |
| [`gateway`](gateway) | ESP32-S3 | PubSubClient, the exported gesture model |
| [`room_controller`](room_controller) | ESP32-S3 | PubSubClient, Adafruit NeoPixel |

## Build

These are Arduino sketches.

1. In each folder, copy `secrets.example.h` to `secrets.h` and enter your Wi-Fi and MQTT details.
2. For the gateway, install an Arduino library of the model, exported from Edge Impulse as `IoT_project_inferencing`. The library is not included, because Edge Impulse's terms do not allow redistributing it. The trained network itself is in [`model/gestures.tflite`](model/gestures.tflite). Choose the "Huge APP" partition scheme.
3. Upload the gateway first. It prints its IP address, which the wearable needs in `secrets.h`.
4. Upload the wearable and the room controller.

## Limitations

- MQTT traffic is encrypted, but the sketches do not verify the broker's certificate. Add its root certificate with `setCACert()` before real use.
- Motion packets on the local network are not encrypted.
