# Hardware configuration and operation

| Function | GPIO |
| --- | --- |
| MPU6050 SDA / SCL | 19 / 18 |
| microSD CS / SCK / MOSI / MISO | 10 / 6 / 7 / 2 |
| Push button / buzzer / LED | 4 / 5 / 3 |

The prototype uses a LILYGO TTGO T-OI PLUS board with an ESP32-C3, MPU6050 IMU, microSD module, active buzzer, BC547 NPN transistor, 1 kΩ base resistor, button, LED, and a nominal 3.7 V 16340 Li-ion battery. The MPU6050 communicates over I²C at 400 kHz with address 0x68 and is configured for ±16 g, ±1000 °/s, DLPF index 4 and nominal 50 Hz sampling. Both sensor and microSD module use 3V3. The active buzzer is switched by the BC547 low-side circuit; its positive terminal follows the board terminal marked 5V.

![Schematic](figures/hardware_schematic.png)

The schematic shows the circuit configuration documented in the thesis.

![Hardware design](figures/prototype_design.png)

![Waist placement design](figures/wearable_placement_design.png)

## Prototype

![Hardware implementation](figures/hardware_implementation_photo.png)

| Wearable prototype | Waist-mounted placement |
| :---: | :---: |
| <img src="figures/prototype_photo.png" alt="Wearable prototype" width="280"> | <img src="figures/waist_placement_photo.png" alt="Prototype mounted at the waist" width="280"> |

## Firmware operation

1. **Sensor calibration:** Open [sensor_calibration.ino](../firmware/sensor_calibration/sensor_calibration.ino). Follow Serial 115200 instructions and use the button to collect six stationary orientations. The offsets in the deployed programs record one research device's calibration configuration.
2. **Data logger:** Open [imu_data_logger.ino](../firmware/imu_data_logger/imu_data_logger.ino). A long press while idle cycles the label. A short press starts recording after a three-second delay or stops ongoing recording. The buffered samples are written to a CSV on microSD.
3. **Fall detection:** Open [fall_detection.ino](../firmware/fall_detection/fall_detection.ino), using the included `model_data.h` and `scaler.h`. After initialization and roughly two seconds of stillness, press and release the button to start/stop a session. The sensor task continuously updates the feature ring buffer. The inference task invokes the INT8 model after the initial full window and every 50 valid samples during active sessions. Alarm events control the buzzer and are recorded alongside inference events.

![Device inference flowchart](figures/device_inference_flowchart.png)

The device uses the log protocol identifier `deteksi_jatuh_v3`. The original CSV field names are supported by the analysis scripts.

## Verification limits

GPIO numbers are taken from the implementation and the reported schematic. The physical return path of the button, sensor wiring, AD0 configuration, differences among hardware units, and actual battery-only voltage at the terminal marked 5V remain incompletely verified. The compile checks described in [Verification](verification.md) do not include flashing or a new physical test.
