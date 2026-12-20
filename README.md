# TinyML Fall Detection on ESP32-C3

A wearable fall detection prototype using a Complementary Filter (CF) and a one-dimensional convolutional neural network (1D-CNN). The system processes motion signals from an MPU6050 sensor locally on an ESP32-C3, activates a buzzer when the fall alarm criteria are met, and records inference and alarm events to a microSD card when logging is active.

This repository accompanies the undergraduate thesis *Sistem Deteksi Jatuh Berbasis TinyML Menggunakan Complementary Filter dan 1D-CNN pada ESP32-C3* by Safitra Rahmaddillah, Computer Engineering, Universitas Brawijaya.

| Wearable prototype | Waist-mounted placement | Hardware implementation |
| :---: | :---: | :---: |
| <img src="docs/figures/prototype_photo.png" alt="Wearable fall detection prototype" width="240"> | <img src="docs/figures/waist_placement_photo.png" alt="Prototype mounted at the waist" width="240"> | <img src="docs/figures/hardware_implementation_photo.png" alt="Prototype hardware components" width="240"> |

## System architecture

![System architecture](docs/figures/system_architecture.png)

- **Data acquisition:** six inertial channels sampled at a nominal 50 Hz.
- **Feature extraction:** six raw channels (raw6) or nine channels (raw6+CF), with CF providing three components of a vertical-reference vector.
- **Model evaluation:** 1D-CNN with four-fold leave-one-subject-out (LOSO) cross-validation.
- **Deployment:** full-integer INT8 quantization and local inference on ESP32-C3 with TensorFlow Lite Micro.
- **Decision and alarm:** 100-sample windows, 50-sample inference stride, classification threshold of 0.50, one positive prediction required for alarm activation, and a five-second alarm cooldown.

## Hardware

| Component | Description |
| --- | --- |
| Microcontroller | LILYGO TTGO T-OI PLUS (ESP32-C3) |
| Motion sensor | MPU6050 |
| Storage | microSD card |
| User interface | Push button, LED and active buzzer |
| Power supply | 16340 Li-ion battery |
| Placement | Perfboard-mounted prototype on a waist belt |

![Hardware schematic](docs/figures/hardware_schematic.png)

See [hardware and operation](docs/hardware.md) for wiring, calibration, and device operation.

## Repository structure

```text
tinyml-fall-detection-esp32c3/
├── docs/                       Documentation and figures
├── firmware/
│   ├── sensor_calibration/     IMU calibration sketch
│   ├── imu_data_logger/         Sensor data acquisition sketch
│   └── fall_detection/          Inference sketch and model headers
├── models/                     Trained Keras and INT8 TFLite models
├── notebooks/                  Data processing, training and evaluation
├── results/                    Aggregate experimental results and plots
├── scripts/                    Device-test analysis and visualization
├── .gitignore
├── README.md
└── requirements.txt
```

## Model development

The study collected 304 IMU recordings from four student participants: 280 simulated falls and 24 daily activity recordings. Segmentation produced 5,696 windows (1,400 FALL and 4,296 ADL), each containing 100 samples. FALL windows were selected around estimated impact points, whereas ADL windows were constructed using a sliding window.

The two input configurations were evaluated using LOSO cross-validation with standardization parameters derived from the training data of each fold. The final nine-channel model was trained on the complete window dataset and converted to INT8 for deployment.

![1D-CNN architecture](docs/figures/cnn_architecture.png)

| Model artifact | File |
| --- | --- |
| Keras model | [fall_detection_cnn_cf.keras](models/fall_detection_cnn_cf.keras) |
| INT8 TFLite model | [fall_detection_cnn_cf_int8.tflite](models/fall_detection_cnn_cf_int8.tflite) |
| Embedded model | [model_data.h](firmware/fall_detection/model_data.h) |
| Scaling and quantization parameters | [scaler.h](firmware/fall_detection/scaler.h) |

## Experimental results

### Model classification (LOSO)

| Input | Accuracy | Precision | Recall | F1 score | FPR |
| --- | ---: | ---: | ---: | ---: | ---: |
| raw6 | 99.28% | 97.71% | 99.50% | 98.57% | 0.79% |
| raw6+CF | 99.47% | 98.27% | 99.71% | 98.96% | 0.61% |

The values are means across four LOSO folds. Adding CF features yielded small favorable differences in the reported mean metrics. These differences are descriptive; their robustness to repeated training with different random seeds was not established.

![Pooled LOSO confusion matrices](results/figures/loso_confusion_matrix.png)

### On-device evaluation

The deployed INT8 model occupies 17,856 bytes. Keras and INT8 class decisions agreed on all 2,000 sampled windows from the final training set at a threshold of 0.50. This is a conversion consistency check, not an independent accuracy evaluation.

| Metric | Observed result |
| --- | ---: |
| Fall trials detected | 60/60 (100%) |
| ADL positive predictions | 0/423 inferences (0% FPR) |
| ADL false alarms | 0 over 419 seconds (inference timestamp span) |
| Recorded inference events | 901 |
| Mean inference execution time | 17.89 ms |
| Session-level accuracy (descriptive) | 64/64 (100%) |

![Inference execution time distribution](results/figures/inference_time_distribution.png)

Aggregate results are available in [results/](results/), including the [device test summary](results/device_test_summary.json), [session-level confusion matrix](results/session_confusion_matrix.csv), and [inference timing statistics](results/inference_timing_statistics.csv).

### Limitations

- LOSO evaluates individual windows, while device testing evaluates falls per trial and ADL per inference. These results are not directly interchangeable.
- Data were collected from four participants under a controlled protocol. ADL coverage and observation duration were limited; zero observed false positives does not establish a zero false-positive rate in general use.
- FALL windows in the dataset were selected using estimated impact points without independent impact annotations. Continuous device inference operates under different conditions.
- Inference execution time does not represent the complete time from a fall event to physical alarm activation.
- The prototype was evaluated using simulated falls and is not clinically validated for older adults.

## Getting started

### Firmware

The verified compilation environment used Arduino CLI 1.6.0, Arduino-ESP32 3.3.0, and the board identifier `esp32:esp32:ttgo-t-oi-plus`.

```sh
arduino-cli core install esp32:esp32@3.3.0
arduino-cli compile --fqbn esp32:esp32:ttgo-t-oi-plus firmware/sensor_calibration
arduino-cli compile --fqbn esp32:esp32:ttgo-t-oi-plus firmware/imu_data_logger
arduino-cli compile --fqbn esp32:esp32:ttgo-t-oi-plus firmware/fall_detection
```

The inference sketch includes the trained model and its scaling parameters. Retraining is not required to compile the supplied firmware. See [verification and dependencies](docs/verification.md) for the tested environment and verification scope.

### Python and notebook

Python 3.12.2 was used for host-side verification. To set up a local environment on Windows:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m jupyter lab
```

Open [fall_detection_cnn_cf.ipynb](notebooks/fall_detection_cnn_cf.ipynb). The default dataset directory is `data/primary/` and can be changed using `FALL_DATASET_DIR`. Generated outputs are stored in `runs/` by default. The original training environment was not fully reconstructed; [requirements.txt](requirements.txt) documents the available dependency information.

### Device-test analysis

The scripts require compatible, authorized session registers and device logs.

```sh
python -B scripts/analyze_device_tests.py --register path/to/register.csv --logs path/to/logs --output runs/device_analysis
python -B scripts/plot_inference_time.py --inference runs/device_analysis/inference_events.csv --output runs/device_figures
```

## Data availability

The original IMU dataset, device-test logs, participant-level data, individual predictions, and participant-derived test vectors are not distributed in this repository. The source code, trained models, documentation, and aggregate results are provided to support inspection of the research implementation. Independent reproduction of the original training and evaluation requires access to the underlying data.

For the input formats and analysis protocol, refer to:

- [Data access and format](docs/data_access.md)
- [Research methodology](docs/methodology.md)
- [Hardware and operation](docs/hardware.md)
- [Verification and dependencies](docs/verification.md)
