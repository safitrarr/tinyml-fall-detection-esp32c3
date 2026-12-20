# Verification and dependencies

Verification covered firmware compilation, notebook code and path handling, model integrity, device-test analysis, and visualization outputs. The checks did not involve retraining or requantizing the model.

## Arduino environment

- Arduino CLI 1.6.0.
- Arduino-ESP32 core 3.3.0.
- FQBN `esp32:esp32:ttgo-t-oi-plus`.
- Wire, SPI, SD and TensorFlow Lite Micro use the board core environment. No separate model-generation step is needed for the compiled inference sketch.

| Sketch | Program storage / available | Global RAM / available | Compile result |
| --- | ---: | ---: | --- |
| sensor_calibration | 319,672 / 1,310,720 bytes | 12,896 / 327,680 bytes | Passed |
| imu_data_logger | 381,688 / 1,310,720 bytes | 13,948 / 327,680 bytes | Passed |
| fall_detection | 474,736 / 1,310,720 bytes | 28,644 / 327,680 bytes | Passed |

The inference ELF contains exactly one instance of the 17,856-byte INT8 payload. The file SHA-256 is `8a73539c3023924573978d1def44804f0c2335129688971497e5e617cf4fc0b4`. The included headers and trained model binaries match the verified research artifacts byte for byte. Global RAM reported by compilation is a static allocation measure. A fresh device flashing operation and physical evaluation were outside this check.

## Python host and notebook dependencies

| Package | Verified host version or status |
| --- | --- |
| Python | 3.12.2 |
| NumPy | 2.1.1 |
| Pandas | 2.3.3 |
| Matplotlib | 3.11.2 (visualization environment) |
| TensorFlow | 2.19.0 |
| Keras | 3.10.0 on host; saved model metadata reports 3.15.1 |
| SciPy, scikit-learn, JupyterLab | Required by notebook; original versions unverified and unavailable in the inspected environments |
| ai-edge-litert | Optional; host test used tf.lite.Interpreter |

The requirements file records the observed local host versions and additional required packages. It is not a lockfile of the original Colab training environment. The host successfully allocated the INT8 tensor inputs [1, 100, 9] and outputs [1, 1] and performed one non-participant synthetic zero-input invocation. This smoke test verifies the model interface without measuring accuracy. Input quantization scale and zero point are 0.2031129152 and −31; output values are 0.00390625 and −128. The complete Keras/Colab training environment was not re-verified.

## Implementation verification

| Check | Result |
| --- | --- |
| Notebook root resolution from repository root and notebooks directory | Passed with authorized internal data and external run directory |
| Notebook code syntax | All code cells parsed successfully |
| Model, scaler and model-data header integrity | Byte-identical to final research snapshot |
| Device-test analysis using the original authorized inputs | All nine CSV/JSON analysis outputs matched the recorded reference hashes |
| Inference timing chart | Published PNG matched the reference byte for byte |
| LOSO visualization | Published aggregate confusion matrix PNG matched the reference byte for byte |

These checks establish compilation, interface compatibility, and consistency of the recorded outputs under the tested environment. They do not establish full end-to-end reproduction of the original experiments, which requires the underlying data and the original training environment. See [data access and input format](data_access.md) for the scope of available research artifacts.
