# Research methodology

## Overview

![Research workflow](figures/research_workflow.png)

The study consists of IMU data acquisition, subject-wise model evaluation, final-model training and quantization, and on-device prototype testing. Figures from the thesis retain their Indonesian labels.

### Data processing and model development

- The 304 labeled recordings from four student participants yield 5,696 windows, each containing 100 samples at a nominal 50 Hz: 4,296 ADL and 1,400 FALL windows.
- Raw6 uses acceleration and angular velocity in three axes. Raw6+CF adds the three components of a unit vertical-reference vector obtained from a Complementary Filter (α = 0.98, nominal dt = 0.02 s).
- ADL recordings use sliding windows with a 50-sample shift. FALL recordings are segmented around an impact estimated from the signals. Impact times have no independent annotation.
- A 1D-CNN compares the two feature configurations on four LOSO folds. Each fold holds out one participant, estimates scaling statistics from its training data and evaluates on the held-out data.
- A separate nine-channel model is trained on all windows before full INT8 conversion. The trained model and its standardization and quantization parameters are included in the repository.

![Window segmentation](figures/window_segmentation.png)

![Model architecture](figures/cnn_architecture.png)

### Notebook stages

| Cell(s), counting all cells from 1 | Purpose |
| --- | --- |
| 3 | Locate repository, configure data/run paths and audit input folders |
| 5 | Exploratory data analysis |
| 7–16 | Signal cleaning and impact estimation |
| 18 | Impact gallery |
| 20 | Window extraction |
| 22 | Complementary Filter features |
| 24 | LOSO training |
| 26 | LOSO evaluation |
| 27 | Visualize saved LOSO results using private prediction artifacts |
| 29–31 | Environment notes and final-model training/export |

Open [fall_detection_cnn_cf.ipynb](../notebooks/fall_detection_cnn_cf.ipynb) from the repository root or notebooks directory. The dataset path can be supplied using `FALL_DATASET_DIR`, otherwise the notebook looks for `data/primary/`. Set `FALL_RUNS_DIR` to choose an output location and `FALL_RUN_NAME` to identify a new run. The export cell writes a new run's files into `model_export/` beneath the run directory, using the same names as the published model binaries. It also generates participant-derived test vectors, which must remain private. The LOSO visualization cell reads private CSV and OOF prediction artifacts from the location specified by `FALL_LOSO_RESULTS_DIR` and writes figures to the run directory. Only the aggregate LOSO confusion matrices are distributed.

### Firmware model deployment

![Model quantization workflow](figures/model_quantization_flowchart.png)

The trained float32 model is stored in `models/fall_detection_cnn_cf.keras` and the full-integer INT8 model in `models/fall_detection_cnn_cf_int8.tflite`. For Arduino compilation, `firmware/fall_detection/model_data.h` embeds the exact TFLite payload and `scaler.h` contains nine-channel statistics, sampling/CF configuration, decision threshold and tensor quantization. Both headers are included alongside the inference sketch.

The final model conversion check compared float32 and INT8 outputs for 2,000 windows sampled from the final training set, measuring 100% decision agreement at threshold 0.50. Mean absolute difference in score was 0.0012 and maximum was 0.0526. This measures conversion agreement on training samples.

## Device evaluation

The same four participants also completed new device-test trials. Each participant completed five repetitions of three fall scenarios (F01, F05 and F08) and one continuous ADL session. The prototype was worn at the front of the waist and battery-powered. The button initiated and ended sessions. FALL-session observation continued briefly after the buzzer triggered.

The primary FALL endpoint is detection per trial (at least one valid positive W event). The primary ADL endpoint is FPR per inference. The session confusion matrix is a descriptive summary. Timing comes from valid W events, with the measured mean execution time of 17.89 ms. Alarm rows A are supporting evidence. The 60/60 FALL trials detected and 0/423 ADL-positive inferences apply to the observed formal test conditions. No independently annotated impact times were recorded; time from impact to alarm cannot be inferred from execution time. Overlapping inference windows are correlated and ADL exposure is limited. Exploratory vigorous ADL observations are excluded from the formal metrics. The prototype has not been clinically validated or evaluated with older adults.

### Analysis for authorized data

```powershell
python -B scripts/analyze_device_tests.py --register path/to/register.csv --logs path/to/logs --output runs/device_analysis
python -B scripts/plot_inference_time.py --inference runs/device_analysis/inference_events.csv --output runs/device_figures
```

The analysis script imports `distribution` and `write_csv` from `device_analysis_support.py`. It produces separate files for session details, inference and alarm events, classification, timing, and summary statistics using the original firmware log schema.

The [results directory](../results/) contains the aggregate session confusion matrix, inference timing statistics, and device-test summary. Reproducing the reported analysis with the original observations requires access to the underlying data and metadata. See [data access](data_access.md) for the input format and distribution scope.
