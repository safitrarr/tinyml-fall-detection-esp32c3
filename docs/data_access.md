# Data access and input format

## Data availability

This repository provides the source code, trained models, firmware headers, documentation, figures, and aggregate evaluation results. Original IMU recordings, device-test registers and logs, participant-level metadata and results, processed recordings, window datasets, out-of-fold (OOF) predictions, and participant-derived test vectors are not distributed.

## Dataset structure

The [training notebook](../notebooks/fall_detection_cnn_cf.ipynb) expects compatible recordings organized by subject and activity class. The following structure describes the expected local input; no research recordings are included.

```text
data/primary/                    # Local, authorized input only
  S01/
    ADLK/
    FALL/
  S02/
  S03/
  S04/
```

Each of the four study participants contributed 70 FALL and six ADLK recordings. Basenames use an anonymized subject code, an activity or fall scenario code, and a trial index. The first line of each CSV contains configuration metadata beginning with `#`, followed by:

```text
t_us,ax,ay,az,gx,gy,gz
```

- `t_us`: relative timestamp in microseconds.
- `ax,ay,az`: corrected accelerometer counts, nominal 2048 LSB/g.
- `gx,gy,gz`: corrected gyroscope counts, nominal 32.8 LSB/(°/s).
- Sampling target: 50 Hz; configured ranges ±16 g and ±1000 °/s, DLPF index 4.

The notebook assigns ADLK to normal (ADL) and FALL to the positive class. Original participant identifiers, file-level metadata, and calibration records are not distributed.

## Device-test inputs

The formal analysis expects a register mapping each session to its original device log, group, scenario, reference class, repetition and reported buzzer observation. Session filenames follow the original U01–U04 naming contract. The reference study used 60 FALL trials (three scenarios × five repetitions × four participants) and four continuous ADL sessions.

The firmware logs W (inference) and A (alarm trigger) records, including counters, relative time and class scores. The [device-test analysis script](../scripts/analyze_device_tests.py) retains the original Indonesian field names and header version for input compatibility and checks the expected inventory of 64 CSV logs. Use only authorized data consistent with this protocol.

## Reproduction limits

The on-device firmware can be compiled with the included model and scaler headers, and the [aggregate results](../results/) can be inspected directly. Training and evaluating a model on the original recordings, regenerating individual OOF predictions, or recomputing formal device-test metrics require access to the private data. Independently owned compatible data may be used for new experiments, whose results are specific to those inputs.

For local experiments, configure the notebook paths or supply input arguments to the analysis scripts. Store generated recordings and individual outcomes in an excluded local directory such as `runs/`. See [research methodology](methodology.md) for the evaluation protocol.
