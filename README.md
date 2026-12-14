# NeuroCore Field Sensor

**1st Place — ASIC category, IEEE UofT IC Hackathon**

NeuroCore is an event-driven digital signal-processing and control core developed for an external TMS system. On a `wake` event, it processes ADC samples through an 8-tap FIR filter, a three-level Haar wavelet transform, and per-band magnitude and power calculations. It compares the dominant band with an externally supplied target index, emits a 3-bit adjustment command, and serializes that command over a Manchester-coded load-shift-keying (LSK) output.

Team: Christoph Kassir, Daniel Zheng, Bingzhi Liu, and Michael Lander.

This repository contains the digital RTL only. The sensor, analog front end, ADC, threshold comparator, and external circuitry that acts on the LSK signal are not implemented here.

See the [technical report](docs/report.md) for the hackathon results, architecture, verification, and implementation notes. The [project information](docs/info.md) includes the pin map and interface timing. Project metadata and RTL sources are in [info.yaml](info.yaml) and [src/](src).

## Implementation readout

The supplied final GDS run reports a die area of 114,858 µm² (0.114858 mm²), 0 macros, and estimated post-route digital-core power of 18.696 mW under the flow's default switching activity. These are flow-reported implementation metrics, not measurements of a complete sensor system or claims about its power autonomy.

## Run the RTL tests

From the repository root:

```sh
cd test
make -B
```
