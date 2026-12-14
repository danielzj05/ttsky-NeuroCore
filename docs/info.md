# NeuroCore Field Sensor

See the [technical report](report.md) for hackathon results, architecture,
verification details, and implementation metrics.

NeuroCore is an event-driven digital signal-processing core. An external
comparator supplies a `wake` pulse; the core then processes its stored ADC
samples and produces a frequency-adjustment command.

## Signal-processing flow

The core runs an 8-tap fixed-coefficient FIR filter, followed by a three-level
Haar wavelet transform. It calculates the magnitude and squared power of each
of the eight resulting bands, finds the dominant band, and compares that
band's index with the externally supplied `target_idx`.

The comparison produces one of five 3-bit commands: hold, increase by one,
decrease by one, increase quickly, or decrease quickly. The command is also
sent as a 14-bit Manchester-coded LSK packet. The digital core does not itself
generate or sense a magnetic field.

## Hardware boundary

Only the digital RTL is included in this repository. A complete system would
need external sensing and analog-conditioning circuitry, an ADC, a threshold
comparator to generate `wake`, and external circuitry to consume the command
and LSK output. An analog front end, ADC, PMIC, energy harvester, and
stimulation hardware are not implemented by this design.

`pwr_gate_ctrl` indicates when the processing pipeline is active and may be
used to control an external switch. It does not power-gate circuitry inside
this RTL.

## Tiny Tapeout pin map

| Pin | Direction | Function |
| --- | --- | --- |
| `ui_in[3:0]` | Input | 4-bit two's-complement ADC sample |
| `ui_in[4]` | Input | `adc_valid` sample strobe |
| `ui_in[5]` | Input | `wake` event pulse |
| `ui_in[7:6]` | Input | Unused |
| `uo_out[2:0]` | Output | 3-bit command |
| `uo_out[3]` | Output | Command-valid pulse |
| `uo_out[4]` | Output | LSK modulator control |
| `uo_out[5]` | Output | LSK packet-in-flight status |
| `uo_out[6]` | Output | `pwr_gate_ctrl`, active while processing |
| `uo_out[7]` | Output | Processing status (same active indication) |
| `uio[0]` | Output | FIR busy |
| `uio[1]` | Output | DWT busy |
| `uio[2]` | Output | Reserved, driven low |
| `uio[5:3]` | Input | `target_idx[2:0]` |
| `uio[7:6]` | Input | Unused |

`wake` and `adc_valid` are synchronized internally. `adc_data` is not
synchronized; hold it stable for at least three clock cycles starting when
`adc_valid` is asserted. A wake event received while the pipeline is busy is
dropped rather than queued. The target index should remain stable through the
command-encoding scan.

The configured clock is 50 MHz. The supplied final GDS metrics report a die
area of 114,858 µm² (0.114858 mm²), no macros, and estimated post-route
digital-core power of 18.696 mW under the flow's default switching activity.
Power is a flow-reported implementation estimate, not a measurement of the
full system or a claim about self-powered operation.

## Testing

The cocotb testbench and source list are in [`../test/`](../test/). Run the RTL
tests from the repository root:

```sh
cd test
make -B
```
