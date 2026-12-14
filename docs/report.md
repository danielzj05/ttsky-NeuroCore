# NeuroCore: A Closed-Loop TMS Control Core Designed for Silicon

*1st place, ASIC category, IEEE UofT IC Hackathon (82 participants), February
2026. Built in one week by Christoph Kassir, Daniel Zheng, Bingzhi Liu, and
Michael Lander. Daniel built the DSP datapath; a teammate built the packet
encoder and LSK modulator.*

## TL;DR

NeuroCore is an event-driven digital controller for an external transcranial
magnetic stimulation (TMS) system, hardened to GDSII on SkyWater 130 nm through
Tiny Tapeout. On a `wake` event it processes 4-bit ADC samples through an 8-tap
FIR filter and a three-level Haar wavelet transform, finds the dominant
frequency band, compares it with a target, and emits a 3-bit correction command
over a Manchester-coded load-shift-keying (LSK) output.

| Result | Value |
| --- | --- |
| Die area | 0.115 mm² (508.76 × 225.76 µm); 3×2 Tiny Tapeout tiles |
| Cells | 5,294 standard cells; 0 macros |
| Timing | 50 MHz target; 9 PVT corners; 0 setup and hold violations |
| Physical checks | 0 Magic DRC errors; 0 LVS errors |
| Compute latency | 41 cycles (0.82 µs), wake to command, RTL simulation |
| Wake-to-packet completion | 2,840 cycles (56.8 µs), RTL simulation; the packet itself occupies 2,800 clocks (14 × 200) |
| Tests | 36 cocotb tests; 35 passed on the reported gate-level run |
| Power | 18.7 mW post-route at the flow's default switching activity |

The final metrics also flag 41 max-fanout violations, 3 max-slew violations,
and 3 antenna-violating nets. These require attention before any tapeout claim.
Power is a flow-reported estimate for the active digital core. It is not
measured silicon power, average system power, or evidence of self-powered
operation.

## The problem and research context

Some TMS systems have FDA marketing authorization for specific major-depression
and obsessive-compulsive disorder indications. Most stimulation parameters are
selected before stimulation rather than adjusted by a controller responding
to measured signals in real time.

NeuroCore explores the digital part of a feedback-control concept: receive
sampled data, extract frequency-band features, compare the result with a
target, and send an adjustment command back to an external system.

Tervo et al. (2022) demonstrated a proof-of-concept TMS–EEG setup that
automatically adjusted stimulation orientation using EEG responses in six
healthy volunteers. That study supports the feasibility of EEG-guided
closed-loop optimization; it is not evidence of clinical benefit, and its
control method differs from NeuroCore's wavelet-band controller.

## System boundary

This repository contains the digital RTL only.

```text
external sensor / AFE / ADC / comparator       this repository
        |                                              |
        +-- 4-bit samples + adc_valid + wake --------> NeuroCore
        +-- target_idx -------------------------------->   |
                                                          +-- 3-bit command
external TMS / coil circuitry <------- LSK control -------+
```

The sensor, analog front end, ADC, threshold comparator, energy harvesting,
package/coil, and stimulation hardware are not implemented here. The implant
and battery-free framing from the hackathon pitch describes the system
concept, not a finished or tested implant.

### External analog-front-end concept

The following schematic was supplied as project context. It is external to
this repository's digital RTL and is not part of the hardened GDS.

![External analog front-end schematic; not integrated in NeuroCore RTL or GDS](assets/external-afe-schematic.png)

## Architecture

```text
wake -> 8-tap FIR -> 3-level Haar DWT -> magnitude + band power
     -> dominant-band search -> compare with target_idx
     -> 3-bit command -> 14-bit Manchester LSK packet
```

### Die layout

The image below shows the routed digital design layout from the supplied GDS
readout.

![NeuroCore routed die layout](assets/neurocore-die-layout.png)

Design choices that mattered under hackathon constraints:

- **Multiplier-free FIR.** The 8-tap filter uses fixed shift-add coefficients,
  so it does not require multipliers.
- **Haar-lifting DWT.** Three levels produce eight bands in four processing
  cycles.
- **One shared multiplier.** The band-power block squares all eight
  sub-bands through one time-shared multiplier with saturation, rather than
  using eight parallel squaring units.
- **Event-driven control.** The pipeline runs on a `wake` event.
  `pwr_gate_ctrl` signals activity and can control an external switch; it does
  not power-gate circuitry inside the RTL.
- **Simple serial output.** The command is ready in 41 cycles, while the
  14-bit LSK packet takes 2,800 clocks at the default 200 clocks per bit.

`wake` and `adc_valid` pass through two-flop synchronizers. `adc_data` is not
synchronized and must remain stable for at least three clocks starting when
`adc_valid` is asserted. The target index should remain stable through the
encoder scan. The command set is hold, increase/decrease by one, and
increase/decrease quickly, selected by comparing the dominant band with
`target_idx`. See [info.md](info.md) for the full pin map and interface timing
rules.

## What changed after the hackathon

The submitted design used an LMS front end. After the event, the team replaced
it with the FIR filter and fixed gate-level failures. Older project metadata
mentioned LMS and CORDIC; those labels were stale relative to the final RTL and
have since been corrected.

## Verification

The cocotb suite contains 36 tests covering the command table, asynchronous
reset recovery, watchdog timeout, spurious wake/ADC inputs, and LSK packet
decode. In the reported gate-level run, 35 of the 36 tests passed.

```sh
cd test
make -B
```

## Implementation notes

The design was hardened with LibreLane/OpenROAD on SkyWater 130 nm. The
supplied final metrics report zero setup and hold violations across nine PVT
corners, zero Magic DRC errors, and zero LVS errors. They also report 41
max-fanout violations, 3 max-slew violations, and 3 antenna-violating nets;
these should be addressed before a tapeout submission.

No tapeout or fabrication is claimed for this design.

## Limitations and next steps

- The analog front end, ADC, energy harvester, and coil are outside this
  design, so system power, tissue heating, and self-powering are unproven.
- Average power depends on sensing and duty-cycle assumptions that the digital
  implementation metrics alone cannot establish.
- The LSK packet dominates end-to-end latency. A faster encoding could reduce
  the packet's 56 µs transmission time if a real system required it.
- Any clinical application would require substantial safety, validation, and
  regulatory work, including applicable IEC 60601 requirements.

## References

- Tervo, A. E., et al. “Closed-loop optimization of transcranial magnetic
  stimulation with electroencephalography feedback.” *Brain Stimulation*
  15(2), 523–531 (2022). [DOI: 10.1016/j.brs.2022.01.016](https://doi.org/10.1016/j.brs.2022.01.016).
- U.S. Food and Drug Administration. [FDA permits marketing of transcranial
  magnetic stimulation for treatment of obsessive compulsive
  disorder](https://www.fda.gov/news-events/press-announcements/fda-permits-marketing-transcranial-magnetic-stimulation-treatment-obsessive-compulsive-disorder)
  (2018). The FDA announcement also notes its 2008 marketing authorization
  for TMS for major depression.

## License

Apache-2.0. See [LICENSE](../LICENSE).
