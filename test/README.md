# NeuroCore testbench

This directory contains the cocotb tests for the `tt_um_NeuroCore` Tiny Tapeout
wrapper. The Makefile already lists the project RTL sources, and `tb.v`
instantiates the project top module.

## Run RTL simulation

From this directory, run:

```sh
make -B
```

The testbench uses Icarus Verilog by default. See [test.py](test.py) for the
scenarios covered by the suite.

## Run gate-level simulation

After hardening, copy the generated gate-level netlist to
`test/gate_level_netlist.v`, then run:

```sh
make -B GATES=yes
```

To view the waveform, open `tb.vcd` with GTKWave:

```sh
gtkwave tb.vcd tb.gtkw
```
