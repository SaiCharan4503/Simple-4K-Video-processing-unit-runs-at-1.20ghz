# Video Processing Unit (VPU) — RTL Exploration

An educational SystemVerilog project exploring the architecture of a streaming video-processing datapath.

**Author:** Sai Charan  
**Primary language:** SystemVerilog  
**Project area:** RTL design · Datapath architecture · Line buffers · Clock-domain crossing · RTL verification

> **Project status:** Experimental RTL project. The frequency and process-node values in the design documents are targets/assumptions, not measured implementation results.

## Project objective

Explore how a streaming image/video datapath can receive pixels, buffer image lines, apply simple spatial processing, and produce a framed output stream.

The current design files describe these major blocks:

- Sensor-side pixel interface and asynchronous FIFO
- Line-buffer and 3×3 window generation
- Pipelined processing datapath
- APB3 control and status registers
- AXI4-Stream-style output interface
- Testbench, assertion and timing-constraint files

## Design assumptions

The current specification documents the following architectural choices:

| Item | Documented assumption |
|---|---|
| Pixel representation | 10-bit single-channel pixel |
| Input throughput | 1 pixel per clock |
| Processing concept | 3×3 spatial filtering and pixel adjustment |
| Input framing | Valid, horizontal-sync and vertical-sync signals |
| Control interface | APB3-style register interface |
| Output interface | AXI4-Stream-style video signals |
| Core clock target | 2.0 GHz |
| Sensor clock target | Up to 1.20 GHz |
| Control clock target | 200 MHz |
| Process target | TSMC 5 nm |

These values describe the intended design model. They do **not** establish that the RTL meets the throughput, frequency, area, power or process-node targets.

## Repository structure

```text
Video processing unit Basic/
├── constraints/
│   └── vpu_top.sdc
├── docs/
│   └── VPU_Design_Specification.md
├── rtl/
│   ├── vpu_async_fifo.sv
│   ├── vpu_csr.sv
│   ├── vpu_datapath.sv
│   ├── vpu_line_buffer.sv
│   ├── vpu_out_if.sv
│   ├── vpu_pkg.sv
│   ├── vpu_sensor_if.sv
│   └── vpu_top.sv
└── tb/
    ├── tb_vpu_top.sv
    ├── vpu_sva_bind.sv
    └── vpu_uvm_pkg.sv
```

## Suggested review and validation sequence

1. Read the architecture and assumptions in the design specification.
2. Review each RTL module and check its interfaces, reset behaviour and synthesizability.
3. Compile the complete RTL with a supported SystemVerilog simulator.
4. Run the testbench and record the exact command, simulator version, test scenarios and pass/fail output.
5. Review CDC paths, FIFO sizing and reset-domain crossings.
6. Review the SDC against the implemented clocks and actual timing paths.
7. Only after successful synthesis and implementation, publish area, timing, power or physical-verification results with reports.

## Current validation status

The repository contains RTL, testbench-related files, a design specification and an SDC file. Their presence alone is not proof that the design compiles, passes simulation, synthesizes, or closes timing.

The testbench source includes reduced-dimension example scenarios. These should not be presented as full-resolution 4K verification unless a full-resolution run and its results are recorded.

No silicon result, signoff timing result, DRC/LVS result, or measured PPA result is claimed here.

## Engineering notes

- Treat the SDC as a starting point that requires review against the actual RTL and clock relationships.
- Verify all multi-bit clock-domain crossings with an appropriate methodology; do not assume that a design note alone proves CDC safety.
- Keep design assumptions, verified behaviour and implementation results clearly separated.
- Add reproducible build and simulation instructions as the project matures.

## Learning objective

Use this project to practise reading and understanding RTL architecture, following data through a pipelined design, reasoning about buffers and clock domains, and learning how verification evidence supports engineering claims.
