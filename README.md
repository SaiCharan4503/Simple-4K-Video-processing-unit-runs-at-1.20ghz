# 4K Video Processing Unit (VPU) — 2.0 GHz Core Clock

An educational SystemVerilog project exploring the architecture of a streaming video-processing datapath, with a **2.0 GHz core-clock target**.

**Author:** Sai Charan  
**Primary language:** SystemVerilog  
**Project area:** RTL design · Datapath architecture · Line buffers · Clock-domain crossing · RTL verification

> **Project status:** Experimental RTL project. The 2.0 GHz value is the design's stated clock target, not a measured timing-closure or silicon result.

## Project objective

Explore how a streaming image/video datapath can receive pixels, buffer image lines, apply spatial processing, and produce a framed output stream.

The repository's RTL is organised around these major blocks:

- Sensor-side pixel interface and asynchronous FIFO
- Line-buffer and 3×3 window generation
- Pipelined processing datapath
- APB3 control and status registers
- AXI4-Stream-style output interface
- Testbench, assertion and timing-constraint files

## Design assumptions

| Item | Documented design target / assumption |
|---|---|
| Pixel representation | 10-bit single-channel pixel |
| Input throughput | 1 pixel per clock |
| Processing concept | 3×3 spatial filtering and pixel adjustment |
| Input framing | Valid, horizontal-sync and vertical-sync signals |
| Control interface | APB3-style register interface |
| Output interface | AXI4-Stream-style video signals |
| **VPU core clock** | **2.0 GHz** |
| Process target | TSMC 5 nm |

The **2.0 GHz core clock** is the intended operating-frequency target for the VPU. It must be validated through synthesis, static timing analysis (STA), and implementation. This README does not claim that the design has achieved timing closure at 2.0 GHz.

These architectural targets do not establish that the RTL meets throughput, frequency, area, power or process-node goals.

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
6. Review the SDC clock definitions and timing constraints against the implemented clock architecture, including the 2.0 GHz core-clock target.
7. Run synthesis and physical implementation, then evaluate setup/hold timing, area, power and physical-verification results.

## Current validation status

The repository contains RTL, testbench-related files, a design specification and an SDC file. Their presence alone is not proof that the design compiles, passes simulation, synthesizes, or closes timing.

The testbench source includes reduced-dimension example scenarios. These should not be presented as full-resolution 4K verification unless a full-resolution run and its results are recorded.

No silicon result, signoff timing result, DRC/LVS result, or measured PPA result is claimed here.

## Engineering notes

- Treat the SDC as a starting point that requires review against the actual RTL and clock relationships.
- Verify all multi-bit clock-domain crossings with an appropriate methodology; do not assume that a design note alone proves CDC safety.
- At a 2.0 GHz target, the clock period is 500 ps. The complete timing budget must account for clock uncertainty, setup time, interconnect delay and implementation effects.
- Keep design assumptions, verified behaviour and implementation results clearly separated.
- Add reproducible build and simulation instructions as the project matures.

## Learning objective

Use this project to practise understanding RTL architecture, tracing data through a pipelined design, reasoning about buffers and clock domains, and learning how verification and implementation evidence support engineering claims.
