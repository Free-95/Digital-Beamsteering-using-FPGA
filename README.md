# Digital Beamsteering Transmitter

An FPGA-based digital beamsteering transmitter (Nexys A7 / Artix-7), with a
MATLAB-based antenna-chain system simulation.

## Project Organization

```
rtl/     - Verilog source, testbenches, constraints, memory init files
matlab/  - Antenna array model, shared UART/packet helpers, ideal vs. measured beam pattern capture scripts
results/ - Saved steering captures with phase values and radiation pattern plots, antenna array figure
```

## MATLAB Files

- **Antenna Model and PhaseShift test:** rectangular_array.m, test_phaseshift.m

- **FPGA synthesis helpers:** generate_fir_coeffs.m, generate_sine_lut.m

- **Helpers for communicating with FPGA:** build_command_packet.m, parse_response_packet.m, q15.m, send_command_and_get_ack.m

- **Actual Phase Shifting using FPGA:** run_base_case_capture.m, extract_measured_excitation.m 

## Running things, in order

1. Program the FPGA with `rtl/src/tx_system_top.v` as the top module
   and `rtl/constraints/constraints.xdc`.
2. Run `test_phaseshift.m` to see how the phaseShift is applied to antenna 
   array model for simulation of the ideal reference. 
3. Run `run_base_case_capture.m` to create the phaseShift using MATLAB for 
   ideal reference and capture the phase values computed by FPGA, then 
   `extract_measured_excitation.m` to recreate the phaseShift using measured 
   values from FPGA to compare against the ideal reference.
