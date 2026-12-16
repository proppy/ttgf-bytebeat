# `MegaBytebeatChipathon` (IEEE SSCS Chipathon 2026)

Mixed-signal GF180MCU (`gf180mcuD`, `gf180mcu_fd_sc_mcu7t5v0`, 5.0 V `VDD`/`VSS`) 24-track bytebeat audio synthesizer macro targeting the IEEE SSCS Open-Source Chipathon 2026 MPW shuttle (`team: xls-team`, `discord: proppy`).

## Architecture Summary

- **Top module & GDS topcell**: `MegaBytebeatChipathon`
- **Phase 1 Macro Die Area**: `896.00 × 760.48 µm` (automatically selects Block `A` `1110 × 1110 µm` / 22 pad slots; supports `--def-template` / `FP_DEF_TEMPLATE` for Phase 2 Block `A` padring abutment)
- **Clocking**: `8.000 MHz` external Schmitt clock (`clk`), divided via cascaded XLS `ClkDiv250` + two half-phase staggered `icgtp_4` clock gates:
  - `gclk_adc` (`/25` = `320.000 kHz`): 5× self-contained 8-bit ramp ADCs (`1.250 kHz` / `0.800 ms` sweep)
  - `gclk` (`/250` = `32.000 kHz`, staggered 13 master cycles from `gclk_adc`): 24-track synthesizer core (`/4` = `8000.000 Hz` exact audio)
- **External Pads (20 total, 1 supply domain)**:
  - Power / Ground (2): `VDD` (`power`), `VSS` (`ground`)
  - Digital Inputs (12): `clk` (`input_schmitt`), `rst_n`, `ena`, `adc_en`, `needle_en`, `track_up`, `track_down`, `step_in`, `step_mode`, `t_reset`, `grain_up`, `grain_down` (11× `input_cmos`)
  - Analog I/O (6, `#S` `Metal2`): `ua[0..3]` (4× 8-bit CV ramp ADCs `sc_adc_ramp_1ch_8b`), `ua[4]` (8-bit 1V/Oct Track Needle ramp ADC), `ua[5]` (8-bit poly-resistor R-2R audio DAC `r2r_ladder_8bit`)
- **Pad-Control Tie Outputs (24 total, `#N` paired side-by-side with inputs)**:
  - `<name>_PD` (`1'b1`) and `<name>_PU` (`1'b0`) for each of the 12 digital inputs, each driven by a dedicated `(* keep *)` `tieh`/`tiel` + `buf_4` cell protected by `RSZ_DONT_TOUCH_RX` (electrically distinct pins for zero Magic/Netgen LVS pin-aliasing).

## Local Build & Verification

```bash
# 1. Generate XLS RTL into gen/chipathon/ (or via .github/workflows/chipathon.yaml)
# 2. Emit LibreLane config (use --skip-macros if analog macros are already built)
uv run python -m chipathon --skip-macros \
  --verilog gen/chipathon/megabytebeat.v \
  --adc8-verilog gen/chipathon/adc_ramp_8b.v \
  --out gen/chipathon/config.yaml

# Optional Phase 2 Block A DEF abutment:
# uv run python -m chipathon --def-template path/to/TEAM_A.def ...

# 3. Run pure-Python contract tests & RTL cocotb verification
uv run pytest -v chipathon/test_chipathon_contracts.py chipathon/test_chipathon_cocotb.py
```
