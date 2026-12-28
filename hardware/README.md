# ZoneBridge carrier board (KiCad 10)

Through-hole carrier (72.95 x 96 mm, 2 layers, GND pours both sides) for. All external connectors face the right edge: DAC 3.5 mm jack, ESP32 RJ45/USB-C, RCA jack, DB9.

- Waveshare **ESP32-S3-ETH** (PoE) – male pins soldered on the bottom, plugs into two 1x20 sockets (J1/J2), RJ45 on top; its USB-C end is flush with the right PCB edge and four 1.66 mm holes (MH8-MH11) match its mounting holes
- **Adafruit 6250 PCM510x I2S DAC** (PCM5100 chip) – solder a 1x8 male header on its bottom edge row (VIN, GND, WSEL, DIN, BCK, Lout, G, Rout; 2.54 mm pitch) and plug it into the 1x8 socket J3. The board outline on the silkscreen shows where it sits; four M2.5 holes (MH4-MH7) match its mounting holes, so fit M2.5 standoffs about as tall as the 1x8 socket (~8.5 mm) to support it. Its 3.5 mm jack faces the right board edge and stays usable.
- **TI MAX3232E** (SOIC-16, 1.27 mm pitch, soldered directly to the carrier at U1) with 0.1 uF caps – 3.3 V RS232 level shifter. Hand-soldering tip: put flux on the pads, tack one corner pad, align (pin 1 dot toward the top-left, marked on the silkscreen), tack the opposite corner, then drag-solder each side and clean up bridges with wick.
- **DB9 male (pins)**, right-angle (J4) - Amphenol FCI LD09P13A4GV00LF, DigiKey 609-5182-ND

## Files
- `zonebridge_carrier.kicad_sch / .kicad_pcb / .kicad_pro` – project (ERC and DRC clean)
- `fab/`, `zonebridge_carrier_gerbers.zip` – Gerbers + drill files
- `tools/` – Python generators (`design.py` is the single netlist source; run with KiCad's `python.exe`)

## Wiring (matches firmware)
| Signal | ESP32 GPIO |
|---|---|
| Matrix TX (to MAX3232 T1IN) | 21 |
| Matrix RX (from MAX3232 R1OUT) | 17 |
| I2S BCK / DIN / LRCK | 40 / 41 / 42 |

DB9: pin 2 = our TX, pin 3 = our RX, pin 5 = GND.

## Settings
- **JP1** (DAC supply): shunt 1-2 = 3V3, 2-3 = 5V (VBUS).
- **JP2/JP3** (TX/RX swap): shunts on 1-2 = straight, on 2-3 = swapped. Use this if the matrix link is silent.
- **DAC module**: the chip needs no SCK/MCK. Its config pads (DE, FIL, MCK, MU, FM) stay on the module; check Adafruit's guide for the defaults (MU = mute in particular).
- Audio out: the module's Lout / G / Rout pass through J3 to a Same Sky RCJ-2223 stacked dual RCA jack (J6; pin 1 GND, pin 2 L/white lower jack, pin 3 R/red upper jack, plus two GND mounting tabs; custom footprint `RCJ-2223` in `zonebridge_carrier.pretty` and STEP model in `zonebridge_carrier.3dshapes`, both built from the Same Sky RCJ-22 datasheet; `tools\make_rcj_step.py` regenerates the model and needs `pip install cadquery`) at the right edge below the ESP32. Its front flange sits 0.5 mm inside the board edge, so the barrels stick out about 7 mm past it. The module's own 3.5 mm jack works in parallel. Check the footprint against the datasheet's recommended PCB layout before ordering.

## Verify before ordering
1. **Header orientation**: assumed top view with USB-C/RJ45 end at the right, pin 1 of each row at the right, H1 on the bottom row and H2 on the top row. Check the silkscreen pin labels against the board.
2. The PoE module overhangs the right end of the carrier; confirm it does not collide.
3. DAC module pin geometry (1x8 row at 2.54 mm, 2.54 mm from the module's long edge, 30.48 x 20.32 mm) was extracted from Adafruit's STEP model; the pin order was read from its render. Confirm VIN accepts the 3.3 V / 5 V you select at JP1.
4. DB9 footprint `LD09P13A4GV00LF` and its STEP model (`tools\make_db9_step.py`) were measured from the manufacturer IGES model; pin rows, 3.10 mm board-lock holes and the 10.4 mm edge-to-hole-centre distance match the Amphenol PC-card drilling drawing.
