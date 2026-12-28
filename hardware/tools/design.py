"""Single source of truth for the ZoneBridge carrier: parts, footprints and nets.

Used by build_sch.py (schematic) and build_pcb.py (board) so both stay in sync.
"""

PROJECT = "zonebridge_carrier"

# ESP32-S3-ETH header pin names (Waveshare pinout; pin 1 is at the USB-C end of each row).
H1_PINS = ["VBUS", "VSYS", "GND", "3V3_EN", "3V3", "GPIO21", "GPIO17", "GND", "GPIO16", "GPIO18",
           "CHIP_PU", "GPIO15", "GND", "GPIO3", "GPIO2", "GPIO1", "GPIO0", "GND", "GPIO44", "GPIO43"]
H2_PINS = ["GPIO20", "GPIO19", "GND", "GPIO48", "GPIO47", "GPIO46", "GPIO45", "GND", "GPIO42", "GPIO41",
           "GPIO40", "GPIO39", "GND", "GPIO38", "GPIO37", "GPIO36", "GPIO35", "GND", "GPIO34", "GPIO33"]

H1_NETS = {"VBUS": "+5V", "3V3": "+3V3", "GPIO21": "MATRIX_TX", "GPIO17": "MATRIX_RX", "GND": "GND"}
H2_NETS = {"GPIO42": "I2S_LRCK", "GPIO41": "I2S_DIN", "GPIO40": "I2S_BCK", "GND": "GND"}

H1_SILK = {"VBUS": "5V", "3V3": "3V3", "GPIO21": "21 TX", "GPIO17": "17 RX", "GND": "GND"}
H2_SILK = {"GPIO42": "42 LRCK", "GPIO41": "41 DIN", "GPIO40": "40 BCK", "GND": "GND"}

FP_SOCKET = "Connector_PinSocket_2.54mm:PinSocket_1x{n:02d}_P2.54mm_Vertical"
FP_DIP16 = "Package_SO:SOIC-16_3.9x9.9mm_P1.27mm"
FP_CAP = "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm"
FP_DB9 = "zonebridge_carrier:LD09P13A4GV00LF"
FP_MH = "MountingHole:MountingHole_3.2mm_M3_Pad_Via"


def conn(ref, value, fp, names, nets, sym):
    return {"ref": ref, "value": value, "fp": fp, "sym": sym,
            "pins": [(str(i + 1), names[i], nets.get(i + 1)) for i in range(len(names))]}


def build_parts():
    parts = []
    h1 = {i + 1: H1_NETS[n] for i, n in enumerate(H1_PINS) if n in H1_NETS}
    h2 = {i + 1: H2_NETS[n] for i, n in enumerate(H2_PINS) if n in H2_NETS}
    parts.append(conn("J1", "ESP32-S3-ETH H1", FP_SOCKET.format(n=20), H1_PINS, h1, "Connector_Generic:Conn_01x20"))
    parts.append(conn("J2", "ESP32-S3-ETH H2", FP_SOCKET.format(n=20), H2_PINS, h2, "Connector_Generic:Conn_01x20"))
    parts.append(conn("J3", "Adafruit 6250 PCM510x", FP_SOCKET.format(n=8),
                      ["VIN", "GND", "WSEL", "DIN", "BCK", "Lout", "G", "Rout"],
                      {1: "DAC_VIN", 2: "GND", 3: "I2S_LRCK", 4: "I2S_DIN", 5: "I2S_BCK", 6: "AUDIO_L",
                       7: "GND", 8: "AUDIO_R"},
                      "Connector_Generic:Conn_01x08"))
    parts.append(conn("JP1", "DAC_VIN_SEL", FP_SOCKET.format(n=3), ["3V3", "VIN", "5V"],
                      {1: "+3V3", 2: "DAC_VIN", 3: "+5V"}, "Connector_Generic:Conn_01x03"))
    parts.append(conn("JP2", "TX_SWAP", FP_SOCKET.format(n=3), ["T1OUT", "DB9_P2", "R1IN"],
                      {1: "RS_TXO", 2: "DB9_P2", 3: "RS_RXI"}, "Connector_Generic:Conn_01x03"))
    parts.append(conn("JP3", "RX_SWAP", FP_SOCKET.format(n=3), ["R1IN", "DB9_P3", "T1OUT"],
                      {1: "RS_RXI", 2: "DB9_P3", 3: "RS_TXO"}, "Connector_Generic:Conn_01x03"))
    u1_names = ["C1+", "V+", "C1-", "C2+", "C2-", "V-", "T2OUT", "R2IN", "R2OUT", "T2IN", "T1IN", "R1OUT",
                "R1IN", "T1OUT", "GND", "VCC"]
    u1 = {1: "C1P", 2: "VPLUS", 3: "C1N", 4: "C2P", 5: "C2N", 6: "VMINUS", 10: "GND", 11: "MATRIX_TX",
          12: "MATRIX_RX", 13: "RS_RXI", 14: "RS_TXO", 15: "GND", 16: "+3V3"}
    parts.append(conn("U1", "MAX3232E", FP_DIP16, u1_names, u1, "Interface_UART:MAX3232"))
    for ref, a, b in [("C1", "C1P", "C1N"), ("C2", "C2P", "C2N"), ("C3", "VPLUS", "GND"),
                      ("C4", "VMINUS", "GND"), ("C5", "+3V3", "GND")]:
        parts.append(conn(ref, "0.1uF", FP_CAP, ["1", "2"], {1: a, 2: b}, "Device:C"))
    db9_names = ["DCD", "TXD", "RXD", "DTR", "GND", "DSR", "RTS", "CTS", "RI"]
    p = conn("J4", "DB9_Male", FP_DB9, db9_names, {2: "DB9_P2", 3: "DB9_P3", 5: "GND"},
             "Connector:DE9_Pins_MountingHoles")
    p["pins"].append(("SH", "SHIELD", "GND"))
    parts.append(p)
    parts.append(conn("J6", "RCA_Dual_Jack", "zonebridge_carrier:RCJ-2223", ["GND", "L", "R"],
                      {1: "GND", 2: "AUDIO_L", 3: "AUDIO_R"}, "Connector_Generic:Conn_01x03"))
    return parts


BOARD_H = 96.0
MOUNT_HOLES = [("MH1", 3.5, 3.5), ("MH3", 3.5, BOARD_H - 3.5)]


