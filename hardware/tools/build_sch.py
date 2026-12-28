import re, sys, uuid, os
sys.path.insert(0, os.path.dirname(__file__))
import design

SYM_DIR = r"C:\Program Files\KiCad\10.0\share\kicad\symbols"
OUT = os.path.join(os.path.dirname(__file__), "..", design.PROJECT + ".kicad_sch")
ROOT = str(uuid.uuid4())
u = lambda: str(uuid.uuid4())

_cache = {}


def lib_text(lib):
    if lib not in _cache:
        _cache[lib] = open(os.path.join(SYM_DIR, lib + ".kicad_sym"), encoding="utf-8").read()
    return _cache[lib]


def block(text, name):
    m = re.search(r'\n\t\(symbol "%s"' % re.escape(name), text)
    if not m:
        raise KeyError(name)
    i = m.start() + 1
    depth = 0
    j = i
    while True:
        c = text[j]
        if c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return text[i:j + 1]
        j += 1


def get_symbol(libid):
    lib, name = libid.split(":")
    t = lib_text(lib)
    b = block(t, name)
    m = re.search(r'\(extends "([^"]+)"\)', b)
    if m:
        parent = block(t, m.group(1))
        b = parent.replace('"%s' % m.group(1), '"%s' % name)
    return b


def pins_of(b):
    out = {}
    for m in re.finditer(r'\(pin (\w+) (\w+)\s*\(at ([-\d.]+) ([-\d.]+) (\d+)\)(.*?)\(number "([^"]+)"', b, re.S):
        out[m.group(7)] = (float(m.group(3)), float(m.group(4)), int(m.group(5)), m.group(1))
    return out


def lib_entry(libid):
    b = get_symbol(libid)
    name = libid.split(":")[1]
    b = b.replace('(symbol "%s"' % name, '(symbol "%s"' % libid, 1)
    return "\t\t" + b.replace("\n", "\n\t")


def prop(k, v, x, y, hide=False):
    return ('\t\t(property "%s" "%s" (at %.2f %.2f 0) %s(effects (font (size 1.27 1.27))))\n'
            % (k, v, x, y, "(hide yes) " if hide else ""))


def place(libid, ref, value, fp, x, y, pwr=False):
    return ('\t(symbol (lib_id "%s") (at %.2f %.2f 0) (unit 1) (exclude_from_sim no) (in_bom %s) '
            '(on_board %s) (dnp no) (uuid "%s")\n' % (libid, x, y, "no" if pwr else "yes", "no" if pwr else "yes", u())
            + prop("Reference", ref, x + 2, y - 2, hide=pwr)
            + prop("Value", value, x + 2, y + 2, hide=False)
            + prop("Footprint", fp, x, y, hide=True)
            + prop("Datasheet", "~", x, y, hide=True)
            + "\t\t(instances (project \"%s\" (path \"/%s\" (reference \"%s\") (unit 1))))\n\t)\n"
            % (design.PROJECT, ROOT, ref))


def label(name, x, y, rot):
    j = {0: "left", 180: "right", 90: "left", 270: "right"}[rot]
    return ('\t(label "%s" (at %.2f %.2f %d) (effects (font (size 1.27 1.27)) (justify %s bottom)) (uuid "%s"))\n'
            % (name, x, y, rot, j, u()))


def nc(x, y):
    return '\t(no_connect (at %.2f %.2f) (uuid "%s"))\n' % (x, y, u())


POWER = {"GND": "power:GND", "+3V3": "power:+3V3", "+5V": "power:+5V"}
body = ""
libs = {}
pwr_n = [0]
flagged = set()


def need(libid):
    libs.setdefault(libid, lib_entry(libid))


for lid in POWER.values():
    need(lid)
need("power:PWR_FLAG")

POS = {"J1": (45, 130), "J2": (110, 130), "J3": (185, 60), "JP1": (185, 110), "U1": (265, 100),
       "C1": (230, 160), "C2": (245, 160), "C3": (260, 160), "C4": (275, 160), "C5": (290, 160),
       "JP2": (330, 60), "JP3": (330, 90), "J4": (370, 120), "J6": (230, 200)}
parts = design.build_parts()
for p in parts:
    if p["ref"] == "J4":
        p["sym"] = "Connector:DE9_Pins_MountingHoles"
    need(p["sym"])
    x, y = [round(v / 2.54) * 2.54 for v in POS[p["ref"]]]
    body += place(p["sym"], p["ref"], p["value"], p["fp"], x, y)
    pins = pins_of(get_symbol(p["sym"]))
    for num, pname, net in p["pins"]:
        if num not in pins:
            continue
        px, py, rot, _ = pins[num]
        ex, ey = x + px, y - py
        lrot = {0: 180, 180: 0, 90: 270, 270: 90}[rot]
        if net is None:
            body += nc(ex, ey)
        elif net in POWER:
            pwr_n[0] += 1
            body += place(POWER[net], "#PWR%03d" % pwr_n[0], net, "", ex, ey, pwr=True)
            if net not in flagged:
                flagged.add(net)
                body += place("power:PWR_FLAG", "#FLG%03d" % pwr_n[0], "PWR_FLAG", "", ex, ey, pwr=True)
        else:
            body += label(net, ex, ey, lrot)

# Sheet-level notes
notes = [
    "ZoneBridge carrier: ESP32-S3-ETH + Adafruit 6250 PCM510x DAC + MAX3232 + DB9 + RCA",
    "JP1: shunt 1-2 = DAC from 3V3, 2-3 = DAC from 5V",
    "JP2/JP3: shunts on 1-2 = straight, on 2-3 = swap TX/RX",
    "DB9 pin2 = TX(out), pin3 = RX(in), pin5 = GND",
]
for i, n in enumerate(notes):
    body += ('\t(text "%s" (at 20 %d 0) (effects (font (size 1.8 1.8)) (justify left)) (uuid "%s"))\n'
             % (n, 20 + i * 6, u()))

sch = ('(kicad_sch (version 20250610) (generator "eeschema") (generator_version "10.0")\n'
       '\t(uuid "%s")\n\t(paper "A2")\n\t(lib_symbols\n%s\n\t)\n%s'
       '\t(sheet_instances (path "/" (page "1")))\n\t(embedded_fonts no)\n)\n'
       % (ROOT, "\n".join(libs.values()), body))
open(OUT, "w", encoding="utf-8").write(sch)
print("wrote", OUT)

