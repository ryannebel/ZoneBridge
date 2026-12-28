import sys, os, math, heapq
sys.path.insert(0, os.path.dirname(__file__))
import numpy as np
import pcbnew
import design

FP_DIR = r"C:\Program Files\KiCad\10.0\share\kicad\footprints"
OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", design.PROJECT + ".kicad_pcb"))
MM = pcbnew.FromMM
V = lambda x, y: pcbnew.VECTOR2I(MM(x), MM(y))

ESP_LEN, ESP_W = 72.8, 21.0   # ESP32-S3-ETH outline; USB-C end flush with the right PCB edge
ESP_PIN1_FROM_EDGE = ESP_LEN - 53.19   # VBUS pin to USB end
ESP_PIN1_X = 53.34
W, H = round(ESP_PIN1_X + ESP_PIN1_FROM_EDGE, 3), design.BOARD_H
DY = 7.62 - 16.0
DAC_X, DAC_Y = 25.5, 53.62  # DAC module origin: its 1x8 pin row starts (VIN) at x+6.35, y = DAC_Y
TRK, CLR, VIA_D, VIA_H = 0.3, 0.2, 0.8, 0.4
GRID = 0.254
MH_FP = "MountingHole:MountingHole_3.2mm_M3"

PLACE = {  # ref: (x, y, angle); all board-edge connectors (DAC jack, ESP RJ45/USB, RCA, DB9) face the right edge
    "J1": (ESP_PIN1_X, 29.72, None), "J2": (ESP_PIN1_X, 11.94, None),
    "JP1": (38.10, 60.20, 90),
    "JP2": (38.10, 67.82, 90), "JP3": (38.10, 72.90, 90),
    "U1": (24.29, 69.217, 0),
    "C1": (12.7, 64.01, 90), "C2": (12.7, 71.63, 90), "C3": (5.08, 66.55, 90),
    "C4": (5.08, 74.17, 90), "C5": (12.7, 79.25, 90),
    "J4": (W - 11.67, 79.35, 90),
    "J6": (W - 7.5, 46.0, 270),
}
PLACE["J3"] = (DAC_X + 6.35, DAC_Y, 90)

board = pcbnew.BOARD()
bds = board.GetDesignSettings()
bds.SetCopperLayerCount(2)
bds.m_TrackMinWidth = MM(0.2)

nets = {}


def net(name):
    if name not in nets:
        n = pcbnew.NETINFO_ITEM(board, name)
        board.Add(n)
        nets[name] = n
    return nets[name]


def load(fpid):
    lib, name = fpid.split(":")
    base = os.path.join(os.path.dirname(OUT), "zonebridge_carrier.pretty") if lib == "zonebridge_carrier" else \
        os.path.join(FP_DIR, lib + ".pretty")
    return pcbnew.FootprintLoad(base, name)


fps = {}
for p in design.build_parts():
    fp = load(p["fp"])
    fp.SetReference(p["ref"])
    fp.SetValue(p["value"])
    x, y, a = PLACE[p["ref"]]
    fp.SetPosition(V(x, y))
    if p["ref"] in ("J1", "J2"):
        for ang in (90, 270):
            fp.SetOrientationDegrees(ang)
            pos = {str(pd.GetNumber()): pd.GetPosition().x for pd in fp.Pads()}
            if pos["2"] < pos["1"]:
                break
    else:
        fp.SetOrientationDegrees(a)
    pn = {num: nm for num, _, nm in p["pins"]}
    for pad in fp.Pads():
        nn = pn.get(str(pad.GetNumber()))
        if nn:
            pad.SetNet(net(nn))
    board.Add(fp)
    fps[p["ref"]] = fp

for ref, x, y in design.MOUNT_HOLES + [("MH2", W - 3.5, 3.5), ("MH12", W - 3.5, H - 3.5)]:
    fp = load(MH_FP)
    fp.SetReference(ref)
    fp.SetPosition(V(x, y))
    fp.Reference().SetVisible(False)
    board.Add(fp)

DAC_HOLES = [(DAC_X + mx, DAC_Y - (my - 2.54)) for mx in (2.54, 27.94) for my in (2.54, 17.78)]
ESP_MID_Y = (11.94 + 29.72) / 2
ESP_X0 = W - ESP_LEN
ESP_HOLES = [(ESP_X0 + 1.58 + dx, ESP_MID_Y + dy) for dx in (0, 54.15) for dy in (-18.25 / 2, 18.25 / 2)]
for i, (x, y) in enumerate(ESP_HOLES):
    fp = load("MountingHole:MountingHole_2.2mm_M2")
    for pad in fp.Pads():
        pad.SetSize(pcbnew.VECTOR2I(MM(1.66), MM(1.66)))
        pad.SetDrillSize(pcbnew.VECTOR2I(MM(1.66), MM(1.66)))
    fp.SetReference("MH%d" % (8 + i))
    fp.SetPosition(V(x, y))
    fp.Reference().SetVisible(False)
    board.Add(fp)
for i, (x, y) in enumerate(DAC_HOLES):
    fp = load("MountingHole:MountingHole_2.7mm_M2.5")
    fp.SetReference("MH%d" % (4 + i))
    fp.SetPosition(V(x, y))
    fp.Reference().SetVisible(False)
    board.Add(fp)

for fp in board.GetFootprints():
    if fp.GetReference().startswith("MH") or fp.GetReference() in ("J1", "J2"):
        for g in list(fp.GraphicalItems()):
            if g.GetLayer() in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
                fp.Remove(g)
for r_ in ("J1", "J2", "J3"):
    fps[r_].Reference().SetVisible(False)

# Board outline
for (x1, y1, x2, y2) in [(0, 0, W, 0), (W, 0, W, H), (W, H, 0, H), (0, H, 0, 0)]:
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(V(x1, y1))
    s.SetEnd(V(x2, y2))
    s.SetLayer(pcbnew.Edge_Cuts)
    s.SetWidth(MM(0.1))
    board.Add(s)

# ---------------- router ----------------
NX, NY = int(W / GRID) + 1, int(H / GRID) + 1
cx = lambda x: int(round(x / GRID))
gx = lambda i: i * GRID


class Obs:
    def __init__(self):
        self.items = []  # (net, kind, x, y, r)  kind pad/track/via/hole


def stencil(r):
    n = int(math.ceil(r / GRID))
    return [(dx, dy) for dx in range(-n, n + 1) for dy in range(-n, n + 1) if math.hypot(dx, dy) * GRID < r - 1e-9]


def stamp(arr, ix, iy, st):
    for dx, dy in st:
        x, y = ix + dx, iy + dy
        if 0 <= x < NX and 0 <= y < NY:
            arr[x, y] = True


R_PAD = 0.85 + CLR + TRK / 2          # track center vs pad
R_TRK = TRK + CLR                     # track center vs track center
R_VIA = VIA_D / 2 + CLR + TRK / 2     # track center vs via center
R_VV = VIA_D + CLR                    # via center vs via center / other via
pad_items = []  # (netname, x, y, rpad)
smd_items = []  # (netname, x, y, half-width, half-height), F.Cu only
for fp in board.GetFootprints():
    for pad in fp.Pads():
        pos = pad.GetPosition()
        if pad.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
            bb = pad.GetBoundingBox()
            smd_items.append((pad.GetNet().GetNetname() if pad.GetNetCode() else "", pos.x / 1e6, pos.y / 1e6,
                              bb.GetWidth() / 2e6, bb.GetHeight() / 2e6))
            continue
        sz = pad.GetSize()
        r = max(sz.x, sz.y) / 2 / 1e6
        if pad.GetShape() == pcbnew.PAD_SHAPE_RECT:
            r = math.hypot(sz.x, sz.y) / 2 / 1e6
        pad_items.append((pad.GetNet().GetNetname() if pad.GetNetCode() else "", pos.x / 1e6, pos.y / 1e6, r))

ST = {}
for (x, y) in DAC_HOLES:
    pad_items.append(("", x, y, 1.35))


def st(r):
    k = round(r, 3)
    if k not in ST:
        ST[k] = stencil(r)
    return ST[k]


tracks = []  # (net, layer, x1,y1,x2,y2)
vias = []    # (net, x, y)


def stamp_box(arr, x, y, hx, hy):
    for ix in range(cx(x - hx) + 1, cx(x + hx) + 1):
        for iy in range(cx(y - hy) + 1, cx(y + hy) + 1):
            if 0 <= ix < NX and 0 <= iy < NY:
                arr[ix, iy] = True


SMD_XY_RAW = {(x, y) for (_, x, y, _, _) in smd_items}
SMD_XY = {(round(x, 3), round(y, 3)) for (_, x, y, _, _) in smd_items}


def layers_for(x, y):
    return [0] if (round(x, 3), round(y, 3)) in SMD_XY else [0, 1]


def blocked_for(netname):
    """Boolean arrays [layer][x,y]: True where a track of netname cannot be centered; vblock for vias."""
    tb = [np.zeros((NX, NY), bool), np.zeros((NX, NY), bool)]
    vb = np.zeros((NX, NY), bool)
    # board edge keep-out
    m = int(0.6 / GRID)
    for L in range(2):
        tb[L][:m, :] = tb[L][-m:, :] = True
        tb[L][:, :m] = tb[L][:, -m:] = True
    vb[:m + 1, :] = vb[-m - 1:, :] = True
    vb[:, :m + 1] = vb[:, -m - 1:] = True
    for (n, x, y, r) in pad_items:
        if n == netname and n != "":
            stamp(vb, cx(x), cx(y), st(r + 0.3 + VIA_D / 2))
            continue
        for L in range(2):
            stamp(tb[L], cx(x), cx(y), st(r + CLR + TRK / 2 + 0.2))
        stamp(vb, cx(x), cx(y), st(r + CLR + VIA_D / 2 + 0.2))
    for (n, x, y, hx, hy) in smd_items:
        if n == netname and n != "":
            stamp_box(vb, x, y, hx + 0.3 + VIA_D / 2, hy + 0.3 + VIA_D / 2)
            continue
        stamp_box(tb[0], x, y, hx + CLR + TRK / 2, hy + CLR + TRK / 2)
        stamp_box(vb, x, y, hx + CLR + VIA_D / 2 + 0.1, hy + CLR + VIA_D / 2 + 0.1)
    for (n, L, x1, y1, x2, y2) in tracks:
        if n == netname:
            continue
        steps = max(1, int(max(abs(x2 - x1), abs(y2 - y1)) / GRID))
        for i in range(steps + 1):
            x = x1 + (x2 - x1) * i / steps
            y = y1 + (y2 - y1) * i / steps
            stamp(tb[L], cx(x), cx(y), st(R_TRK))
            stamp(vb, cx(x), cx(y), st(TRK / 2 + CLR + VIA_D / 2))
    for (n, x, y) in vias:
        if n == netname:
            continue
        for L in range(2):
            stamp(tb[L], cx(x), cx(y), st(R_VIA))
        stamp(vb, cx(x), cx(y), st(R_VV))
    return tb, vb


def route_net(name, pads):
    """pads: list of (x,y). Connect all with Manhattan A* on two layers."""
    if len(pads) < 2:
        return True
    tb, vb = blocked_for(name)
    # pad's own cell must be passable even if close to others
    for (x, y) in pads:
        for L in range(2):
            tb[L][cx(x), cx(y)] = False
        vb[cx(x), cx(y)] = True  # vias on pads are not allowed
    connected = set()  # (ix, iy, layer)
    for L in layers_for(*pads[0]):
        connected.add((cx(pads[0][0]), cx(pads[0][1]), L))
    remaining = list(pads[1:])
    ok = True
    # prefer starting with nearest
    while remaining:
        # choose remaining pad nearest to any connected cell
        remaining.sort(key=lambda p: min(abs(cx(p[0]) - c[0]) + abs(cx(p[1]) - c[1]) for c in connected))
        px, py = remaining.pop(0)
        sx, sy = cx(px), cx(py)
        start = [(sx, sy, L) for L in layers_for(px, py)]
        goal = connected
        dist = {}
        pq = []
        for s in start:
            dist[s] = (0, None)
            heapq.heappush(pq, (0, s))
        found = None
        while pq:
            d, cur = heapq.heappop(pq)
            if dist[cur][0] < d:
                continue
            if cur in goal:
                found = cur
                break
            x, y, L = cur
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = x + dx, y + dy
                if 0 <= nx < NX and 0 <= ny < NY and not tb[L][nx, ny]:
                    # discourage wrong-way routing a bit: layer 0 prefers vertical, layer 1 horizontal
                    pen = 1 if ((L == 0) == (dx != 0)) else 0
                    nd = d + 10 + pen * 3
                    n = (nx, ny, L)
                    if n not in dist or nd < dist[n][0]:
                        dist[n] = (nd, cur)
                        heapq.heappush(pq, (nd, n))
            nl = 1 - L
            if not vb[x, y] and not tb[nl][x, y]:
                nd = d + 60
                n = (x, y, nl)
                if n not in dist or nd < dist[n][0]:
                    dist[n] = (nd, cur)
                    heapq.heappush(pq, (nd, n))
        if not found:
            print("FAILED to route", name, "pad", px, py, "goal", [(gx(c[0]), gx(c[1]), c[2]) for c in list(goal)[:2]], "reach", len(dist), "startblocked", [bool(tb[L][sx, sy]) for L in (0, 1)], "goalnbrs", [[bool(tb[0][c[0] + d, c[1]]) for d in (-1, 1)] for c in list(goal)[:1]])
            ok = False
            continue
        path = []
        c = found
        while c is not None:
            path.append(c)
            c = dist[c][1]
        # path goes goal -> start; emit segments
        emit_path(name, path, (px, py))
        for c in path:
            connected.add(c)
        # make via locations connected on both layers
        for k in range(1, len(path)):
            if path[k][2] != path[k - 1][2]:
                connected.add((path[k][0], path[k][1], 0))
                connected.add((path[k][0], path[k][1], 1))
        # refresh blockers for own net not needed (same net passable)
    return ok


def emit_path(name, path, pad_xy):
    # path: list of cells from goal to start(pad). Merge colinear runs.
    pts = [(gx(c[0]), gx(c[1]), c[2]) for c in path]
    # first/last connect to true pad centre
    segs = []
    run_start = 0
    for i in range(1, len(pts)):
        if pts[i][2] != pts[i - 1][2]:
            if i - 1 > run_start:
                segs.append((pts[run_start], pts[i - 1]))
            vias.append((name, pts[i][0], pts[i][1]))
            run_start = i
            continue
        if i - run_start >= 2:
            d1 = (pts[i - 1][0] - pts[run_start][0], pts[i - 1][1] - pts[run_start][1])
            d2 = (pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
            if (d1[0] != 0) != (d2[0] != 0) or (d1[1] != 0) != (d2[1] != 0):
                segs.append((pts[run_start], pts[i - 1]))
                run_start = i - 1
    if len(pts) - 1 > run_start:
        segs.append((pts[run_start], pts[-1]))
    for a, b in segs:
        tracks.append((name, a[2], a[0], a[1], b[0], b[1]))
    # stub from the last point to the true pad centre
    last = pts[-1]
    if abs(last[0] - pad_xy[0]) > 1e-6 or abs(last[1] - pad_xy[1]) > 1e-6:
        tracks.append((name, last[2], last[0], last[1], pad_xy[0], pad_xy[1]))


def pad_xy_by_net():
    d = {}
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNetCode():
                p = pad.GetPosition()
                d.setdefault(pad.GetNet().GetNetname(), []).append((p.x / 1e6, p.y / 1e6))
    return d


pads_by_net = pad_xy_by_net()

# Escape stubs: each SMD pad gets a short F.Cu track straight out of the pad onto the grid
STUB = 2.0
stub_end = {}
for (n, x, y, hx, hy) in smd_items:
    if n == "":
        continue
    sign = -1 if x < PLACE["U1"][0] else 1
    ex = round((x + sign * STUB) / GRID) * GRID
    stub_end[(x, y)] = (ex, y)
    tracks.append((n, 0, x, y, ex, y))
for n in pads_by_net:
    pads_by_net[n] = [stub_end.get(p, p) for p in pads_by_net[n]]
SMD_XY_RAW = set(stub_end.values())
SMD_XY = {(round(x, 3), round(y, 3)) for (x, y) in SMD_XY_RAW}
order = [n for n in pads_by_net if n != "GND"]
order.sort(key=lambda n: (not n.startswith("RS_"), len(pads_by_net[n])))
fail = False
for n in order:
    if not route_net(n, sorted(set(pads_by_net[n]))):
        fail = True

# Tie SMD GND pads to the nearest through-hole GND pad (the pour can't reach them between neighbours)
gnd_all = sorted(set(pads_by_net.get("GND", [])))
gnd_th = [p for p in gnd_all if p not in SMD_XY_RAW]
for p in [p for p in gnd_all if p in SMD_XY_RAW]:
    q = min(gnd_th, key=lambda t: abs(t[0] - p[0]) + abs(t[1] - p[1]))
    if not route_net("GND", [p, q]):
        fail = True

for (n, L, x1, y1, x2, y2) in tracks:
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(V(x1, y1))
    t.SetEnd(V(x2, y2))
    t.SetWidth(MM(TRK))
    t.SetLayer(pcbnew.F_Cu if L == 0 else pcbnew.B_Cu)
    t.SetNet(net(n))
    board.Add(t)
for (n, x, y) in vias:
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(V(x, y))
    v.SetWidth(MM(VIA_D))
    v.SetDrill(MM(VIA_H))
    v.SetNet(net(n))
    board.Add(v)

# GND pours on both layers
for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net("GND"))
    z.SetMinThickness(MM(0.25))
    z.SetLocalClearance(MM(0.3))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    o = z.Outline()
    o.NewOutline()
    for (x, y) in [(0.3, 0.3), (W - 0.3, 0.3), (W - 0.3, H - 0.3), (0.3, H - 0.3)]:
        o.Append(MM(x), MM(y))
    board.Add(z)


# ---------------- silkscreen ----------------
def text(s, x, y, size=1.0, layer=pcbnew.F_SilkS, angle=0, justify=None):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetPosition(V(x, y))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
    t.SetTextThickness(MM(0.15))
    t.SetTextAngleDegrees(angle)
    if justify == "left":
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    board.Add(t)


text("ESP32-S3-ETH: USB-C/RJ45 end at right ->", 36, 41.8 + DY, 0.9)
for i, n in enumerate(design.H1_PINS):
    if n in design.H1_SILK:
        text(design.H1_SILK[n], ESP_PIN1_X - 2.54 * i, 32.5 + DY, 0.8, angle=90)
for i, n in enumerate(design.H2_PINS):
    if n in design.H2_SILK:
        text(design.H2_SILK[n], ESP_PIN1_X - 2.54 * i, 26.5 + DY, 0.8, angle=90)
# ESP32-S3-ETH outline (72.8 x 21), USB-C end flush with the right board edge
for (a, b, c_, d) in [(ESP_X0 + 0.4, ESP_MID_Y - 10.5, W - 0.4, ESP_MID_Y - 10.5), (W - 0.4, ESP_MID_Y - 10.5, W - 0.4, ESP_MID_Y + 10.5),
                      (W - 0.4, ESP_MID_Y + 10.5, ESP_X0 + 0.4, ESP_MID_Y + 10.5), (ESP_X0 + 0.4, ESP_MID_Y + 10.5, ESP_X0 + 0.4, ESP_MID_Y - 10.5)]:
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(V(a, b))
    s.SetEnd(V(c_, d))
    s.SetLayer(pcbnew.F_SilkS)
    s.SetWidth(MM(0.15))
    board.Add(s)
# DAC module outline (30.48 x 20.32); 3.5 mm jack end faces the right board edge
mx1, mx2 = DAC_X, DAC_X + 30.48
my1, my2 = DAC_Y - 17.78, DAC_Y + 2.54
for (a, b, c, d) in [(mx1, my1, mx2, my1), (mx2, my1, mx2, my2), (mx2, my2, mx1, my2), (mx1, my2, mx1, my1)]:
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(V(a, b))
    s.SetEnd(V(c, d))
    s.SetLayer(pcbnew.F_SilkS)
    s.SetWidth(MM(0.15))
    board.Add(s)
text("Adafruit 6250 DAC (jack ->)", DAC_X + 15, my1 + 1.5, 0.9)
text("VIN GND WS DIN BCK L G R", DAC_X + 6.35 + 8.9, DAC_Y + 2.0 + 0.0, 0.8)
text("JP1 1-2:3V3 2-3:5V", 44.5, 57.6, 0.8)
text("JP2 TX", 48.0, 67.82, 0.8)
text("JP3 RX", 48.0, 72.9, 0.8)
text("1-2 straight", 43.5, 76.4, 0.8)
text("2-3 swap", 43.5, 77.8, 0.8)
text("ZoneBridge carrier", 15, H - 1.4, 1.2)
text("DB9 M: 2=TX 3=RX 5=GND", 44.5, H - 2.0, 0.8)

board.Save(OUT)
board = pcbnew.LoadBoard(OUT)
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
board.Save(OUT)
print("saved", OUT, "tracks", len(tracks), "vias", len(vias), "FAILED" if fail else "all routed")

