"""Viability agent vs finite state machine, with export to GIF / MP4.
Keys: SPACE reset | G save GIF | M save MP4.   Requires: pip install pillow
MP4 additionally needs: pip install imageio imageio-ffmpeg"""
import tkinter as tk
import math, random
from types import SimpleNamespace
from PIL import Image, ImageDraw

W = 500
S, G = (60, 440), (440, 60)
OBS = [(250, 250, 50), (165, 335, 35), (335, 165, 35), (130, 200, 35),
       (370, 330, 35), (250, 110, 30), (400, 240, 28)]
PB, KAPPA = 0.02, 0.0022
V = math.sqrt(PB / KAPPA)                        # optimal cruise speed v*
R, M0, K, E0, NC = 6, 50, 15, 20.0, 24
TITLES = ("Viability: barrier field + Gibbs policy", "Finite state machine: SEEK / TURN")
KINDS, COLS = ("viab", "fsm"), ("#60a5fa", "#fbbf24")
cos, sin, hypot, atan2, pi = math.cos, math.sin, math.hypot, math.atan2, math.pi


def margins(x, y):
    return [hypot(x - cx, y - cy) - r - R for cx, cy, r in OBS] + [x - R, W - x - R, y - R, W - y - R]


def cost(x, y, h, th):
    ms = margins(x, y)
    if min(ms) <= 0:
        return None
    barrier = -K * sum(math.log(min(m, M0) / M0) for m in ms)
    turn = 3 * abs((th - h + pi) % (2 * pi) - pi) / pi
    return hypot(x - G[0], y - G[1]) + barrier + turn


class Agent:
    def __init__(self, kind):
        self.kind, self.p, self.e, self.s = kind, list(S), E0, "running"
        self.h, self.st, self.t, self.ta = atan2(G[1] - S[1], G[0] - S[0]), "SEEK", 0, 0
        self.tr = [tuple(S)]

    def viab(self, x, y):
        c = [(cost(x + V * cos(t), y + V * sin(t), self.h, t), t) for t in (2 * pi * k / NC for k in range(NC))]
        c = [(a, t) for a, t in c if a is not None]
        if not c:
            return None
        tau = max(0.05, 0.02 * min(margins(x, y)))
        c0 = min(a for a, _ in c)
        return random.choices([t for _, t in c], [math.exp(-(a - c0) / tau) for a, _ in c])[0]

    def fsm(self, x, y):
        ga = atan2(G[1] - y, G[0] - x)
        if self.st == "SEEK" and min(margins(x + 40 * cos(ga), y + 40 * sin(ga))) < 15:
            self.st, self.t, self.ta = "TURN", 25, ga + pi / 2
        if self.st == "TURN":
            self.t -= 1
            if self.t <= 0:
                self.st = "SEEK"
            return self.ta
        return ga

    def step(self):
        if self.s != "running":
            return
        x, y = self.p
        th = self.viab(x, y) if self.kind == "viab" else self.fsm(x, y)
        if th is None:
            self.s = "boxed in"
            return
        self.h = th
        x, y = x + V * cos(th), y + V * sin(th)
        self.p = [x, y]
        self.tr.append((x, y))
        self.e -= PB + KAPPA * V * V
        if min(margins(x, y)) <= 0:
            self.s = "crashed"
        elif self.e <= 0:
            self.s = "out of fuel"
        elif hypot(x - G[0], y - G[1]) < 14:
            self.s = "arrived"


def field_at(x, y):
    d = hypot(G[0] - x, G[1] - y) or 1
    fx, fy = (G[0] - x) / d, (G[1] - y) / d
    for cx, cy, r in OBS:
        dd = hypot(x - cx, y - cy) or 1
        m = dd - r - R
        if 0 < m < M0:
            fx += K / m * (x - cx) / dd
            fy += K / m * (y - cy) / dd
    n = hypot(fx, fy) or 1
    return fx / n, fy / n


def scene(c, title, arrows):
    c.create_text(W / 2, 14, text=title, fill="#cfd8ea", font=("Helvetica", 12, "bold"))
    if arrows:
        for gx in range(25, W, 25):
            for gy in range(35, W, 25):
                if min(margins(gx, gy)) > 0:
                    ux, uy = field_at(gx, gy)
                    c.create_line(gx, gy, gx + 13 * ux, gy + 13 * uy, arrow=tk.LAST, fill="#2b3b5c")
    for cx, cy, r in OBS:
        if arrows:
            c.create_oval(cx - r - R - M0, cy - r - R - M0, cx + r + R + M0, cy + r + R + M0, outline="#1f2a44", dash=(2, 5))
        c.create_oval(cx - r, cy - r, cx + r, cy + r, fill="#4a2434", outline="#d0607e", width=2)
    c.create_oval(G[0] - 14, G[1] - 14, G[0] + 14, G[1] + 14, outline="#4ade80", width=2)
    c.create_text(G[0], G[1], text="G", fill="#4ade80")


def draw(c, a, col):
    c.delete("d")
    if len(a.tr) > 1:
        c.create_line(*[v for pt in a.tr for v in pt], fill=col, width=2, tags="d")
    x, y = a.p
    c.create_oval(x - R, y - R, x + R, y + R, fill={"running": col, "arrived": "#4ade80"}.get(a.s, "#ef4444"), outline="white", tags="d")
    c.create_rectangle(10, W - 16, 10 + 150 * max(a.e, 0) / E0, W - 8, fill=col, outline="", tags="d")
    c.create_text(170, W - 12, anchor="w", fill="#cfd8ea", tags="d",
                  text=f"fuel {max(a.e, 0):.1f}   {a.s}" + (f"   [{a.st}]" if a.kind == "fsm" else ""))


class PilCanvas:
    """Offscreen stand-in exposing the few Canvas methods scene()/draw() use."""
    def __init__(self):
        self.im = Image.new("RGB", (W, W), "#0f1420")
        self.d = ImageDraw.Draw(self.im)

    def snap(self):
        self.base = self.im.copy()

    def delete(self, _):
        self.im.paste(self.base)

    def create_line(self, *pts, fill="white", width=1, arrow=None, **kw):
        self.d.line(list(pts), fill=fill, width=int(width))
        if arrow:
            x0, y0, x1, y1 = pts
            a = atan2(y1 - y0, x1 - x0)
            for s in (-0.5, 0.5):
                self.d.line([x1, y1, x1 - 5 * cos(a + s), y1 - 5 * sin(a + s)], fill=fill)

    def create_oval(self, x0, y0, x1, y1, fill="", outline="", width=1, **kw):
        self.d.ellipse([x0, y0, x1, y1], fill=fill or None, outline=outline or None, width=int(width))

    def create_rectangle(self, x0, y0, x1, y1, fill="", outline="", **kw):
        self.d.rectangle([x0, y0, x1, y1], fill=fill or None, outline=outline or None)

    def create_text(self, x, y, text="", fill="white", anchor="center", **kw):
        x0 = x - self.d.textlength(text) / 2 if anchor == "center" else x
        self.d.text((x0, y - 6), text, fill=fill)


def export(fmt):
    if not rec:
        return
    pcs = [PilCanvas(), PilCanvas()]
    for p, t, ar in zip(pcs, TITLES, (True, False)):
        scene(p, t, ar)
        p.snap()
    frames = []
    for i in range(0, len(rec), 2):              # every 2nd frame, 25 fps playback = live speed
        im = Image.new("RGB", (2 * W, W))
        for j, p in enumerate(pcs):
            pos, e, s, st = rec[i][j]
            tr = [tuple(S)] + [r[j][0] for r in rec[:i + 1]]
            draw(p, SimpleNamespace(kind=KINDS[j], p=pos, e=e, s=s, st=st, tr=tr), COLS[j])
            im.paste(p.im, (j * W, 0))
        frames.append(im)
    name = f"viability_vs_fsm.{fmt}"
    try:
        if fmt == "mp4":
            import imageio.v2 as iio
            import numpy as np
            iio.mimsave(name, [np.asarray(f) for f in frames], fps=25, macro_block_size=1)
        else:
            frames[0].save(name, save_all=True, append_images=frames[1:], duration=40, loop=0, optimize=True)
        root.title(f"saved {name} ({len(frames)} frames)")
    except Exception as ex:
        root.title(f"could not save {fmt}: {ex}")


root = tk.Tk()
root.title("SPACE reset | G save GIF | M save MP4")
cv = [tk.Canvas(root, width=W, height=W, bg="#0f1420", highlightthickness=0) for _ in range(2)]
for c, t, ar in zip(cv, TITLES, (True, False)):
    c.pack(side=tk.LEFT)
    scene(c, t, ar)
ags, rec, hold = [Agent(k) for k in KINDS], [], 0


def reset(_=None):
    global hold
    ags[:] = [Agent(k) for k in KINDS]
    rec.clear()
    hold = 0
    root.title("SPACE reset | G save GIF | M save MP4")


def tick():
    global hold
    for a, c, col in zip(ags, cv, COLS):
        a.step()
        draw(c, a, col)
    hold = 0 if any(a.s == "running" for a in ags) else hold + 1
    if hold <= 30:                               # keep ~0.6 s of the final pose
        rec.append([(list(a.p), a.e, a.s, a.st) for a in ags])
    root.after(20, tick)


root.bind("<space>", reset)
root.bind("<g>", lambda _: export("gif"))
root.bind("<m>", lambda _: export("mp4"))
tick()
root.mainloop()
