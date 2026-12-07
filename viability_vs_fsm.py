"""Viability agent (log-barrier field + Gibbs action selection) vs a finite state machine.
Same world, same speed, same fuel. Press SPACE to reset. Run: python viability_vs_fsm.py"""
import tkinter as tk
import math, random

W = 500
S, G = (60, 440), (440, 60)                      # start, goal
OBS = [(250, 250, 50), (165, 335, 35), (335, 165, 35), (130, 200, 35),
       (370, 330, 35), (250, 110, 30), (400, 240, 28)]
PB, KAPPA = 0.02, 0.0022                         # basal power, drag
V = math.sqrt(PB / KAPPA)                        # optimal cruise speed v* (eq. 14)
R, M0, K, E0, NC = 6, 50, 15, 20.0, 24           # body, barrier range, barrier weight, fuel, candidates
cos, sin, hypot, atan2, pi = math.cos, math.sin, math.hypot, math.atan2, math.pi


def margins(x, y):                               # safety margin vector m_cone (obstacles + walls)
    return [hypot(x - cx, y - cy) - r - R for cx, cy, r in OBS] + [x - R, W - x - R, y - R, W - y - R]


def cost(x, y, h, th):                           # goal distance + log barrier + inertia; None = outside K
    ms = margins(x, y)
    if min(ms) <= 0:
        return None
    barrier = -K * sum(math.log(min(m, M0) / M0) for m in ms)
    turn = 3 * abs((th - h + pi) % (2 * pi) - pi) / pi
    return hypot(x - G[0], y - G[1]) + barrier + turn


class Agent:
    def __init__(self, kind):
        self.kind, self.p, self.e, self.s = kind, list(S), E0, "running"
        self.h, self.st, self.t, self.ta, self.tr = atan2(G[1] - S[1], G[0] - S[0]), "SEEK", 0, 0, [tuple(S)]

    def viab(self, x, y):                        # Gibbs-Boltzmann over admissible velocities (eq. 18-19)
        c = [(cost(x + V * cos(t), y + V * sin(t), self.h, t), t) for t in (2 * pi * k / NC for k in range(NC))]
        c = [(a, t) for a, t in c if a is not None]
        if not c:
            return None
        tau = max(0.05, 0.02 * min(margins(x, y)))   # tau -> 0 at the boundary: greedy, safe
        c0 = min(a for a, _ in c)
        return random.choices([t for _, t in c], [math.exp(-(a - c0) / tau) for a, _ in c])[0]

    def fsm(self, x, y):                         # SEEK goal; if blocked, TURN 90 deg for 25 steps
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
        self.e -= PB + KAPPA * V * V             # E = (P_basal + kappa v^2) dt  (eq. 13)
        if min(margins(x, y)) <= 0:
            self.s = "crashed"
        elif self.e <= 0:
            self.s = "out of fuel"
        elif hypot(x - G[0], y - G[1]) < 14:
            self.s = "arrived"


def field_at(x, y):                              # -grad(distance + barrier): attraction + repulsion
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


root = tk.Tk()
root.title("Viability vs FSM  (SPACE = reset)")
cv = [tk.Canvas(root, width=W, height=W, bg="#0f1420", highlightthickness=0) for _ in range(2)]
for c, t, ar in zip(cv, ("Viability: barrier field + Gibbs policy", "Finite state machine: SEEK / TURN"), (True, False)):
    c.pack(side=tk.LEFT)
    scene(c, t, ar)
ags = [Agent("viab"), Agent("fsm")]


def reset(_=None):
    ags[:] = [Agent("viab"), Agent("fsm")]


def tick():
    for a, c, col in zip(ags, cv, ("#60a5fa", "#fbbf24")):
        a.step()
        draw(c, a, col)
    root.after(20, tick)


root.bind("<space>", reset)
tick()
root.mainloop()
