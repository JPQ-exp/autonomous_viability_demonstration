# Viability vs. Finite State Machine

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24883060.svg)](https://doi.org/10.5281/zenodo.24883060)

A small, dependency-free demonstration (not an experiment) of **viability-driven navigation**: an agent
crosses a field of obstacles using a repulsive barrier field and a Gibbs-Boltzmann policy, side by side with
a classic **finite state machine** (FSM) doing the same task, at the same speed and with the same fuel.

**Video:** [`assets/viability_vs_fsm.mp4`](assets/viability_vs_fsm.mp4)
(left: viability agent with its vector field; right: FSM)

## Run

```bash
python viability_vs_fsm.py        # tkinter only, SPACE resets
python viability_vs_fsm_rec.py    # same, plus G = save GIF, M = save MP4
pip install pillow                # for GIF export
pip install imageio imageio-ffmpeg  # additionally, for MP4 export
```

## The theory in brief

Based on *A Vector-Geometric Framework for Autonomous Viability and Metabolic Allocation*
(J. C. Perales Quiroga, 2026; [`paper.pdf`](paper.pdf), DOI above). Instead of a reward function, survival is
a **state constraint**: the agent must stay inside a viable set `K` for all time (Aubin's viability theory).

| Idea | Equation | What it does |
|---|---|---|
| Viability cone | `K = {x : Hx ≥ x_min}`, margins `m = Hx − x_min > 0` | Death is any `m_i ≤ 0`. |
| Log-barrier safety field | `Φ = −(1/γ) Σ η_i ln m_i`, `p = −∇Φ = (1/γ) Hᵀ(η ⊘ m)` | Repulsion that diverges at the boundary; urgency emerges without tuning rewards. |
| Optimal cruise speed | `E(v) = D(P_basal/v + κv)` → `v* = √(P_basal/κ)`, `E_min = 2D√(κP_basal)` | Energy-minimizing speed; a gap is crossable iff `E_tank > E_min`. |
| Tangent-cone filter | discard `u` with `ẋ ∉ T_K(x)` | Unsafe velocities are never candidates. |
| Gibbs-Boltzmann policy | `π(u_j) ∝ exp(−β c_j)`, `β = 1/τ(m)` | Exploratory when safe (`β→0`), greedy and safe near the boundary (`β→∞`). |

The paper also covers metabolic allocation (orthogonal projection on a conservation hyperplane) and the
energetic cost of belief updates (`λ·D_KL`); the demo does not use these.

### How the demo maps to the theory

- **Margins:** distance to each obstacle and wall (minus body radius), so `m_cone` is spatial here.
- **Barrier field:** the faint arrows are `−∇(distance to goal + log barrier)`; dashed rings show its range.
- **Policy:** 24 candidate velocities at speed `v*`; those leaving `K` are discarded, the rest are sampled
  by Gibbs-Boltzmann with `τ` proportional to the smallest margin.
- **Fuel:** drains at `P_basal + κv²` per step (Eq. 13); running out ends the run.
- **FSM baseline:** `SEEK` the goal; if the point 40 px ahead is too close to an obstacle, `TURN` 90° for 25
  steps, then `SEEK` again. It has no notion of margin, so it can clip obstacles or waste fuel.

The point is qualitative: the FSM encodes *what to do* in hand-picked situations, while the viability agent
encodes *what must never happen* and lets safe behavior follow from the geometry. The Gibbs sampling is
stochastic, so runs differ slightly.

## Citation

Cite via the Zenodo record: <https://doi.org/10.5281/zenodo.24883060>

## References

1. Aubin, *Viability Theory*, Birkhäuser, 1991.
2. Kooijman, *Dynamic Energy Budget Theory for Metabolic Organisation*, CUP, 2010.
3. Ames et al., "Control barrier functions: Theory and applications," ECC 2019.
4. Charnov, "Optimal foraging, the marginal value theorem," *Theor. Popul. Biol.*, 1976.
5. Boyd & Vandenberghe, *Convex Optimization*, CUP, 2004.