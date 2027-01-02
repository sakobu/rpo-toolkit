# Formation Design

This document covers the formation-design vocabulary implemented in `rpo-core`. For the
architectural positioning (advisory vs enforced, ground-based vs flight software), see the
**Formation Design** section of [the README](../README.md#formation-design).

The toolkit implements the quasi-nonsingular ROE formation-design vocabulary from D'Amico
2010 directly:

- **Passively safe** is a result: without burns, the deputy keeps a passive separation for a
  free-drift time. It is only true for those two numbers, such as "200 m for 24 h".
- **e/i separation** is the technique that gets there: parallel or anti-parallel relative
  e and i vectors, so that the radial and cross-track offsets never vanish together. Alone it
  does not make an orbit passively safe, because drag and J2 wear it down.
- **Passive separation** (minimum of D'Amico Eq. 2.21): the smallest radial/cross-track
  distance over a revolution. Seen along the flight path, the deputy moves on an ellipse that
  the e/i vectors shape and the relative semi-major axis shifts up or down. The separation is
  the distance from the chief to that ellipse. D'Amico Eq. 2.22 is the case without a shift;
  it overstates the separation as soon as drag changes the relative semi-major axis.
- **Passively safe perch** (D'Amico Eq. 2.32): on departure from a far-field approach, the perch
  can be replaced by one that keeps a requested separation without burns for a requested time,
  one day unless set. The app offers **both** the nominal perch, the one that was asked for, and the
  passively safe one. Default is nominal; the analyst explicitly opts in. A perch that already keeps the
  separation stays as it is.
- **Passively safe arrivals at waypoints** (D'Amico Eqs. 2.17, 2.21 to 2.23): for each user-placed
  waypoint, an arrival at _exactly_ the same position that keeps the separation without burns
  for the same time. Shown as an advisory card next to the planned arrival.
- **Transit monitoring** (D'Amico Eqs. 2.28–2.30) — per-leg e/i separation profiles along
  each coast arc with mission-wide minimum flagged. Eq. 2.28 is the J2 secular rate of δα,
  Eq. 2.29 the integrated form δα(t) that yields the per-leg profile, and Eq. 2.30 is the
  relative-perigee drift `dφ/du = (3/2)γ(5cos²i−1)`. Red zones identify when the formation
  would temporarily lose passive-abort capability during a guided approach.
- **Free-drift abort analysis** (D'Amico Eq. 2.33, bounded-motion criterion) — per-leg
  diagnostic showing what happens if the departure burn doesn't fire. Eq. 2.33 is the
  closed-orbit condition `γ·sin(2i)·Δi + (1/7)·Δa/a = 0`; abort analysis evaluates a given
  ROE state against it. Runs alongside the nominal plan, not after it.

## How a design holds over time

Two effects wear a formation down when nobody burns:

- **Differential drag** lowers one spacecraft relative to the other at a nearly constant rate,
  which shifts the relative ellipse (D'Amico Eq. 2.37). A 6U cubesat next to a 500 kg
  servicer loses about 5 m per orbit at 400 km and 25 m at 300 km.
- **J2** turns the e-vector and shears the i-vector (Eqs. 2.29, 2.30), about 3.5 degrees per
  day in an ISS-like orbit, so they do not stay parallel.

The design uses the dynamics of the plan, drag included when the propagator has it. It lays the
nominal shape out halfway through the coast and carries it back to the start, which halves what
the drift can take, and then enlarges the shape until the smallest separation over the whole
coast is the requested one (D'Amico Sec. 2.2.2 recommends size to make up for the offset).

Flown for a day in full physics, a perch designed for 200 m, 6U next to 500 kg
(`rpo-nyx/tests/passive_separation.rs`):

| Altitude | Designed with drag | Designed without drag |
| -------- | ------------------ | --------------------- |
| 400 km   | 204 m              | 127 m                 |
| 300 km   | 201 m              | 6 m                   |

Limits:

- A waypoint closer to the flight path of the chief than the separation has no safe arrival,
  whatever the velocity, because every orbit through it comes at least that near. That covers
  any point straight ahead of or behind the chief. The engine says so instead of suggesting one.
- Designed without drag in the propagator, the separation holds only for spacecraft with the
  same ballistic coefficient.
- The separation is counted from the flight path, as the two spacecraft pass each other.
  Near-circular chief orbits only (e below about 0.1).

## Missions that start in proximity

A perch is where a transfer ends. A deputy already in proximity has no transfer, so there is no
perch to design: the plan starts from the deputy's own state, and safety requirements only add
the advisory waypoint and transit results. Moving the start would plan from a state the deputy
does not have.

## Why advisory, not enforced

Short maneuver legs naturally produce poor intermediate e/i geometry even when operational
safety (3D keep-out distance) is fully satisfied. Enforcing e/i as a hard planning constraint
would reject many otherwise operationally safe guided approaches. The tool enforces what must
not be violated (keep-out distance, checked along the whole path, not only at samples) and evaluates what
requires analyst judgment (passive safety, advisory cards with explicit opt-in).

## Primitive → equation mapping

| Primitive                         | Function                                                              | Source                 |
| --------------------------------- | --------------------------------------------------------------------- | ---------------------- |
| Passive separation                | `compute_ei_separation()`                                             | D'Amico Eqs. 2.21–2.23 |
| Passively safe arrival            | `design_passively_safe_arrival()` → `accept_passively_safe_arrival()` | D'Amico Eq. 2.17, 2.23 |
| Passively safe perch              | `design_perch()` → `apply_perch_design()`                             | D'Amico Eq. 2.32       |
| Transit e/i profile               | `assess_transit_safety()`                                             | D'Amico Eqs. 2.28–2.30 |
| Free-drift abort + bounded-motion | `compute_free_drift_analysis()`                                       | D'Amico Eq. 2.33       |

## See also

Collision avoidance (COLA) is a separate module — reactive burn planning via inverse GVE
when POCA crosses a threshold, rather than passive-geometry design. Sources: D'Amico §2.4
(Relative Orbit Control), Eqs. 2.38–2.41, 2.44, 2.50–2.56. Code: `rpo-core/mission/avoidance/`.
The burn is sized with the near-circular form of Eq. 2.38 and then checked with the exact
burn map in `rpo-core/elements/gve.rs`, which targeting uses as well.

## References

- D'Amico, _Autonomous Formation Flying in Low Earth Orbit_, PhD thesis, TU Delft 2010.
  [PDF](references/Damico_PhD.pdf).
