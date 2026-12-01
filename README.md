# Shuttlecock Flight Lab

A 3D badminton shuttlecock simulator that runs in the browser. It models the shuttle as a spinning rigid body: air drag, the flip from skirt-first to cork-first after the hit, spin from the feathers, and contact with the net and floor. The page also checks the model against published high-speed camera measurements.

## Run it

**Live demo:** https://harishduda.github.io/shuttlecock-flight-lab/

Or open `index.html` in any modern browser. It is a single file. It needs an internet connection to load three.js and the fonts from a CDN.

**Controls:** pick a shot (Clear, Smash, Drop, Drive, Lift, Net shot) or set speed, angle, contact point, wind, altitude and temperature yourself. <kbd>Space</kbd> hits, <kbd>1</kbd>–<kbd>6</kbd> pick a shot, <kbd>C</kbd> changes camera. Use the **Follow** camera with slow motion to watch the flip.

## The model

| Part | How it's modelled |
|---|---|
| Drag | Quadratic drag ½ρC<sub>d</sub>Av² acting at the skirt's centre of pressure, 3.0 cm behind the centre of mass. C<sub>d</sub> is solved from the terminal speed (≈0.54 for 6.7 m/s with a 66 mm skirt) and rises when the shuttle flies side-on. |
| Flip | Drag behind the centre of mass turns the shuttle like the fins on an arrow. It leaves the racket skirt-first, about 30° off its incoming line, turning at about 1 rad/s per m/s of launch speed. |
| Rotation | Full 3D rotation (Euler's equations, quaternions), with moment of inertia 1.2 × 10⁻⁶ kg·m². Damping of the wobble grows with airspeed. |
| Spin | The feathers spin the shuttle about its axis at a rate set by its airspeed. Nylon spins less than feather. |
| Air | Density from altitude (ISA pressure) and temperature. Wind along and across the court. |
| Contact | Net 1.524 m high, with tape clips and catches. The cork bounces at about 18% of its impact speed. Landings are called IN or OUT on the doubles court. |

The model runs at 5,000 steps per second, using a semi-implicit Euler method.

## Checked against published data

| Check | Published | Model |
|---|---|---|
| Flip time at 18.6 m/s | 16 ms | 12 ms |
| Flip time at 10.4 m/s | 39 ms | 45 ms |
| Settling time at 18.6 / 10.4 m/s | ~130 / ~180 ms | 112 / 170 ms |
| Terminal speed | 6.7 m/s | 6.70 m/s |
| Drag area C<sub>d</sub>·S | 18.2 ± 1.4 cm² | 18.5 cm² |
| Range of the 9 launches in Cohen et al. Fig. 10 | drag model matched to film | 1.6% average difference |

The measured flip times come from film at 5 ms and 6.5 ms per frame, so they are accurate to about one frame. The starting angle off the racket and the damping were tuned against these flip measurements, so the flip comparison is a calibration. The terminal speed, drag area and trajectory comparisons are independent checks.

## Files

- `src/physics.js`: the physics model, with no dependencies. It also runs in Node (`require('./src/physics.js')`).
- `src/app.html`: the page (three.js scene, controls, charts, validation).
- `build.sh`: puts `src/physics.js` inside `src/app.html` and writes `index.html` (standalone page, used by GitHub Pages) and `shuttle-lab.html` (the same page without the document wrapper, for the Claude artifact).

After editing anything in `src/`, run:

```bash
./build.sh
```

## Sources

1. C. Cohen, B. Darbois Texier, D. Quéré, C. Clanet, [“The physics of badminton”](https://iopscience.iop.org/article/10.1088/1367-2630/17/6/063001), *New J. Phys.* 17, 063001 (2015). Flip measurements, trajectories, drag coefficient. It also quotes Cooke's moment of inertia and centre-of-pressure distance.
2. A. Cooke, [Shuttlecock aerodynamics](https://www.worldbadminton.com/reference/research/documents/5084354.pdf), *Sports Engineering* (1999).
3. J. McLachlan et al., [Aerodynamics of a Badminton Shuttlecock](https://www.worldbadminton.com/reference/research/documents/Aerodynamics_of_a_Badminton_Shuttlecock.pdf).
4. [ISEA 2022 free-flight study](https://docs.lib.purdue.edu/cgi/viewcontent.cgi?article=1095&context=resec-isea).
