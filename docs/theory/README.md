# Theory

[`theory.typ`](theory.typ) is a [Typst](https://typst.app) document with the theory behind the
system. Each section starts from the general theory and ends with this system's actual parameter
values and what they mean:

1. **System and notation:** signal chain, frames, symbols.
2. **Teleoperation:** position vs. rate control, the rate mapping, bilateral force feedback, and
   the operator as an admittance. This explains why feedback gain 0.4 and a 20 N/m centring spring
   work better.
3. **Force sensing and signal processing:** wrenches and lever arms (why the torque limit trips
   first), bias, gravity and zeroing, first-order filters and their delay, deadbands,
   Savitzky–Golay derivatives.
4. **Impedance and admittance control:** causality, why admittance suits the UR3e, the
   mass-damper-spring with its poles, time constants and steady states, the velocity-sum
   structure, the push force along Z, and the safety envelope.
5. **Discrete-time implementation:** RK4 and its stability for the chosen time step.
6. **Stability of the contact loop:** a sufficient condition relating contact stiffness, damping,
   delay and virtual mass.
7. **Peg-in-hole mechanics:** forces at a tapered wall, the sideways force needed to slide,
   jamming and wedging, remote-centre compliance.
8. **Contact limit:** the latch states and the away-only projection.
9. **Identifying an admittance from demonstrations:** equation-error and output-error fits, why
   the mass and the operator's delay can't be separated, correlation measures.
10. **Parameter choices** with the theory and evidence behind each.

## Compiling

```bash
typst compile theory.typ        # from this folder: writes theory.pdf
typst watch theory.typ          # recompile on every save
```

Install Typst from https://github.com/typst/typst/releases (a single binary), with
`cargo install typst-cli`, or `snap install typst`. You can also upload `theory.typ` and the
`figures/` folder to the web editor at https://typst.app. The document uses no packages, only the
fonts built into Typst.

The figures in `figures/` were generated with matplotlib from the admittance model and the
parameters in the code.
