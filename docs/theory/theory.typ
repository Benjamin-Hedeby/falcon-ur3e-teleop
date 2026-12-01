// Theory behind the Falcon -> UR3e teleoperation and the admittance Insert.
// Compile:  typst compile theory.typ        (from this folder; produces theory.pdf)

#set document(title: "Falcon–UR3e teleoperation: theory", author: "falcon-ur3e-teleop")
#set page(paper: "a4", margin: (x: 2.3cm, y: 2.5cm), numbering: "1")
#set text(size: 10.5pt, lang: "en")
#set par(justify: true)
#set heading(numbering: "1.1")
#set math.equation(numbering: "(1)")
#show heading.where(level: 1): it => block(above: 1.6em, below: 0.9em, it)
#show figure.caption: set text(size: 9.5pt)

#let note(body) = block(fill: luma(244), inset: 9pt, radius: 3pt, width: 100%, body)
#let blk(body) = box(stroke: 0.6pt, inset: 6pt, radius: 3pt, body)

#align(center)[
  #text(18pt, weight: "bold")[Theory behind the Falcon–UR3e teleoperation \ and the admittance Insert]
  #v(0.4em)
  #text(11pt)[Peg-in-hole insertion for remote maintenance: teleoperation, force sensing, \ admittance control, contact mechanics and parameter identification]
  #v(0.3em)
  #text(10pt, fill: luma(90))[Companion to the `falcon-ur3e-teleop` repository · December 2026]
]

#v(0.8em)

#note[
  *What this document is.* The repository's README explains how to use the system, and `docs/admittance-tuning/` reports the real-robot experiments. This document explains *why* the system is built the way it is. Each section starts from the general theory and ends with what it means for this system, using the actual values in the code. @sec:summary collects the parameter choices with their justification.
]

#outline(indent: auto, depth: 2)

#pagebreak()

= System and notation <sec:system>

A Novint Falcon (a 3-DoF parallel haptic device, workspace about 10 cm per side, peak force about 9 N) is held by the operator. A ROS 2 node reads its grip position $bold(p)$ and buttons and renders a force $bold(F)_"hand"$ on the grip. The teleop bridge turns the grip position into a velocity command for a Universal Robots UR3e, and turns the force measured by the UR3e's wrist force/torque sensor into $bold(F)_"hand"$. In the *admittance Insert*, a virtual mass-damper-spring driven by the measured contact force adds a velocity of its own to the operator's command. The task is to insert a 733 g gripper housing (the peg) into a tapered socket.

#figure(
  grid(columns: 9, align: horizon + center, column-gutter: 5pt,
    blk[Operator \ hand], [⇄], blk[Falcon \ $bold(p)$, $bold(F)_"hand"$], [⇄],
    blk[Bridge: rate map, \ feedback, admittance], [⇄], blk[UR3e velocity \ control (`speedl`)], [⇄],
    blk[Peg and \ socket]),
  caption: [Signal chain. Forward: grip position → velocity command → robot motion. Back: contact wrench → wrist sensor → filtered, scaled force on the grip. The admittance closes a second, automatic loop from the contact force to the robot velocity.],
) <fig:chain>

*Frames.* `base_link` is the robot's base frame used by the bridge; the controller's `base` frame is `base_link` rotated by $pi$ about $z$, i.e. $R = "diag"(-1, -1, 1)$. Twist commands are sent in `base`. $z$ points up, so insertion is along $-z$. "Sideways" means the $x$–$y$ plane.

#table(
  columns: (auto, 1fr), stroke: none, inset: (x: 6pt, y: 3pt),
  table.header([*Symbol*], [*Meaning*]),
  [$bold(f)$, $bold(tau)$], [force and torque measured by the wrist sensor],
  [$bold(F)$], [contact force on the tool (zeroed, filtered), per axis $F$],
  [$x, v, a$], [virtual admittance displacement, velocity, acceleration (per axis)],
  [$M, D, K$], [virtual mass (kg), damping (N s/m), stiffness (N/m)],
  [$bold(v)_"op"$, $bold(v)_"adm"$], [operator's commanded velocity, admittance velocity],
  [$g$], [force-feedback gain `ft_gain` (N on the grip per N at the tool)],
  [$k_s$], [joystick centring spring `rate_spring` (N/m)],
  [$Delta t$], [sample time: 10 ms (twist, admittance), 5 ms (force loop)],
  [$f_c$, $omega_c$], [filter cut-off frequency (Hz), $omega_c = 2 pi f_c$],
  [$k_e$], [effective stiffness of the contact (socket + peg + arm)],
  [$T$], [total loop delay (sensing, filtering, communication, servo)],
  [$alpha$, $mu$], [taper half-angle (from vertical), friction coefficient],
)

= Teleoperation <sec:teleop>

== Position control and rate control

In *position control* the robot follows the scaled grip displacement, $bold(x)_"robot" = bold(x)_0 + s (bold(p) - bold(p)_0)$. It is intuitive, but the Falcon's 10 cm workspace covers only $10 s$ cm of robot motion. A large $s$ makes fine positioning impossible; a small $s$ needs constant re-clutching.

In *rate control* (joystick control) the grip displacement sets a *velocity*. Any distance can be covered without re-clutching, and fine motion is easy near the centre. The price is that the operator controls position only through an integrator, so corrections are slower, and the grip has no natural "home": a centring spring has to provide one. The insertion task uses rate control streamed as a Cartesian velocity (twist mode).

== The rate mapping <sec:ratemap>

With $bold(d) = bold(p) - bold(p)_0$ the grip offset from where the clutch was pressed and $r = norm(bold(d))$, the bridge commands

$ bold(v)_"op" = cases(
  bold(0) & "if" r <= r_"dz",
  v_max (min(1, (r - r_"dz") / (r_"full" - r_"dz")))^n s_"slider" / 100 dot.op bold(d) / r & "otherwise",
) $ <eq:rate>

with dead zone $r_"dz" = 5$ mm, full deflection $r_"full" = 40$ mm, exponent $n = 2$, maximum speed $v_max$ (`rate_max_speed`; 20 mm/s in the data-collection preset) and the pendant speed slider $s_"slider"$ in percent. The dead zone makes "hands off" mean "stop" even though the grip never rests exactly at $bold(p)_0$. The exponent $n > 1$ makes the speed grow slowly at first, which gives finer control at low speed. Scaling by the slider keeps the command consistent with what the robot can actually do.

== Bilateral force feedback

A teleoperator is *bilateral* when information flows both ways: motion forward, force back. The ideal is *transparency*: the operator feels the environment as if touching it directly, i.e. the impedance felt at the hand equals the environment's impedance (Lawrence 1993). Real systems trade transparency against stability. Delays in the loop, high feedback gains and stiff environments push a force-feedback loop towards oscillation, and every safety margin taken costs transparency (Hokayem and Spong 2006).

Here the feedback is *direct force reflection*: the force on the grip is the measured contact force, scaled,

$ bold(F)_"hand" = "sat"_(F_max) ( -k_s bold(d) + g sigma (norm(tilde(bold(f))) - d_b) / norm(tilde(bold(f))) tilde(bold(f)) ) , $ <eq:ff>

where $tilde(bold(f))$ is the zeroed, low-pass-filtered sensor force in `base_link` (@sec:sensing), $d_b$ the deadband `ft_deadband`, $sigma = plus.minus 1$ the sign `ft_sign`, and $"sat"_(F_max)$ scales the vector down to the cap `ff_max_force` (the Falcon itself peaks at about 9 N). The result is smoothed once more per 5 ms tick ($bold(F) arrow.l bold(F) + 0.3 (bold(F)_"new" - bold(F))$, equivalent to an 11 Hz first-order filter) to soften contact edges.

== The operator as an admittance <sec:operator>

With rate control and force feedback, the operator's hand, the Falcon and the rate mapping together behave like an admittance: a contact force produces a velocity. A simple model shows which knobs matter. Let the hand act as a spring $k_h$ about the position the operator intends, $bold(p)_"int"$. The force balance on the grip is

$ k_s bold(d) + k_h (bold(d) - bold(d)_"int") = g bold(F) quad => quad bold(d) = (g bold(F) + k_h bold(d)_"int") / (k_s + k_h) . $

Linearising the rate mapping @eq:rate around the operating point as $bold(v)_"op" approx c bold(d)$, the part of the velocity caused by the contact force is

$ bold(v)_F = (c g) / (k_s + k_h) bold(F) quad <=> quad D_"eq" = (k_s + k_h) / (c g) . $ <eq:deq>

So the operator-in-the-loop yields to contact like a damper $D_"eq"$, plus a reaction delay of a few hundred milliseconds. Raising the feedback gain $g$ or softening the centring spring $k_s$ lowers $D_"eq"$, i.e. makes the system more compliant. This matches the experiments: at $g = 0.2$ the operator yielded 0.23 mm/s per newton ($D_"eq" approx 4300$ N s/m) with the strongest response 0.8 s after the force, while at $g = 0.4$ it was 0.76 mm/s per newton ($D_"eq" approx 1300$ N s/m) at 0.3 s. The improvement is larger than the factor 2 in $g$, so the operator's own stiffness $k_h$ evidently dropped too: a stronger, clearer cue lets the hand relax and follow it.

*Why the centring spring masked the contact.* The spring force is $k_s r$. With the slow data-collection preset the operator held the grip near full deflection ($r approx 50$ mm) for the whole descent, so at the default $k_s = 50$ N/m about 2.5–3 N pushed back on the hand with no contact at all, comparable to the contact feedback itself ($g F approx 0.4 times 5$ N $= 2$ N). Lowering $k_s$ to 20 N/m cut it to about 1 N. A spring is still needed: without it, the grip has no reference position, and nothing returns it to the dead zone when the hand relaxes.

*Why not raise $g$ further.* Two limits. First, saturation: the Falcon cannot exceed about 9 N, and once @eq:ff clips, the force on the hand is no longer proportional to the contact force. At $g = 0.8$ the recorded contact forces would have been clipped at 7 N for 19 % of the time. Second, stability: a higher $g$ raises the loop gain of the human–robot loop while its delay (the operator's reaction, about 0.2–0.3 s) stays the same (@sec:stability).

= Force sensing and signal processing <sec:sensing>

== Wrenches and frames

The wrist sensor measures a *wrench* $(bold(f), bold(tau))$ in its own frame. Forces rotate as vectors, $bold(f)_b = R bold(f)_s$, with $R$ the sensor's orientation in `base_link` (from TF, applied as a quaternion rotation). A torque also depends on the point it is taken about: moving the reference point by $bold(r)$ changes it to $bold(tau)' = bold(tau) - bold(r) times bold(f)$. A sideways force $f_h$ acting a distance $ell$ along the tool axis from the reference point gives $norm(bold(tau)) = ell f_h$.

*Consequence for the peg.* The peg is long (flange to tip at least 226 mm), so sideways contact forces produce large torques. In the trials the 2 N m torque limit was reached with total contact forces of only 10–15 N, which corresponds to an effective lever arm of 0.13–0.2 m. This is why the torque limit, not the 25 N force limit, is what usually trips, especially when the peg bottoms out.

== Bias, gravity and zeroing

A strain-gauge sensor reading is $bold(f)_s = bold(f)_"contact" + bold(f)_"gravity" + bold(b) + bold(n)$: the contact force, the weight of everything below the sensor (here the 733 g peg, 7.2 N), a slowly drifting bias $bold(b)$, and noise $bold(n)$. The weight is constant in `base_link` but rotates in the sensor frame when the tool rotates. The UR controller compensates the configured payload, and the bridge removes what remains by *zeroing*: it subtracts a reading taken with no contact.

Zeroing is only valid while the tool orientation is the same as when the zero was taken, because otherwise the gravity term changes. Every mode of this system holds the orientation fixed, so a single zero stays valid. The zero is taken at different moments for different purposes:

- *Force feedback:* the reading just after the clutch is pressed.
- *Admittance:* the mean of the first 20 samples (0.2 s) after the Insert starts. This is why the Insert must be started with the peg out of contact: a contact force present at that moment would be cancelled out and never acted on.
- *Contact limit:* one zero for the whole trial, taken at the start. Re-zeroing at every clutch press would hide a force left over from a contact and let the arm push harder than the limit.

Measured noise on the UR3e with the peg was about 0.05 N sideways, 0.1 N vertically and 0.01 N m in torque (standard deviations), small compared with contact forces of several newtons.

== First-order low-pass filtering <sec:filter>

All force signals are smoothed with a first-order low-pass filter,

$ H(s) = 1 / (1 + s / omega_c) , quad omega_c = 2 pi f_c . $

At low frequencies its phase lag is $arctan(omega / omega_c) approx omega / omega_c$, the same as a pure delay of

$ T_"filter" approx 1 / omega_c = 1 / (2 pi f_c) . $ <eq:filterdelay>

The code discretises it in two ways. The admittance input uses the exact step response, $alpha = 1 - e^(-omega_c Delta t)$; the feedback path uses the backward-Euler form $alpha = (Delta t) / (Delta t + 1 / omega_c)$. Both update $y_k = y_(k-1) + alpha (u_k - y_(k-1))$. The values in use are:

#table(
  columns: 5, stroke: 0.4pt + luma(200), inset: 5pt, align: (left, center, center, center, center),
  table.header([*Signal*], [*$f_c$*], [*Rate*], [*$alpha$*], [*$T_"filter"$*]),
  [Force feedback (`ft_filter_hz`)], [5 Hz], [200 Hz], [0.136], [32 ms],
  [Admittance input (`adm_filter_hz`)], [10 Hz], [100 Hz], [0.467], [16 ms],
  [Falcon output smoothing], [11 Hz], [200 Hz], [0.3], [14 ms],
  [Contact limit], [50 Hz], [200 Hz], [], [3 ms],
)

The trade-off is always noise against delay. The contact limit uses a light filter so it reacts quickly; the force feedback uses a heavier one, because motion jitter fed back through the hand into the joystick would otherwise make the command shake.

== Deadbands

A *magnitude* deadband shrinks the force vector by $d_b$ and keeps its direction:

$ bold(F)_"out" = cases(bold(0) & "if" norm(bold(F)) <= d_b, (norm(bold(F)) - d_b) / norm(bold(F)) bold(F) & "otherwise") . $

Unlike zeroing each component separately, this has no jump at the threshold and does not distort the direction. For the admittance ($d_b = 1$ N) it matters because the admittance integrates force: any residual bias, however small, would otherwise make the tool drift at $F_"bias" / D$, and with $K = 0$ in $z$ that drift would never stop. The cost is that forces below 1 N get no compliance.

== Differentiating measured positions: Savitzky–Golay <sec:sg>

The analysis needs velocity and acceleration from sampled positions. Finite differences amplify noise by about $1 / Delta t$ per derivative, so a second difference at 500 Hz multiplies position noise by about $2.5 times 10^5$ s#super[−2]. A Savitzky–Golay filter instead fits a polynomial of order $p$ by least squares to a sliding window of $2m + 1$ samples and differentiates the polynomial (Savitzky and Golay 1964). The result is a fixed convolution kernel per derivative that also acts as a low-pass filter. The analysis uses $p = 3$ and 25 samples (48 ms at 500 Hz).

= Impedance and admittance control <sec:adm>

== Two ways to make a robot compliant

A robot touching the environment exchanges energy with it, so controlling position alone (stiff) or force alone is not enough. *Impedance control* regulates the dynamic relation between motion and force instead (Hogan 1985). It comes in two causal forms:

- *Impedance control:* measure motion, command force, $F = Z(s) X$. It needs a robot whose joint torques can be commanded, and suits light, back-drivable arms.
- *Admittance control:* measure force, command motion, $X = Y(s) F$ with $Y = Z^(-1)$. It suits stiff, position- or velocity-controlled industrial robots such as the UR3e, whose interface is a velocity (`speedl`) and whose high-gain inner loops reject disturbances very well.

The two forms are complementary (Ott, Mukherjee and Nakamura 2010). An impedance-controlled robot is stable against stiff environments but feels heavy in free space; an admittance-controlled robot feels light in free space but is sensitive to stiff contact, which is exactly the case for a rigid peg in a rigid socket (@sec:stability). Because the UR3e only offers velocity and position interfaces, admittance control is the natural choice here.

== The virtual mass-damper-spring

Per translation axis (in `base_link`) the Insert simulates

$ M dot.double(x) + D dot(x) + K x = F , $ <eq:adm>

where $F$ is the zeroed, filtered, deadbanded contact force on the tool and $x$ is a *virtual* displacement. It is not a measured robot position. Its velocity is added to the operator's command (@sec:velform). In the Laplace domain the admittances from force to position and to velocity are

$ (X(s)) / (F(s)) = 1 / (M s^2 + D s + K) , quad (V(s)) / (F(s)) = s / (M s^2 + D s + K) . $ <eq:tf>

The standard second-order quantities follow:

$ omega_n = sqrt(K / M) , quad zeta = D / (2 sqrt(K M)) , quad s_(1,2) = (-D plus.minus sqrt(D^2 - 4 M K)) / (2 M) . $ <eq:poles>

For $zeta >> 1$ (strongly overdamped) the two poles separate into a *fast* one at $s_1 approx -D/M$ and a *slow* one at $s_2 approx -K/D$:

$ tau_"fast" approx M / D , quad tau_"slow" approx D / K . $ <eq:timeconst>

This gives each parameter a clear physical meaning:

- *D* sets how fast the tool yields to a steady force: velocity $F/D$ on the time scale between $tau_"fast"$ and $tau_"slow"$.
- *M* sets how quickly that velocity is reached ($tau_"fast"$). Too small, and noise and sensor delay dominate; too large, and the tool responds sluggishly.
- *K* sets where the tool ends up: steady deflection $F/K$, reached on the time scale $tau_"slow"$, and a pull back towards the starting point once the force is gone.

*Values used.* Sideways $M = 40$ kg, $D = 1000$ N s/m, $K = 400$ N/m give

#table(
  columns: 2, stroke: 0.4pt + luma(200), inset: 5pt,
  [$omega_n$, $zeta$], [3.16 rad/s (0.50 Hz), 3.95 (strongly overdamped: no overshoot or oscillation)],
  [poles], [$-24.6$ and $-0.41$ rad/s],
  [$tau_"fast"$, $tau_"slow"$], [41 ms ($approx M/D$ = 40 ms) and 2.46 s ($approx D/K$ = 2.5 s)],
  [yield rate], [$1/D$ = 1 mm/s per newton],
  [steady deflection], [$1/K$ = 2.5 mm per newton],
)

#figure(image("figures/step_response.png", width: 88%),
  caption: [Response of the sideways admittance to a 9 N force step (10 N minus the 1 N deadband) for the three damping values tested on the robot, each with $M = 0.04 D$. The velocity rises within $tau_"fast"$ to almost $F/D$, then decays on $tau_"slow" = D/K$ as the spring takes over. Lower damping yields faster but settles at the same deflection $F/K$.]
) <fig:step>

== Admittance on top of the operator's command <sec:velform>

The robot receives the sum of the two velocities,

$ bold(v)_"cmd" = bold(v)_"op" + bold(v)_"adm" , $ <eq:sum>

capped at `max_tcp_speed`. The admittance state therefore describes a *deviation* from where the operator is driving the tool, which has two consequences:

- *Sideways*, where the operator commands little, the tool yields to the socket wall by up to $F/K$ and returns when the force goes away. The stiffness $K$ is what makes the peg come back towards the operator's line instead of wandering.
- *Along $z$* there is no spring ($K_z = 0$). When the operator pushes down at $v_"op"$ against a hard stop, the tool stops when $v_"adm" = -v_"op"$, i.e. at the force

$ F_z = D_z v_"op" . $ <eq:push>

So $D_z$ converts the operator's commanded speed into a contact force: with $D_z = 1000$ N s/m, every 1 mm/s of commanded descent becomes 1 N of push on the bottom. With $M_z = 60$ kg the response time is $M_z / D_z = 60$ ms.

== Safety envelope

The Insert stops itself if the virtual displacement exceeds 30 mm or the virtual speed exceeds 50 mm/s. From the steady-state deflection, a *sustained* sideways force above $K times 30 "mm" + d_b = 13$ N ends the Insert. This is a useful sanity check: in a working insertion the taper forces are a few newtons (@sec:peg), so a large, persistent force means something is wrong (jammed peg, wrong socket, mis-zeroed sensor), and stopping is the right reaction.

= Discrete-time implementation <sec:discrete>

The bridge integrates @eq:adm every twist tick ($Delta t = 10$ ms) with the classical fourth-order Runge–Kutta method, holding $F$ constant over the step (zero-order hold). For the state $bold(y) = (x, v)$ and $dot(bold(y)) = bold(g)(bold(y))$:

$ bold(k)_1 = bold(g)(bold(y)_k) , quad bold(k)_2 = bold(g)(bold(y)_k + (Delta t) / 2 bold(k)_1) , quad bold(k)_3 = bold(g)(bold(y)_k + (Delta t) / 2 bold(k)_2) , quad bold(k)_4 = bold(g)(bold(y)_k + Delta t bold(k)_3) , $
$ bold(y)_(k+1) = bold(y)_k + (Delta t) / 6 (bold(k)_1 + 2 bold(k)_2 + 2 bold(k)_3 + bold(k)_4) . $

*Stability of the integrator.* For a mode $dot(y) = lambda y$, RK4 multiplies the state by $R(z) = 1 + z + z^2/2 + z^3/6 + z^4/24$ per step, with $z = lambda Delta t$. It is stable for real $z$ between $-2.785$ and 0. The fastest admittance pole gives $z = -24.6 times 0.01 = -0.25$, far inside that range, and the local error is $O(Delta t^5)$. Explicit Euler would also be stable here (limit $-2$) but noticeably less accurate. Because @eq:adm is linear, an exact discretisation with the matrix exponential would also be possible; RK4 was chosen because it handles changing parameters and a varying $Delta t$ simply.

*Timing.* The step uses the *measured* interval since the previous tick, bounded to between 2 and 30 ms, so a stalled executor cannot cause one huge integration step. The UR controller additionally commands zero velocity if no twist arrives for 0.1 s (patched driver).

= Stability of the contact loop <sec:stability>

In contact, the admittance and the environment form a feedback loop: the force moves the tool, and the tool's motion changes the force. Model the contact as a spring $k_e$ (the combined stiffness of socket, peg, gripper and arm, as seen by the sensor) and lump all delays into $T$: sensing, the filters (@sec:filter), the 10 ms command tick and the robot's velocity servo. With @eq:tf and neglecting $K$, which is tiny compared with $k_e$, the loop gain is

$ L(s) = (k_e e^(-s T)) / (s (M s + D)) . $ <eq:loop>

Its magnitude is at most $k_e / (omega D)$, so the crossover frequency satisfies $omega_c <= k_e / D$. Its phase is $-pi/2 - arctan(omega M / D) - omega T$, and since $arctan(z) <= z$ the phase margin is at least $pi/2 - omega_c (T + M/D)$. A sufficient condition for stability is therefore

$ k_e / D (T + M / D) < pi / 2 quad <=> quad k_e < pi / 2 dot.op D / (T + M / D) . $ <eq:stab>

What this rule says:

- *The tolerable contact stiffness is proportional to $D$.* Lowering the damping makes the tool more compliant, but also makes it bounce sooner against stiff contact. That is the main reason $D$ cannot be made arbitrarily small.
- *The virtual mass acts like extra delay* ($M/D$ adds to $T$). That is why $M$ is kept to a small fraction of $D$ (a 40 ms response time) rather than "physical" values: a 1300 kg mass, as the operator fit suggested, would add more than a second of effective delay.
- *Filters add delay* (@eq:filterdelay), so they cost stability margin.

With $T approx 30$ ms as a rough example, the bound is about $1.3 times 10^4$, $2.2 times 10^4$ and $3.4 times 10^4$ N/m for $D$ = 600, 1000 and 1500 N s/m. The contact stiffness was not measured, so these numbers only show the trend. All three settings were stable on the robot, partly because friction, the deadband and the compliance of the arm and gripper make the effective $k_e$ lower than that of the steel parts alone (Colgate and Hogan 1988; Keemink, van der Kooij and Stienen 2018).

The same reasoning applies to the human loop of @sec:operator: there $T$ is the operator's reaction time (hundreds of milliseconds), so the loop tolerates far less gain. Force feedback alone can only make the operator yield slowly, which is the main argument for handing the fast part of the compliance to the admittance controller.

= Peg-in-hole mechanics <sec:peg>

== Forces at a tapered wall

Consider the peg's tip touching a tapered wall that makes an angle $alpha$ with the vertical (@fig:taper). The wall pushes on the peg with a normal force $N$, perpendicular to the wall, and a friction force $mu N$ along the wall, opposing the peg's downward slide. Resolving into a horizontal component $F_h$ (towards the hole axis) and a vertical component $F_v$ (upwards):

$ F_h = N (cos alpha - mu sin alpha) , quad F_v = N (sin alpha + mu cos alpha) , quad F_h / F_v = (1 - mu tan alpha) / (tan alpha + mu) . $ <eq:taper>

As long as $mu tan alpha < 1$, pushing down produces a sideways force towards the axis: the taper converts insertion force into a centring force. This is what the admittance exploits. It turns $F_h$ into sideways motion, so the peg slides down the taper into line with the hole instead of being pressed harder against the wall.

#figure(image("figures/taper_forces.png", width: 62%),
  caption: [Forces on the peg tip at a tapered wall. The normal force $N$ and friction $mu N$ combine into the contact force $F_c$, whose horizontal part $F_h$ drives the lateral admittance and whose vertical part $F_v$ opposes the insertion.]
) <fig:taper>

== How much sideways force does sliding need?

To follow a wall at angle $alpha$ while descending at speed $v_z$, the peg must move sideways at $v_h = v_z tan alpha$. With the lateral admittance in steady sliding ($dot(v) approx 0$), the sideways force needed is

$ F_h approx D v_z tan alpha + K x_h , $ <eq:slide>

a damping part proportional to the sliding speed and a spring part proportional to how far the peg has been displaced from the operator's line. The required push follows from @eq:taper: $F_v = F_h (tan alpha + mu) / (1 - mu tan alpha)$.

*Example.* The exact taper angle is not used anywhere in the code; take $alpha = 30 degree$ and $mu = 0.3$ for illustration. In the D = 1000 trial the Insert descended at about 6.6 mm/s, so the damping part is $1000 times 0.0066 times tan 30 degree approx 3.8$ N, and 5–15 mm of displacement adds 2–6 N through $K$. The recorded sideways force was 2–7 N, consistent with this picture, and $F_v approx 1.06 F_h$ for these values.

The equation also shows the trade-offs:
- A stiff robot ($D, K -> infinity$) cannot slide, and $F_h$ grows until something gives: the contact limit trips or the peg jams.
- A low $D$ needs less force to slide but brings the stability limit of @sec:stability closer.
- A high $K$ pulls the peg back towards the operator's (possibly misaligned) line and raises the force.
- Descending more slowly lowers the force in proportion.

== Jamming, wedging and remote-centre compliance

Rigid-part insertion has two classic failure modes (Whitney 1982). In *jamming* the forces and moments applied to the peg are in the wrong ratio, so the friction at the contacts balances them and the peg stops even though it is not geometrically stuck. In *wedging* the peg touches both sides of the hole at once, with the contact forces pointing at each other, and gets stuck geometrically. Both become more likely with angular misalignment and with compliance centred far from the peg tip. A *remote-centre compliance* (RCC) device places the centre of compliance at the peg tip, so lateral forces at the tip produce translation rather than rotation, which avoids both.

The admittance here is purely translational and acts at the TCP, which is set at the peg tip. It therefore behaves like the translational half of an RCC. Rotation is held fixed, so angular misalignment is not corrected; the system relies on the peg starting aligned. This is a known limitation.

= Contact limit <sec:limit>

The contact limit is a latching safety stop on the magnitudes $norm(bold(F))$ and $norm(bold(tau))$ of the contact wrench (zeroed once per trial, filtered at 50 Hz), checked every 5 ms:

#table(
  columns: (auto, 1fr), stroke: 0.4pt + luma(200), inset: 5pt,
  table.header([*State*], [*Behaviour and transitions*]),
  [Armed], [Normal operation. Goes to *Tripped* if $norm(bold(F)) >= F_"lim"$ or $norm(bold(tau)) >= tau_"lim"$ while the clutch is held.],
  [Tripped], [The arm is stopped and the grip ignored. Releasing and pressing the clutch again goes to *Armed* if the wrench is now below the limits, otherwise to *Recovering*.],
  [Recovering], [Only motion away from the contact is allowed. Goes to *Armed* as soon as the wrench drops below the limits; releasing the clutch goes back to *Tripped*.],
)

*Away-only motion* projects the commanded velocity onto the half-space pointing away from the contact. With $hat(bold(u)) = bold(F) / norm(bold(F))$ the direction of the contact force on the tool (away from the obstacle),

$ bold(v)' = bold(v) - min(0, bold(v) dot.op hat(bold(u))) hat(bold(u)) . $ <eq:away>

The component into the obstacle is removed and every other component kept, so the operator can slide or lift off. Below 1 N there is no reliable direction, and no motion is allowed.

The latch makes re-engaging a deliberate act, and keeping one zero for the whole trial ensures a force left over from a contact still counts. Without this, re-zeroing at a clutch press while pressed against the socket would allow another full limit's worth of force on top.

= Identifying an admittance from demonstrations <sec:ident>

== The idea and the model

With the admittance off and force feedback on, the operator provides the compliance. If the operator's commanded motion responds to the contact force like a mass-damper-spring with a reaction delay $tau$, then

$ F(t - tau) = M a(t) + D v(t) + K x(t) + c_j , $ <eq:idmodel>

per sideways axis, where $c_j$ is a constant per contact segment $j$ (it absorbs the unknown reference position of the spring). Fitting @eq:idmodel to recorded trials would give "human-like" parameters.

*Commanded, not measured, motion.* In contact the socket constrains the peg, so the measured motion mostly reflects the socket's geometry. A fit to it describes the socket, not the operator, and on real data it produced masses of thousands of kilograms and stiffnesses around 5000 N/m. The fit therefore uses the operator's *commanded* velocity (from the twist topic), integrated for $x$ and smoothed and differentiated for $a$.

== Equation error and its bias

@eq:idmodel is linear in the parameters $bold(theta) = (M, D, K, c_1, ...)$, so stacking the samples into $bold(Phi) bold(theta) = bold(F)$ gives the least-squares estimate

$ hat(bold(theta)) = (bold(Phi)^T bold(Phi))^(-1) bold(Phi)^T bold(F) . $

This *equation-error* estimate is biased. The regressor $a$ is a second derivative of a noisy signal, and noise in a regressor (an errors-in-variables problem) shrinks its coefficient towards zero. So $hat(M)$ is underestimated, and a longer delay $tau$ then compensates (Ljung 1999).

== Output error

The second stage avoids differentiating twice. It simulates @eq:idmodel from the measured force, with the delay, and adjusts $M, D, K$ and the offsets until the *simulated* position matches the commanded position in the least-squares sense:

$ min_(M, D, K, c_j) sum_k (x_k - hat(x)_k (M, D, K, c_j, tau))^2 , quad tau "on a grid" . $

D and K are recovered within a few percent on synthetic data. M is not, for the reason below.

== Why M and the delay cannot be separated

With $K$ negligible at the frequencies that matter, the operator model in the Laplace domain is

$ (V(s)) / (F(s)) = e^(-s tau) / (M s + D) = 1 / D dot.op e^(-s tau) / (1 + s M / D) approx 1 / D e^(-s (tau + M / D)) quad "for" omega << D / M , $ <eq:confound>

using $1 / (1 + s T_m) approx e^(-s T_m)$ to first order. At frequencies well below $D / M$ the mass and the delay have the same effect, a lag, so only the sum $tau + M/D$ is determined by the data. Separating them needs excitation near $D/M$: about 4 Hz for $D = 1000$ N s/m and $M = 40$ kg. An operator's corrective motions stay below about 2 Hz. @fig:confound shows three models with the same $tau + M/D$: their phase curves coincide through the operator's band, and their magnitudes differ by at most a dB or two near its upper edge, which is lost in the operator's variability.

#figure(image("figures/mass_delay.png", width: 88%),
  caption: [Frequency response of $e^(-s tau) / (M s + D)$ for three $(M, tau)$ pairs with the same $tau + M/D = 0.3$ s. In the band where an operator corrects (shaded) the phase is nearly identical and the magnitudes differ only slightly, so a fit cannot tell them apart.]
) <fig:confound>

This is why the fit reports a *range* of equally good $(M, tau)$ pairs and why $M$ is chosen from a response time ($M = 0.04 D$) instead. It is also the same lag-like role of $M/D$ that limits stability in @eq:stab.

== Simpler measures: cross-correlation and slope

The fit is fragile, so two model-free measures are also used. With $F$ the sideways force and $v$ the commanded velocity during contact, the correlation at lag $ell$,

$ r(ell) = ("cov"(F(t), v(t + ell))) / (sigma_F sigma_v) , $

shows *how strongly* and *how quickly* the operator responds (the lag of the peak). The regression slope $b(ell) = ("cov"(F(t), v(t + ell))) / sigma_F^2$ is the yield rate in m/s per newton, i.e. $1 / D_"eq"$ at that lag. These measures showed the effect of the feedback gain clearly (@eq:deq) even when the full fit scattered.

= Parameter choices and their justification <sec:summary>

#table(
  columns: (auto, auto, 1fr), stroke: 0.4pt + luma(200), inset: 5pt,
  table.header([*Parameter*], [*Value*], [*Theory and evidence*]),
  [Sideways $D$], [1000 N s/m], [Yield rate 1 mm/s per N (@eq:timeconst). The operator fit pooled to about 950. Stability bound proportional to $D$ (@eq:stab). 600–1500 all worked; 1000 gave the best trial.],
  [Sideways $M$], [40 kg], [Not identifiable (@eq:confound). Chosen for $M/D = 40$ ms: fast response, small added lag in @eq:stab.],
  [Sideways $K$], [400 N/m], [2.5 mm per N steady deflection; $tau_"slow" = 2.5$ s; pulls the peg back to the operator's line. The fit gave 440–630 N/m.],
  [$D_z$, $M_z$, $K_z$], [1000, 60, 0], [No spring along the insertion axis: the push force is $D_z v_"op"$ (@eq:push), response time 60 ms.],
  [Admittance deadband], [1 N], [Stops drift from residual bias, which matters most on $z$ where $K = 0$.],
  [Admittance filter], [10 Hz], [16 ms added lag (@eq:filterdelay), acceptable against $tau_"fast" = 40$ ms.],
  [Insert limits], [30 mm, 50 mm/s], [Sustained sideways force above about 13 N ends the Insert; normal sliding needs a few N (@eq:slide).],
  [Feedback gain $g$], [0.4], [Halves $D_"eq"$ compared with 0.2 (@eq:deq); response peaked at 0.3 s instead of 0.8 s; stays under the 7 N cap.],
  [Centring spring $k_s$], [20 N/m], [Removes about 2 N of free-air force that masked contact (@sec:operator), still returns the grip to centre.],
  [Contact limit], [25 N, 2 N m], [Torque limit reached first because of the long lever arm (0.13–0.2 m).],
  [Integration], [RK4, 10 ms], [$lambda Delta t = -0.25$, well inside RK4's stability range.],
)

= References

- Colgate, J. E. and Hogan, N. (1988). Robust control of dynamically interacting systems. _International Journal of Control_, 48(1), 65–88.
- Hogan, N. (1985). Impedance control: An approach to manipulation, Parts I–III. _ASME Journal of Dynamic Systems, Measurement, and Control_, 107(1), 1–24.
- Hokayem, P. F. and Spong, M. W. (2006). Bilateral teleoperation: An historical survey. _Automatica_, 42(12), 2035–2057.
- Keemink, A. Q. L., van der Kooij, H. and Stienen, A. H. A. (2018). Admittance control for physical human–robot interaction. _The International Journal of Robotics Research_, 37(11), 1421–1444.
- Lawrence, D. A. (1993). Stability and transparency in bilateral teleoperation. _IEEE Transactions on Robotics and Automation_, 9(5), 624–637.
- Ljung, L. (1999). _System Identification: Theory for the User_ (2nd ed.). Prentice Hall.
- Ott, C., Mukherjee, R. and Nakamura, Y. (2010). Unified impedance and admittance control. _IEEE International Conference on Robotics and Automation (ICRA)_, 554–561.
- Savitzky, A. and Golay, M. J. E. (1964). Smoothing and differentiation of data by simplified least squares procedures. _Analytical Chemistry_, 36(8), 1627–1639.
- Siciliano, B., Sciavicco, L., Villani, L. and Oriolo, G. (2009). _Robotics: Modelling, Planning and Control_, chapter 9 (Force control). Springer.
- Whitney, D. E. (1982). Quasi-static assembly of compliantly supported rigid parts. _ASME Journal of Dynamic Systems, Measurement, and Control_, 104(1), 65–77.
