# PID Cruise Control

▶ [Play the simulation](https://alexisgerlack.github.io/PID-loop-simulation/)

## Introduction

Cruise control has a simple job: hold a car at the speed the driver sets, even when the road tilts. To do that, it compares the car's actual speed to the set speed and adjusts the throttle to close the gap. A common way to decide how much to adjust is a PID controller, which combines three terms: proportional (the error now), integral (the error built up over time) and derivative (how fast the error is changing).

In this project, we model a car under cruise control with Newton's second law and a first-order engine lag, then linearize the model around 25 m/s to get a second-order ODE. We solve it analytically, compare the result with a numerical solution of the full nonlinear model, and explain what each term means physically. We then add the PID controller and look at how each gain changes the car's response. You can follow along in the simulation and test your understanding with the course assignment at the end.
&nbsp;

## Derivation

### The model
We are working with cruise control, which regulates speed, so we focus on $v(t)$. In our model we treat the car as an object with mass moving along a line. Things like suspension and tire slip are not accounted for because they would overcomplicate the model and overshadow the cruise control.

![car diagram](images/car_diagram.png)

Newton's second law gives the foundation for our ODE. Following the cruise control model in Åström and Murray [1], the forces on the car are the engine force and three resisting forces: aerodynamic drag, rolling resistance and gravity on a slope:

$$m\frac{dv}{dt} = F - F_{drag} - F_{roll} - F_{grade}$$

$F$ is the force the engine delivers to the wheels. It's the only thing cruise control can change.
$F_{drag} = \tfrac{1}{2}\rho C_d A v^2$ is aerodynamic drag. It grows with $v^2$, so it does a lot at highway speed and makes the model nonlinear.
$F_{roll} = C_{rr} m g$ is rolling resistance, mostly constant with speed.
$F_{grade} = m g \sin\theta$ is gravity along a slope. This is the disturbance.

### The engine lag
Pressing the throttle doesn't produce force instantly. We model this as:

$$\tau\frac{dF}{dt} + F = F_{max}\,u$$

$u$ is the throttle (0 to 1) and $\tau$ is the response time. If $u$ increases, $F$ rises smoothly toward $F_{max}u$ instead of jumping. Together the two equations, one in $v$ and one in $F$, give second-order behavior.

### Linearization
The $v^2$ drag term is the only nonlinearity, but damping ratios need a linear model. Cruise control holds speed near a set speed $v_0$, so near $v_0$ we replace the drag curve with its tangent line:

$$\frac{d}{dv}\left(\tfrac{1}{2}\rho C_d A v^2\right)\Big|_{v_0} = \rho C_d A v_0 \equiv b$$

Write $v = v_0 + \delta v$, $F = F_0 + \delta F$, $u = u_0 + \delta u$, where the "0" values are the steady state. The constant terms cancel, leaving:

$$m\,\delta\dot v + b\,\delta v = \delta F$$
$$\tau\,\delta\dot F + \delta F = F_{max}\,\delta u$$

$b$ acts like viscous friction: extra speed means proportionally extra drag, which brings the car back to a steady speed.

### Second-order ODE
Substituting $\delta F = m\,\delta\dot v + b\,\delta v$ into the second equation:

$$m\tau\,\delta\ddot v + (m + b\tau)\,\delta\dot v + b\,\delta v = F_{max}\,\delta u$$

### Closing the loop
The controller sets the throttle from the speed error $e = v_{set} - v$:

$$u = K_p e + K_i \int e\,dt + K_d \frac{de}{dt}$$

- **P** reacts to the current error. On its own, it leaves a steady-state offset on hills.
- **I** adds up past error, which drives the offset to zero.
- **D** reacts to how fast the error is changing.

### Parameters
| Symbol | Meaning | Value |
|---|---|---|
| $m$ | mass | 1200 kg |
| $k = \tfrac{1}{2}\rho C_d A$ | drag constant | 0.42 N·s²/m² |
| $C_{rr}$ | rolling resistance | 0.015 |
| $g$ | gravity | 9.81 m/s² |
| $F_{max}$ | max engine force | 15000 N |
| $\tau$ | engine response time | 0.25 s |
| $v_0$ | cruising speed | 25 m/s (90 km/h) |

&nbsp;

## Model Solution

Now that we have the governing equation, we solve it. We solve the model analytically using the linearized ODE, and numerically using the nonlinear model. Our force model (engine, gravity on a slope, rolling resistance and drag proportional to $v^2$) follows the cruise control example in Åström and Murray [1]. All values are from the parameter table above.

### Steady state
At a steady speed on a flat road, $\dot v = 0$, so the engine force balances drag and rolling resistance:

$$F_0 = \tfrac{1}{2}\rho C_d A\, v_0^2 + C_{rr} m g = 0.42(25^2) + 0.015(1200)(9.81) = 262.5 + 176.6 = 439\ \text{N}$$

That's a throttle of $u_0 = F_0/F_{max} = 0.029$, so holding 25 m/s takes only about 3% of the engine.

### Analytical solution
At $v_0 = 25$ m/s the slope of the drag curve is $b = \rho C_d A\, v_0 = 2(0.42)(25) = 21$ N·s/m. Our linearized ODE

$$m\tau\,\delta\ddot v + (m + b\tau)\,\delta\dot v + b\,\delta v = F_{max}\,\delta u$$

has coefficients $m\tau = 300$, $m + b\tau = 1205.25$ and $b = 21$. Its characteristic equation factors into two first-order pieces:

$$m\tau s^2 + (m + b\tau)s + b = (\tau s + 1)(m s + b) = 0$$

so the transfer function from throttle to speed is

$$\frac{\delta V(s)}{\delta U(s)} = \frac{F_{max}}{(\tau s + 1)(m s + b)} = \frac{K_{dc}}{(\tau_1 s + 1)(\tau_2 s + 1)}, \qquad K_{dc} = \frac{F_{max}}{b} = 714\ \tfrac{\text{m/s}}{\text{throttle}}$$

with two time constants:

- $\tau_1 = m/b = 57.1$ s, the slow **drag** time constant: how long the car takes to settle at a new speed
- $\tau_2 = \tau = 0.25$ s, the fast **engine** time constant

This is a second-order system with two real solutions ($s = -1/\tau_1 = -0.0175$ s⁻¹ and $s = -1/\tau_2 = -4$ s⁻¹). Its step response is a constant plus two decaying exponentials, found with partial fractions [2]:

$$\delta v(t) = K_{dc}\,\delta u + K_1 e^{-t/\tau_1} + K_2 e^{-t/\tau_2}$$

Choosing $K_1$ and $K_2$ so the car starts at steady state ($\delta v(0) = 0$, $\delta\dot v(0) = 0$) gives

$$\delta v(t) = K_{dc}\,\delta u\left[1 - \frac{\tau_1 e^{-t/\tau_1} - \tau_2 e^{-t/\tau_2}}{\tau_1 - \tau_2}\right]$$

For the small throttle step in Figure 1, $\delta u = 0.005$:

$$\delta v(t) = 3.57 - 3.59\,e^{-t/57.1} + 0.016\,e^{-t/0.25}\ \ \text{m/s}$$

Both solutions are real and negative, so the car settles at $\delta v = K_{dc}\,\delta u = 3.57$ m/s **without oscillating**. Because $\tau_2 \ll \tau_1$, the fast engine term is tiny and dies out within about a second, so the response looks almost first order [2].

### Numerical solution
We also solved the full nonlinear model (with $v^2$ drag and the engine lag) numerically in MATLAB with `ode45`. Figure 1 in the [Plots](#plots) section compares it with the analytical solution above for the same throttle step. The two match closely at first, but the nonlinear model settles slightly lower, because the tangent line underestimates drag once the speed moves away from 25 m/s. So the linear model is accurate near cruising speed, which is exactly where cruise control operates.
&nbsp;

## Explanation of the Model

The solution tells us *what* the car does. This section explains *why*.

### What each term means
In $m\tau\,\delta\ddot v + (m + b\tau)\,\delta\dot v + b\,\delta v = F_{max}\,\delta u$:

- $b\,\delta v$ (drag): a restoring term. If the car goes a little faster than $v_0$, drag grows and slows it back down. This is why a car with a fixed throttle settles at *some* steady speed instead of speeding up forever.
- $(m + b\tau)\,\delta\dot v$: mostly the car's inertia $m$. Changing speed takes force. The small $b\tau$ part comes from the engine lag.
- $m\tau\,\delta\ddot v$: this term exists only because of the engine lag. With an instant engine ($\tau = 0$) the model would be first order.
- $F_{max}\,\delta u$: the input, which is the only thing the controller can change.
- Hills ($m g \sin\theta$) push on the car the same way as the throttle, but in the opposite direction. To the controller, a hill is like someone easing off the gas.

### Why the car on its own doesn't oscillate
Oscillation needs something that acts like a spring, a force that pushes back based on position, so energy can move back and forth. The car does not have that. Drag resists speed so it acts like a damper, and the engine lag only delays the force. That's why the characteristic equation factors into $(\tau s + 1)(m s + b)$, with two real roots [2]. The car is just two first-order processes in a row: the engine responds (0.25 s), then the speed follows (57 s). Its damping ratio, $\zeta = 7.59$, is far above 1.

### What the controller changes
Adding the PID controller (see Problem 5) changes the coefficients of the equation. To keep it second order, we treat the engine as instant (τ = 0), which is reasonable because its 0.25 s response is much faster than the car's 57 s drag time constant:

$$(m + F_{max}K_d)\,\delta\ddot{v} + (b + F_{max}K_p)\,\delta\dot{v} + F_{max}K_i\,\delta v = F_{max}K_i\,\delta v_{set}$$

- $K_p$ adds to the damping, so the car responds faster.
- $K_i$ adds a spring pulling the speed to exactly $v_{set}$. That's what removes the offset on hills (Figure 3), and it's also what makes oscillation possible: too much $K_i$ makes the speed overshoot and bounce.
- $K_d$ adds to the mass term, because the derivative of a speed error is an acceleration.


&nbsp;

## Plots

The plots below show the model in action: first the car on its own, then with the controller responding to a speed change and to a hill.

![Open loop](images/open_loop.png)

*Figure 1. No controller. The throttle steps slightly above the value needed to hold 25 m/s. The linearized model matches the full nonlinear model at first, then settles a little higher, because the tangent line underestimates drag as the speed moves away from 25 m/s. The car takes several minutes to settle and never overshoots.*

![Raising the target](images/raise_target.png)

*Figure 2. The target speed is raised from 25 to 27 m/s. P only settles below the target: it needs some error left over to keep the throttle open. PI and PID both reach exactly 27 m/s, with a small overshoot.*

![Hill](images/3%20degree%20hill.png)

*Figure 3. The car drives onto a 3° hill at t = 10 s. With P only, the speed drops. With PI, it dips briefly and then returns to exactly 25 m/s, because the integral builds up the extra throttle the hill needs.*

&nbsp;

## Course Assignment

The course assignment walks students through the same derivation step by step, using the simulation to check their answers and explore the controller.

### Learning objectives
By the end of this assignment, you should be able to:

1. Model a physical system using Newton's second law: identify the forces on a car (engine, drag, rolling resistance, grade) and model the engine's delay as a first-order lag. (Problems 1–2)
2. Linearize a nonlinear ODE and reduce it to a second-order ODE: find the steady state, replace the v² drag term with its tangent line, and combine two first-order equations into one second-order ODE. (Problems 3–4)
3. Use the damping ratio to predict and explain system behavior: decide whether a system is overdamped or underdamped, and explain how the P, I and D gains change the response, using the simulation to test predictions. (Problems 4–5)

### Problems
These problems are also in the simulation. Select Derivation to work on them, then Check answers to check your numbers.

Use these values (they're the ones in the simulation): $m = 1200$ kg, $k = \tfrac{1}{2}\rho C_d A = 0.42$, $C_{rr} = 0.015$, $g = 9.81$ m/s², $F_{max} = 15000$ N, $\tau = 0.25$ s.

Problem 1: Use Newton's second law to write $m\frac{dv}{dt}$ using the four forces. At a steady speed on a flat road, $\frac{dv}{dt} = 0$. How much engine force $F$ holds the car at 25 m/s?

Problem 2: Using $\tau\frac{dF}{dt} + F = F_{max}u$, the engine starts at $F = 0$ and the throttle jumps to $u = 0.1$. Solve for $F(t)$. How much force is there after one response time, $t = \tau$?

Problem 3: $b$ is the slope of the drag curve $k v^2$ at $v_0$. What is $b$ at $v_0 = 25$ m/s?

Problem 4: Substitute $m\,\delta\dot v + b\,\delta v = \delta F$ into $\tau\,\delta\dot F + \delta F = F_{max}\,\delta u$ to get one equation of the form $A\,\delta\ddot v + B\,\delta\dot v + C\,\delta v = F_{max}\,\delta u$. Find $A$, $B$ and $C$. Then work out the damping ratio $\zeta = B/(2\sqrt{AC})$ using your $b$. Below 1 the car overshoots, and above 1 it creeps up slowly. Which is the car on its own?

Problem 5: Walk through this process yourself, using the simulation as a visual. Try different gains and note what patterns you notice. Can you put $u$ into your ODE and find the closed-loop equation?

### Solutions

Problem 1: With uphill as positive, the engine pushes forward and the three resistances push back:

$$m\frac{dv}{dt} = F - k v^2 - C_{rr} m g - m g\sin\theta$$

At a steady speed nothing accelerates, so the engine force must exactly cancel the resistances. On a flat road $\theta = 0$:

$$F_0 = k v_0^2 + C_{rr} m g = 0.42(25^2) + 0.015(1200)(9.81) = 262.5 + 176.6 = \mathbf{439\ N}$$

Drag is about 60% of this, which is why it is dominant at highway speed.

Problem 2: With $u = 0.1$ held constant, the force heads toward $F_{max}u = 1500$ N, and the gap closes exponentially with time constant $\tau$:

$$F(t) = F_{max}u\left(1 - e^{-t/\tau}\right) = 1500\left(1 - e^{-t/0.25}\right)$$

This starts at $F(0) = 0$ and approaches 1500 N. At $t = \tau$: $F = 1500(1 - e^{-1}) = \mathbf{948\ N}$, which is 63% of the final force. That's what a time constant means: after one $\tau$, the system has covered 63% of the way to its target.

Problem 3: The tangent line's slope is the derivative of the drag at $v_0$:

$$b = \frac{d}{dv}(k v^2)\Big|_{v_0} = 2 k v_0 = 2(0.42)(25) = \mathbf{21\ N\cdot s/m}$$

So near 25 m/s, each extra 1 m/s of speed adds about 21 N of drag.

Problem 4: The first equation gives $\delta F = m\,\delta\dot v + b\,\delta v$, so $\delta\dot F = m\,\delta\ddot v + b\,\delta\dot v$. Substituting both into the engine equation:

$$\tau(m\,\delta\ddot v + b\,\delta\dot v) + m\,\delta\dot v + b\,\delta v = F_{max}\,\delta u$$
$$m\tau\,\delta\ddot v + (m + b\tau)\,\delta\dot v + b\,\delta v = F_{max}\,\delta u$$

So $A = m\tau = 300$, $B = m + b\tau = 1205.25$ and $C = b = 21$. Then

$$\zeta = \frac{1205.25}{2\sqrt{300 \times 21}} = \frac{1205.25}{158.7} = \mathbf{7.59}$$

This is far above 1, so the car on its own is overdamped. It approaches a new speed and never overshoots it. Physically, drag only resists speed, so it acts like a damper, and the car has nothing that acts like a spring to make it bounce.

Problem 5: This question is open-ended. In the simulation, P makes the car respond faster but leaves it a little below the target. I brings it to the exact target, even on hills, but too much I makes the speed overshoot and bounce.

For the closed-loop equation, take the engine as instant ($\tau = 0$), so $m\,\delta\dot v + b\,\delta v = F_{max}\,\delta u$. Substitute the PID law and differentiate once to remove the integral. Because $v_{set}$ is constant, $\dot e = -\delta\dot v$. This gives

$$(m + F_{max}K_d)\,\delta\ddot v + (b + F_{max}K_p)\,\delta\dot v + F_{max}K_i\,\delta v = F_{max}K_i\,\delta v_{set}$$

Each gain changes one coefficient. $K_p$ adds damping, $K_i$ acts like a spring pulling the speed to $v_{set}$, and $K_d$ adds to the mass term. At steady state the derivatives are zero, so $\delta v = \delta v_{set}$: with I, the car reaches its exact set speed.

## Conclusion
Feedback changes that behavior. Proportional control speeds up the response but leaves a steady-state error. Adding integral action removes that error, both for a new target speed and on a hill, at the cost of possible overshoot. Derivative action acts on how fast the error is changing and adds to the effective mass of the system.

Our model leaves out effects such as suspension and tire slip, and the simplified closed-loop equation also ignores engine lag. A natural next step would be to include that lag, which makes the closed-loop system third order when integral control is on, and to see how it limits the gains you can use.
&nbsp;

## References
1. K. J. Åström and R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, Princeton University Press, 2008. Section 3.1, "Cruise control." Companion page: [Cruise control (FBSwiki, Caltech)](https://www.cds.caltech.edu/~murray/amwiki/Cruise_control.html)
2. M. Zywno, *Introduction to Control Systems*, Toronto Metropolitan University (Pressbooks). Section 6.2, ["Second Order Overdamped Systems"](https://pressbooks.library.torontomu.ca/controlsystems/?p=752)
3. [PID-101](https://github.com/botprof/PID-101), Jupyter notebooks on PID control
4. [NI: PID Theory Explained](https://www.ni.com/en/shop/labview/pid-theory-explained.html)
5. [Control Tutorials for MATLAB & Simulink: Cruise Control, PID](https://ctms.engin.umich.edu/CTMS/index.php?example=CruiseControl&section=ControlPID)
