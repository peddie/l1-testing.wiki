Overview
--------

To get better overall performance, Greg is using Serious Optimization™ to design a flight controller.  To make the optimization problem nicer and avoid the curse of dimensionality, we'd like the inner loops to provide very good, near-linear responses in the face of cross-coupling between axes, varying flight regimes, etc.  This project is investigating L1 adaptive control ([0], [1], [2]) as a way to achieve this kind of improvement in inner-loop controller response.

Results so far
--------------

 - The L1 adaptive controller for matched uncertainties, presented in section 2.2 in the textbook [0], seems to perform impressively well when applied to a simple test system with fairly aggressive but structurally matched uncertainties, including in situations where the true parameter values go outside the respective compact sets the controller is allowed for its estimates.  

 - The modification discussed in [4] for actuator saturation was applied, and nothing went wrong.  We don't have good metrics yet, but it didn't seem to provide much of an improvement in the situation where the saturation constraints aren't too bad.  This may be partly because performance was so good to begin with, and the projection operator and high-speed adaptation should mean we don't have to worry about parameter estimates winding up even without this modification.




Open questions
--------------

Questions are **in bold** within context.

## ||x||_L_infinity

**Is it really just a rolling maximum?**  If so, **is there a nice way to put this in a continuous-time controller** without making your integrator sad?

In the L1 textbook [0], see Appendix sections A.8 and A.9, then check out either Section 2.5 of the main text, particularly pages 94-97, or Section 3.2 (MIMO), particularly pages 141-144.  I (MP) don't really understand some of this math very well.

## MIMO architectures

The original papers [1], [2] and Chapter 2 of the textbook [0] present a variety of successive extensions to the SISO theory, each one tackling a more difficult situation than the last.  The question is: **which of these architectures can be generalized to a MIMO context?**  See below.

The L1 textbook [0] presents two control architectures in a MIMO context.

 - That for unmodeled, unmatched uncertainties in the system dynamics (Section 3.2), where the aforementioned L-infinity norm of the "true" (estimated) state is used as a regressor to parameterize the unmodeled dynamics as a linear time-varying system.  This architecture has unknown gain (canonically called `ω`), unknown coefficients (`θ`) and unknown additive disturbances (`σ`), and it partitions `θ` and `σ` into two segments, one for modeled dynamics and the other for unmodeled dynamics.  This architecture is a generalization of section 2.5 to the MIMO context.

 - That for discrete-time controllers, which they call "piecewise-constant" (in the sense of "zero-order hold") and I am compelled to call a deadbeat-style adaptation law.  This has only the additive disturbance parameter `σ`, partitioned again into the modeled and unmodeled components.  The paper discussing the original flight tests with NASA [3] uses this MIMO architecture: they estimate only an additive disturbance parameter using a deadbeat-style adaptation law.  This same discrete-time architecture also appears in [5] and [7].  I suppose this architecture sort of gives "the ultimate MIMO integral loop".

The paper from TU Munich about quadcopters [7] uses an L1 adaptive controller, but it's only used to augment the rate loop, so all the interesting but confusing problems to do with quaternion representations are avoided.

It seems like there's little use in having `θ` in the discrete-time context if you can always update `σ` to perfectly cancel the state predictor error.  These updates will be as high-bandwidth as your control loop will allow anyway.  But **is `ω` now useless as well?**  Certainly if you update more than one parameter set in this deadbeat-style adaptation loop, you have to allocate the prediction error properly, which may be a bit convoluted.

**Can the simple, easy-to-understand architecture from section 2.2 and 2.3 work in a MIMO context**, or does the fact that it's never presented in the literature mean there's some problem with it that doesn't arise in the SISO context?  Maybe there is a problem with the parameter estimates for `θ` potentially leading to surprise MIMO zeros or something, and a stability proof is no longer possible?

## Feedforward commands

**Can feedforward signals (e.g. from a reference model or separately optimized trajectory) even provide any improvement** if the controller successfully rejects all disturbances below the bandwidth of the input filter and within the actuator constraints?

If feedforward can provide improvement, **can the parameter estimate for `ω` be used (perhaps with a separate filter) to correctly scale the feedforward command?**

Originally I was investigating these questions because of my experience with backstepping attitude quat controllers.  However, the Munich paper [7] uses the L1 controller to augment the rate part of one of these controllers but leaves the basic architecture intact.

## Loop shaping

The "loop-shaping" modification with gain matrix `K_sp` is discussed briefly in section 2.1.6 of the textbook [0], in the SISO context, on a trivial example.  It also appears in passing in [3], but [3] refers the reader to [5] for more details on the control architecture used -- and [5] never mentions this part of the architecture. 

My (MP) understanding is that this modification can provide proper damping for the higher-order closed-loop system composed of the state predictor and the adaptive parameter estimator, since even if the state predictor is well-damped, the super-fast adaptation loop pole can still make the whole system a bit underdamped (and this underdamping was confirmed numerically in GNU Octave by examining Bode plots).  The hope was that implementing loop shaping would allow equivalent noise performance at the system input with a lower adaptive gain Γ and a lower-order input filter D(s).

I worked through some math based on Section 2.1.6 of the book and came up with some equations to help me design `K_sp` for SISO systems like the test one.  The results were sanity-checked in Octave, and the Bode plots were all as expected.  Unfortunately, while implementing loop shaping was trivial, the chosen parameters caused no change.  Increasing the bandwidth of the `K_sp` matrix led to noticeable changes in output trajectory without clear improvement, and the corresponding Bode plot analysis suggested that the system should remain damped but be very stiff.

**What did I do wrong?  How should `K_sp` be used?**

## Time-varying reference systems

Chapter 5 of the textbook [0] suggests that time-varying reference systems can be stabilized as well, with the same SISO architecture we're already using (from 2.2 and 2.3).

**Can we use this to do a linearized reference model `A_m` for a truly nonlinear system** like rigid-body dynamics?  **Is there any reason to use a linearized reference in this case, rather than the known nonlinear dynamics?**

## MIMO unmodeled dynamics

We spent a long time understanding the `H_m^(-1) * H_um` term in the MIMO architectures.  Here's our current understanding.  `σ` is partitioned into two parts: `σ_m`, which represents input disturbances in the part of the state space spanned by `B_m`, and `σ_um`, which represents input disturbances in the part of the state space not spanned by `B_m`.  `σ_um` is run through the dynamics `H_um` = `C(sI - A_m)B_um` to determine the effect of the estimated unmodeled input disturbances on the system state.  This quantity is then run through the inverse dynamics of `H_m` to determine what control signals we could give to cancel out these effects on the state.  This is the source of the requirement that `H_m` be minimum-phase.

When we ask GNU Octave to invert `H_m`, we get out a system in expanded state-space form (`E xdot = A_m x + B_m u`) with 5 states, and when we form the combined system `H_m^(-1) H_um`, we get 8 states.  The system `H_m^(-1) H_um` isn't proper on its own.  It seems like either

 - there is a trick to realizing systems of this form, possibly relying on the fact that `B_um` is the null space of `B_m` to make things proper.  I haven't found anything suggestive in [6], but this is not my area of expertise.

 - a larger segment of the controller can be realized properly as a whole, but this specific transfer function cannot.  If this is the case, it seems like it could make it tough to write nice clean code that implements each part of the system separately.

**Which one is it?  Is there any approximate form we could give that doesn't involve this gnarly inverse and DAE stuff but still gives some approximation to the right control inputs to cancel out the unmodeled dynamics?**

### Update

Personal communication with some L1 researchers yielded "yeah, that's tricky; people have published various ways to work around it."  There is no trick based on the fact that `B_um` is in the null space of `B_m`.  The AirStar design paper [10] segments the input filter `C(s)` into two parts: "C(s) is a strictly proper stable filter and C_2(s) is selected to ensure that C_2(s)H_m^-1H_um is also proper and stable."  This seems analogous to #2 above.

Bugs
----

The reason `NaN` can appear in solutions is the way that the CasADi-friendly projection operator is defined.  If `grad(f) == 0`, then the multiplicative switch ``(ft `geq` 0)*(dfty `gt` 0)`` will be 0.  Unfortunately, `0 * NaN = NaN`.

References
----------

[0] L1 Adaptive Control Theory, Guaranteed Robustness with Fast Adaptation, Naira Hovakimyan and Chengyu Cao (Available [here](https://books.google.com.au/books?id=EIsEWk4j1E4C&printsec=frontcover) as a Google Books preview)

[1] [Design and Analysis of a Novel L1 Adaptive Controller, Part I: Control Signal and Asymptotic Stability](http://www.engr.uconn.edu/~ccao/caopaper/CaoACC06Design.pdf)

[2] [Design and Analysis of a Novel L1 Adaptive Controller, Part II: Guaranteed Transient Performance](http://aim.engr.uconn.edu/caopaper/CaoACC06DesignII.pdf)

[3] [Flight test of an L1 Adaptive Controller on the NASA AirSTAR Flight Test Vehicle](http://ntrs.nasa.gov/archive/nasa/casi.ntrs.nasa.gov/20100033219.pdf)

[4] [L1 Adaptive Controller in the Presence of Input Saturation](http://www.enu.kz/repository/2009/AIAA-2009-6064.pdf)

[5] [L1 Adaptive Controller for Multi–Input Multi–Output Systems in the Presence of Nonlinear Unmatched Uncertainties](http://scl.hanyang.ac.kr/scl/database/papers/ACC/2010/data/papers/1263.pdf)

[6] [Multivariable Feedback Control: Analysis and Design](http://een.iust.ac.ir/profs/Jahed/MultiVariable/Multivariable%20Feedback%20Control%20-%20Analysis%20and%20Design.pdf)

[7] [Attitude Control of a Multicopter using L1 augmented Quaternion based Backstepping](http://ieeexplore.ieee.org/xpls/abs_all.jsp?arnumber=7024376)

[8] [Analysis of Linear L1 Adaptive Control Architectures for Aerospace Applications](http://lup.lub.lu.se/luur/download?func=downloadFile&recordOId=3402215&fileOId=3909784)

[9] [Augmenting L1 adaptive control of piecewise constant type to a fighter aircraft](http://www.control.lth.se/documents/2012/pett_etal2012gnc.pdf)

[10] [L1 Adaptive Control Design for NASA AirSTAR Flight Test Vehicle](http://www.enu.kz/repository/2009/AIAA-2009-5738.pdf)