# Attitude EKFs in two coordinate systems

## Experiment and conventions

Both filters estimate a body-to-inertial rotation $R$, body angular rate $w$ and body gyro bias $b$. They use the same saved observations, applied body torques, clock, fixed inertia $J$, initialization and noise scales. The gyro is an observation. Hidden torque, bias truth and plant truth are available only to the scorer. The comparison fixes all settings in one [configuration](../configs/attitude_ekf.json) across methods and logs. These are local first-order covariance models on a nine-dimensional state. The previous milestone gives the [sensor laws and limits of identifiability](attitude_sensors.md).

The multiplicative EKF represents attitude error by $R_{\rm true}=R\operatorname{Exp}(\delta\theta)$ and uses additive rate and bias errors. The coordinate EKF stores a three-vector of modified Rodrigues parameters (MRPs) and uses additive errors in that chart. Both use the same relative-rotation observation chart. This design isolates differences in the attitude correction and subsequent covariance transport.

**Method provenance.** Markley's comparison discusses a global reference attitude with a local three-parameter error and distinguishes continuous and discrete resets (paragraph following Eq. 22). UKF-M's attitude example gives the retraction $C\operatorname{Exp}(\xi)$ in its ATTITUDE.phi entry. Our torque-driven, rate-and-bias-augmented discrete Jacobians below follow from the project plant. No IEKF stability conclusion is used here; Barrau and Bonnabel's Theorem 1, condition (7), requires a separate dynamics identity. [Markley, pp. 3–4](https://ntrs.nasa.gov/api/citations/20040037784/downloads/20040037784.pdf) · [UKF-M attitude model](https://caor-mines-paristech.github.io/ukfm/model.html#ukfm.ATTITUDE.phi) · [Barrau and Bonnabel, Theorem 1](https://arxiv.org/pdf/1410.1465)

## Chart differential and boundary policy

Use a unit quaternion with vector part $v$ and scalar part $s$, composing active rotations in the same order as matrix multiplication. Define $p=v/(1+s)$. From $s^2+v^Tv=1$, substitution gives $v=2p/(1+p^Tp)$ and $s=(1-p^Tp)/(1+p^Tp)$. A unit right increment is $(\delta\theta/2,1)+O(\|\delta\theta\|^2)$ by the sine and cosine half-angle formulas. Quaternion multiplication gives $dv=(sI+[v]_\times)\delta\theta/2$, $ds=-v^T\delta\theta/2$. Differentiating the quotient yields

$$
 dp=C(p)\,d\theta,\qquad C(p)=\tfrac14[(1-p^Tp)I+2[p]_\times+2pp^T].
$$

Multiplying by the transpose and using $[p]_\times^2=pp^T-(p^Tp)I$ and $[p]_\times p=0$ gives $CC^T=(1+p^Tp)^2 I/16$. Thus conversion is invertible for finite $p$. Define $D=\mathrm{diag}(C,I,I)$ for the coordinate filter and $D=I_9$ for the multiplicative filter. A physical right-error covariance $P_r$ becomes $DP_rD^T$ to first order by expanding the covariance of the linear image. This applies to all cross blocks.

The quaternion and its negative represent the same rotation (both act by $q(0,x)q^{-1}$ in scalar-first notation). Reversing both signs sends $p$ to its shadow $s_p(p)=-p/(p^Tp)$. The primary representative has $\|p\|\le1$. During prediction the carried quaternion is composed first, then negated if its scalar part is negative, and encoded through $v/(1+s)$. This division has denominator at least one. After additive correction, switch to the shadow if the raw norm exceeds one. At equality retain the current lift. The initial representative uses SciPy's primary MRP conversion. At an exact half-turn either lift is physically valid. All differentials at a representation boundary condition on a fixed output sheet for the perturbed states. Differentiating a sample-by-sample choice of primary representative through its jump would be invalid.

## Discrete prediction

Over the time $h$ between two events use the previous held applied torque $u$. The common mean map is the midpoint rule of the [plant model](mathematical_model.md), taken once per event interval. Truth in the saved pilots has a finer step. Put

$$
 f(w)=J^{-1}(u-w\times Jw),\quad v=w+\tfrac h2 f(w),\quad
 w'=w+h f(v),\quad a=hv,\quad E=\operatorname{Exp}(a),\quad R'=RE,\quad b'=b .
$$

Differentiation in direction $z$ gives $J\,df=-z\times Jw-w\times Jz$. Hence $A(w)=J^{-1}([Jw]_\times-[w]_\times J)$, $V=I+hA(w)/2$ and $W=I+hA(v)V$ are the rate-field, midpoint-rate and terminal-rate derivatives respectively. The inertia equations are computed with linear solves.

Let $J_r(a)=\int_0^1\operatorname{Exp}(-ta)\,dt$. Differentiating the exponential flow as in the [attitude sensor derivation](attitude_sensors.md) gives $\operatorname{Exp}(a+z)=E\operatorname{Exp}(J_r(a)z+O(\|z\|^2))$. Integrating Rodrigues' formula, with $K=[a]_\times$ and $t=\|a\|$, yields $J_r=I-(1-\cos t)K/t^2+(t-\sin t)K^2/t^3$. At zero its value is $I$. The code uses the sine half-angle identity and the sine/cosine Taylor series through degree four in the two scalar coefficients below $10^{-3}$ rad.

The old right attitude perturbation passes through $E$ as $E^T\delta\theta$, since $E^T[\delta\theta]_\times E=[E^T\delta\theta]_\times$. The perturbation in $a$ contributes $J_r(a)hV\,\delta w$. In physical and native coordinates the complete prediction Jacobians are

$$
 F_r=\begin{pmatrix} E^T & J_r(a)hV & 0\\0&W&0\\0&0&I\end{pmatrix},
 \qquad F=D_{\rm new}F_rD_{\rm old}^{-1}.
$$

The latter expression includes any prediction chart switch by mapping directly into the selected terminal sheet. This avoids constructing a potentially huge intermediate MRP. The propagated native covariance is $FPF^T+Q$ under the assumption that the effective process increment is independent of the starting error.

**Process approximation.** The applied torque is known. For both motions the filters assume the pilot's disturbance half-widths $d_i$, even for the zero-disturbance slew. A centered uniform variable on $[-d_i,d_i]$ has variance $d_i^2/3$ by integrating $x^2/(2d_i)$. Independent axes give diagonal $\Sigma_d$. Freezing the acceleration response at $J^{-1}$ over a hold $H$ gives rate-increment covariance $H^2 J^{-1}\Sigma_d J^{-T}$. A white acceleration surrogate matched to that variance over one complete hold has spectral density $S=H J^{-1}\Sigma_d J^{-T}$. Integrating independent acceleration increments with weights $(h-t)I$ for angle and $I$ for rate yields

$$
 Q_r[\theta,w]=
 \begin{pmatrix} h^3S/3 & h^2S/2\\ h^2S/2 & hS\end{pmatrix}.
$$

Indeed the covariance blocks are integrals of the products of those weights against $S\,dt$. This model approximates within-hold time correlation, attitude transport and gyroscopic coupling in the noise term. The mean and its Jacobian retain gyroscopic coupling. Bias uncertainty adds the specified per-gyro-increment diagonal covariance only on arrival of a subsequent gyro sample, before its update. Tick zero already has initial bias uncertainty. Orientation-only and input-only events add no bias increment. Transform the resulting $Q_r$ by $D_{\rm new}$.

## Observations and covariance reset

Freeze the predicted mean while constructing observations. The gyro residual is $y-(w+b)$ with $H_g=[0,I,I]$. For orientation use $r_R=\operatorname{Log}(R^T Z)$. Under $Z=R\operatorname{Exp}(\delta\theta)\operatorname{Exp}(\epsilon)$, expansion of the two exponentials and of the local logarithm at identity gives $r_R=\delta\theta+\epsilon+O((\|\delta\theta\|+\|\epsilon\|)^2)$. Hence $H_R=[I,0,0]D^{-1}$ and the noise coefficient is $I$. The derivative concerns the observation in a **frozen** nominal chart, evaluated at zero error and zero noise. It is not the derivative of the residual when the anchor is moved at a fixed nonzero innovation. At relative angle at least $\pi-10^{-8}$ rad the implementation stops and records the ambiguous local update. A multiplicative correction of that size also exits its selected local chart.

Stack simultaneous rows and use block-diagonal sensor covariance $N$ by the stated noise independence. Compute $K=PH^T(HPH^T+N)^{-1}$ by solving the innovation system. For independent prior and observation errors, the centered corrected error is $(I-KH)e-Kn$ in the linearized model. Expanding its covariance gives the Joseph expression $U=(I-KH)P(I-KH)^T+KNK^T$. Completing the square in this covariance for any competing gain gives excess $(K'-K)(HPH^T+N)(K'-K)^T$, proving local linear minimum covariance. This argument concerns the linear surrogate.

Let $d=Kr$ and let $e$ be the deviation about that correction in the old error coordinates. Rate and bias take additive corrections, so their reset blocks are identities. For the multiplicative EKF the new right error is

$$
 \operatorname{Log}\!\left(\operatorname{Exp}(-d_\theta)
                   \operatorname{Exp}(d_\theta+e_\theta)\right)
 =J_r(d_\theta)e_\theta+O(\|e_\theta\|^2).
$$

This uses the exponential derivative above; the sign of its leading skew term is negative. For the coordinate EKF let $p_*=p+d_p$. In the unchanged chart subtracting the new mean leaves $e_p$, so $G_\theta=I$. When the representation switches, the new centered error is $s_p(p_*+e_p)-s_p(p_*)$. Differentiating the quotient yields $G_\theta=-I/(p_*^Tp_*)+2p_*p_*^T/(p_*^Tp_*)^2$. Set $P^+=GUG^T$, $G=\mathrm{diag}(G_\theta,I,I)$ in both filters. This matrix transports the whole covariance, including attitude/rate and attitude/bias correlations. It is the differential of the reset, not a finite-uncertainty distributional identity.

**Numerical policy.** Every propagated and corrected native covariance is checked for finiteness and symmetry, symmetrized to remove floating-point skew, and checked by Cholesky factorization. No diagonal loading, silently restarted filters or discarded measurements are used. An invalid covariance, failed solve, invalid posterior or rejected local rotation records the tick, time, operation and reason. The output retains completed event estimates and omits full-log scores after any failure.

## Verification and interpretation

The independent audit perturbs all nine native coordinates with centered steps $10^{-5}$ and $5\times10^{-6}$ in their respective numerical units. It reconstructs the nonlinear step and sensor outputs using SciPy rotations and direct torque integration of the same discrete midpoint map. The centered formula cancels even Taylor terms and has $O(s^2)$ truncation error for smooth maps by Taylor's theorem; floating-point subtraction adds roundoff. Cases cover identity, noncommuting rotations, points near a half-turn, and a step and correction that both select the MRP shadow. Reset covariances are compared with $G_{\rm FD}UG_{\rm FD}^T$ for dense $U$. Separate tests exercise the **actual stacked update** with a correlated prior, singular-cut failure logging, analytic noise-free spin with staggered sensors, previous-torque timing and the small-error limit. [Executable audit](../src/geometric_estimation/experiments/attitude_ekf_checks.py) · [Tests](../tests/test_attitude_ekf.py)

For scoring, attitude error is the shortest vector $\operatorname{Log}(\hat R^TR)$, and body rate and bias use truth minus estimate. RMSE is the square root of the mean squared vector norm over all posterior gyro ticks. Joint NEES uses a solve in right-body coordinates after transporting the entire covariance by $D^{-1}$. If that nine-vector were exactly centered Gaussian with the specified positive-definite covariance, whitening would give nine independent standard normals, hence a $\chi^2_9$ squared norm. The pilot's 95% ellipsoid containment fraction is descriptive. The ticks are temporally dependent, and the six logs share sensor draws and two truth histories. The [project report](../reports/project_report.md) reports conditional log-level differences and no population confidence interval.
