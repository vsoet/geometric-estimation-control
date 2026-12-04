# What attitude sensors distinguish

## Assumptions and sample clocks

The state at a gyro tick is $(R,\omega,b)$, where $R$ rotates body components into inertial components. The three entries of $\omega$ and gyro bias $b$ use fixed body axes and rad/s. The gyro is a measurement of rate. The plant propagates with an applied torque in N m. Hidden disturbance enters only the truth plant. The [dynamics and midpoint step](mathematical_model.md) define the trajectory between measurements.

The pilot uses a 400 Hz integer clock. Tick zero and the terminal state at tick 12,000 are included. Sample gyro every 4 ticks, orientation every 80 ticks, and the next applied command every 20 ticks before the terminal state. The orientation clock supports an integer phase, including times strictly between gyro samples. Read the state reached under the preceding torque, emit all available readings together, then begin the next held command. The caller may process the two simultaneous sensors as one stacked observation. Conditional independence of their errors belongs to the model; a nonlinear filter's choice of update order still needs specification.

**Observation and drift laws.** On the gyro clock $g_k$, and on the scheduled orientation clock $o_j$, generate

$$
b_0=\mu_b+D_0 z_0,\quad b_{k+1}=b_k+D_b z^b_k,\quad
y_k=\omega(g_k)+b_k+D_g z^g_k,\quad
Z_j=R(o_j)\operatorname{Exp}(D_R z^R_j).
$$

Each $D$ is diagonal. All $z$ vectors have independent standard normal components and are assumed independent across streams and times. The orientation error is a rotation vector in the body's right perturbation coordinates. Its exponential defines a probability law on rotations. For example, a perturbation parallel to a fixed unit axis gives the same rotation after adding $2\pi$ along that axis. The generating vector therefore cannot be recovered globally by taking the shortest logarithm.

Covariances of the additive terms are $D D^T$ by linearity of expectation and $\mathbb E[zz^T]=I$. Over $\ell$ gyro intervals $b_{k+\ell}-b_k$ has covariance $\ell D_bD_b^T$, since the centered independent increments have zero cross-covariance. Tick zero uses the initial draw. The first increment belongs to the interval ending at the second gyro reading. These are **per-sample** standard deviations. Changing the gyro clock at fixed $D_b$ changes the accumulated variance per second.

The pilot sets $\mu_b=0$, initial bias standard deviation 0.012 rad/s per axis, bias-increment standard deviation 0.00002 rad/s per gyro interval, gyro standard deviations (0.003, 0.003, 0.004) rad/s and orientation standard deviation 0.010 rad per axis. Initial bias is several gyro-noise standard deviations. The 3,000 increments give per-axis end-to-start bias standard deviation $\sqrt{3000}\,0.00002\approx0.00110$ rad/s, which allows a measurable drift in saved truth without dominating the chosen initial spread. These are synthetic pilot scales. [Exact configuration](../configs/attitude_sensors.json)

One PCG64 stream per error source uses the same master seed and distinct SeedSequence child keys 0, 1, 2, 3 for initial bias, bias increments, gyro noise and orientation noise. Every scheduled reading is generated before masking. The deterministic outages drop only orientation samples in the half-open truth-tick intervals [800,1600) or [4800,5600), in separate scenarios. A retained reading and its bias/noise draws consequently have the same indices in every scenario. A fixed inertial reorientation $S$ leaves the gyro unchanged and sends $Z_j$ to $SZ_j$, by associativity of the observation product. This supplies a frame test.

## What a single observation or a constant spin identifies

**Instantaneous, ideal observations.** At a gyro tick the map is $(R,\omega,b)\mapsto\omega+b$. For every vector $c$, replacing $(\omega,b)$ by $(\omega+c,b-c)$ gives the same reading. The attitude does not appear. An ideal orientation observation gives the entire rotation matrix directly. Even together the two observations leave this three-parameter rate/bias ambiguity. In local coordinates their differentials are $[0,I,I]$ and $[I,0,0]$, by differentiating the sum and taking the local right rotation vector at the observed attitude. The stacked differential thus has rank six. During a gyro-only interval even the known-input rate dynamics are independent of absolute attitude. Replacing $R(t)$ by $S R(t)$ for any fixed $S\in SO(3)$ preserves $\dot R=R\widehat\omega$ and every gyro reading. An attitude anchor from before the interval can still be propagated using a model.

**Constant body rate.** Suppose the rate is constant on an interval of length $T>0$. Differentiation of $R_0\operatorname{Exp}(t\omega)$ gives the kinematics. If $T\|\omega\|<\pi$, the orientation endpoints give $\omega=\operatorname{Log}(R_0^TR_T)/T$ by the shortest-log uniqueness proof in the working paper. A simultaneous gyro gives $b=y-\omega$. At a half-turn the signed axis is ambiguous. Without the rate bound, adding $2\pi/T$ along the spin axis gives identical sampled orientations on a regular grid, and subtracting the same shift from bias preserves gyro readings. For time-varying multi-axis motion this constant-spin inversion does not follow; the next result analyses the implemented dynamics directly.

## A local result on each actual pilot window

**Claim and hypotheses.** Consider two consecutive available, exact orientations $n$ equal truth steps apart, with a gyro at the first endpoint. Hold fixed the inertia, applied commands and the **entire external torque history** on the window. No assumption about future bias increments is needed for the starting bias. Write $h$ for the truth step, $T=nh$, and $M$ for an upper bound on the norms of every starting and midpoint rate on the reference window. With $\lambda_{\min},\lambda_{\max}$ the extreme eigenvalues of $J$, set

$$
L=\frac{\lambda_{\max}-\lambda_{\min}}{\lambda_{\min}}M,\qquad
B=\tfrac12\big(\exp(LT)-1+MT\big).
$$

If $B<1$, the three ideal observations (starting attitude, starting gyro, ending attitude) locally distinguish all nine starting coordinates for the discrete truth model. The smallest singular value of the right-coordinate endpoint-attitude derivative with respect to starting rate is at least $T(1-B)$ seconds. This is a sufficient condition. It bounds sensitivity to initial rate with other inputs fixed.

**Proof, rate derivative.** Use $f(w,u)=J^{-1}(u-w\times Jw)$. Replacing $J$ inside the cross product by $K=J-(\lambda_{\max}+\lambda_{\min})I/2$ preserves $w\times Jw$. For an increment $p$ the derivative is $-J^{-1}(p\times Kw+w\times Kp)$. Since $\|a\times b\|\le\|a\|\|b\|$, its operator norm at the relevant rates is at most $2\|J^{-1}\|\|K\|M=L$, by diagonalizing symmetric $J$. Let $W_j=\partial w_j/\partial w_0$, $V_j=\partial v_j/\partial w_0$ for $v_j=w_j+h f(w_j,u_j)/2$. With $A_j=D_w f(w_j,u_j)$ and $C_j=D_w f(v_j,u_j)$, the implemented step gives

$$
W_0=I,\quad V_j=(I+hA_j/2)W_j,\quad
W_{j+1}=[I+hC_j(I+hA_j/2)]W_j .
$$

The increment in each factor of $W$ has norm at most $hL+(hL)^2/2\le e^{hL}-1$ by the exponential series. Expanding the product into nonempty products bounds $\|W_j-I\|\le e^{Ljh}-1$ and $\|W_j\|\le e^{Ljh}$. Consequently $\|V_j-I\|\le e^{L(j+1/2)h}-1$, using $1+hL/2\le e^{hL/2}$.

**Proof, attitude derivative.** For $E=\operatorname{Exp}(a)$, a variation $p$ of $a$ has right-coordinate effect $J_r(a)p=\int_0^1\operatorname{Exp}(-sa)p\,ds$. To see this, write $E(s)=\operatorname{Exp}(sa)$, let $\widehat z(s)=E(s)^T\partial_p E(s)$, and differentiate $E'=E\widehat a$. Then $z'=-a\times z+p$, $z(0)=0$. Integrating the linear equation at $s=1$ gives the displayed integral. Product differentiation of $R_n=R_0E_0\cdots E_{n-1}$, $E_j=\operatorname{Exp}(hv_j)$, now gives its right-coordinate derivative

$$
G=h\sum_{j=0}^{n-1} P_j J_r(hv_j)V_j,\qquad
P_j=(E_{j+1}\cdots E_{n-1})^T .
$$

Here $P_j$ transports a local perturbation through the remaining rotations. Each rotation has operator norm one. Also $\|\operatorname{Exp}(a)-I\|\le\|a\|$ by integrating the exponential derivative along $sa$ and using $\|\widehat a\|=\|a\|$ (equality for a unit vector perpendicular to $a$). Telescoping a product of rotations and integrating the final fractional rotation gives

$$
\|P_jJ_r(hv_j)-I\|\le (n-j-\tfrac12)hM,\qquad \|P_jJ_r(hv_j)\|\le1 .
$$

In each term subtract $I$ by first replacing $V_j$ by $I$. Average the two error bounds over $j$. The transport part averages to $MT/2$. On $0\le s\le T$, convexity gives $e^{Ls}-1\le(s/T)(e^{LT}-1)$; the midpoint times average to $T/2$. Hence $\|G/T-I\|_2\le B$. Applying the reverse triangle inequality to $(G/T)p$ proves the singular-value bound.

**Proof, local distinguishability.** Use the chart $\phi(w)=\operatorname{Log}(R_n(w_0)^T R_n(w))$ near $w_0$. Its derivative there is $G$, since the right rotation-vector chart has identity differential at zero. Smoothness of the finite product and the local logarithm gives a ball on which $\|D\phi/T-I\|$ is bounded by some $q<1$ when $B<1$. Integrating the derivative along a line segment in that ball gives $\|\phi(w)-\phi(w')\|\ge T(1-q)\|w-w'\|$. Thus the ending rotation locally fixes the initial rate once the starting attitude is known. The starting gyro then fixes the initial bias. With rates determined throughout the fixed-input window, exact gyro readings also give the bias at their own sample times by subtraction.

**Numerical application.** For each pair the runner reconstructs the starting and midpoint rates from the saved inputs, checks the archived one-step rate and rotation recurrences to absolute entrywise tolerance $10^{-12}$, rounds the observed speed maximum up to a milliradian/s, and evaluates $B$. It stores every window, including the pairs bridging outages. On the first longest window of each scenario it also perturbs each initial rate component by ±$10^{-5}$ and ±$5\,10^{-6}$ rad/s, re-integrates both paths with fixed torques and differences their final right rotation vectors. These finite differences independently check the sensitivity calculation. The analytical implication above is exact under its hypotheses. The reported evaluations of the hypotheses are float64 numerical evidence, without interval arithmetic. [Numerical report](../reports/attitude_sensors.md)

## A constructive limit with hidden inputs

Consider the same inertia, actuator and sensor clocks on a stationary, zero-command case. One solution has zero spin, bias and disturbance. For a second solution take a principal x-axis spin with initial rate $v=5\,10^{-5}$ rad/s. In each orientation period $T=0.2$ s choose angular acceleration $-4v/T$ in the first half and $+4v/T$ in the second. Each half covers exactly two actuator intervals. The body rate traverses $v\to-v\to v$ linearly. Each half integrates to zero angle since its endpoint rates average to zero. Consequently every scheduled orientation is identical to the stationary case, although interior attitudes differ. The required disturbance amplitude is $J_{xx}4v/T=0.0018$ N m, inside the pilot x-axis bound of 0.003 N m. At every gyro tick choose $b_k=-\omega_k$, making the two noiseless gyro sequences identical. The required finite bias-increment sequence lies in the support of the specified Gaussian drift; common additive sensor-noise draws preserve the paired equality. The scalar constant-acceleration substeps integrate this construction exactly in real arithmetic.

This demonstrates nonuniqueness of the deterministic inverse problem when hidden torque and drift paths are free to vary. It does not assert equality of their probabilities or of state-conditioned measurement distributions. The fixed-input local result likewise supplies neither a stochastic observability theorem nor expected bias accuracy under noise. New motions, sensor schedules or closed-loop policies require a new analysis.
