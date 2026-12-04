# Mathematical model and conventions

Updated 3 December 2026. The [attitude roadmap](attitude_roadmap.md) extends the original project brief. All reference computations use float64. Units are radians and seconds unless explicitly stated otherwise.

## Torus definitions and elementary proofs

**Definition.** $\mathbb T = \mathbb R/(2 \pi \mathbb Z)$; $\mathbb T^n$ is the Cartesian product. For $a \in \mathbb R$, define

$$ 
\text{wrap}(a) = a - 2 \pi \lfloor (a + \pi)/(2 \pi)\rfloor,
$$

coordinatewise. Its codomain is $[-\pi, \pi)$. The implementation uses an equivalent remainder construction in exact arithmetic and preserves already canonical float64 inputs. It rejects nonfinite inputs. Floating point pi is the implementation's boundary; mathematical pi is the definition's boundary. No phase-accuracy guarantee is made for arbitrarily large float64 angles.

**Derivation.** Writing $q = \lfloor(a+\pi)/(2\pi)\rfloor$ gives $q \leq (a+\pi)/(2\pi) < q+1$, hence $-\pi \leq a-2\pi q < \pi$. Two representatives in this interval differing by $2\pi$ times an integer must coincide, since their difference has magnitude less than $2\pi$. Therefore $\text{wrap}(a+2\pi m)=\text{wrap}(a)$, $\text{wrap}(\text{wrap}(a))=\text{wrap}(a)$, and $exp(i \text{wrap}(a))=exp(ia)$. The tie at $\pi$ selects $-\pi$. These are real-arithmetic identities; tests use stated numerical tolerances.

**Definition and derivation.** The signed local residual is $r=\text{wrap}(y-\theta)$. Its magnitude is a shortest circle distance: every other lift is $r+2\pi m$, whose absolute value is at least $\|r\|$ for $r \in [-\pi,\pi)$. At distance $\pi$ the sign is a convention; both lifts have the same length. A torus residual is a vector of these coordinate residuals. The reported coordinate RMS is sqrt(sum over ticks and coordinates of $r^2$ / ((N+1)n)); it is not the RMS of the vector norm (which would differ by $\sqrt{n}$). The paired filter experiment instead uses $r=\text{wrap(truth-estimate)}$, with the same squared-distance convention; its covariances and updates are derived in filtering_derivations.md.

## Two-angle counterexample

**Project derivation.** For $0<\varepsilon<\pi/2$ let $a=\pi-\varepsilon$ and $b=-\pi+\varepsilon$. Their arithmetic mean is zero. Their unit-vector sum is

$$
\exp(ia)+\exp(ib) = -\exp(-i \varepsilon)-\exp(i \varepsilon) = -2 \cos(\varepsilon).
$$

Since $\cos(\varepsilon)>0$, this is a nonzero negative real number, with direction $\pi \mod 2\pi$ and canonical representative $-\pi$. The normalized resultant length is $\cos(\varepsilon)$. Thus these two averaging rules disagree by $\pi$. At $\varepsilon=\pi/2$ the vector sum is zero and its direction undefined; the example rejects that endpoint. This proves a representation-dependent failure of arithmetic averaging, not failure of local-error EKFs.

## Discrete torus dynamics

**Model assumptions.** Start with n=2, known rate input v[k], and

$$
\begin{cases}
\theta[k+1] = \text{wrap}(\theta[k] + \mathrm{dt} v[k] + w[k]), &   k=0,...,N-1,\\
y[k]       = \text{wrap}(\theta[k] + e[k]), & k=0,...,N.
\end{cases}
$$

$\theta[0]$ is prescribed. $v$ has units rad/s, $w$ and $e$ are angular increments in rad. Noise parameters describe per-tick distributions. They are not continuous diffusion intensities. Changing $\mathrm{dt}$ while holding these laws fixed changes the stochastic experiment; no continuous-time limit is asserted.

Assume the pairs $w[k]$ are iid over $k$, the pairs $e[k]$ are iid over $k$, and the process and observation sequences are independent. Dependence between coordinates within a pair is specified separately. Pseudorandom streams approximate those assumptions; they are not mathematical proofs of independence. See noise_models.md for the distributions and sampling errors.

**Exact-arithmetic replay identity.** Put z[k]=exp(i theta[k]) coordinatewise. By the wrapping identity,

$$
z[k] = \exp(i \theta[0]) \prod_{j=0}^{k-1} \exp(i(\mathrm{dt} v[j]+w[j])).
$$

This follows by induction on $k$ and supplies an independent complex-product check. With constant $v$ and $w=0$ it reduces to $\exp(i(\theta[0]+k \mathrm{dt} v))$. Similarly $\exp(iy[k])=z[k] exp(ie[k])$; consequently $\text{wrap}(y[k]-\theta[k])=\text{wrap}(e[k])$. These identities justify the deterministic tests and noise-recovery diagnostic. The simulator is an explicit discrete model, so numerical integration step-refinement is not an acceptance gate here; it is required for the later continuous-time rigid body.

**Representation changes.** Adding coordinatewise integer multiples of $2\pi$ to the initial lift leaves the physical trajectory unchanged by the induction above. Tests preserve the same noise arrays. Moving the cut/origin of the statistical construction is a different operation: the same probability measure must be pushed forward under the coordinate change. Reapplying the cut-relative noise recipe at a new origin is not an invariance test.

## Pilot configuration, not a physical calibration

The development configuration has $\mathrm{dt}=0.05 s$, $N=400$ (20 s), $v=(0.8,-0.6)$ rad/s, $\theta[0]=(\pi-0.1,-\pi+0.1)$, process concentrations $(16,16)$, and process $\lambda=0$. Observation concentrations are $(4,8)$; the two conditions use $\lambda=0$ and $0.8$. Concentrations and $\lambda$ are dimensionless. These values deliberately produce branch crossings and visible noise; they are engineering choices for a smoke diagnostic, not identified sensor parameters. There is one shared truth trajectory, different observation sequences, and $50,000$ separate iid diagnostic pairs in each condition. Diagnostic pairs do not constitute independent trajectory trials.

## Attitude geometry and rigid-body truth

**Definitions.** R maps body coordinates into inertial coordinates, $R^\top R=I, \det(R)=1$. For $v=(v1,v2,v3)$,

$$
\begin{cases}
[v]_x = [[0,-v_3,v_2],[v_3,0,-v_1],[-v_2,v_1,0]], \\
\text{vee}(A) = (A_{32},A_{13},A_{21}) & \text{for skew-symmetric} A.
\end{cases}
$$

Matrix multiplication verifies $[v]_x w=v \times w$ and $\text{vee}([v]_x)=v$. The intended state is $(R,\omega,b_g)$ in $SO(3) \times \mathbb R^3 \times \mathbb R^3$. Its nine intrinsic dimensions can be verified using an explicit local chart. For skew $A$, $I-A$ is invertible: $(I-A)v=0$ would give $0=v^\top(I-A)v=|v|^2$. The Cayley map $C(A)=(I+A)(I-A)^{-1}$ is orthogonal by transposition and commutation of $I+A$ with $I-A$; its determinant is $+1$ by the continuity argument below, along $C(tA)$. Conversely, on rotations with $R+I$ invertible, $A=(R-I)(R+I)^{-1}$ inverts $C$ by direct multiplication and is skew, since $A^\top=(I+R)^{-1}(I-R)=-A$. These rational maps are smooth inverses on a neighborhood of identity, so the three independent skew entries are local coordinates. Left multiplication by any fixed rotation gives such a chart around that rotation. Thus there are three rotation coordinates, three rate coordinates, and three bias coordinates. This Cayley construction is a dimension proof, not the selected filter retraction.

The right perturbation is $R = R_{\text{hat}} \exp(hat(\delta_\theta))$, with body perturbation coordinates. The implemented vector API is exp_so3(delta_theta) and log_so3(R_hat.T @ R). Sections 4 and 5 of the [working paper](../reports/project_introduction.pdf) derive Rodrigues' formula, the zero-angle expansions, half-turn ambiguity and sign policy. The selected half-turn vector has a positive component at the first largest diagonal pivot of the computed symmetric axis projector. Off the numerical tie band, the antisymmetric part selects its orientation. All inputs and outputs use float64. As the magnitude of a rotation vector grows, rounding its norm can lose phase accuracy. The reference tests exercise angles up to five pi plus 0.2 rad.

**Algebraic preservation proof.** For skew $A$, $\exp(A)^\top \exp(A)=\exp(-A)\exp(A)=I$, using the exponential series and the fact that A commutes with -$A$. The determinant of $\exp(tA)$ is continuous and takes only values $\pm 1$ by orthogonality; at $t=0$ it is $+1$, so it remains $+1$. Thus multiplicative corrections preserve $SO(3)$. This proves neither statistical optimality nor stability.

### Physical assumptions and frame conventions

The plant is a single rigid body about its center of mass. Its state is attitude R and body-frame angular velocity w (rad/s). Gyro bias evolves on the gyro clock in the [sensor model and distinguishability derivation](attitude_sensors.md). The constant body inertia J (kg m²) is symmetric positive definite. An ideal actuator clips each requested body torque c to independent bounds ±L, giving a=clip(c,-L,L) (N m). A hidden external body torque d (N m) is added after clipping. Inputs are sampled at the left endpoint of each interval and held in **body coordinates** on [kT,(k+1)T). The terminal state has no new command. Estimator logs supply a. Store d separately to permit replay of truth.

**Kinematics and balance.** For each body-fixed basis vector e, the definition of inertial angular velocity gives (Re)'=(Rw)×(Re)=R(w×e). The last equality follows from preservation of oriented volume and inner products by R, which characterize the cross product. Stacking the three basis vectors gives R'=R[w]_x. Inertial angular momentum is H=RJw. Newton–Euler angular momentum balance about the center of mass is the physical postulate H'=R(a+d). Differentiating RJw and multiplying by R transpose yields

    w' = f(w,u) = solve(J, u - w × (Jw)),    u = a + d.

**Exact checks.** When u=0, H'=0. For kinetic energy E=wᵀJw/2, symmetry gives E'=wᵀJw'=wᵀu because w is perpendicular to w×Jw. Thus E is constant under zero torque. If Jw₀ is parallel to w₀ then f(w₀,0)=0. The constant rate and R(t)=R₀ Exp(t w₀) solve both equations by direct differentiation. On a bounded ball the polynomial rate field has bounded derivative, hence a Lipschitz constant L. Two solutions starting together have rate difference bounded by L times the integral of their difference in norm. On any subinterval of length Δ with LΔ<1 the supremum difference is at most LΔ times itself and so vanishes. Repeating from each endpoint gives uniqueness on the interval of existence. The same argument applies to the linear attitude equation after fixing the rate. For a torque along the same principal axis, fixed unit vector v with Jv=Iv, the rate along v obeys s'=u_parallel/I. Over one hold the angle increment is s₀t+u_parallel t²/(2I). Another independent check uses J=diag(A,A,C) with zero torque. Substitution gives w₃'=0 and (w₁+iw₂)'=i(C−A)w₃(w₁+iw₂)/A, hence planar precession at that signed frequency.

### Integration and local error derivation

Take an integer number m of equal substeps h=T/m on every hold. The saved trajectory contains all mN+1 states and all N input triples. Join state and input logs by integer interval index. In exact arithmetic a substep is

    v = w + (h/2) f(w,u)
    w_next = w + h f(v,u)
    R_next = R Exp(h v).

The solve uses the full inertia tensor. No reprojection is applied. Each exact exponential lies in SO(3) by the proof above, and products preserve orthogonality and unit determinant by multiplication. Floating-point group defects are measured separately.

**Order on a fixed finite horizon.** Write W=[w]_x, F=[f(w,u)]_x. On a hold with bounded rates, f is smooth. Taylor expansion gives w(t+h)=w+h f+(h²/2)D_w f · f+O(h³). Expanding f(v,u) gives the same quadratic term in the rate step. Differentiating R'=RW gives R''=R(W²+F). Since h[v]_x=hW+h²F/2, the matrix exponential in the rotation step reproduces the constant, linear and quadratic terms of R(t+h). The local defects are O(h³) with uniform constants on a compact neighborhood of the trajectory. For completeness, the step map on matrix entries and rates looks like identity plus h times a smooth function with bounded derivative on this neighborhood. Its Lipschitz factor is at most 1+Ch there. Starting with e₀=0, iteration of e_{j+1}≤(1+Ch)e_j+Kh³ gives e_j≤Kh³ j exp(Cjh)=O(h²) at fixed final time. For sufficiently small h this bound keeps the numerical solution inside the neighborhood. Every discontinuity is an integration boundary, so each Taylor argument uses a single held torque. This is an asymptotic result. The constants and the finite-step pilot accuracy are assessed separately.

### Independent reference, scores and numerical budget

The comparison solver evolves the nine unconstrained matrix entries of R and three inertial components of H using R'=R[solve(J,RᵀH)]_x and H'=Ru. Substitution of H=RJw proves equivalence on exact proper rotations. It starts from (R₀,R₀Jw₀) and restarts at every input switch, retaining the terminal state. Its grid and coordinates differ from the production stepper. Its adaptive tolerances and its observed group defects are recorded in the metrics. Solver tolerances control local error estimates and the reference itself remains numerical. [SciPy 1.15.3, solve_ivp, DOP853 and tolerances](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.integrate.solve_ivp.html)

For rotations A,B take d(A,B) as the angle of AᵀB, computed from its trace and skew part by the atan2 formula derived in the working paper. For rates use the Euclidean norm of the body-coordinate difference. Both runs use the same body axes. The RMS is the square root of the average squared norm over common time samples, including both endpoints. The maximum is over the same samples.

**Effect on a fixed estimator's score.** For a unit vector x, use Rodrigues' formula with axis v and angle α of AᵀB. Then (Ax)ᵀ(Bx)=cos α+(1−cos α)(vᵀx)², so the maximum angle between Ax and Bx over x equals α (choose x perpendicular to v). The angle between unit vectors satisfies the triangle inequality. Indeed, for consecutive angles β,γ, resolving the two outside vectors along and perpendicular to the middle one bounds their dot product below by cos β cos γ−sin β sin γ. For β+γ≤π this gives the inequality by monotonicity of arccos. For larger sums it follows from the upper bound π. Taking the maximum over x proves the triangle inequality for d. Hence replacing truth A by B changes any fixed attitude estimate's pointwise error by at most d(A,B). The Euclidean triangle inequality gives the rate counterpart. Applying the reverse triangle inequality to the vector of per-tick errors divided by the square root of the tick count bounds the change in RMSE by the paired RMS discrepancy. A uniform bound δ also bounds changes in sorted errors by δ, since all entries lie between the corresponding originals shifted by ±δ and sorting is coordinatewise monotone. This covers maxima and empirical order-statistic tails on the evaluated ticks.

These bounds concern rescoring a fixed sequence of estimates. Recovery times, threshold crossings and controllers that generate new trajectories need their own refinement checks. Repeat the numerical audit when changing the motion, input law, inertia or clock. See the [pilot results and finite-step tolerances](../reports/attitude_truth.md).
