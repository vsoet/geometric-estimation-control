# Mathematical model and conventions

Status: torus model and paired local-filter benchmark, 2 December 2026. The parent `Geometric_Estimation_Project_Brief.md` remains the roadmap. Labels below separate assumptions, definitions, derivations, and future work. All computation uses float64. Units are radians and seconds unless explicitly stated otherwise.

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

## Implemented attitude geometry and planned rigid-body model

**Definitions.** R maps body coordinates into inertial coordinates, $R^\top R=I, \det(R)=1$. For $v=(v1,v2,v3)$,

$$
\begin{cases}
[v]_x = [[0,-v_3,v_2],[v_3,0,-v_1],[-v_2,v_1,0]], \\
\text{vee}(A) = (A_{32},A_{13},A_{21}) & \text{for skew-symmetric} A.
\end{cases}
$$

Matrix multiplication verifies $[v]_x w=v \times w$ and $\text{vee}([v]_x)=v$. The intended state is $(R,\omega,b_g)$ in $SO(3) \times \mathbb R^3 \times \mathbb R^3$. Its nine intrinsic dimensions can be verified using an explicit local chart. For skew $A$, $I-A$ is invertible: $(I-A)v=0$ would give $0=v^\top(I-A)v=|v|^2$. The Cayley map $C(A)=(I+A)(I-A)^{-1}$ is orthogonal by transposition and commutation of $I+A$ with $I-A$; its determinant is $+1$ by the continuity argument below, along $C(tA)$. Conversely, on rotations with $R+I$ invertible, $A=(R-I)(R+I)^{-1}$ inverts $C$ by direct multiplication and is skew, since $A^\top=(I+R)^{-1}(I-R)=-A$. These rational maps are smooth inverses on a neighborhood of identity, so the three independent skew entries are local coordinates. Left multiplication by any fixed rotation gives such a chart around that rotation. Thus there are three rotation coordinates, three rate coordinates, and three bias coordinates. This Cayley construction is a dimension proof, not the selected filter retraction.

The right perturbation is $R = R_{\text{hat}} \exp(hat(\delta_\theta))$, with body perturbation coordinates. The implemented vector API is exp_so3(delta_theta) and log_so3(R_hat.T @ R). Sections 4 and 5 of the [working paper](../reports/project_introduction.pdf) derive Rodrigues' formula, the zero-angle expansions, half-turn ambiguity and sign policy. The selected half-turn vector has a positive component at the first largest diagonal pivot of the computed symmetric axis projector. Off the numerical tie band, the antisymmetric part selects its orientation. All inputs and outputs use float64. As the magnitude of a rotation vector grows, rounding its norm can lose phase accuracy. The reference tests exercise angles up to five pi plus 0.2 rad.

**Algebraic preservation proof.** For skew $A$, $\exp(A)^\top \exp(A)=\exp(-A)\exp(A)=I$, using the exponential series and the fact that A commutes with -$A$. The determinant of \exp(tA)$ is continuous and takes only values $\pm 1$ by orthogonality; at $t=0$ it is $+1$, so it remains $+1$. Thus multiplicative corrections preserve $SO(3)$. This proves neither statistical optimality nor stability.

**Future physical assumptions and derivation.** $J$ is constant symmetric positive definite in body coordinates, torque is body-frame torque, $\omega$ is body-frame angular velocity, and angular momentum balance holds. Given $\mathrm{dR} / \mathrm{dt}=R[\omega]_ x$ and $H=RJ \omega$, differentiation gives $\mathrm{dH}/\mathrm{dt}=R(\omega \times J \omega+J d \omega/\mathrm{dt})$. Equating to $R(\tau_{\text{actual}}+d)$ gives $J d\omega/\mathrm{dt}=\tau_{\text{actual}}+d-\omega \times J \omega$. These are the brief's planned plant equations, not implemented dynamics. Sensor coordinates, observability, covariance reset, and discretization must be derived before filtering.
