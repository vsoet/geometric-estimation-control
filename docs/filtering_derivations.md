# Torus local linear filters: derivations and limits

This benchmark crosses ordinary/wrapped innovations with full/diagonal covariance inputs. No UKF, invariant EKF, rigid-body filter, or controller is implemented here. The original two-angle demonstration remains a separate sensor diagnostic.

## 1. Prior and information supplied

Use the discrete model and principal representatives in mathematical_model.md. Define local error delta=wrap(theta-mu) and retraction phi_mu(a)=wrap(mu+a). Every method receives the same known inputs, initial center mu0, initial covariance P0, measurements, dt, and specified noise parameters. No method receives truth or sampled noise.

**Prior assumption.** Draw independent delta0_j uniformly on [-a_j,a_j], 0<a_j<pi, and set theta0=wrap(mu0+delta0). Symmetry gives zero error mean; direct integration gives variance (1/(2a)) integral_{-a}^a x^2 dx=a^2/3. Thus P0=diag(a_j^2/3). All methods start from mu0,P0. Assimilate y0 without adding Q; subsequently predict then assimilate. The physical prior is an experimental choice, not a posterior fitted to evaluation data.

## 2. Noise covariance from the joint density

Write f_j,F_j for the density/CDF in noise_models.md. The representative means are zero by evenness. The marginal variances are s_j^2=integral x^2 f_j(x)dx. Expand the cosine copula using cos(A-B)=cos A cos B+sin A sin B and separate the integrals:

    E[e1 e2] = lambda (a1 a2 + b1 b2),
    aj = integral x cos(2pi Fj(x)) fj(x)dx,
    bj = integral x sin(2pi Fj(x)) fj(x)dx.

The product-density contribution is zero because both means vanish. Symmetry gives F(-x)=1-F(x), making the integrand for a odd. Hence a=0 exactly and

    C = [[s1^2, lambda b1 b2], [lambda b1 b2, s2^2]].

For x>0, 1/2<F(x)<1 and sin(2pi F(x))<0; the integrand for b is even. Therefore b<0, and covariance has the sign of lambda, but lambda is not generally the correlation coefficient. At kappa=0, F(x)=(x+pi)/(2pi), so s^2=pi^2/3 and b=integral_0^1 (2pi u-pi)sin(2pi u)du=-1 by integration by parts. This gives an analytic independent check.

**Positive definiteness.** For |lambda|<1 the joint density is positive in the square's interior. For nonzero z, z.e is nonconstant on this open square; its squared deviation from its mean is positive on an open set of positive probability. Therefore Var(z.e)>0, proving C positive definite.

**Numerical contract.** Integrate the marginal expressions by Gauss-Legendre quadrature at orders 128 and 256, computing F at each node by independent adaptive quadrature. Require covariance agreement within 1e-9 absolute rad^2. This refinement and integration error estimates are numerical evidence, not interval certification. Symmetry sets a=0 exactly and its numerical residual is recorded. Full filters receive these ideal Q,R matrices; diagonal ablations receive their diagonal parts. P0 remains identical. The default independent process law makes Q diagonal in both modes, so only R information differs.

The sampler approximates the ideal marginal CDF. Its previously derived discretization bound B also bounds moment errors in exact arithmetic. Couple X=F^{-1}(U), Xtilde=G^{-1}(U) using the same uniform U. The identity |x-y|=integral |1{x<=t}-1{y<=t}|dt and nesting of these events under the monotone quantile coupling imply E|X-Xtilde|=integral|F-G|dt<=2pi B. Thus |E Xtilde^2-E X^2|<=4pi^2 B. Under the common copula coupling, |E Xtilde1 Xtilde2-E X1 X2|<=2pi^2(B1+B2), since |ab-cd|<=pi(|a-c|+|b-d|) on this cut. Approximate means have magnitude <=2pi B_j, so centered covariance adds at most 4pi^2 B1 B2 off diagonal and (2pi B_j)^2 on the diagonal. Floating point and quadrature errors are outside these exact-arithmetic bounds.

## 3. Prediction and innovations

Predict mu_minus=wrap(mu_plus+dt v). Exactly, delta_minus=wrap(delta_plus+w). Within a local lift away from its cut, the error/noise Jacobians are I and the local linear surrogate is delta_minus=delta_plus+w. Assuming independent zero-mean errors in this surrogate, expansion of the outer product gives P_minus=P_plus+Q; the cross terms vanish. In the actual wrapped conditional distribution this is an approximation.

With estimates stored canonically, define

    ordinary: nu=y-mu_minus,
    wrapped:  nu=wrap(y-mu_minus).

The quotient identity proves that wrapped nu=wrap(delta_minus+e). In a common local lift its surrogate is nu=delta_minus+e, with observation Jacobian I. The ordinary residual may differ from this local residual by 2pi times an integer vector even for small physical errors. It is an intentional coordinate ablation, not a representative of every EKF. Both variants canonicalize prediction and correction.

## 4. Gain and covariance proof

Assume a zero-mean prior error d with covariance P and independent zero-mean observation error e with covariance R, both finite; S=P+R is positive definite. A linear correction K(d+e) leaves error (I-K)d-Ke. Expanding its covariance gives

    J(K)=(I-K)P(I-K)^T + K R K^T.

Set Kstar=P S^{-1}, computed by a linear solve. Expanding and completing the square gives

    J(K)=P-P S^{-1}P + (K-Kstar)S(K-Kstar)^T.

The last term is positive semidefinite, since z^T D S D^T z=(D^T z)^T S(D^T z)>=0. Thus Kstar minimizes each directional variance and mean squared Euclidean error among linear gains for this surrogate. No Gaussian assumption is needed for this result. It proves neither global torus optimality nor nonlinear Bayesian optimality. A diagonal filter optimizes its misspecified surrogate, not the full-covariance expression with the true R.

The implemented update is

    mu_plus=wrap(mu_minus+K nu),
    P_plus=(I-K)P_minus(I-K)^T + K R K^T.

This covariance is the Joseph form just derived. For SPD P,R it is SPD: vanishing of its quadratic form would require both (I-K)^T z=0 and K^T z=0, contradicting nonzero z. Code checks symmetry and positive definiteness, with no jitter, covariance reset, or silent regularization. Symmetrization (P+P^T)/2 removes roundoff antisymmetry only; the maximum change is logged.

## 5. Reset and geometric interpretation

After correction c, the exact error is wrap(delta_minus-c). Away from the cut its derivative with respect to delta_minus is I. Thus this torus chart needs no additional nonidentity first-order reset Jacobian. Measurement-dependent correction covariance is already included in J(K). At the cut the derivative is undefined; no global Gaussian covariance interpretation is asserted.

Coordinatewise z_plus=z_minus exp(i K nu) equals the wrapped additive correction, by exp(i wrap(a))=exp(ia). This proves its circle-preserving interpretation. Multiplication of planar rotation matrices gives C(a)C(b)=C(a+b) by sine/cosine addition identities. A separately labeled manifold update would therefore duplicate the wrapped method for this model; it is not a fifth independent algorithm or an IEKF stability theorem.

**Primary reference consulted before implementation:** [UKF-M geometry documentation, SO(2), exp/log/wedge](https://caor-mines-paristech.github.io/ukfm/geometry.html#so-2), read 2 December 2026, for planar rotation representation and atan2 conventions. The filtering equations above are derived here. No UKF-M code or filter algorithm was copied. This project explicitly selects -pi at the branch tie.

## 6. Limits and subsequent gates

Finite-kappa noise has support throughout the cut, so the no-wrapping surrogate is not an almost-sure global model. The benchmark evaluates empirical errors and uncertainty diagnostics under this mismatch. Full covariance captures second moments, not the complete dependent law. No stability, global calibration, or higher-order propagation advantage follows from these derivations.

Before rigid-body filtering, read Markley and UKF-M's relevant filter equations and derive propagation/Jacobians/reset for the selected coordinates. Before an invariant EKF, check Barrau/Bonnabel's precise hypotheses for the actual augmented dynamics and sensors. SO(3) primitives, observability, bias estimation, and control remain separate gates.
