# Circular noise: proofs and numerical contract

The construction is from the supplied project brief; no originality claim or borrowed implementation. Formulae below describe ideal real arithmetic with iid uniforms. Numerical approximations are stated separately.

## Marginals and dependence

**Definitions.** Fix origin 0 and cut [-pi,pi). For kappa>=0,

    I0(kappa) = (1/(2pi)) integral_{-pi}^{pi} exp(kappa cos t) dt,
    f_kappa(x) = exp(kappa cos x)/(2pi I0(kappa)),
    F_kappa(x) = integral_{-pi}^{x} f_kappa(t) dt,  -pi <= x <= pi.

The integral defining I0 is positive and finite, so f is positive and integrates to one. Hence F is continuous and strictly increasing with endpoint values 0 and 1, and admits an inverse on [0,1]. The code uses the closed interval only as an auxiliary quantile domain; random inputs are in [0,1), and simulated angles are canonicalized. The supported implementation range is 0<=kappa<=32. Concentrations outside this range are rejected, although the mathematical model exists for every finite kappa>=0.

**Project derivation.** On the unit square let

    c_lambda(u,v) = 1 + lambda cos(2pi(u-v)),   |lambda|<1.

It is at least 1-|lambda|>0. Integrating in either coordinate gives 1 because the cosine completes a full period, hence c is normalized and both marginals are uniform. At lambda=0 the joint law is the product uniform law. For nonzero lambda, c differs from 1 on an open set of positive area, so it is not the product law.

With (U,V) having density c, set E_j=F_j^{-1}(U_j). For x in the cut, monotonicity gives P(E_j<=x)=P(U_j<=F_j(x))=F_j(x), proving the marginal law. The change of variables du=f_1(x)dx, dv=f_2(y)dy gives joint density

    p(x,y) = c_lambda(F_1(x),F_2(y)) f_1(x) f_2(y).

Invertibility also implies that E_1,E_2 are independent iff U,V are independent. Thus lambda changes dependence while preserving marginals in the ideal model. This parameter is not a Pearson correlation coefficient. With numerical inversion the prescribed marginals are approximated to the documented error; both experimental conditions use the same approximation.

## Rejection sampler proof and diagnostics

Propose iid uniform pairs on [0,1)^2 and an independent acceptance uniform A. Accept if A<c_lambda(U,V)/M, where M=1+|lambda|. This probability is in [0,1]. For any measurable set B in the square,

    P(proposal in B and accepted) = integral_B c_lambda / M,
    P(accepted) = 1/M.

Dividing yields the target density conditional on acceptance. Independent proposal/acceptance triples give an iid accepted sequence: conditioning on each possible number of rejected proposals before a retained point leaves its accepted density c, independently of preceding triples. Taking the first n accepted values therefore preserves that law. Fixed-size batches and discarding surplus accepted values do not alter these first n values. The code records all acceptances among all proposals, including discarded surplus, so its acceptance diagnostic is not artificially reduced by batching. That ratio is descriptive; batching can make the final total proposal count random, so it is not assigned a fixed-sample binomial confidence interval.

**Fourier moments.** If h is a 2pi-periodic integrable function, integrating h(2pi(u-v)) over u for each fixed v integrates one full period. Consequently the expectation under c is its period average against 1+lambda cos t. Orthogonality over a full period gives

    E cos(2pi(U-V)) = lambda/2,
    E sin(2pi(U-V)) = 0,
    E cos^2(2pi(U-V)) = 1/2,
    Var(cos(2pi(U-V))) = 1/2-lambda^2/4.

For completeness, integral cos=integral sin=0; cos^2=(1+cos(2t))/2 has average 1/2; cos^3=(3cos t+cos 3t)/4 has average 0; and sin t cos t=sin(2t)/2 has average 0. These identities supply every displayed moment. The standard error of the empirical cosine mean is sqrt(Var/n), since variances of independent summands add.

**Marginal moments.** Symmetry of f gives E sin E=0 by oddness. E cos E is the integral of cos(x)f(x), calculated independently by adaptive quadrature. Defining I1(k) as (1/(2pi)) integral cos(x)exp(k cos x)dx shows that this mean is I1/I0; no asymptotic approximation is used. At k=0, F^{-1}(u)=2pi u-pi exactly in real arithmetic, and both sine and cosine means are zero by full-period integration.

## Tabulated inverse CDF and error proof

For k>0 the implementation samples f at evenly spaced nodes x_j, spacing h=2pi/m, accumulates composite trapezoids T_j, and divides by Z=T_m. Let G be the piecewise linear interpolation of T_j/Z. In exact arithmetic f>0 implies G strictly increases from 0 to 1; the implemented quantile interpolates its inverse. Tables double m from 4096 until the bound below is at most the requested tolerance. A memory ceiling of 2^22 intervals can reject very stringent requests. For k=0 the quantile uses the closed-form uniform expression.

Write P=1/(2pi i0e(k)), using i0e(k)=exp(-k)I0(k) for k>=0. Then f(x)=exp(k(cos x-1)) P, so

    max f <= P,
    f' = -k sin(x) f,
    f'' = (-k cos(x)+k^2 sin^2(x)) f,
    max |f'| <= M1=kP,     max |f''| <= M2=(k+k^2)P.

**Interpolation bound proof.** For a twice continuously differentiable function g on [a,b], subtract its linear interpolant L and a multiple C(t-a)(t-b) chosen to make the result zero at an interior point x. Applying Rolle's theorem twice to the three zeros gives C=g''(xi)/2 for some xi. Thus |g(x)-L(x)|<=max|g''|(x-a)(b-x)/2. Its maximum is max|g''|h^2/8; integrating the pointwise bound gives max|g''|h^3/12. Apply this integrated bound to f on each grid interval. At every node,

    |T_j-F(x_j)| <= E = 2pi h^2 M2/12,
    |Z-1| <= E.

For E<1, since F is in [0,1],

    |T_j/Z-F(x_j)| <= (|T_j-F(x_j)| + F(x_j)|1-Z|)/Z
                      <= 2E/(1-E).

Linear interpolation is a convex combination of the node values, so interpolation of those node errors does not increase their maximum. Applying the pointwise bound to F, with |F''|=|f'|<=M1, proves the uniform bound

    sup_x |G(x)-F(x)| <= B = 2E/(1-E) + h^2 M1/8.

For q=G^{-1}(u), G(q)=u, so |F(q)-u|<=B. If U is uniform then P(G^{-1}(U)<=x)=G(x), which also proves that the approximate marginal CDF differs from the target by at most B. This is a probability-space bound, not a uniform angular-quantile error bound. A small density in the tails can amplify angular errors.

**Numerical qualifications.** B is an exact-arithmetic discretization bound evaluated numerically, not an interval-arithmetic certification. Floating point accumulation, special-function errors, and CDF plateaus from rounding are outside that proof. The endpoint values are handled explicitly. Each table is independently audited at 81 fixed quantiles, including 1e-12 and 1-1e-12: adaptive quadrature integrates exp(k cos x) and normalizes by a separate full integral, without using the table or i0e. These audits are evidence at the tested points; QUADPACK error estimates are not rigorous interval bounds. Tests additionally cover k=0,.01,1,4,8,16,32 and grid refinement. Stronger certified rounding control is future work if required for a claim depending on it.

## Statistical acceptance thresholds, with proof

We test known expectations and CDF values without fitting parameters from the samples. The demo checks 48 statistics: in each of two conditions, two trigonometric moments per marginal, nine fixed CDF thresholds per marginal, and two copula moments. They need not be mutually independent for the family bound below. The observations within each statistic are assumed iid under the mathematical sampler model.

**Bounded mean inequality (derived here).** If X is supported on [a,b], let H(s)=log E exp(s(X-E X)). Differentiating under the integral is valid by boundedness, and H''(s) is the variance under the exponentially tilted law. Under any law on [a,b], with midpoint c, Var(X)=min_d E(X-d)^2<=E(X-c)^2<=(b-a)^2/4. Since H(0)=H'(0)=0, integrating H'' twice gives H(s)<=s^2(b-a)^2/8. Independence and Markov's inequality then imply

    P(mean(X)-E X >= t) <= exp(-snt + n s^2(b-a)^2/8).

Minimizing over s>0 gives s=4t/(b-a)^2 and bound exp(-2nt^2/(b-a)^2). Apply the same argument to -X and sum the two tails:

    P(|mean(X)-E X| >= t) <= 2 exp(-2nt^2/(b-a)^2).

Taking t=(b-a)sqrt(log(2m/alpha)/(2n)) and applying the union bound to m statistics gives family failure probability at most alpha. The demo uses m=48, alpha=1e-6, range width 2 for sine/cosine and width 1 for indicator functions. Tests use their own stated family sizes. These are conservative regression thresholds, not confidence intervals for estimator superiority.

**Allowance for inversion.** If approximate and exact CDFs G,F differ by at most B, indicator expectations differ by at most B. For a differentiable g, integration by parts gives E_G g-E_F g=-integral (G-F)g', since the boundary CDF differences vanish. Its magnitude is at most B integral|g'|. Both sine and cosine have total variation 4 on [-pi,pi], so the code adds 4B to their mean thresholds and B to the CDF thresholds. Copula moments are checked before inversion. Floating point, quadrature, and deterministic PRNG limitations still apply; the statistical bound is conditional on the ideal iid model and the stated deterministic bound.

## Primary implementation references actually consulted

Read on 2 December 2026, using the versions installed here:

- [SciPy 1.15.3, scipy.stats.vonmises, Notes](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.stats.vonmises.html#notes): density and the distinction between a circular CDF and a cut-relative line distribution. We integrate our explicit cut-relative CDF rather than assuming SciPy's circular extension is an ordinary real CDF.
- [SciPy 1.15.3, scipy.special.i0e, definition and Notes](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.special.i0e.html): scaled Bessel identity used in the density evaluation.
- [NumPy 2.1, Parallel random number generation, SeedSequence spawning](https://numpy.org/doc/2.1/reference/random/parallel.html#seedsequence-spawning): stream creation. Its probabilistic stream-separation discussion does not prove physical independence.

The original sampler imports no filter, IEKF theorem, UKF algorithm, or control guarantee. The subsequent local torus filters and their mathematical qualifications are derived in filtering_derivations.md. The brief's rigid-body filtering/control primary references must be read at their relevant equations before those later implementations.
