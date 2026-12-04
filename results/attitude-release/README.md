# Attitude release verification

The clean Windows run built and installed the project wheel in a fresh virtual environment, ran the full test suite and pointing demo, then replayed the frozen benchmark. For finite floating-point values $a$ and $b$, the verifier applies Python's `math.isclose` criterion.

$$
|a-b|\leq \max\left(10^{-9}, 10^{-8}\max(|a|,|b|)\right).
$$

The comparison uses the same eight seeds and three conditions as the published benchmark. Run counts, acceptance indicators and fallback reasons are checked by equality. Timing fields are recorded separately. [Frozen reference](../attitude-closed-loop-evaluation/) · [Reproduction commands](../../README.md#reproduce-the-attitude-release) · [Typeset release note](../../reports/attitude_release.pdf)

| File | Contents |
|---|---|
| [Comparison](comparison.json) | Trial verification, tolerances and timing differences |
| [Rerun trials](trials.jsonl) | One record per run with seed, scenario, method and observed results |
| [Rerun metadata](run.json) | Seeds, configuration hashes, solver version and wall time |
| [Pointing demo summary](demo-summary.json) | Results of the one-seed demo |
| [Environment](environment.json) and [package versions](installed-versions.txt) | Python, platform and packages installed in the isolated environment |
| [Test summary](test-summary.json) and [stage log](progress.jsonl) | Test counts and release check stages |
| [Wheel hash](wheel-sha256.txt) | SHA-256 of the tested local wheel |
| [Figure](closed-loop-figure.png) | Chart regenerated from the frozen trial archive |
