$ErrorActionPreference='Stop'
$root=(Get-Location).Path
$py=(Resolve-Path '.tmp/release-9f2fa963/venv/Scripts/python.exe').Path
$env:PYTHONPATH=(Resolve-Path src).Path
& $py -B -m geometric_estimation.experiments.persistent_load_diagnosis --pilot --output results/persistent-load-diagnosis-pilot
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $py -B -c "import json; from pathlib import Path; p=Path('results/persistent-load-diagnosis-pilot'); p1=json.loads((p/'progress.json').read_text()); s=json.loads((p/'summary.json').read_text()); assert p1['finished'] and p1['completed']==12 and len(s['cells'])==6 and s['failures']==0"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $py -B -m geometric_estimation.experiments.persistent_load_diagnosis --output results/persistent-load-diagnosis
exit $LASTEXITCODE
