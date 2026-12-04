param([string]$Output = 'results/my-release-check', [string]$Python = 'python')
$ErrorActionPreference = 'Stop'
Set-Location (Split-Path -Parent $PSScriptRoot)
$launcher = (Get-Command $Python -CommandType Application).Source
$out = [IO.Path]::GetFullPath($Output, (Get-Location).Path)
if (Test-Path -LiteralPath $out) { throw "Output already exists: $out" }
New-Item -ItemType Directory -Path $out | Out-Null
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PYTHONNOUSERSITE = '1'
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$env:MKL_NUM_THREADS = '1'
Remove-Item Env:PYTHONPATH -ErrorAction SilentlyContinue
$encoding = [Text.UTF8Encoding]::new($false)
function Mark([string]$phase, [string]$state, [string]$detail='') {
    $entry = [ordered]@{ utc = (Get-Date).ToUniversalTime().ToString('o'); phase = $phase; state = $state; detail = $detail }
    [IO.File]::AppendAllText((Join-Path $out 'progress.jsonl'), ($entry | ConvertTo-Json -Compress) + [Environment]::NewLine, $encoding)
    Write-Output "$phase $state $detail"
}
function Invoke-Python([string]$exe, [string[]]$arguments) {
    & $exe @arguments
    if ($LASTEXITCODE -ne 0) { throw "Python exited $LASTEXITCODE during $phase" }
}
$phase = 'clean_install'
try {
    Mark $phase 'running'
    $scratch = Join-Path (Get-Location).Path ('.tmp/release-' + [Guid]::NewGuid().ToString('N').Substring(0, 8))
    New-Item -ItemType Directory -Path $scratch | Out-Null
    $env:TEMP = $scratch
    $env:TMP = $scratch
    $envdir = Join-Path $scratch 'venv'
    Invoke-Python $launcher @('-m','venv',$envdir)
    $py = Join-Path $envdir 'Scripts/python.exe'
    Invoke-Python $py @('-m','pip','install','--disable-pip-version-check','--only-binary=:all:','-r','requirements-lock.txt','-r','requirements-mpc.txt')
    $wheelDir = Join-Path $out 'wheel'
    Invoke-Python $py @('-m','pip','wheel','--disable-pip-version-check','--no-deps','--no-build-isolation','--wheel-dir',$wheelDir,'.')
    $wheels = @(Get-ChildItem -LiteralPath $wheelDir -Filter 'geometric_estimation_control-*.whl')
    if($wheels.Count -ne 1) { throw 'Expected exactly one project wheel' }
    Invoke-Python $py @('-m','pip','install','--disable-pip-version-check','--no-deps',$wheels[0].FullName)
    Invoke-Python $py @('-m','pip','check')
    $meta = & $py -c "import json,platform,sys,geometric_estimation; print(json.dumps(dict(python=sys.version,platform=platform.platform(),machine=platform.machine(),processor=platform.processor(),module=geometric_estimation.__file__,isolated=sys.prefix!=sys.base_prefix)))"
    if($LASTEXITCODE -ne 0){throw 'Cannot verify clean import'}
    $installed = $meta | ConvertFrom-Json
    if(-not $installed.isolated -or -not $installed.module.StartsWith($envdir,[StringComparison]::OrdinalIgnoreCase)){throw 'Import did not come from the clean wheel installation'}
    $installed.module = [IO.Path]::GetRelativePath($envdir,$installed.module)
    [IO.File]::WriteAllText((Join-Path $out 'environment.json'),($installed | ConvertTo-Json)+[Environment]::NewLine,$encoding)
    $freeze = & $py -m pip list --format=freeze --disable-pip-version-check
    if ($LASTEXITCODE -ne 0) { throw 'Cannot record installed versions' }
    [IO.File]::WriteAllLines((Join-Path $out 'installed-versions.txt'),[string[]]$freeze,$encoding)
    $hash = (Get-FileHash -LiteralPath $wheels[0].FullName -Algorithm SHA256).Hash.ToLowerInvariant()
    [IO.File]::WriteAllText((Join-Path $out 'wheel-sha256.txt'),$hash+[Environment]::NewLine,$encoding)
    Mark $phase 'complete'
    $phase='tests'; Mark $phase 'running'
    Invoke-Python $py @('-m','pytest','-p','no:cacheprovider','--disable-warnings','-q',"--junitxml=$out/tests.xml")
    Mark $phase 'complete'
    $phase='pointing_demo'; Mark $phase 'running'
    Invoke-Python $py @('-m','geometric_estimation.experiments.attitude_closed_loop','--output',(Join-Path $out 'demo'))
    Mark $phase 'complete'
    $phase='frozen_evaluation'; Mark $phase 'running'
    Invoke-Python $py @('-m','geometric_estimation.experiments.attitude_closed_loop_evaluation','--output',(Join-Path $out 'evaluation'))
    Mark $phase 'complete'
    $phase='reproducibility'; Mark $phase 'running'
    Invoke-Python $py @('reports/verify_release.py',$out,'results/attitude-closed-loop-evaluation')
    Mark $phase 'complete'
    Mark 'release_check' 'complete'
} catch {
    Mark $phase 'failed' $_.Exception.Message
    exit 1
}
