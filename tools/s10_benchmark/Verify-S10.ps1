# Benchmark the committed S10 and drdds source diff from a local checkout.
[CmdletBinding()]
param([switch]$Functional, [switch]$OriginalFirst, [ValidateSet(6,8)][int]$Jobs = 6)
$Repo = Join-Path $PSScriptRoot '../..'
$ErrorActionPreference = 'Stop'
$ref = 'aebe93a7db39ecfec01af40ba269b8456b733d94'
$image = 's10-humble-benchmark:local'
function Invoke-S10Docker {
    & docker @args
    if ($LASTEXITCODE -ne 0) { throw "Docker command failed ($LASTEXITCODE)." }
}
$repoPath = (Resolve-Path -LiteralPath $Repo).Path
if ((git -C $repoPath rev-parse --verify "$ref^{commit}") -ne $ref) { throw "Missing upstream revision $ref" }
$engine = docker context show
if ($engine -ne 'desktop-linux' -or $env:DOCKER_HOST) {throw 'Use the local Docker Desktop Linux context.'}
Invoke-S10Docker version --format '{{.Server.Version}}'
if (!(docker image ls -q $image)) {
    Get-Content -LiteralPath (Join-Path $PSScriptRoot Dockerfile) | docker build -t $image -
    if ($LASTEXITCODE) {throw 'Failed to build the simulation image.'}
}
$tag = [guid]::NewGuid().ToString('N')
$patch = Join-Path $PSScriptRoot "$tag.patch"
$archive = Join-Path $PSScriptRoot "$tag.tar"
$logDir = Join-Path $PSScriptRoot "runs\$tag"
New-Item -ItemType Directory -Path $logDir | Out-Null
$container = $null
try {
    git -C $repoPath archive --format=tar -o $archive $ref src/drdds src/S10_sdk_deploy
    if ($LASTEXITCODE) {throw 'Could not archive S10 sources.'}
    git -C $repoPath diff --binary "--output=$patch" $ref HEAD -- src/S10_sdk_deploy src/drdds
    if ($LASTEXITCODE -or !(Get-Item -LiteralPath $patch).Length) {throw 'Missing S10 source diff.'}
    $container = Invoke-S10Docker run -d --network none --user 1000:1000 --cpus 6 --memory 10g --pids-limit 512 --cap-drop ALL --security-opt=no-new-privileges $image sleep 1500
    if ($container -notmatch '^[a-f0-9]{64}$') {throw 'Container creation failed.'}
    Invoke-S10Docker cp $archive "$($container):/tmp/upstream.tar"
    Invoke-S10Docker cp $patch "$($container):/tmp/s10-build.patch"
    foreach ($name in 'pair.sh','measure.py','interfaces.py','compare-policy.sh','probe.cpp','test-modes.sh','loopback.py','test-shutdown.sh','functional.sh','frames.cpp','timing.py','check-invalidation.sh','check-worker.sh','check-python.sh','callbacks.cpp','callbacks.py') {
        Invoke-S10Docker cp (Join-Path $PSScriptRoot $name) "$($container):/tmp/$name"
    }
    Write-Host "Comparing original and candidate in $logDir"
    $order = [int]$OriginalFirst.IsPresent
    docker exec -e "ORIGINAL_FIRST=$order" -e "S10_JOBS=$Jobs" $container bash -c 'bash /tmp/pair.sh > /tmp/pair.log 2>&1'
    $status = $LASTEXITCODE
    Invoke-S10Docker cp "$($container):/tmp/pair.log" (Join-Path $logDir 'pair.log')
    Get-Content (Join-Path $logDir 'pair.log')
    if ($status) {throw 'Comparison failed. See pair.log.'}
    docker exec $container python3 /tmp/timing.py /tmp/pair.log
    $timingStatus = $LASTEXITCODE
    if ($Functional) {
        docker exec -e "S10_JOBS=$Jobs" $container bash /tmp/functional.sh
        $status = $LASTEXITCODE
    }
    Invoke-S10Docker cp "$($container):/tmp/evidence/." $logDir
    if ($status) {throw 'Functional test failed. See the evidence folder.'}
    if ($timingStatus) {throw 'Timing limits missed or measurement incomplete. See pair.log.'}
} finally {
    if (Test-Path -LiteralPath $patch) {Remove-Item -LiteralPath $patch}
    if ($container -match '^[a-f0-9]{64}$') {docker rm -f $container | Out-Null}
    if (Test-Path -LiteralPath $archive) {Remove-Item -LiteralPath $archive}
}
