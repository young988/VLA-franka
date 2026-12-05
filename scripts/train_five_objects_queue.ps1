# Train ACT, SmolVLA full fine-tuning, then Diffusion on every five_objects episode.
# Windows PowerShell 5.1; run in the same lerobot-gpu environment as train_scaling_benchmark.ps1.
# Example:
#   conda activate lerobot-gpu
#   & "D:/ycq/VLA/scripts/train_five_objects_queue.ps1"

param(
    [string]$BaseDir = "D:/ycq/VLA",
    [string]$SmolVlaBasePath = "D:/models/smolvla_base",
    [string]$CondaEnvName = "lerobot-gpu",
    [int]$NumWorkers = 6,
    [int]$TargetPasses = 5,
    [switch]$StopOnError,
    [switch]$ExportForUbuntu
)

$ErrorActionPreference = "Continue" # tqdm writes to stderr in Windows PowerShell 5.1.
if ($TargetPasses -lt 1) { throw "TargetPasses must be at least 1." }
if ($NumWorkers -lt 0) { throw "NumWorkers must be nonnegative." }

$DatasetDir = Join-Path $BaseDir "five_objects"
$InfoPath = Join-Path $DatasetDir "meta/info.json"
if (-not (Test-Path -LiteralPath $InfoPath -PathType Leaf)) {
    throw "Dataset not found: $InfoPath (expected beside $BaseDir/tape)."
}
$Info = Get-Content -LiteralPath $InfoPath -Raw -Encoding UTF8 | ConvertFrom-Json
$TotalEpisodes = [int]$Info.total_episodes
$TotalFrames = [int]$Info.total_frames
if ($TotalEpisodes -ne 100 -or $TotalFrames -ne 133729) {
    throw "Unexpected five_objects metadata: $TotalEpisodes episodes, $TotalFrames frames; expected 100 and 133729."
}
foreach ($Key in @("action", "observation.state", "observation.images.front", "observation.images.wrist")) {
    if ($Info.features.PSObject.Properties.Name -notcontains $Key) {
        throw "Dataset is missing feature '$Key'."
    }
}

function Resolve-EnvRoot([string]$Name) {
    if ($env:CONDA_PREFIX -and ((Split-Path $env:CONDA_PREFIX -Leaf) -ieq $Name) -and
        (Test-Path -LiteralPath (Join-Path $env:CONDA_PREFIX "Scripts/lerobot-train.exe"))) {
        return $env:CONDA_PREFIX
    }
    $Cmd = Get-Command "lerobot-train" -ErrorAction SilentlyContinue
    if ($Cmd -and $Cmd.Source) {
        $Root = Split-Path (Split-Path $Cmd.Source -Parent) -Parent
        if ((Split-Path $Root -Leaf) -ieq $Name -and (Test-Path -LiteralPath (Join-Path $Root "python.exe"))) {
            return $Root
        }
    }
    $CondaBins = @()
    if ($env:CONDA_EXE -and (Test-Path -LiteralPath $env:CONDA_EXE)) { $CondaBins += $env:CONDA_EXE }
    $CondaCmd = Get-Command "conda" -CommandType Application -ErrorAction SilentlyContinue
    if ($CondaCmd -and $CondaCmd.Source) { $CondaBins += $CondaCmd.Source }
    foreach ($Bin in $CondaBins) {
        foreach ($Line in (& $Bin env list 2>$null)) {
            if ($Line -match "^\s*$([regex]::Escape($Name))\s+\*?\s*(.+)$") {
                $Root = $Matches[1].Trim()
                if (Test-Path -LiteralPath (Join-Path $Root "Scripts/lerobot-train.exe")) { return $Root }
            }
        }
    }
    foreach ($Root in @(
        "$env:USERPROFILE/miniconda3/envs/$Name",
        "$env:USERPROFILE/anaconda3/envs/$Name",
        "C:/ProgramData/miniconda3/envs/$Name",
        "C:/miniconda3/envs/$Name",
        "D:/miniconda3/envs/$Name",
        "D:/conda/envs/$Name"
    )) {
        if (Test-Path -LiteralPath (Join-Path $Root "Scripts/lerobot-train.exe")) { return $Root }
    }
    return $null
}

$EnvRoot = Resolve-EnvRoot $CondaEnvName
if (-not $EnvRoot) { throw "Could not find lerobot-train.exe in conda environment '$CondaEnvName'." }
$PythonExe = Join-Path $EnvRoot "python.exe"
$TrainExe = Join-Path $EnvRoot "Scripts/lerobot-train.exe"
$env:CONDA_PREFIX = $EnvRoot
$env:PATH = (@(
    $EnvRoot, "$EnvRoot/Library/mingw-w64/bin", "$EnvRoot/Library/usr/bin",
    "$EnvRoot/Library/bin", "$EnvRoot/Scripts", "$EnvRoot/bin"
) -join ";") + ";" + $env:PATH

if (-not (Test-Path -LiteralPath (Join-Path $SmolVlaBasePath "config.json") -PathType Leaf)) {
    throw "SmolVLA base checkpoint not found: $SmolVlaBasePath/config.json"
}

# The new dataset uses AV1 MP4. Check both cameras with the Windows Python environment
# before any GPU job starts.
$DecodeCheck = @'
import av
import pathlib
import sys

root = pathlib.Path(sys.argv[1])
for camera in ("observation.images.front", "observation.images.wrist"):
    video = next((root / "videos" / camera).rglob("*.mp4"))
    with av.open(str(video)) as container:
        next(container.decode(video=0))
print("Decoded one frame from each camera")
'@
$DecodeScriptPath = Join-Path ([System.IO.Path]::GetTempPath()) ("five_objects_decode_{0}.py" -f [guid]::NewGuid().ToString("N"))
try {
    [System.IO.File]::WriteAllText($DecodeScriptPath, $DecodeCheck, (New-Object System.Text.UTF8Encoding($false)))
    & $PythonExe $DecodeScriptPath $DatasetDir
    $DecodeExitCode = $LASTEXITCODE
} finally {
    Remove-Item -LiteralPath $DecodeScriptPath -Force -ErrorAction SilentlyContinue
}
if ($DecodeExitCode -ne 0) { throw "AV1 video preflight failed in $CondaEnvName." }

$OutputRoot = Join-Path $BaseDir "five_objects_exp"
$RunsRoot = Join-Path $OutputRoot "runs"
$LogsRoot = Join-Path $OutputRoot "logs"
$ExportRoot = Join-Path $OutputRoot "export_for_ubuntu"
New-Item -ItemType Directory -Force -Path $RunsRoot, $LogsRoot | Out-Null
$SummaryLog = Join-Path $LogsRoot "queue_summary.log"

function Write-Banner([string]$Message) {
    $Line = "[$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')] $Message"
    Write-Host $Line -ForegroundColor Cyan
    Add-Content -LiteralPath $SummaryLog -Value $Line -Encoding UTF8
}

function Test-PolicyCheckpoint([string]$PolicyDir) {
    if (-not (Test-Path -LiteralPath (Join-Path $PolicyDir "config.json") -PathType Leaf)) { return $false }
    foreach ($Name in @("model.safetensors", "model.safetensors.index.json", "pytorch_model.bin")) {
        if (Test-Path -LiteralPath (Join-Path $PolicyDir $Name) -PathType Leaf) { return $true }
    }
    return $false
}

function Get-FinalPolicyDir([string]$OutDir, [string]$StepName) {
    foreach ($Path in @(
        (Join-Path $OutDir "checkpoints/$StepName/pretrained_model"),
        (Join-Path $OutDir "$StepName/pretrained_model")
    )) {
        if (Test-PolicyCheckpoint $Path) { return $Path }
    }
    return $null
}

function Get-ResumeConfig([string]$OutDir, [int]$TargetSteps) {
    $CheckpointsRoot = Join-Path $OutDir "checkpoints"
    if (-not (Test-Path -LiteralPath $CheckpointsRoot -PathType Container)) { return $null }
    $Candidates = Get-ChildItem -LiteralPath $CheckpointsRoot -Directory |
        Where-Object { $_.Name -match '^\d{6}$' -and [int]$_.Name -lt $TargetSteps } |
        Sort-Object Name -Descending
    foreach ($Checkpoint in $Candidates) {
        $PolicyDir = Join-Path $Checkpoint.FullName "pretrained_model"
        $StateDir = Join-Path $Checkpoint.FullName "training_state"
        $Config = Join-Path $PolicyDir "train_config.json"
        if (-not (Test-PolicyCheckpoint $PolicyDir) -or -not (Test-Path -LiteralPath $Config -PathType Leaf)) { continue }
        $Complete = $true
        foreach ($Name in @(
            "training_step.json", "optimizer_state.safetensors", "optimizer_param_groups.json",
            "rng_state.safetensors", "scheduler_state.json"
        )) {
            if (-not (Test-Path -LiteralPath (Join-Path $StateDir $Name) -PathType Leaf)) { $Complete = $false; break }
        }
        if ($Complete) { return $Config }
    }
    return $null
}

function Export-Policy([string]$SourceDir, [string]$RunName) {
    $Destination = Join-Path $ExportRoot "$RunName/pretrained_model"
    if (Test-Path -LiteralPath $Destination) {
        Write-Banner "[EXPORT SKIP] $Destination already exists."
        return
    }
    New-Item -ItemType Directory -Force -Path (Split-Path $Destination -Parent) | Out-Null
    Copy-Item -LiteralPath $SourceDir -Destination $Destination -Recurse -ErrorAction Stop
    foreach ($Name in @("config.json", "train_config.json")) {
        $JsonPath = Join-Path $Destination $Name
        if (Test-Path -LiteralPath $JsonPath -PathType Leaf) {
            $Raw = Get-Content -LiteralPath $JsonPath -Raw -Encoding UTF8
            $WindowsPath = $SmolVlaBasePath.Replace('/', '\')
            $EscapedWindowsPath = $WindowsPath.Replace('\', '\\')
            $Patched = $Raw.Replace($EscapedWindowsPath, 'lerobot/smolvla_base')
            $Patched = $Patched.Replace($WindowsPath, 'lerobot/smolvla_base')
            $Patched = $Patched.Replace($SmolVlaBasePath.Replace('\', '/'), 'lerobot/smolvla_base')
            if ($Patched -ne $Raw) {
                [System.IO.File]::WriteAllText($JsonPath, $Patched, (New-Object System.Text.UTF8Encoding($false)))
            }
        }
    }
    Write-Banner "[EXPORTED] $Destination"
}

# LeRobot --steps counts micro-batches; each job sees about TargetPasses x all frames.
# Keep the batches and SmolVLA accumulation settings from train_scaling_benchmark.ps1.
$Jobs = @(
    @{ Model = "act"; Batch = 16; Accum = 1 },
    @{ Model = "smolvla_full_finetune"; Batch = 8; Accum = 4 },
    @{ Model = "diffusion"; Batch = 16; Accum = 1 }
)
$RenameMapArg = "--rename_map={'observation.images.front':'observation.images.camera1','observation.images.wrist':'observation.images.camera2'}"
$Failed = @()
Write-Banner "Dataset=$DatasetDir; episodes=$TotalEpisodes; frames=$TotalFrames; all episodes included; target_passes=$TargetPasses"
Write-Banner "Python env=$EnvRoot; output=$OutputRoot"

for ($Index = 0; $Index -lt $Jobs.Count; $Index++) {
    $Job = $Jobs[$Index]
    $Model = $Job.Model
    $Batch = [int]$Job.Batch
    $Accum = [int]$Job.Accum
    $Steps = [int]([math]::Ceiling(([double]$TotalFrames * $TargetPasses / $Batch / $Accum)) * $Accum)
    $SaveFreq = [int]([math]::Floor($Steps / 2 / $Accum) * $Accum)
    $StepName = "{0:D6}" -f $Steps
    $RunName = "${Model}_five_objects_all"
    $OutDir = Join-Path $RunsRoot $RunName
    $LogPath = Join-Path $LogsRoot "$RunName.log"
    $JobLabel = "[$($Index + 1)/$($Jobs.Count)]"

    $FinalPolicy = Get-FinalPolicyDir $OutDir $StepName
    if ($FinalPolicy) {
        Write-Banner "$JobLabel [SKIP] $RunName finished: $FinalPolicy"
        if ($ExportForUbuntu) { Export-Policy $FinalPolicy $RunName }
        continue
    }

    $ResumeConfig = Get-ResumeConfig $OutDir $Steps
    if ($ResumeConfig) {
        Write-Banner "$JobLabel [RESUME] $RunName from $ResumeConfig"
        $TrainArgs = @("--config_path=$ResumeConfig", "--resume=true")
    } else {
        if (Test-Path -LiteralPath $OutDir) {
            $Archive = "$OutDir.incomplete-$(Get-Date -Format 'yyyyMMdd-HHmmss-fff')"
            Move-Item -LiteralPath $OutDir -Destination $Archive -ErrorAction Stop
            Write-Banner "$JobLabel Archived incomplete output: $Archive"
        }
        $TrainArgs = @(
            "--dataset.repo_id=local/franka_five_objects",
            "--dataset.root=$DatasetDir",
            "--output_dir=$OutDir",
            "--job_name=$RunName",
            "--batch_size=$Batch",
            "--accelerator.gradient_accumulation.steps=$Accum",
            "--num_workers=$NumWorkers",
            "--steps=$Steps",
            "--log_freq=200",
            "--save_checkpoint=true",
            "--save_freq=$SaveFreq"
        )
        switch ($Model) {
            "act" { $TrainArgs += @("--policy.type=act", "--policy.use_amp=true", "--policy.push_to_hub=false") }
            "diffusion" { $TrainArgs += @("--policy.type=diffusion", "--policy.use_amp=true", "--policy.push_to_hub=false") }
            "smolvla_full_finetune" {
                $TrainArgs += @(
                    "--policy.path=$SmolVlaBasePath", "--policy.empty_cameras=1",
                    "--policy.use_amp=true", "--policy.use_peft=false",
                    "--policy.train_expert_only=false", "--policy.freeze_vision_encoder=false",
                    "--policy.push_to_hub=false", $RenameMapArg
                )
            }
        }
    }

    Write-Banner "$JobLabel [START] $RunName; batch=$Batch x accum=$Accum; micro_steps=$Steps; save_freq=$SaveFreq"
    $StartedAt = Get-Date
    $global:LASTEXITCODE = 0
    # PowerShell 5.1 wraps native stderr lines as ErrorRecord objects. Convert
    # them back to plain text before teeing, while preserving the process exit code.
    & $TrainExe @TrainArgs 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -FilePath $LogPath -Append
    $TrainExitCode = $LASTEXITCODE
    $ElapsedMinutes = [math]::Round(((Get-Date) - $StartedAt).TotalMinutes, 1)
    $FinalPolicy = Get-FinalPolicyDir $OutDir $StepName
    if ($TrainExitCode -ne 0 -or -not $FinalPolicy) {
        Write-Banner "$JobLabel [FAIL] $RunName; exit=$TrainExitCode; final_checkpoint=$([bool]$FinalPolicy); minutes=$ElapsedMinutes; log=$LogPath"
        $Failed += $RunName
        if ($StopOnError) { exit 1 }
        continue
    }
    Write-Banner "$JobLabel [DONE] $RunName; minutes=$ElapsedMinutes; checkpoint=$FinalPolicy"
    if ($ExportForUbuntu) { Export-Policy $FinalPolicy $RunName }
}

if ($Failed.Count -gt 0) {
    Write-Banner "Queue finished with $($Failed.Count) failed job(s): $($Failed -join ', ')"
    exit 1
}
Write-Banner "ALL 3 FIVE_OBJECTS JOBS COMPLETED SUCCESSFULLY"
