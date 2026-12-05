# ==============================================================================
# Franka Tape Pick-and-Place Scaling Benchmark (Windows + RTX 4090 24GB)
# Models  : act, diffusion, smolvla_expert_only, smolvla_lora, smolvla_full_finetune
# Scales  : 50, 100, 150 episodes (15 runs total)
# Usage   :
#   conda activate lerobot-gpu
#   Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
#   & "D:\ycq\VLA\train_scaling_benchmark.ps1"
# ==============================================================================

param(
    [string]$BaseDir = "D:/ycq/VLA",
    [string]$SmolVlaBasePath = "D:/models/smolvla_base",
    [string]$CondaEnvName = "lerobot-gpu",
    [int]$NumWorkers = 6,
    [switch]$StopOnError = $false,
    [switch]$LoraOnly,
    [switch]$DiffusionOnly,
    [switch]$AllModels,
    [switch]$WaitForBenchmark
)

# Keep "Continue" around native commands so Python logging/tqdm on stderr
# does not trigger PowerShell 5.1 NativeCommandError when piped to Tee-Object.
$ErrorActionPreference = "Continue"

$Tape1Dir         = "$BaseDir/tape"
$Tape2Candidates  = @("$BaseDir/tape_02", "$BaseDir/tape02")
$MergedDatasetDir = "$BaseDir/tape_merged"
$MergedRepoId     = "local/franka_tape_merged"
$OutputRoot       = "$BaseDir/scaling_exp"
$RunsRoot         = "$OutputRoot/runs"
$ExportRoot       = "$OutputRoot/export_for_ubuntu"
$LogDir           = "$OutputRoot/logs"

New-Item -ItemType Directory -Force -Path $RunsRoot   | Out-Null
New-Item -ItemType Directory -Force -Path $ExportRoot | Out-Null
New-Item -ItemType Directory -Force -Path $LogDir     | Out-Null

$SummaryLog = "$LogDir/benchmark_summary.log"

if ($LoraOnly -and ($DiffusionOnly -or $AllModels)) {
    throw "-LoraOnly cannot be combined with -DiffusionOnly or -AllModels."
}
if ($DiffusionOnly -and $AllModels) {
    throw "-DiffusionOnly and -AllModels cannot be used together."
}
$RunDiffusionOnly = (-not $LoraOnly) -and (-not $AllModels)

if ($WaitForBenchmark) {
    if (-not $LoraOnly) { throw "-WaitForBenchmark requires -LoraOnly." }
    if (-not (Test-Path -LiteralPath $SummaryLog -PathType Leaf)) {
        throw "Benchmark summary not found: $SummaryLog"
    }
    Write-Host "Waiting for the full benchmark to finish in $SummaryLog"
    # Follow the current 12-job batch even when its interactive PowerShell stays open.
    while ($true) {
        $LastJobFinished = $false
        $BenchmarkFinished = $false
        foreach ($Line in (Get-Content -LiteralPath $SummaryLog -Encoding UTF8 -ErrorAction Stop)) {
            if ($Line -match '\] Using Python env:') {
                $LastJobFinished = $false
                $BenchmarkFinished = $false
            } elseif ($Line -match '\[12/12\] \[(DONE|SKIP|FAIL)\] smolvla_full_finetune_ep150\b') {
                $LastJobFinished = $true
            } elseif ($LastJobFinished -and $Line -match '\] (ALL 12 BENCHMARK JOBS COMPLETED SUCCESSFULLY!|Benchmark finished with \d+ failed job\(s\):)') {
                $BenchmarkFinished = $true
            }
        }
        if ($BenchmarkFinished) { break }
        Start-Sleep -Seconds 30
    }
}

function Write-Banner([string]$Msg) {
    $Ts = Get-Date -Format "yyyy-MM-dd HH:mm:ss"
    $Line = "[$Ts] $Msg"
    Write-Host $Line -ForegroundColor Cyan
    Add-Content -Path $SummaryLog -Value $Line -Encoding UTF8
}

# ------------------------------------------------------------------------------
# Resolve Conda Environment Executables (works even if child powershell reset PATH)
# ------------------------------------------------------------------------------
function Resolve-EnvRoot([string]$EnvName) {
    # 1. Check if lerobot-train is already on PATH in the active shell
    $Cmd = Get-Command "lerobot-train" -ErrorAction SilentlyContinue
    if ($Cmd -and $Cmd.Source) {
        $ScriptsDir = Split-Path $Cmd.Source -Parent
        $CandidateRoot = Split-Path $ScriptsDir -Parent
        if (Test-Path "$CandidateRoot/python.exe") {
            return $CandidateRoot
        }
    }

    # 2. Check CONDA_PREFIX if it matches EnvName
    if ($env:CONDA_PREFIX -and (Test-Path "$env:CONDA_PREFIX/Scripts/lerobot-train.exe")) {
        if ((Split-Path $env:CONDA_PREFIX -Leaf) -ieq $EnvName) {
            return $env:CONDA_PREFIX
        }
    }

    # 3. Query conda env list via CONDA_EXE or conda on PATH
    $CondaBins = @()
    if ($env:CONDA_EXE -and (Test-Path $env:CONDA_EXE)) { $CondaBins += $env:CONDA_EXE }
    $CondaCmd = Get-Command "conda" -CommandType Application -ErrorAction SilentlyContinue
    if ($CondaCmd -and $CondaCmd.Source) { $CondaBins += $CondaCmd.Source }
    foreach ($CBin in $CondaBins) {
        $Lines = & $CBin env list 2>$null
        foreach ($L in $Lines) {
            if ($L -match "^\s*$([regex]::Escape($EnvName))\s+\*?\s*(.+)$") {
                $Found = $Matches[1].Trim()
                if (Test-Path "$Found/Scripts/lerobot-train.exe") {
                    return $Found
                }
            }
        }
    }

    # 4. Probe common Windows Miniconda / Anaconda locations
    $CommonRoots = @(
        "$env:USERPROFILE/miniconda3/envs/$EnvName",
        "$env:USERPROFILE/anaconda3/envs/$EnvName",
        "$env:LOCALAPPDATA/miniconda3/envs/$EnvName",
        "$env:LOCALAPPDATA/anaconda3/envs/$EnvName",
        "C:/ProgramData/miniconda3/envs/$EnvName",
        "C:/ProgramData/anaconda3/envs/$EnvName",
        "C:/miniconda3/envs/$EnvName",
        "C:/anaconda3/envs/$EnvName",
        "D:/miniconda3/envs/$EnvName",
        "D:/anaconda3/envs/$EnvName",
        "D:/conda/envs/$EnvName",
        "D:/ProgramData/miniconda3/envs/$EnvName"
    )
    foreach ($Cand in $CommonRoots) {
        if (Test-Path "$Cand/Scripts/lerobot-train.exe") {
            return $Cand
        }
    }
    return $null
}

$EnvRoot = Resolve-EnvRoot -EnvName $CondaEnvName
if (-not $EnvRoot) {
    Write-Host "[ERROR] Could not locate 'lerobot-train.exe' in conda env '$CondaEnvName'." -ForegroundColor Red
    Write-Host "Please run in your activated ($CondaEnvName) PowerShell window using:" -ForegroundColor Yellow
    Write-Host '  Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass' -ForegroundColor Yellow
    Write-Host '  & "D:\ycq\VLA\train_scaling_benchmark.ps1"' -ForegroundColor Yellow
    exit 1
}

# Prepend Conda Windows DLL & Scripts directories so child processes find CUDA/FFmpeg/PyAV DLLs
$CondaPathEntries = @(
    $EnvRoot,
    "$EnvRoot\Library\mingw-w64\bin",
    "$EnvRoot\Library\usr\bin",
    "$EnvRoot\Library\bin",
    "$EnvRoot\Scripts",
    "$EnvRoot\bin"
) -join ";"
$env:PATH = "$CondaPathEntries;$env:PATH"
$env:CONDA_PREFIX = $EnvRoot

$PythonExe      = Join-Path $EnvRoot "python.exe"
$LerobotTrain   = Join-Path $EnvRoot "Scripts\lerobot-train.exe"
$LerobotEdit    = Join-Path $EnvRoot "Scripts\lerobot-edit-dataset.exe"

if (-not (Test-Path $LerobotTrain)) {
    Write-Error "lerobot-train.exe not found at: $LerobotTrain"
    exit 1
}
if ($LoraOnly) {
    Write-Banner "LoRA batch using Python env: $EnvRoot"
} elseif ($RunDiffusionOnly) {
    Write-Banner "Diffusion batch using Python env: $EnvRoot"
} else {
    Write-Banner "Using Python env: $EnvRoot"
}
Write-Banner "Using lerobot-train: $LerobotTrain"

# ------------------------------------------------------------------------------
# Step 0: Merge tape (61 eps) + tape_02 (89 eps) -> tape_merged (150 eps)
# ------------------------------------------------------------------------------
$MergedInfoJson = "$MergedDatasetDir/meta/info.json"
if (-not (Test-Path $MergedInfoJson)) {
    if ($LoraOnly -or $RunDiffusionOnly) { throw "Merged benchmark dataset not found: $MergedInfoJson" }
    $Tape2Dir = $null
    foreach ($Cand in $Tape2Candidates) {
        if (Test-Path "$Cand/meta/info.json") {
            $Tape2Dir = $Cand
            break
        }
    }
    if (-not (Test-Path "$Tape1Dir/meta/info.json")) {
        Write-Error "Dataset 1 not found at: $Tape1Dir/meta/info.json"
        exit 1
    }
    if (-not $Tape2Dir) {
        Write-Error "Dataset 2 not found at '$BaseDir/tape_02' or '$BaseDir/tape02'."
        exit 1
    }
    if (Test-Path $MergedDatasetDir) {
        Write-Banner "Removing incomplete merged directory: $MergedDatasetDir"
        Remove-Item -Recurse -Force $MergedDatasetDir
    }

    Write-Banner "Merging '$Tape1Dir' + '$Tape2Dir' -> '$MergedDatasetDir' ..."
    $MergeArgs = @(
        "--operation.type=merge",
        "--operation.repo_ids=['local/franka_tape_1','local/franka_tape_2']",
        "--operation.roots=['$Tape1Dir','$Tape2Dir']",
        "--new_repo_id=$MergedRepoId",
        "--new_root=$MergedDatasetDir",
        "--push_to_hub=false"
    )
    $global:LASTEXITCODE = 0
    & $LerobotEdit @MergeArgs 2>&1 | Tee-Object -FilePath "$LogDir/00_merge_dataset.log"
    if (($LASTEXITCODE -ne 0) -or (-not (Test-Path $MergedInfoJson))) {
        Write-Error "Dataset merge failed (exit code $LASTEXITCODE)."
        exit 1
    }
} else {
    Write-Banner "Found existing merged dataset: $MergedDatasetDir"
}

$MetaInfo = Get-Content -Raw -Path $MergedInfoJson | ConvertFrom-Json
$TotalEps = [int]$MetaInfo.total_episodes
$TotalFrames = [int]$MetaInfo.total_frames
Write-Banner "Merged dataset ready: total_episodes=$TotalEps, total_frames=$TotalFrames"
if ($TotalEps -lt 150) {
    Write-Error "Expected at least 150 episodes in $MergedDatasetDir, but got $TotalEps."
    exit 1
}

# ------------------------------------------------------------------------------
# Helper: Patch Windows local base path -> HuggingFace repo_id for Ubuntu rollout
# ------------------------------------------------------------------------------
function Export-ForUbuntu([string]$SrcPretrainedDir, [string]$RunName) {
    $DstDir = "$ExportRoot/$RunName/pretrained_model"
    if (Test-Path $DstDir) {
        Remove-Item -Recurse -Force $DstDir
    }
    New-Item -ItemType Directory -Force -Path (Split-Path $DstDir -Parent) | Out-Null
    Copy-Item -Recurse -Force -Path $SrcPretrainedDir -Destination $DstDir

    foreach ($JsonName in @("config.json", "adapter_config.json", "train_config.json")) {
        $JsonPath = "$DstDir/$JsonName"
        if (Test-Path $JsonPath) {
            $Raw = Get-Content -Raw -Path $JsonPath -Encoding UTF8
            $Patched = $Raw.Replace("D:\\models\\smolvla_base", "lerobot/smolvla_base")
            $Patched = $Patched.Replace("D:/models/smolvla_base", "lerobot/smolvla_base")
            if ($Patched -ne $Raw) {
                [System.IO.File]::WriteAllText($JsonPath, $Patched, (New-Object System.Text.UTF8Encoding($false)))
            }
        }
    }
    Write-Banner "Exported Ubuntu-ready checkpoint -> $DstDir"
}

# ------------------------------------------------------------------------------
# Step 1: Define 15 Training Jobs (Ordered 50 -> 100 -> 150 episodes)
# Note: In LeRobot, --steps counts micro-batches (samples = batch_size * steps,
#       optimizer_updates = steps / grad_accum).
#       All 3 SmolVLA variants match Effective Batch = 32 and identical sample
#       & optimizer update counts at each data scale:
#         50 eps (~27.5k frames):  6,000 updates (192k samples, ~7.0 epochs)
#        100 eps (~56.5k frames): 10,000 updates (320k samples, ~5.7 epochs)
#        150 eps (~85.9k frames): 15,000 updates (480k samples, ~5.6 epochs)
# ------------------------------------------------------------------------------
$RenameMapArg = "--rename_map={'observation.images.front':'observation.images.camera1','observation.images.wrist':'observation.images.camera2'}"

$Experiments = @(
    # ========================== 50 Episodes ==========================
    @{ Model = "act";                   Eps = 50;  Batch = 16; Accum = 1; Steps = 20000; SaveFreq = 10000 },
    @{ Model = "diffusion";             Eps = 50;  Batch = 16; Accum = 1; Steps = 20000; SaveFreq = 10000 },
    @{ Model = "smolvla_expert_only";   Eps = 50;  Batch = 32; Accum = 1; Steps = 6000;  SaveFreq = 3000  },
    @{ Model = "smolvla_lora";          Eps = 50;  Batch = 16; Accum = 2; Steps = 12000; SaveFreq = 6000  },
    @{ Model = "smolvla_full_finetune"; Eps = 50;  Batch = 8;  Accum = 4; Steps = 24000; SaveFreq = 12000 },

    # ========================== 100 Episodes =========================
    @{ Model = "act";                   Eps = 100; Batch = 16; Accum = 1; Steps = 30000; SaveFreq = 15000 },
    @{ Model = "diffusion";             Eps = 100; Batch = 16; Accum = 1; Steps = 30000; SaveFreq = 15000 },
    @{ Model = "smolvla_expert_only";   Eps = 100; Batch = 32; Accum = 1; Steps = 10000; SaveFreq = 5000  },
    @{ Model = "smolvla_lora";          Eps = 100; Batch = 16; Accum = 2; Steps = 20000; SaveFreq = 10000 },
    @{ Model = "smolvla_full_finetune"; Eps = 100; Batch = 8;  Accum = 4; Steps = 40000; SaveFreq = 20000 },

    # ========================== 150 Episodes =========================
    @{ Model = "act";                   Eps = 150; Batch = 16; Accum = 1; Steps = 40000; SaveFreq = 20000 },
    @{ Model = "diffusion";             Eps = 150; Batch = 16; Accum = 1; Steps = 40000; SaveFreq = 20000 },
    @{ Model = "smolvla_expert_only";   Eps = 150; Batch = 32; Accum = 1; Steps = 15000; SaveFreq = 7500  },
    @{ Model = "smolvla_lora";          Eps = 150; Batch = 16; Accum = 2; Steps = 30000; SaveFreq = 15000 },
    @{ Model = "smolvla_full_finetune"; Eps = 150; Batch = 8;  Accum = 4; Steps = 60000; SaveFreq = 30000 }
)

if ($LoraOnly) {
    $Experiments = @($Experiments | Where-Object { $_.Model -eq 'smolvla_lora' })
} elseif ($RunDiffusionOnly) {
    $Experiments = @($Experiments | Where-Object { $_.Model -eq 'diffusion' })
}

function Test-PolicyCheckpoint([string]$Model, [string]$PolicyDir) {
    if (-not (Test-Path -LiteralPath "$PolicyDir/config.json" -PathType Leaf)) { return $false }
    if ($Model -ne 'smolvla_lora') { return $true }
    return ((Test-Path -LiteralPath "$PolicyDir/adapter_config.json" -PathType Leaf) -and
        (Test-Path -LiteralPath "$PolicyDir/adapter_model.safetensors" -PathType Leaf))
}

$TotalJobs = $Experiments.Count
$FailedJobs = @()

for ($Idx = 0; $Idx -lt $TotalJobs; $Idx++) {
    $Exp      = $Experiments[$Idx]
    $JobNum   = $Idx + 1
    $Model    = $Exp.Model
    $Eps      = $Exp.Eps
    $Batch    = $Exp.Batch
    $Accum    = $Exp.Accum
    $Steps    = $Exp.Steps
    $SaveFreq = $Exp.SaveFreq

    $RunName  = "${Model}_ep$( '{0:D3}' -f $Eps )"
    $OutDir   = "$RunsRoot/$RunName"
    $LogFile  = "$LogDir/$RunName.log"
    $FinalStepStr = "{0:D6}" -f $Steps

    # Check if final checkpoint already exists
    $FinalCkptA = "$OutDir/checkpoints/$FinalStepStr/pretrained_model"
    $FinalCkptB = "$OutDir/$FinalStepStr/pretrained_model"
    if (Test-PolicyCheckpoint $Model $FinalCkptA) {
        Write-Banner "[$JobNum/$TotalJobs] [SKIP] $RunName already finished ($FinalCkptA)"
        if (-not (Test-Path "$ExportRoot/$RunName/pretrained_model/config.json")) {
            Export-ForUbuntu -SrcPretrainedDir $FinalCkptA -RunName $RunName
        }
        continue
    }
    if (Test-PolicyCheckpoint $Model $FinalCkptB) {
        Write-Banner "[$JobNum/$TotalJobs] [SKIP] $RunName already finished ($FinalCkptB)"
        if (-not (Test-Path "$ExportRoot/$RunName/pretrained_model/config.json")) {
            Export-ForUbuntu -SrcPretrainedDir $FinalCkptB -RunName $RunName
        }
        continue
    }

    # Episode subset argument: [0,1,...,Eps-1]
    $EpListStr = "[" + ((0..($Eps - 1)) -join ",") + "]"

    # On Windows the numeric checkpoint may exist even when the `last` symlink does not.
    $ResumeCfg = "$OutDir/checkpoints/last/pretrained_model/train_config.json"
    if ($Model -eq 'smolvla_lora') {
        $ResumeCfg = $null
        $CheckpointRoot = "$OutDir/checkpoints"
        if (Test-Path -LiteralPath $CheckpointRoot -PathType Container) {
            $Checkpoints = Get-ChildItem -LiteralPath $CheckpointRoot -Directory -ErrorAction Stop |
                Where-Object { $_.Name -match '^\d{6}$' -and [int]$_.Name -lt $Steps } |
                Sort-Object Name -Descending
            foreach ($Checkpoint in $Checkpoints) {
                $PolicyDir = Join-Path $Checkpoint.FullName 'pretrained_model'
                $StateDir = Join-Path $Checkpoint.FullName 'training_state'
                $SavedConfig = "$PolicyDir/train_config.json"
                if ((Test-PolicyCheckpoint $Model $PolicyDir) -and
                    (Test-Path -LiteralPath $SavedConfig -PathType Leaf) -and
                    (Test-Path -LiteralPath "$StateDir/training_step.json" -PathType Leaf) -and
                    (Test-Path -LiteralPath "$StateDir/optimizer_state.safetensors" -PathType Leaf) -and
                    (Test-Path -LiteralPath "$StateDir/optimizer_param_groups.json" -PathType Leaf) -and
                    (Test-Path -LiteralPath "$StateDir/rng_state.safetensors" -PathType Leaf) -and
                    (Test-Path -LiteralPath "$StateDir/scheduler_state.json" -PathType Leaf)) {
                    $ResumeCfg = $SavedConfig
                    break
                }
            }
        }
    }
    if ($ResumeCfg -and (Test-Path -LiteralPath $ResumeCfg -PathType Leaf)) {
        Write-Banner "[$JobNum/$TotalJobs] [RESUME] $RunName from $ResumeCfg"
        $TrainArgs = @(
            "--config_path=$ResumeCfg",
            "--resume=true"
        )
    } else {
        if (Test-Path $OutDir) {
            if ($Model -eq 'smolvla_lora') {
                $ArchivedDir = "$OutDir.incomplete-$(Get-Date -Format 'yyyyMMdd-HHmmss-fff')"
                Move-Item -LiteralPath $OutDir -Destination $ArchivedDir -ErrorAction Stop
                Write-Banner "[$JobNum/$TotalJobs] Archived incomplete run at $ArchivedDir"
            } else {
                Write-Banner "[$JobNum/$TotalJobs] Removing incomplete directory without checkpoint: $OutDir"
                Remove-Item -Recurse -Force $OutDir
            }
        }

        $CommonArgs = @(
            "--dataset.repo_id=$MergedRepoId",
            "--dataset.root=$MergedDatasetDir",
            "--dataset.episodes=$EpListStr",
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
            "act" {
                $PolicyArgs = @(
                    "--policy.type=act",
                    "--policy.use_amp=true",
                    "--policy.push_to_hub=false"
                )
            }
            "diffusion" {
                $PolicyArgs = @(
                    "--policy.type=diffusion",
                    "--policy.use_amp=true",
                    "--policy.push_to_hub=false"
                )
            }
            "smolvla_expert_only" {
                $PolicyArgs = @(
                    "--policy.path=$SmolVlaBasePath",
                    "--policy.empty_cameras=1",
                    "--policy.use_amp=true",
                    "--policy.use_peft=false",
                    "--policy.train_expert_only=true",
                    "--policy.freeze_vision_encoder=true",
                    "--policy.push_to_hub=false",
                    $RenameMapArg
                )
            }
            "smolvla_lora" {
                # The older Windows factory treats use_peft=true as loading an existing adapter.
                # Top-level --peft.* wraps the base model after it has loaded.
                $PolicyArgs = @(
                    "--policy.path=$SmolVlaBasePath",
                    "--policy.empty_cameras=1",
                    "--policy.use_amp=true",
                    "--policy.use_peft=false",
                    "--policy.train_expert_only=true",
                    "--policy.freeze_vision_encoder=true",
                    "--policy.push_to_hub=false",
                    "--peft.method_type=LORA",
                    "--peft.r=16",
                    "--peft.lora_alpha=32",
                    $RenameMapArg
                )
            }
            "smolvla_full_finetune" {
                $PolicyArgs = @(
                    "--policy.path=$SmolVlaBasePath",
                    "--policy.empty_cameras=1",
                    "--policy.use_amp=true",
                    "--policy.use_peft=false",
                    "--policy.train_expert_only=false",
                    "--policy.freeze_vision_encoder=false",
                    "--policy.push_to_hub=false",
                    $RenameMapArg
                )
            }
            default {
                throw "Unknown model type: $Model"
            }
        }
        $TrainArgs = $CommonArgs + $PolicyArgs
    }

    $EffBatch = $Batch * $Accum
    Write-Banner "[$JobNum/$TotalJobs] [START] $RunName | eps=$Eps | batch=$Batch x accum=$Accum (eff=$EffBatch) | micro_steps=$Steps"
    $StartTime = Get-Date

    $global:LASTEXITCODE = 0
    if ($Model -eq 'smolvla_lora') {
        & $LerobotTrain @TrainArgs 2>&1 | Tee-Object -FilePath $LogFile -Append
    } else {
        & $LerobotTrain @TrainArgs 2>&1 | Tee-Object -FilePath $LogFile
    }
    $ExitCode = $LASTEXITCODE

    $ElapsedMin = [math]::Round(((Get-Date) - $StartTime).TotalMinutes, 1)
    $FoundCkptDir = $null
    if (Test-PolicyCheckpoint $Model $FinalCkptA) {
        $FoundCkptDir = $FinalCkptA
    } elseif (Test-PolicyCheckpoint $Model $FinalCkptB) {
        $FoundCkptDir = $FinalCkptB
    }

    if (($ExitCode -ne 0) -or (-not $FoundCkptDir)) {
        Write-Banner "[$JobNum/$TotalJobs] [FAIL] $RunName failed (exit=$ExitCode, ckpt_found=$([bool]$FoundCkptDir)) after ${ElapsedMin} min (see $LogFile)"
        $FailedJobs += $RunName
        if ($StopOnError) {
            exit 1
        }
        continue
    }

    Write-Banner "[$JobNum/$TotalJobs] [DONE] $RunName finished in ${ElapsedMin} min"
    Export-ForUbuntu -SrcPretrainedDir $FoundCkptDir -RunName $RunName
}

Write-Banner "======================================================================"
if ($FailedJobs.Count -eq 0) {
    if ($LoraOnly) {
        Write-Banner "LoRA batch completed successfully ($TotalJobs jobs)."
    } elseif ($RunDiffusionOnly) {
        Write-Banner "Diffusion batch completed successfully ($TotalJobs jobs)."
    } else {
        Write-Banner "ALL $TotalJobs BENCHMARK JOBS COMPLETED SUCCESSFULLY!"
    }
    Write-Banner "Ubuntu-ready checkpoints are packed in: $ExportRoot"
} else {
    $BatchName = if ($LoraOnly) { 'LoRA batch' } elseif ($RunDiffusionOnly) { 'Diffusion batch' } else { 'Benchmark' }
    Write-Banner "$BatchName finished with $($FailedJobs.Count) failed job(s): $($FailedJobs -join ', ')"
    exit 1
}
