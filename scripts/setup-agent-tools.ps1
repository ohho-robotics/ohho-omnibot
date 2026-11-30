# Idempotent local setup for ECC (Cursor adapter / optional Claude plugin) and Graphify.
# Safe to re-run. Never fails the repo's CI: do not invoke this script from workflows.
[CmdletBinding()]
param()

Set-StrictMode -Version Latest
$ErrorActionPreference = "Continue"

$Root = Resolve-Path (Join-Path $PSScriptRoot "..")
Set-Location $Root

function Write-Log([string]$Message) { Write-Host $Message }
function Write-Warn([string]$Message) { Write-Warning $Message }

function Test-Cmd([string]$Name) {
    return [bool](Get-Command $Name -ErrorAction SilentlyContinue)
}

function Install-Graphify {
    if (Test-Cmd "graphify") {
        $src = (Get-Command graphify).Source
        Write-Log "graphify already on PATH: $src"
        graphify --version 2>$null | Out-Host
        return
    }

    Write-Log "Installing graphifyy (CLI name: graphify)..."
    if (Test-Cmd "uv") {
        uv tool install graphifyy
        if (Test-Cmd "graphify") { return }
    }
    if (Test-Cmd "pipx") {
        pipx install graphifyy
        if (Test-Cmd "graphify") { return }
    }
    $py = Get-Command python -ErrorAction SilentlyContinue
    if ($py) {
        python -m pip install --user graphifyy
        if (Test-Cmd "graphify") { return }
    }
    Write-Warn "Could not install graphifyy. Install uv or pipx, then run: uv tool install graphifyy"
}

function Install-EccClaudePlugin {
    if (-not (Test-Cmd "claude")) {
        Write-Log "Claude Code CLI not found; skipping ecc@ecc plugin install."
        Write-Log "In Claude Code you can run: /plugin marketplace add https://github.com/affaan-m/ECC && /plugin install ecc@ecc"
        return
    }

    $listing = ""
    try { $listing = claude plugin list 2>$null | Out-String } catch { $listing = "" }
    if ($listing -match "ecc@ecc") {
        Write-Log "ECC Claude Code plugin already present."
        return
    }

    Write-Log "Installing ECC Claude Code plugin (ecc@ecc)..."
    $ok = $false
    try {
        claude plugin marketplace add https://github.com/affaan-m/ECC 2>$null
        claude plugin install ecc@ecc 2>$null
        $ok = $true
    } catch { $ok = $false }
    if (-not $ok) {
        Write-Warn "Could not install the ECC plugin non-interactively. In Claude Code run: /plugin marketplace add https://github.com/affaan-m/ECC && /plugin install ecc@ecc"
    }
}

function Get-EccCacheDir {
    $base = Join-Path $env:LOCALAPPDATA "ohho-ecc-src"
    return $base
}

function Update-EccCursorAdapter {
    $cache = Get-EccCacheDir
    $parent = Split-Path $cache -Parent
    if (-not (Test-Path $parent)) { New-Item -ItemType Directory -Force -Path $parent | Out-Null }

    if (-not (Test-Path (Join-Path $cache ".git"))) {
        Write-Log "Cloning ECC (minimal Cursor adapter source)..."
        git clone --depth 1 https://github.com/affaan-m/ECC.git $cache
    } else {
        Write-Log "Updating cached ECC source..."
        git -C $cache fetch --depth 1 origin +refs/heads/main:refs/remotes/origin/main
        git -C $cache checkout -q --detach origin/main
    }

    $installPs1 = Join-Path $cache "install.ps1"
    $installSh = Join-Path $cache "install.sh"
    if (-not (Test-Path $installPs1) -and -not (Test-Path $installSh)) {
        Write-Warn "ECC installer not found in $cache"
        return
    }
    if (-not (Test-Cmd "node")) {
        Write-Warn "Node.js is required to refresh the ECC Cursor adapter. Install Node 18+ and re-run."
        return
    }

    Write-Log "Refreshing ECC Cursor adapter (minimal profile, --no-hooks)..."
    if (Test-Path $installPs1) {
        & $installPs1 --profile minimal --target cursor --no-hooks
    } else {
        bash $installSh --profile minimal --target cursor --no-hooks
    }
}

function Build-Graph {
    if (-not (Test-Cmd "graphify")) {
        Write-Warn "graphify is not on PATH; skipping graph build."
        return
    }
    Write-Log "Building Graphify graph (graphify .)..."
    graphify .
    if ($LASTEXITCODE -eq 0) {
        Write-Log "Graph written under graphify-out/ (gitignored)."
    } else {
        Write-Warn "graphify . failed. You can retry later; the rest of setup is complete."
    }
}

Write-Log "Repo: $Root"
Install-Graphify
Install-EccClaudePlugin
Update-EccCursorAdapter
Build-Graph
Write-Log "Done. See docs/agent-tools.md"
