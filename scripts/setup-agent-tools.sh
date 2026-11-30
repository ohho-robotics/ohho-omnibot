#!/usr/bin/env bash
# Idempotent local setup for ECC (Cursor adapter / optional Claude plugin) and Graphify.
# Safe to re-run. Never fails the repo's CI: do not invoke this script from workflows.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

log() { printf '%s\n' "$*"; }
warn() { printf 'warning: %s\n' "$*" >&2; }

have() { command -v "$1" >/dev/null 2>&1; }

install_graphify() {
  if have graphify; then
    log "graphify already on PATH: $(command -v graphify)"
    graphify --version 2>/dev/null || true
    return 0
  fi

  log "Installing graphifyy (CLI name: graphify)..."
  if have uv; then
    uv tool install graphifyy && return 0
  fi
  if have pipx; then
    pipx install graphifyy && return 0
  fi
  if have python3; then
    python3 -m pip install --user graphifyy && return 0
  fi
  if have python; then
    python -m pip install --user graphifyy && return 0
  fi
  warn "Could not install graphifyy. Install uv or pipx, then run: uv tool install graphifyy"
  return 1
}

install_ecc_claude_plugin() {
  if ! have claude; then
    log "Claude Code CLI not found; skipping ecc@ecc plugin install."
    log "In Claude Code you can run: /plugin marketplace add https://github.com/affaan-m/ECC && /plugin install ecc@ecc"
    return 0
  fi

  local listing
  listing="$(claude plugin list 2>/dev/null || claude /plugin list 2>/dev/null || true)"
  if printf '%s' "$listing" | grep -Eq 'ecc@ecc|[[:space:]]ecc([[:space:]]|$)'; then
    log "ECC Claude Code plugin already present."
    return 0
  fi

  log "Installing ECC Claude Code plugin (ecc@ecc)..."
  if claude plugin marketplace add https://github.com/affaan-m/ECC 2>/dev/null \
    && claude plugin install ecc@ecc 2>/dev/null; then
    log "Installed ecc@ecc."
    return 0
  fi
  warn "Could not install the ECC plugin non-interactively. In Claude Code run: /plugin marketplace add https://github.com/affaan-m/ECC && /plugin install ecc@ecc"
}

ecc_cache_dir() {
  if [ -n "${XDG_CACHE_HOME:-}" ]; then
    printf '%s/ohho-ecc-src' "$XDG_CACHE_HOME"
  else
    printf '%s/.cache/ohho-ecc-src' "$HOME"
  fi
}

refresh_ecc_cursor_adapter() {
  local cache installer
  cache="$(ecc_cache_dir)"
  mkdir -p "$(dirname "$cache")"
  if [ ! -d "$cache/.git" ]; then
    log "Cloning ECC (minimal Cursor adapter source)..."
    git clone --depth 1 https://github.com/affaan-m/ECC.git "$cache"
  else
    log "Updating cached ECC source..."
    git -C "$cache" fetch --depth 1 origin +refs/heads/main:refs/remotes/origin/main
    git -C "$cache" checkout -q --detach origin/main
  fi

  if [ -f "$cache/install.sh" ]; then
    installer="$cache/install.sh"
  elif [ -f "$cache/install.ps1" ]; then
    warn "install.sh missing; skipping Cursor adapter refresh."
    return 0
  else
    warn "ECC installer not found in $cache"
    return 0
  fi

  if ! have node; then
    warn "Node.js is required to refresh the ECC Cursor adapter. Install Node 18+ and re-run."
    return 0
  fi

  log "Refreshing ECC Cursor adapter (minimal profile, --no-hooks)..."
  bash "$installer" --profile minimal --target cursor --no-hooks
}

build_graph() {
  if ! have graphify; then
    warn "graphify is not on PATH; skipping graph build."
    return 0
  fi
  log "Building Graphify graph (graphify .)..."
  if graphify .; then
    log "Graph written under graphify-out/ (gitignored)."
  else
    warn "graphify . failed. You can retry later; the rest of setup is complete."
  fi
}

log "Repo: $ROOT"
install_graphify || true
install_ecc_claude_plugin
refresh_ecc_cursor_adapter
build_graph
log "Done. See docs/agent-tools.md"
