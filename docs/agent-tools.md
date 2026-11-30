# Agent tooling

This repository ships a project-local [ECC](https://github.com/affaan-m/ECC) Cursor adapter and advisory [Graphify](https://github.com/Graphify-Labs/graphify) config so coding agents can use the same setup after a fresh clone.

## One-line setup

```bash
./scripts/setup-agent-tools.sh
```

Windows:

```powershell
.\scripts\setup-agent-tools.ps1
```

The script is idempotent. It installs the Graphify CLI (`graphifyy` on PyPI, `graphify` on PATH) if missing, installs the ECC Claude Code plugin when Claude Code is available, refreshes the ECC Cursor adapter, and builds a local knowledge graph with `graphify .` when the CLI is present.

## What is committed

- ECC Cursor adapter: `.cursor/agents/ecc-*.md`, `.cursor/rules/`, and `.cursor/ecc-install-state.json`
- Graphify guidance: `.graphifyignore`, `.cursor/rules/graphify.mdc`, and a short section in `AGENTS.md` (and `CLAUDE.md` when that file already exists)
- `graphify-out/` is gitignored. Do not commit generated graphs, ECC memory, or agent-data files.

The official ECC installer may also materialize local-only Cursor skills, commands, and MCP stubs. Those are gitignored to keep the repo footprint small. Re-run the setup script after a clone to restore them on your machine.

## Graphify is optional

If `graphify` is on your PATH and `graphify-out/graph.json` exists, you can use `graphify query`, `graphify path`, and `graphify explain` for codebase questions. If Graphify is not installed, use the normal repo tools. Tasks must not fail because Graphify is missing.

The PyPI package name is `graphifyy`. Install it with `uv tool install graphifyy`, or fall back to `pipx install graphifyy` or `pip install --user graphifyy`.

## ECC Claude Code plugin (optional)

If you use Claude Code, the plugin slug is `ecc@ecc`:

```text
/plugin marketplace add https://github.com/affaan-m/ECC
/plugin install ecc@ecc
```

Use one install method per harness. Do not stack a full manual Claude install on top of the plugin.

## CI

These tools are for local and editor use. CI must not run Graphify or ECC hooks, and the committed files must not require them to be installed on runners.
