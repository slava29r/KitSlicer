# MCP integration

The native MCP server in `src/slic3r/GUI/Mcp` (HTTP on loopback, default port 13619,
discovery in `<datadir>/mcp/server.json`, `tools/call` with Bearer token) is the base
every external project below talks to. `tools/mcp/orca_mcp.py` is the stdlib-only
harness for launching and driving it; `tools/mcp/README.md` covers it.
`orca-slicer --mcp-stdio` forwards stdio JSON-RPC to that endpoint.

## Vendored projects

| Where | Upstream | What it adds |
|---|---|---|
| `tools/mcp/external/orcaslicer-mcp/` | MaxEllis/orcaslicer-mcp 0.1.33 | Python MCP server (96 `@mcp.tool` tools), entry `orcaslicer_mcp.server:main`. Two backends: `builtin` — the native 2.6 endpoint via `<datadir>/mcp/server.json` discovery (`builtin.py`, `builtin_client.py`); and the Remote API plugin (`client.py`, `plugin/orcaslicer_mcp_plugin.py`, `plugin/orcacloud/`). High-level layer over the raw tools: per-feature breakdowns, slice comparison (`compare.py`), physics checks, plate description, knowledge index, guard/undo of changes. Also `skills/orcaslicer-mcp` (SKILL.md + `references/traps.md`). |
| `tools/mcp/external/orcamcp/` | okets/OrcaMCP | `orcamcp-bridge.py` stdio→HTTP bridge serving the cached `orcamcp_tools.json` manifest when the app is not running, plus `start_orca`; `.mcp.json` client config. Fallback for clients that only speak stdio; the native `McpStdioBridge` covers the same shape. |
| `skills/orcaslicer-mcp-skills/` | OrcaSlicer/orcaslicer-mcp-skills | Agent skills for Claude Code / Codex / opencode: `SKILL.md` plus `references/` (actions, CAD, gizmos, calibration, plugins, replays). Plugin manifests vendored at repo root: `.claude-plugin/`, `.codex-plugin/`; package README/LICENSE/PRIVACY under `skills/`. |
| `tools/mcp/external/orcaslicer-mcp/skills/orcaslicer-mcp/` | MaxEllis/orcaslicer-mcp `skills/` | The MaxEllis server's own skill (settings, physics gate, slice checking). |

## What was *not* ported

`okets/OrcaMCP` C++ (`src/slic3r/GUI/Mcp`) is the same 102 files as this repo's;
the local copies are larger in every differing file (`AutomationRuntime`,
`McpTools`, `UiInspector`, `Tools/*`), and `docs/HLSD/mcp-server.md` /
`docs/HLSD/mcp-tools.md` are larger locally (47701/166642 bytes vs 46042/158175).
So no C++ was copied: okets contributes only the bridge files above.
`MaxEllis/OrcaSlicer` is a plain upstream clone (no MCP files in the tree);
its MCP lives entirely in the Python server / plugin above.

## Using it

```bash
pip install "mcp>=2.2,<3" "anyio>=4.9" "httpx>=0.27,<1" "websockets>=12"
# Built-in backend: OrcaSlicer with Preferences > General > AI features > MCP server on
# (env ORCA_BACKEND=builtin, discovery via <datadir>/mcp/server.json)
python -m orcaslicer_mcp.server          # stdio server, or `orcaslicer-mcp` after pip install -e tools/mcp/external/orcaslicer-mcp
# Plugin backend (stock OrcaSlicer 2.5): side-load plugin/orcaslicer_mcp_plugin.py
# stdio fallback: python tools/mcp/external/orcamcp/orcamcp-bridge.py
# Harness: python tools/mcp/orca_mcp.py launch / call <tool> '<json>' / stop
```

## Skills

`skills/orcaslicer-mcp-skills/references/actions.md` is generated from
`tests/data/command_catalog.json` by `tools/mcp/gen_skill_reference.py` and was
regenerated here (it was stale upstream: `tool_search`→`tool_describe`,
`action_search`→`action_list`, `view_toggle_activity_panel`, `publish_3mf`, …).
Verify with `python tools/mcp/gen_skill_reference.py . --check`.
