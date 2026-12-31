# OrcaMCP bridge (okets/OrcaMCP)

`orcamcp-bridge.py` translates MCP stdio to HTTP requests to OrcaSlicer's
embedded server. It serves the cached `orcamcp_tools.json` manifest (plus its
own `start_orca` tool) while the app is not running, so clients stay healthy.

Client config (`.mcp.json`):

```json
{ "mcpServers": { "orca-slicer": { "command": "python3", "args": ["./tools/mcp/external/orcamcp/orcamcp-bridge.py"] } } }
```

The native `McpStdioBridge` (`orca-slicer --mcp-stdio`) covers the same
stdio shape against `<datadir>/mcp/server.json`; use this bridge when a client
needs the cached tool list before the app starts. C++ of okets is not needed
here: its `src/slic3r/GUI/Mcp` is the same 102 files as the repo's, local
versions larger.
