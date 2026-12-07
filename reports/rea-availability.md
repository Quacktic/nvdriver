# REA MCP availability check — 2026-12-06 (Windows box)

## 1. Tool names found

**REA: YES.** `searchTools` in codemode returns **274 `mcp__rea__*` tools** — exactly the
`tool_count: 274` declared by the skill. Present and relevant:
`procedure_pseudo_code`, `procedure_assembly`, `batch_decompile`, `decompile_jeb_item`,
`open_binary`, `binary_session`, `close_binary`, `list_procedures`, `address_name`,
`current_procedure`, `goto_address`, `list_bookmarks`, `update_analysis_settings`,
`inspect_analysis_settings`, `capture_process_scenario`, `inspect_kernel_module`, etc.

**Separate GhidraMCP server: YES.** `mcp__ghidra__*` tools are also registered
(`decompile_function`, `decompile_function_by_address`, `rename_function`, `list_functions`,
`get_function_xrefs`, `disassemble_function`, `get_program_info`, …). These need the
LaurieWired GhidraMCP server up.

## 2. How the skill/config expects REA to be invoked

From `C:\Users\Sky\.pi\agent\mcp.json`:

- **`rea` — stdio** (not a socket):
  - command: `C:\Users\Sky\AppData\Local\pi-node\current\node.exe`
  - args: `C:\Users\Sky\rea\node_modules\rea-agents\scripts\rea.mjs mcp` (REA 7.0.0, file exists)
  - env: `GHIDRA_INSTALL_DIR=D:\Ghidra\ghidra_12.2_PUBLIC`, `JAVA_HOME=D:\Ghidra\jdk25`
- **`ghidra` — uvx bridge to a running Ghidra GUI**:
  - `uvx --from git+https://github.com/LaurieWired/GhidraMCP ghidra-mcp --ghidra-server http://127.0.0.1:8089/`
  - Requires the Ghidra GUI with the MCP plugin listening on 127.0.0.1:8089; not verified running.

The skill (`C:\Users\Sky\.agents\skills\reverse-engineer-anything\SKILL.md`, v63) says tools
arrive via the registered MCP server and reach the model through codemode (`searchTools`);
Ghidra 12.2+ is required for native decompilation. `rea doctor --provider ghidra` (run here)
reports **all checks healthy**: Ghidra 12.2 at `D:\Ghidra\ghidra_12.2_PUBLIC`, headless
`analyzeHeadless.bat`, native decompiler OK, JDK 25 at `D:\Ghidra\jdk25`.

## 3. Is nv-kernel.o_binary (580.178.04) analysis reachable from this box?

**Tooling: yes. Target binary: not present locally.**

- The target path per `analysis/closed-driver-580/BRIEF.md` is
  `/home/geodd/nvidia-driver/analysis-580.178.04/extracted/kernel/nvidia/nv-kernel.o_binary`
  (SHA-256 `5269a23f…`) — i.e. on **geodd03**, not this Windows box.
- Searched `C:\Users\Sky` (incl. `rea-work`, `.cache\rea`, repo tree) and `D:\` for
  `nv-kernel.o_binary`, `*.o_binary`, and digest prefix `5269a23f`: **no local copy found**.
- Local Ghidra artifacts: `C:\Users\Sky\Test.gpr` + `Test.rep` exist but are near-empty
  (0-byte `.gpr`, one tiny idata db); REA's local evidence cache
  (`C:\Users\Sky\.cache\rea\evidence\`) holds only a `where.exe` PE x86_64 analysis.
  No cached project contains nv-kernel.o_binary on this box.
- No Ghidra server endpoint is configured beyond the local `127.0.0.1:8089` GhidraMCP entry;
  `~/.ssh/config` lists only `delltower` (192.168.254.84) — **no geodd03 host entry**, so
  remote fetch from this box needs credentials/host info the user has.
- Local REA + Ghidra 12.2 headless is fully healthy, so if `nv-kernel.o_binary` were copied
  here (or served from geodd03), `open_binary` with `provider_id: "ghidra"` would work —
  note REA's native provider here validated against a **PE** target; the kernel `.o` is
  relocatable ELF (use `inspect_kernel_module` for ELF-level facts).

**Verdict:** REA MCP is available and Ghidra 12.2 headless is healthy on this Windows box,
but a Ghidra analysis of nv-kernel.o_binary is **not currently reachable** — the binary lives
on geodd03 and no copy or project containing it exists locally. Copy the binary over
(or open a REA session on geodd03) before the 7-step REA loop can run here.