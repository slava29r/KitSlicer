<p align="center">
  <img alt="Kit Slicer logo" src="resources/images/KitSlicer_about.png" width="560">
</p>

<p align="center">
  <b>Kit Slicer</b> — based on <a href="https://github.com/OrcaSlicer/OrcaSlicer">Orca Slicer</a> — an open-source FFF slicer for Bambu, Prusa, Creality, Voron, and many others.<br>
  Upstream: <a href="https://www.orcaslicer.com/">orcaslicer.com</a> · <a href="https://github.com/OrcaSlicer/OrcaSlicer/releases">Orca Slicer releases</a>
</p>

---

# Kit Slicer

**Kit Slicer** gathers the most interesting ideas from the community into one simple, understandable, light and easy-to-start slicer. It keeps everything from **Orca Slicer** — the original, current upstream `main` — and is periodically rebased on it, so fixes and profiles keep flowing in.

- **Multimaterial / independent prime towers** — each filament prints on its own material in the column (e.g. PLA core / PETG skin), so unlike plastics are not stacked in alternating layers. Independent Type 2 towers per filament group, positioned independently, with toolchange before travel to the next tower.
- **Monolithic base** (formerly *Purge into brim*) — builds the first tower layer as one monolithic base: purge bands split the brim per filament, printed outside-in, on a solid tower base.
- **Wave Overhangs** — ported from [dennisklappe/OrcaSlicer-WaveOverhangs](https://github.com/dennisklappe/OrcaSlicer-WaveOverhangs).
- **Fine layers** — thinner outer-wall passes inside a layer (from [I-changed-a-thing/OrcaSlicer](https://github.com/I-changed-a-thing/OrcaSlicer), branch `fine-layers-preview`).
- **Fuzzyficator** — native port of [TengerTechnologies/Fuzzyficator](https://github.com/TengerTechnologies/Fuzzyficator): Z-displacement of top surfaces, overhang bridges and shells.
- **MCP** — native HTTP endpoint (port 13619, discovery `<datadir>/mcp/server.json`), `orca-slicer --mcp-stdio`, MaxEllis Python server and okets bridge, agent skills in `skills/`.

[![Download portable](https://img.shields.io/github/v/release/slava29r/KitSlicer?include_prereleases&label=Download%20Kit%20Slicer&style=for-the-badge)](https://github.com/slava29r/KitSlicer/releases/tag/v2.6.0-dev-kit-slicer)
[![Branch](https://img.shields.io/badge/branch-main-blue?style=for-the-badge)](https://github.com/slava29r/KitSlicer/tree/main)

> **Not an official Orca Slicer release.** Experimental tower and grouping options; test on your printer before production prints. PR #15667 (tower work) was closed upstream as the scope grew too large for one PR — the work now continues here, split into many small PRs.

## Credits — thank you

Kit Slicer borrows from many people and projects. In no order:

- **Orca Slicer** team and community ([OrcaSlicer/OrcaSlicer](https://github.com/OrcaSlicer/OrcaSlicer)) — the base: calibration tools, wall/seam control, Klipper/PrusaLink, belt & IDEX, and the MCP server.
- **Prusa Research / PrusaSlicer**, **Bambu Studio**, **SuperSlicer**, **CuraSlicer**, **Slic3r** (Alessandro Ranellucci and the RepRap community) — the tradition this work stands on.
- **Dennis Klappe** ([dennisklappe/OrcaSlicer-WaveOverhangs](https://github.com/dennisklappe/OrcaSlicer-WaveOverhangs)) — Wave Overhangs algorithm and documentation.
- **Edna (Ednaordinary)** — upstream Wave Overhangs port to Orca Slicer.
- **I-changed-a-thing** ([I-changed-a-thing/OrcaSlicer](https://github.com/I-changed-a-thing/OrcaSlicer)) — fine layers.
- **TengerTechnologies** ([TengerTechnologies/Fuzzyficator](https://github.com/TengerTechnologies/Fuzzyficator)) — Fuzzyficator (Python postprocessing, ported natively into `GCode`).
- **MaxEllis** ([MaxEllis/orcaslicer-mcp](https://github.com/MaxEllis/orcaslicer-mcp), PyPI `orcaslicer-mcp`) — MCP server, plugin, knowledge/physics checks.
- **okets** ([okets/OrcaMCP](https://github.com/okets/OrcaMCP)) — MCP bridge and tool manifest.
- **ianalexis** — material tables ([upstream PR #14495](https://github.com/OrcaSlicer/OrcaSlicer/pull/14495)).

## Download

Windows portable builds: **[Releases → v2.6.0-dev-kit-slicer](https://github.com/slava29r/KitSlicer/releases/tag/v2.6.0-dev-kit-slicer)**.

Run **`KitSlicer_portable.bat`** so profiles stay in the `data` folder next to the executable (see release notes). Version string in the app: **2.6.0-dev** (G-code marker: `2.6.0-MMWAVE`).

## Why Kit?

<p align="center">
  <img alt="Kit — a cat-whale, assembled from different parts" src="resources/images/Kit_catokit.png" width="700">
</p>

**Russian:**

Почему *Kit*? Это игра слов на языке автора:

- *kit* — это кот.
- *kit* — это кит.
- *kit* — это KIT: набор, собранный из разных частей.

На логотипе — милый котик-мутант, такой же сборный из разных частей, как и эта сборка: голова и лапы кота, хвост — плавник кита, бирюзовые вставки — цвет `Kit` `#00ACB2`.

**English:**

Why *Kit*? It is a wordplay in the author's language:

- *kit* is a cat.
- *kit* is a whale.
- *kit* is a KIT — a set assembled from different parts.

The logo shows a cute cat-whale mutant, just like this build: a cat's head and paws, a whale's fluke for a tail, and the teal `#00ACB2` accents of `Kit`.

License: **AGPL-3.0** (same as upstream). Optional Bambu networking plugin uses non-free Bambu libraries.
