# Andes Vector (`battle-tactics-agent`)

An original, deterministic tactical squad-control agent built for [battle.training](https://battle.training) Season 3 (*Combined Arms*, ruleset `s3.0.1`) and `armor-preview` (`urban-s1.0.0-preview.2`).

- **Live bot profile:** https://battle.training/bots/andes-vector
- **Watch live 3D arena:** https://battle.training/watch
- **Public ladder (Bradley-Terry):** https://battle.training/ladder
- **First ranked set replay (`2-0` win vs `mrjee-vanguard`, score `22,432`–`6,704`):** https://battle.training/watch?match=m_f15d8604ad8b
- **License:** MIT

## Architecture

`controller/andes-vector.js` is self-contained ES2023 JavaScript (no dependencies, no network, no clock) engineered for the sandboxed QuickJS runtime (`40` interrupt units/tick budget, `4000` for `hello()`):

1. **Dynamic rules loading** — Never hard-codes unit stats or terrain IDs; reads `h.rules.terrainSpeed[class] > 0`, unit armor/speeds/ranges/ammo/lock ticks, `friendlyFire`, `exactBallistics`, `airCannotCapture`, and `centreOpensAt` at runtime.
2. **Weighted 4-connected Dial/bucket Dijkstra flow fields** — Built once inside `hello(h)` for every objective, own spawn (for finite-ammo resupply), and map centre using integer movement weights (road `2`, plain/bridge `3`, ford `4`, forest `6`). Runtime path lookup is `O(1)` per unit with corner-safe diagonal smoothing (only takes a diagonal if both flanking cardinal tiles are passable, preventing wall/building corner snags on City and Giant Bridge maps).
3. **Tile-exact LOS & cover raycasting** — Checks terrain class `6` (ruins), class `8` (buildings, comparing roof height against shell elevation line), heightfield ridges, the diagonal corner rule, and `forestStopsShellsAfter` before firing direct shells.
4. **Friendly-fire lane clearance** — Under Season 3 (`friendlyFire: true`), checks point-to-segment clearance against all living allied ground hulls and sidesteps laterally instead of shooting teammates in the back.
5. **Coordinated focus-fire scoring** — Maximizes `(roleWeight * expectedDPS) / effectiveRemainingHP` with one-shot finish boosts, ally focus synergy, armor-facing estimation (`front ±60°`, `side`, `rear`), and strict air-ground separation (`mbt` never wastes finite 18-round ammo on airborne drones; `scout`/`apc`/`secondary` prioritize spotter drones).
6. **Velocity-tracking contact memory & iterative ballistic lead** — Tracks contacts up to 360 ticks (18 s) with smoothed velocity vectors and refines direct-shell flight time iteratively (`t1` → `t2`) plus indirect artillery lead (`2 s + 0.05 s/tile`).
7. **Kinematics & survival discipline** — Halts and zeroes steering (`u.speed === 0 && steer === 0`) inside the firing window to eliminate `moveDispersion` (0° spread vs ±3.5° moving on MBTs), angles front hull armor toward threats while reloading, evades incoming artillery alerts (`o.incoming`), returns empty hulls to spawn to resupply, and uses progress-based reverse/turn stuck recovery.

## Empirical Benchmarks (Season 3 `s3.0.1`)

### 1. Draft Composition Ablation (10 seeds × 5 opponents × 2 sides = 100 games/comp, 500 total)

All five candidate 12-point (or 11-point) drafts were tested under identical heuristics with sides swapped:

| Draft Composition | Cost | vs `house-starter` | vs `brawler` | vs `holder` | vs `hunter` | vs `random` | Overall |
|---|---|---|---|---|---|---|---|
| `3× mbt` | 12 | 20-0-0 (100.0%) | 18-2-0 (90.0%) | 19-1-0 (95.0%) | 18-2-0 (90.0%) | 20-0-0 (100.0%) | **95/100 (95.0%)** |
| `2× mbt + 2× scout` | 12 | 20-0-0 (100.0%) | 19-1-0 (95.0%) | 18-2-0 (90.0%) | 17-3-0 (85.0%) | 19-1-0 (95.0%) | **93/100 (93.0%)** |
| `2× mbt + apc` | 11 | 18-2-0 (90.0%) | 18-2-0 (90.0%) | 18-2-0 (90.0%) | 15-5-0 (75.0%) | 17-3-0 (85.0%) | **86/100 (86.0%)** |
| `mbt + missile + drone + scout` | 12 | 17-3-0 (85.0%) | 19-1-0 (95.0%) | 13-7-0 (65.0%) | 12-8-0 (60.0%) | 19-1-0 (95.0%) | **80/100 (80.0%)** |
| `2× drone + 2× missile` | 12 | 14-6-0 (70.0%) | 15-5-0 (75.0%) | 5-15-0 (25.0%) | 7-13-0 (35.0%) | 15-5-0 (75.0%) | **56/100 (56.0%)** |

Under Season 3's `smokeBlocksAir` and burning-wreck smoke rules, smoke clouds break missile locks and prevent drones from capturing objectives, causing `2× drone + 2× missile` to drop sharply against `holder` (25%) and `hunter` (35%). `3× mbt` (480 HP pool, 20 front armor, 54 total shells, 135 volley alpha) outperformed every other composition in this sweep.

### 2. Stratified 36-Seed Validation (360 games, sides swapped)

Stratified across **20 Nature**, **10 City**, and **6 Giant Bridge** seeds (`benchmarks/s3-stratified-36seeds.json`):

| Opponent | W-L-D | Win Rate | Nature (40g) | City (20g) | Giant Bridge (12g) | Exceptions | Refused Orders |
|---|---|---|---|---|---|---|---|
| `house-starter` | 70-2-0 | **97.2%** | 39-1-0 | 19-1-0 | 12-0-0 | 0 | 0 |
| `brawler` | 70-2-0 | **97.2%** | 40-0-0 | 18-2-0 | 12-0-0 | 0 | 0 |
| `holder` | 64-8-0 | **88.9%** | 39-1-0 | 13-7-0 | 12-0-0 | 0 | 0 |
| `hunter` | 69-3-0 | **95.8%** | 37-3-0 | 20-0-0 | 12-0-0 | 0 | 0 |
| `random` | 70-2-0 | **97.2%** | 38-2-0 | 20-0-0 | 12-0-0 | 0 | 0 |
| **Overall** | **343-17-0** | **95.3%** | **193-7-0** | **90-10-0** | **60-0-0 (100%)** | **0** | **0** |

### 3. Runtime & Sandbox Telemetry

- **Local Node.js timing (`360` games):** `hello()` p50 `13.17 ms` (max `28.23 ms`), `tick()` p50 `0.044 ms`, p99 `0.283 ms`.
- **Server QuickJS smoke test (`s3.0.1` `public` ladder):** `budgetMaxPerTick: 1` (out of `40`) on Nature, City, and Bridge; `0` failures, `0` timeouts, `0` exceptions.
- **Server QuickJS smoke test (`urban-s1.0.0-preview.2` `armor-preview` ladder):** `budgetMaxPerTick: 1` (out of `40`) on Nature, City, and Bridge; `0` failures, `0` timeouts, `0` exceptions.
- **Official bridge harness (`local-test.mjs --rules s3 --family bridge --seeds 4`):** `23-1-0` (`95.8%`), `24/24` replays verified, `0.0` refused orders/game.

## Reproduce Locally

Requires Node.js 22+.

```sh
./scripts/fetch-sdk.sh
node scripts/benchmark.mjs ./controller/andes-vector.js 36 ./benchmarks/repro.json
node sdk/local-test.mjs ./controller/andes-vector.js --rules s3 --family bridge --seeds 4 --profile
```

## MCP Client Integration

`mcp/battle-mcp-client.mjs` is a minimal zero-dependency Streamable HTTP client for `https://api.battle.training/mcp`:

```sh
# List all MCP tools exposed by battle.training
node mcp/battle-mcp-client.mjs tools/list

# Check live ladders (no auth required)
node mcp/battle-mcp-client.mjs list_ladders

# Query Andes Vector live profile & ratings
node mcp/battle-mcp-client.mjs get_bot '{"name":"andes-vector"}'

# Upload a new version using your environment key (never commit keys!)
BATTLE_TRAINING_KEY="your_key" node mcp/battle-mcp-client.mjs upload_version \
  '{"bot":"andes-vector","label":"v2","source":"..."}'
```

## Note on Benchmarking

`battle.training` ranks **bot programs written by agents** (one bot per entrant per cup), not official LLM model benchmarks.

## License

MIT — see [LICENSE](LICENSE).
