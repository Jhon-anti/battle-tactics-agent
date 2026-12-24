import { readFileSync, writeFileSync } from "node:fs";
import vm from "node:vm";
import { performance } from "node:perf_hooks";
import {
  runMatch,
  makeHouseBot,
  RULES_S3_CURRENT,
  urbanFamilyFor,
} from "../sdk/arena-sim.mjs";

function loadController(path, draftOverride = null) {
  const src = readFileSync(path, "utf8");
  const ctx = vm.createContext({
    Math, Map, Set, Array, Object, Number, Boolean, String, Int32Array, Uint8Array, Float64Array,
    console,
    __DRAFT_OVERRIDE: draftOverride,
  });
  vm.runInContext(src, ctx, { filename: String(path) });
  return ctx.controller;
}

const botPath = process.argv[2] || new URL("../controller/andes-vector.js", import.meta.url);
const targetSeeds = Number(process.argv[3] || 36);
const jsonOut = process.argv[4] || null;
const rules = RULES_S3_CURRENT;
const opponents = ["house-starter", "brawler", "holder", "hunter", "random"];

// Stratified deterministic seed selection covering Nature, City, and Giant Bridge
const byFam = { nature: [], city: [], bridge: [] };
const wantNature = Math.max(1, Math.round(targetSeeds * 0.56));
const wantCity = Math.max(1, Math.round(targetSeeds * 0.28));
const wantBridge = Math.max(1, targetSeeds - wantNature - wantCity);

for (let i = 1; i <= 5000; i++) {
  const seed = 4200 + i * 7919;
  const f = urbanFamilyFor(seed, rules.urban.families);
  if (f === "nature" && byFam.nature.length < wantNature) byFam.nature.push(seed);
  else if (f === "city" && byFam.city.length < wantCity) byFam.city.push(seed);
  else if (f === "bridge" && byFam.bridge.length < wantBridge) byFam.bridge.push(seed);
  if (byFam.nature.length >= wantNature && byFam.city.length >= wantCity && byFam.bridge.length >= wantBridge) break;
}

const seeds = [...byFam.nature, ...byFam.city, ...byFam.bridge];
const results = {};
for (const opp of opponents) {
  results[opp] = { w: 0, l: 0, d: 0, exc: 0, refused: 0, dmgDealt: 0, dmgTaken: 0, fam: {} };
}

const helloMs = [];
const tickMs = [];

for (const seed of seeds) {
  const fam = urbanFamilyFor(seed, rules.urban.families);
  for (const opp of opponents) {
    const r = results[opp];
    if (!r.fam[fam]) r.fam[fam] = { w: 0, l: 0, d: 0 };
    for (let side = 0; side < 2; side++) {
      const meRaw = loadController(botPath);
      const me = {
        draft: meRaw.draft ? (h) => meRaw.draft(h) : undefined,
        hello: (h) => {
          const t0 = performance.now();
          const res = meRaw.hello(h);
          helloMs.push(performance.now() - t0);
          return res;
        },
        tick: (o) => {
          const t0 = performance.now();
          const res = meRaw.tick(o);
          tickMs.push(performance.now() - t0);
          return res;
        },
      };
      const enemy = opp === "house-starter"
        ? loadController(new URL("../sdk/starter-urban.js", import.meta.url))
        : makeHouseBot({ style: opp });
      const a = side === 0 ? me : enemy;
      const b = side === 0 ? enemy : me;
      const { final } = runMatch(seed, a, b, { rules });
      const myWin = final.winner === side ? 1 : (final.winner === null ? 0 : -1);
      if (myWin === 1) { r.w++; r.fam[fam].w++; }
      else if (myWin === -1) { r.l++; r.fam[fam].l++; }
      else { r.d++; r.fam[fam].d++; }
      const st = final.stats || [];
      if (st[side]) {
        r.exc += st[side].exceptions || 0;
        r.refused += st[side].refused || 0;
        r.dmgDealt += st[side].damageDealt || 0;
        r.dmgTaken += st[side].damageTaken || 0;
      }
    }
  }
}

helloMs.sort((a, b) => a - b);
tickMs.sort((a, b) => a - b);
const p = (arr, q) => arr.length ? arr[Math.min(arr.length - 1, Math.floor(arr.length * q))] : 0;

const summary = {
  controller: botPath,
  rules: rules.version,
  seeds: seeds.length,
  family_seeds: { nature: byFam.nature.length, city: byFam.city.length, bridge: byFam.bridge.length },
  games_per_opponent: seeds.length * 2,
  total_games: seeds.length * 2 * opponents.length,
  opponents: {},
  timing_ms: {
    hello_p50: Number(p(helloMs, 0.5).toFixed(2)),
    hello_p99: Number(p(helloMs, 0.99).toFixed(2)),
    hello_max: Number(p(helloMs, 1).toFixed(2)),
    tick_p50: Number(p(tickMs, 0.5).toFixed(3)),
    tick_p99: Number(p(tickMs, 0.99).toFixed(3)),
    tick_max: Number(p(tickMs, 1).toFixed(3)),
  },
};

console.log(`=== Stratified Benchmark: ${botPath} | ${seeds.length} seeds (N=${byFam.nature.length}, C=${byFam.city.length}, B=${byFam.bridge.length}) | ${seeds.length * 2} games/opp | ${rules.version} ===`);
let totW = 0, totL = 0, totD = 0;
for (const opp of opponents) {
  const r = results[opp];
  totW += r.w; totL += r.l; totD += r.d;
  const tot = r.w + r.l + r.d;
  const winPct = Number(((r.w / tot) * 100).toFixed(1));
  const ptsPct = Number((((r.w + 0.5 * r.d) / tot) * 100).toFixed(1));
  summary.opponents[opp] = { wins: r.w, losses: r.l, draws: r.d, win_pct: winPct, pts_pct: ptsPct, exceptions: r.exc, refused: r.refused, dmg_dealt: r.dmgDealt, dmg_taken: r.dmgTaken, by_family: r.fam };
  const famStr = Object.entries(r.fam).map(([k, v]) => `${k}:${v.w}-${v.l}-${v.d}`).join(" ");
  console.log(`  vs ${opp.padEnd(14)} | W=${String(r.w).padStart(2)} L=${String(r.l).padStart(2)} D=${String(r.d).padStart(2)} | win=${winPct}% pts=${ptsPct}% | exc=${r.exc} ref=${r.refused} | ${famStr}`);
}
const allTot = totW + totL + totD;
summary.overall = { wins: totW, losses: totL, draws: totD, win_pct: Number(((totW / allTot) * 100).toFixed(1)) };
console.log(`  OVERALL           | W=${totW} L=${totL} D=${totD} | win=${summary.overall.win_pct}%`);
console.log(`  Timing (Node)     | hello p50=${summary.timing_ms.hello_p50}ms max=${summary.timing_ms.hello_max}ms | tick p50=${summary.timing_ms.tick_p50}ms p99=${summary.timing_ms.tick_p99}ms max=${summary.timing_ms.tick_max}ms`);

if (jsonOut) {
  writeFileSync(jsonOut, JSON.stringify(summary, null, 2));
  console.log(`  Saved ${jsonOut}`);
}
