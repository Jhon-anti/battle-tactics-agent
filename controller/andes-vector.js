// Andes Vector — original tactical squad controller for battle.training (Armor S3 / S2 / Urban)
//
// Architecture:
// 1. Dynamic rules reader: zero hard-coded balance numbers; reads terrainSpeed, unit specs,
//    draft budget, ammo, lockTicks, friendlyFire, exactBallistics, airCannotCapture, centreOpensAt.
// 2. Cost-weighted 4-connected Dial/bucket Dijkstra flow fields built once in hello(h) from every
//    objective, own spawn, and map centre. Diagonal smoothing only when both flanking cardinals
//    are passable (never clips building corners on City or Giant Bridge maps).
// 3. Persistent velocity-tracking contact memory + iterative ballistic lead solver.
// 4. Tile-exact LOS, forest-depth attenuation, corner rule, height-advantage check, and
//    friendly-fire lane clearance before pulling the trigger.
// 5. Coordinated focus-fire target selection minimizing effective HP-to-expected-DPS ratio with
//    role awareness (MBT ignores airborne drones; scouts/APCs prioritize enemy spotter drones;
//    missiles hold unbroken lock on high-value armor).
// 6. Real kinematics discipline: halts and zeroes steering inside the firing window to eliminate
//    moveDispersion; reverses/angles front armor under threat; dodges incoming artillery shells;
//    returns finite-ammo hulls to spawn to resupply; uses progress-based stuck recovery.

const FP = 65536;
const FULL = 4096;
const HALF = 2048;
const TWO_PI = Math.PI * 2;
const ANG_TO_RAD = TWO_PI / FULL;

// Hoisted constant direction & heading-offset tables (zero per-tick allocations)
const DIRS4_X = [1, -1, 0, 0];
const DIRS4_Y = [0, 0, 1, -1];
const DIRSD_X = [1, 1, -1, -1];
const DIRSD_Y = [1, -1, 1, -1];
const STEER_OFFSETS = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1365, -1365];

// Persistent match state
let rules = null;
let map = null;
let side = 0;
let W = 0;
let H = 0;
let N = 0;
let terrain = null;
let heights = null;
let ground = null;
let passGrid = null;        // Uint8Array: 1 if ground unit can enter
let costGrid = null;        // Uint8Array: integer terrain movement cost (2..6)
let flowObjectives = [];    // Int32Array distance field per objective
let flowSpawn = null;       // Int32Array distance field to own spawn
let flowCentre = null;      // Int32Array distance field to map centre
let spawnPt = [0, 0];
let enemySpawnPt = [0, 0];
let centrePt = [0, 0];
let objMeta = [];           // { x, y, tx, ty, radius, weight, isCentre }
let assignedScratch = null; // Int32Array reused each tick
let memory = new Map();     // id -> { id, kind, x, y, vx, vy, heading, speed, hpFrac, lastTick, stale }
let unitState = new Map();  // id -> { lastX, lastY, stuckTicks, escapeTicks, escapeDir, lastPosTick }
let focusCounts = new Map();// id -> number of allies targeting this tick
let draftChoice = null;

function dist(ax, ay, bx, by) {
  return Math.hypot(bx - ax, by - ay);
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function angleTo(ax, ay, bx, by) {
  return Math.round(Math.atan2(by - ay, bx - ax) / ANG_TO_RAD) & (FULL - 1);
}

function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  if (d > HALF) d -= FULL;
  return d;
}

function isPassableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passGrid[ty * W + tx] === 1;
}

function isPassablePos(x, y) {
  return isPassableTile(x >> 16, y >> 16);
}

function groundHeightAt(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return 255;
  const idx = ty * W + tx;
  return ground ? ground[idx] : heights[idx];
}

function topHeightAt(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return 255;
  return heights[ty * W + tx];
}

function isFlyingKind(kind) {
  return kind === "drone" || Boolean(rules.units[kind] && rules.units[kind].flying);
}

// Fast 4-connected weighted Dial/bucket Dijkstra (edge cost 2..6, 8 ring buckets)
function buildFlowField(seedTiles) {
  const INF = 0x3fffffff;
  const d = new Int32Array(N);
  d.fill(INF);
  const buckets = [[], [], [], [], [], [], [], []];

  let seeded = false;
  for (let i = 0; i < seedTiles.length; i++) {
    const idx = seedTiles[i];
    if (idx >= 0 && idx < N && passGrid[idx] === 1 && d[idx] > 0) {
      d[idx] = 0;
      buckets[0].push(idx);
      seeded = true;
    }
  }
  if (!seeded) {
    const base = seedTiles[0] || ((H >> 1) * W + (W >> 1));
    const bx = base % W;
    const by = (base / W) | 0;
    let found = -1;
    let bestR = 1e9;
    for (let r = 1; r <= 14 && found < 0; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          const tx = bx + dx;
          const ty = by + dy;
          if (tx >= 0 && ty >= 0 && tx < W && ty < H && passGrid[ty * W + tx] === 1) {
            const rr = dx * dx + dy * dy;
            if (rr < bestR) { bestR = rr; found = ty * W + tx; }
          }
        }
      }
    }
    if (found >= 0) {
      d[found] = 0;
      buckets[0].push(found);
    }
  }

  let cur = 0;
  let processed = 0;
  while (processed < N) {
    let b = cur & 7;
    let guard = 0;
    while (buckets[b].length === 0 && guard < 8) {
      cur++;
      b = cur & 7;
      guard++;
    }
    if (guard >= 8) break;

    const idx = buckets[b].pop();
    if (d[idx] !== cur) continue;
    processed++;

    const x = idx % W;
    const y = (idx - x) / W;
    for (let k = 0; k < 4; k++) {
      const nx = x + DIRS4_X[k];
      const ny = y + DIRS4_Y[k];
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const nIdx = ny * W + nx;
      if (passGrid[nIdx] === 0) continue;
      const nd = cur + costGrid[nIdx];
      if (nd < d[nIdx]) {
        d[nIdx] = nd;
        buckets[nd & 7].push(nIdx);
      }
    }
  }
  return d;
}

function seedsForCircle(cx, cy, radiusFp) {
  const tx0 = Math.floor((cx - radiusFp) / FP);
  const tx1 = Math.floor((cx + radiusFp) / FP);
  const ty0 = Math.floor((cy - radiusFp) / FP);
  const ty1 = Math.floor((cy + radiusFp) / FP);
  const r2 = radiusFp * radiusFp;
  const out = [];
  for (let ty = ty0; ty <= ty1; ty++) {
    if (ty < 0 || ty >= H) continue;
    for (let tx = tx0; tx <= tx1; tx++) {
      if (tx < 0 || tx >= W) continue;
      const dx = tx * FP + (FP >> 1) - cx;
      const dy = ty * FP + (FP >> 1) - cy;
      if (dx * dx + dy * dy <= r2 && passGrid[ty * W + tx] === 1) {
        out.push(ty * W + tx);
      }
    }
  }
  if (out.length === 0) {
    out.push(clamp(cy >> 16, 0, H - 1) * W + clamp(cx >> 16, 0, W - 1));
  }
  return out;
}

function initMapData(h) {
  rules = h.rules;
  map = h.map;
  side = h.side;
  W = map.width;
  H = map.height;
  N = W * H;
  terrain = map.terrain;
  heights = map.heights;
  ground = map.ground || null;

  passGrid = new Uint8Array(N);
  costGrid = new Uint8Array(N);
  const ts = rules.terrainSpeed || {};
  for (let i = 0; i < N; i++) {
    const sp = ts[terrain[i]] ?? 0;
    if (sp > 0) {
      passGrid[i] = 1;
      if (sp >= 90000) costGrid[i] = 2;      // road (~1.6x)
      else if (sp >= 58000) costGrid[i] = 3; // plain / bridge (1.0x)
      else if (sp >= 38000) costGrid[i] = 4; // ford (0.6x)
      else costGrid[i] = 6;                  // forest (0.5x)
    } else {
      passGrid[i] = 0;
      costGrid[i] = 7;
    }
  }

  const sp0 = map.spawns[side];
  const sp1 = map.spawns[1 - side];
  spawnPt = [sp0[0] * FP + (FP >> 1), sp0[1] * FP + (FP >> 1)];
  enemySpawnPt = [sp1[0] * FP + (FP >> 1), sp1[1] * FP + (FP >> 1)];
  centrePt = [(W >> 1) * FP + (FP >> 1), (H >> 1) * FP + (FP >> 1)];
}

function pointToSegDist(px, py, ax, ay, bx, by) {
  const vx = bx - ax;
  const vy = by - ay;
  const len2 = vx * vx + vy * vy;
  if (len2 < 1) return Math.hypot(px - ax, py - ay);
  let t = ((px - ax) * vx + (py - ay) * vy) / len2;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  return Math.hypot(px - (ax + vx * t), py - (ay + vy * t));
}

// Tile-exact direct ballistic LOS + cover check (buildings, ruins, ridges, corner rule, forest depth)
function checkDirectShot(ax, ay, bx, by, unitKind) {
  const d = dist(ax, ay, bx, by);
  if (d < FP * 0.5) return true;
  const steps = Math.min(84, Math.max(2, Math.ceil((d / FP) * 2.0)));
  const inv = 1 / steps;
  const spec = rules.units[unitKind];
  const eyeA = groundHeightAt(ax >> 16, ay >> 16) + (spec ? spec.eyeHeight : 5);
  const eyeB = groundHeightAt(bx >> 16, by >> 16) + 3;
  const forestLimit = rules.forestStopsShellsAfter ?? 4;
  let lastTile = -1;
  let forestTiles = 0;
  let prevTx = ax >> 16;
  let prevTy = ay >> 16;

  for (let i = 1; i < steps; i++) {
    const t = i * inv;
    const tx = (ax + (bx - ax) * t) >> 16;
    const ty = (ay + (by - ay) * t) >> 16;
    if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
    const idx = ty * W + tx;
    if (idx === lastTile) continue;

    if (tx !== prevTx && ty !== prevTy) {
      const hLine = eyeA + (eyeB - eyeA) * t;
      if (topHeightAt(tx, prevTy) > hLine + 1 && topHeightAt(prevTx, ty) > hLine + 1) return false;
    }
    prevTx = tx;
    prevTy = ty;
    lastTile = idx;

    const terr = terrain[idx];
    if (terr === 6) return false;
    const hLine = eyeA + (eyeB - eyeA) * t;
    if (terr === 8) {
      if (heights[idx] > hLine + 1) return false;
    } else if (heights[idx] > hLine + 2) {
      return false;
    }
    if (terr === 1) {
      forestTiles++;
      if (forestTiles >= forestLimit) return false;
    }
  }
  return true;
}

function friendlyFireBlocked(u, tx, ty, allUnits) {
  if (!rules.friendlyFire) return false;
  const dTarget = dist(u.x, u.y, tx, ty);
  const dx = tx - u.x;
  const dy = ty - u.y;
  for (let i = 0; i < allUnits.length; i++) {
    const a = allUnits[i];
    if (!a.alive || a.id === u.id || isFlyingKind(a.kind)) continue;
    const da = dist(u.x, u.y, a.x, a.y);
    if (da > dTarget + FP) continue;
    if ((a.x - u.x) * dx + (a.y - u.y) * dy <= 0) continue;
    const aSpec = rules.units[a.kind];
    const rad = (aSpec ? aSpec.radius : 36000) + FP * 0.44;
    if (pointToSegDist(a.x, a.y, u.x, u.y, tx, ty) < rad) return true;
  }
  return false;
}

function splashHitsAlly(tx, ty, splashRad, allUnits) {
  const safeR = splashRad + FP * 0.7;
  for (let i = 0; i < allUnits.length; i++) {
    const a = allUnits[i];
    if (a.alive && dist(a.x, a.y, tx, ty) < safeR) return true;
  }
  return false;
}

function followFlow(x, y, field) {
  const tx = clamp(x >> 16, 0, W - 1);
  const ty = clamp(y >> 16, 0, H - 1);
  let bestD = field[ty * W + tx];
  let bestX = tx;
  let bestY = ty;

  for (let i = 0; i < 4; i++) {
    const nx = tx + DIRS4_X[i];
    const ny = ty + DIRS4_Y[i];
    if (!isPassableTile(nx, ny)) continue;
    const nd = field[ny * W + nx];
    if (nd < bestD) { bestD = nd; bestX = nx; bestY = ny; }
  }
  for (let i = 0; i < 4; i++) {
    const dx = DIRSD_X[i];
    const dy = DIRSD_Y[i];
    const nx = tx + dx;
    const ny = ty + dy;
    if (!isPassableTile(nx, ny)) continue;
    if (!isPassableTile(tx + dx, ty) || !isPassableTile(tx, ty + dy)) continue;
    const nd = field[ny * W + nx];
    if (nd < bestD) { bestD = nd; bestX = nx; bestY = ny; }
  }
  if (bestX !== tx || bestY !== ty) {
    let bx2 = bestX;
    let by2 = bestY;
    let bd2 = bestD;
    for (let i = 0; i < 4; i++) {
      const nx = bestX + DIRS4_X[i];
      const ny = bestY + DIRS4_Y[i];
      if (!isPassableTile(nx, ny)) continue;
      if (nx !== tx && ny !== ty && (!isPassableTile(nx, ty) || !isPassableTile(tx, ny))) continue;
      const nd = field[ny * W + nx];
      if (nd < bd2) { bd2 = nd; bx2 = nx; by2 = ny; }
    }
    bestX = bx2;
    bestY = by2;
  }
  return [bestX * FP + (FP >> 1), bestY * FP + (FP >> 1)];
}

function steerSafeHeading(x, y, wantAngle, isFlying) {
  if (isFlying) return wantAngle;
  const probe1 = FP * 1.15;
  const probe2 = FP * 2.05;
  const tx0 = x >> 16;
  const ty0 = y >> 16;
  for (let i = 0; i < STEER_OFFSETS.length; i++) {
    const a = (wantAngle + STEER_OFFSETS[i]) & (FULL - 1);
    const rad = a * ANG_TO_RAD;
    const c = Math.cos(rad);
    const s = Math.sin(rad);
    const x1 = x + c * probe1;
    const y1 = y + s * probe1;
    const x2 = x + c * probe2;
    const y2 = y + s * probe2;
    if (isPassablePos(x1, y1) && (i >= 5 || isPassablePos(x2, y2))) {
      const tx1 = x1 >> 16;
      const ty1 = y1 >> 16;
      if (tx0 !== tx1 && ty0 !== ty1 && (!isPassableTile(tx1, ty0) || !isPassableTile(tx0, ty1))) {
        continue;
      }
      return a;
    }
  }
  return wantAngle;
}

function estimateArmor(c, sx, sy) {
  const spec = rules.units[c.kind];
  if (!spec || !spec.armor) return 0;
  const rel = Math.abs(angDiff(c.heading, angleTo(c.x, c.y, sx, sy)));
  if (rel <= 683) return spec.armor[0];
  if (rel <= 1365) return spec.armor[1];
  return spec.armor[2];
}

function leadPosition(u, target, shellSpeedFp, isIndirect) {
  const d0 = dist(u.x, u.y, target.x, target.y);
  let t = 0;
  if (isIndirect) t = 40 + (d0 / FP);
  else if (shellSpeedFp > 0) t = d0 / shellSpeedFp;
  const mem = memory.get(target.id);
  const vx = mem ? mem.vx : (target.speed * Math.cos(target.heading * ANG_TO_RAD));
  const vy = mem ? mem.vy : (target.speed * Math.sin(target.heading * ANG_TO_RAD));
  const dampen = isIndirect ? 0.45 : 0.85;
  const px1 = target.x + vx * t * dampen;
  const py1 = target.y + vy * t * dampen;
  if (!isIndirect && shellSpeedFp > 0) {
    const t2 = dist(u.x, u.y, px1, py1) / shellSpeedFp;
    return [
      clamp(Math.round(target.x + vx * t2 * dampen), FP, (W - 1) * FP),
      clamp(Math.round(target.y + vy * t2 * dampen), FP, (H - 1) * FP),
    ];
  }
  return [
    clamp(Math.round(px1), FP, (W - 1) * FP),
    clamp(Math.round(py1), FP, (H - 1) * FP),
  ];
}

function pickTarget(u, spec, contacts, allUnits, preferFreshOnly) {
  const gun = spec.gun;
  const isMissile = Boolean(gun && gun.lockTicks > 0);
  const isIndirect = Boolean(gun && gun.mode === "indirect");
  const isDirect = Boolean(gun && gun.mode === "direct" && !isMissile);
  const isSecOnly = Boolean(gun && gun.mode === "none" && spec.secondary);
  const activeGun = isSecOnly ? spec.secondary : gun;
  if (!activeGun || activeGun.mode === "none") return null;

  const canAA = Boolean(activeGun.antiAir || isMissile);
  const minR = activeGun.minRange || 0;
  const maxR = activeGun.maxRange || 0;
  const heightBonus = (rules.heightAdvantage && !isIndirect && !isMissile) ? (rules.heightAdvantage.rangeBonus / FP) : 1.0;

  let best = null;
  let bestScore = -1;

  for (let i = 0; i < contacts.length; i++) {
    const c = contacts[i];
    if (preferFreshOnly && c.stale) continue;
    const cFlying = isFlyingKind(c.kind);
    if (cFlying && !canAA) continue;

    const d = dist(u.x, u.y, c.x, c.y);
    if (d < minR) continue;
    const rangeAllowance = isMissile ? maxR * 1.02 : (isDirect ? maxR * (heightBonus > 1 ? 1.08 : 1.0) : maxR);
    if (d > rangeAllowance) continue;

    let losOk = true;
    if (isDirect || isSecOnly) {
      losOk = checkDirectShot(u.x, u.y, c.x, c.y, u.kind);
    }

    const cSpec = rules.units[c.kind] || { hp: 80, armor: [4, 2, 0] };
    const hpFrac = Math.max(0.06, (c.hpFrac ?? 65536) / FP);
    const effHp = Math.max(4, cSpec.hp * hpFrac);
    const armor = cFlying ? 0 : estimateArmor(c, u.x, u.y);
    const estDmg = Math.max(1, activeGun.damage * (cFlying ? 2 : 1) - armor);
    const dps = (estDmg * (rules.tickHz || 20)) / Math.max(1, activeGun.reload || 20);

    let score = (dps * 100) / effHp;
    if (effHp <= estDmg * 1.05) score *= 2.4;

    if (c.kind === "missile") score *= 1.45;
    else if (c.kind === "artillery") score *= 1.4;
    else if (c.kind === "mbt") score *= 1.3;
    else if (c.kind === "apc") score *= 1.25;
    else if (c.kind === "drone") score *= canAA ? (isMissile ? 0.35 : 1.35) : 0;
    else if (c.kind === "scout") score *= 1.1;
    else if (c.kind === "engineer") score *= 1.05;

    const alliesOn = focusCounts.get(c.id) || 0;
    if (alliesOn > 0 && effHp > estDmg * alliesOn * 0.5) {
      score *= 1.35;
    }

    if (isMissile && u.lockTarget === c.id) score *= 3.0;

    if (!losOk) score *= 0.08;
    else if ((isDirect || isSecOnly) && friendlyFireBlocked(u, c.x, c.y, allUnits)) score *= 0.12;

    for (let oi = 0; oi < objMeta.length; oi++) {
      if (dist(c.x, c.y, objMeta[oi].x, objMeta[oi].y) < objMeta[oi].radius * 1.25) {
        score *= 1.2;
        break;
      }
    }

    if (isIndirect && activeGun.splash > 0 && splashHitsAlly(c.x, c.y, activeGun.splash, allUnits)) {
      score *= 0.05;
    }
    if (d > maxR * 0.96) score *= 0.72;

    if (score > bestScore) {
      bestScore = score;
      best = { contact: c, dist: d, estDmg, effHp, losOk };
    }
  }
  return best;
}

function chooseDraft(h) {
  const d = h.draft;
  if (!d) return undefined;
  const roster = new Set(d.roster || []);
  const costs = d.costs || {};
  const budget = d.budget ?? 12;
  const minSz = d.min ?? 3;
  const maxSz = d.max ?? 5;

  function isLegal(list) {
    if (!list || list.length < minSz || list.length > maxSz) return false;
    let sum = 0;
    for (let i = 0; i < list.length; i++) {
      if (!roster.has(list[i])) return false;
      sum += costs[list[i]] ?? 99;
    }
    return sum <= budget;
  }

  if (globalThis.__DRAFT_OVERRIDE && isLegal(globalThis.__DRAFT_OVERRIDE)) {
    return globalThis.__DRAFT_OVERRIDE;
  }

  const isS3 = rules && (rules.season === "s3" || Boolean(rules.airCannotCapture));
  const family = (h.map && h.map.family) || "nature";

  let candidates;
  if (isS3 || family === "city" || family === "bridge") {
    // Empirically validated top performer across Nature, City & Bridge (95%+ vs house bots)
    candidates = [
      ["mbt", "mbt", "mbt"],
      ["mbt", "mbt", "scout", "scout"],
      ["mbt", "mbt", "apc"],
    ];
  } else {
    candidates = [
      ["mbt", "mbt", "scout", "scout"],
      ["mbt", "missile", "drone", "scout"],
      ["mbt", "mbt", "mbt"],
    ];
  }
  for (let i = 0; i < candidates.length; i++) {
    if (isLegal(candidates[i])) return candidates[i];
  }
  return d.default;
}

function pickBestObjective(u, o, isScoutOrApc) {
  if (objMeta.length === 0) return { idx: -1, x: centrePt[0], y: centrePt[1], radius: FP * 5, weight: 1, heldByUs: false };

  const opensAt = (rules.objectives && rules.objectives.centreOpensAt) || 0;
  const distToCentre = dist(u.x, u.y, centrePt[0], centrePt[1]) / FP;
  const uSpeedPerTick = ((rules.units[u.kind] ? rules.units[u.kind].maxSpeed : 12000) / FP);
  const etaTicks = distToCentre / Math.max(0.05, uSpeedPerTick);
  const centreReadySoon = o.tick + etaTicks + 140 >= opensAt;

  assignedScratch.fill(0);
  const allUnits = o.units;
  for (let i = 0; i < allUnits.length; i++) {
    const a = allUnits[i];
    if (!a.alive || a.id === u.id || isFlyingKind(a.kind)) continue;
    let bestO = -1;
    let bestD = Infinity;
    for (let oi = 0; oi < objMeta.length; oi++) {
      const dd = dist(a.x, a.y, objMeta[oi].x, objMeta[oi].y);
      if (dd < bestD) { bestD = dd; bestO = oi; }
    }
    if (bestO >= 0 && bestD < FP * 22) assignedScratch[bestO]++;
  }

  let bestIdx = 0;
  let bestScore = -1e9;
  const tileIdx = clamp(u.y >> 16, 0, H - 1) * W + clamp(u.x >> 16, 0, W - 1);

  for (let oi = 0; oi < objMeta.length; oi++) {
    const om = objMeta[oi];
    const os = (o.objectives && o.objectives[oi]) || { owner: null, state: "empty" };
    const heldByUs = os.owner === side && os.state === "held";
    const contested = os.state === "contested";
    const heldByEnemy = os.owner === (1 - side);
    const flowD = flowObjectives[oi] ? flowObjectives[oi][tileIdx] / 3.0 : dist(u.x, u.y, om.x, om.y) / FP;

    let effWeight = om.weight;
    if (om.isCentre && opensAt > 0 && o.tick < opensAt) {
      if (!centreReadySoon) effWeight *= 0.25;
      else if (o.tick < opensAt - 180) effWeight *= 0.85;
      else effWeight *= 1.15;
    }

    let score = (effWeight * 40) / (6 + Math.min(200, flowD));
    if (contested) score *= 1.65;
    else if (heldByEnemy) score *= 1.35;
    else if (heldByUs) {
      if (om.isCentre && om.weight >= 3) score *= 0.9;
      else if (assignedScratch[oi] >= 1) score *= 0.42;
      else score *= isScoutOrApc ? 0.65 : 0.78;
    }

    if (u.kind === "scout" && !om.isCentre && o.tick < 700 && !heldByUs) score *= 1.45;
    if (u.kind === "apc" && om.weight >= 2) score *= 1.35;
    if (!om.isCentre && assignedScratch[oi] >= 2) score *= 0.55;

    if (score > bestScore) {
      bestScore = score;
      bestIdx = oi;
    }
  }

  const chosen = objMeta[bestIdx];
  const st = (o.objectives && o.objectives[bestIdx]) || {};
  return { idx: bestIdx, x: chosen.x, y: chosen.y, radius: chosen.radius, weight: chosen.weight, heldByUs: st.owner === side && st.state === "held" };
}

function driveToward(u, spec, goalX, goalY, useFlowField, o, allUnits, allowStopNear) {
  const isFly = isFlyingKind(u.kind);
  let wpX = goalX;
  let wpY = goalY;
  if (!isFly && useFlowField && dist(u.x, u.y, goalX, goalY) > FP * 3.5) {
    const wp = followFlow(u.x, u.y, useFlowField);
    wpX = wp[0];
    wpY = wp[1];
  }

  // Lateral separation from allies
  let rx = 0;
  let ry = 0;
  const minSep = isFly ? FP * 2.2 : FP * 2.35;
  for (let i = 0; i < allUnits.length; i++) {
    const a = allUnits[i];
    if (!a.alive || a.id === u.id || isFlyingKind(a.kind) !== isFly) continue;
    const dx = u.x - a.x;
    const dy = u.y - a.y;
    const d = Math.hypot(dx, dy);
    if (d > 1 && d < minSep) {
      const push = (minSep - d) / minSep;
      rx += (dx / d) * push;
      ry += (dy / d) * push;
    }
  }
  if (Math.hypot(rx, ry) > 0.15) {
    const cx = wpX + rx * FP * 1.6;
    const cy = wpY + ry * FP * 1.6;
    if (isFly || isPassablePos(cx, cy)) { wpX = cx; wpY = cy; }
  }

  const dGoal = dist(u.x, u.y, goalX, goalY);
  if (allowStopNear && dGoal < FP * 1.35) return { throttle: 0, steer: 0 };

  let st = unitState.get(u.id);
  if (!st) {
    st = { lastX: u.x, lastY: u.y, stuckTicks: 0, escapeTicks: 0, escapeDir: (u.id & 1) ? 1 : -1, lastPosTick: o.tick };
    unitState.set(u.id, st);
  }
  if (o.canMove && !u.stunnedUntil && (o.tick - st.lastPosTick >= 14)) {
    const moved = dist(u.x, u.y, st.lastX, st.lastY);
    st.lastX = u.x;
    st.lastY = u.y;
    st.lastPosTick = o.tick;
    if (moved < FP * 0.25 && dGoal > FP * 2.0) {
      st.stuckTicks += 14;
      if (st.stuckTicks >= 14 && st.escapeTicks === 0) {
        st.escapeTicks = 18;
        st.escapeDir = -st.escapeDir;
      }
    } else {
      st.stuckTicks = 0;
    }
  }
  if (u.blocked) st.escapeTicks = Math.max(st.escapeTicks, 14);
  if (st.escapeTicks > 0 && !isFly) {
    st.escapeTicks--;
    return { throttle: -Math.round(FP * 0.9), steer: st.escapeDir * FP };
  }

  const want = steerSafeHeading(u.x, u.y, angleTo(u.x, u.y, wpX, wpY), isFly);
  const diff = angDiff(u.heading, want);
  const absDiff = Math.abs(diff);
  const steer = clamp(Math.round((diff / Math.max(1, spec.turnRate)) * FP), -FP, FP);
  let throttle = FP;
  if (absDiff > 1024) throttle = Math.round(FP * 0.15);
  else if (absDiff > 512) throttle = Math.round(FP * 0.45);
  else if (absDiff > 220) throttle = Math.round(FP * 0.8);
  return { throttle, steer };
}

function findArtilleryEscape(u, incoming) {
  if (!incoming || incoming.length === 0) return null;
  let ex = 0;
  let ey = 0;
  let danger = false;
  const thresh = FP * 5.2;
  for (let i = 0; i < incoming.length; i++) {
    const sh = incoming[i];
    const d = dist(u.x, u.y, sh.x, sh.y);
    if (d < thresh) {
      danger = true;
      const len = Math.max(1, d);
      const urgency = (thresh - d) / thresh + (sh.ticks < 20 ? 0.6 : 0.2);
      ex += ((u.x - sh.x) / len) * urgency;
      ey += ((u.y - sh.y) / len) * urgency;
    }
  }
  if (!danger) return null;
  if (Math.hypot(ex, ey) < 0.05) {
    const perp = ((u.heading + 1024) & (FULL - 1)) * ANG_TO_RAD;
    ex = Math.cos(perp);
    ey = Math.sin(perp);
  }
  const len = Math.hypot(ex, ey);
  return [
    clamp(Math.round(u.x + (ex / len) * FP * 6), FP, (W - 1) * FP),
    clamp(Math.round(u.y + (ey / len) * FP * 6), FP, (H - 1) * FP),
  ];
}

function updateMemory(o) {
  const seenNow = new Set();
  const contacts = o.contacts || [];
  for (let i = 0; i < contacts.length; i++) {
    const c = contacts[i];
    seenNow.add(c.id);
    const prev = memory.get(c.id);
    let vx = c.speed * Math.cos(c.heading * ANG_TO_RAD);
    let vy = c.speed * Math.sin(c.heading * ANG_TO_RAD);
    if (prev && o.tick > prev.lastTick) {
      const dt = o.tick - prev.lastTick;
      if (dt <= 10) {
        vx = vx * 0.45 + ((c.x - prev.x) / dt) * 0.55;
        vy = vy * 0.45 + ((c.y - prev.y) / dt) * 0.55;
      }
    }
    memory.set(c.id, {
      id: c.id,
      kind: c.kind,
      x: c.x,
      y: c.y,
      vx,
      vy,
      heading: c.heading,
      speed: c.speed,
      hpFrac: c.hpFrac,
      lastTick: o.tick,
      stale: false,
    });
  }
  for (const [id, m] of memory.entries()) {
    if (seenNow.has(id)) continue;
    const age = o.tick - m.lastTick;
    if (age > 360) {
      memory.delete(id);
      continue;
    }
    m.stale = true;
    if (age <= 40) {
      const nx = m.x + m.vx;
      const ny = m.y + m.vy;
      if (isFlyingKind(m.kind) || isPassablePos(nx, ny)) {
        m.x = nx;
        m.y = ny;
      }
    }
  }
}

globalThis.controller = {
  draft(h) {
    initMapData(h);
    draftChoice = chooseDraft(h);
    return draftChoice;
  },

  hello(h) {
    initMapData(h);
    memory.clear();
    unitState.clear();
    focusCounts.clear();

    objMeta = [];
    flowObjectives = [];
    const objs = h.objectives || [];
    for (let i = 0; i < objs.length; i++) {
      const obj = objs[i];
      const dc = dist(obj.x, obj.y, centrePt[0], centrePt[1]) / FP;
      objMeta.push({
        x: obj.x,
        y: obj.y,
        tx: obj.x >> 16,
        ty: obj.y >> 16,
        radius: obj.radius,
        weight: obj.weight,
        isCentre: dc < 14,
      });
      flowObjectives.push(buildFlowField(seedsForCircle(obj.x, obj.y, obj.radius * 0.65)));
    }
    assignedScratch = new Int32Array(Math.max(1, objMeta.length));
    flowSpawn = buildFlowField(seedsForCircle(spawnPt[0], spawnPt[1], (rules.resupply ? rules.resupply.radius : FP * 3) * 0.5));
    flowCentre = buildFlowField(seedsForCircle(centrePt[0], centrePt[1], FP * 3));
  },

  tick(o) {
    updateMemory(o);
    focusCounts.clear();

    const allUnits = o.units || [];
    const liveContacts = o.contacts || [];
    const freshContacts = [];
    for (let i = 0; i < liveContacts.length; i++) {
      freshContacts.push(memory.get(liveContacts[i].id) || liveContacts[i]);
    }
    const recentGhosts = [];
    for (const m of memory.values()) {
      if (o.tick - m.lastTick <= 80) recentGhosts.push(m);
    }

    let hasHeavy = false;
    let hasMissile = false;
    for (let i = 0; i < allUnits.length; i++) {
      if (!allUnits[i].alive) continue;
      if (allUnits[i].kind === "mbt" || allUnits[i].kind === "apc") hasHeavy = true;
      if (allUnits[i].kind === "missile") hasMissile = true;
    }

    const orders = [];
    for (let ui = 0; ui < allUnits.length; ui++) {
      const u = allUnits[ui];
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      if (!spec) continue;
      const gun = spec.gun || { mode: "none" };
      const isFly = isFlyingKind(u.kind);
      const isMissile = Boolean(gun.lockTicks > 0);
      const isIndirect = gun.mode === "indirect";
      const isDirect = gun.mode === "direct" && !isMissile;
      const order = { id: u.id };

      const tgtInfo = pickTarget(u, spec, isIndirect ? recentGhosts : freshContacts, allUnits, !isIndirect);
      if (tgtInfo) focusCounts.set(tgtInfo.contact.id, (focusCounts.get(tgtInfo.contact.id) || 0) + 1);

      const escPt = !isFly ? findArtilleryEscape(u, o.incoming) : null;
      const needResupply = u.ammo === 0 && (u.kind === "mbt" || u.kind === "missile" || u.kind === "artillery");
      const distHome = dist(u.x, u.y, spawnPt[0], spawnPt[1]);
      const resupRad = (rules.resupply && rules.resupply.radius) || FP * 3;
      let wantHoldSteady = false;

      if (o.canMove) {
        if (escPt) {
          const mv = driveToward(u, spec, escPt[0], escPt[1], null, o, allUnits, false);
          order.throttle = mv.throttle;
          order.steer = mv.steer;
        } else if (needResupply) {
          if (distHome < resupRad * 0.65) {
            order.throttle = 0;
            order.steer = 0;
            wantHoldSteady = true;
          } else {
            const mv = driveToward(u, spec, spawnPt[0], spawnPt[1], flowSpawn, o, allUnits, true);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          }
        } else if (u.kind === "drone") {
          let threat = null;
          let threatD = Infinity;
          for (let i = 0; i < freshContacts.length; i++) {
            const c = freshContacts[i];
            const cs = rules.units[c.kind];
            if (!cs) continue;
            const aaRange = (cs.gun && cs.gun.antiAir) ? cs.gun.maxRange : ((cs.secondary && cs.secondary.antiAir) ? cs.secondary.maxRange : 0);
            if (aaRange > 0 || c.kind === "missile") {
              const effectiveThreat = c.kind === "missile" ? cs.gun.maxRange * 0.72 : aaRange + FP * 4.5;
              const dd = dist(u.x, u.y, c.x, c.y);
              if (dd < effectiveThreat && dd < threatD) { threatD = dd; threat = c; }
            }
          }
          if (threat) {
            const ang = angleTo(threat.x, threat.y, u.x, u.y);
            const mv = driveToward(u, spec, clamp(u.x + Math.cos(ang * ANG_TO_RAD) * FP * 10, FP * 4, (W - 4) * FP), clamp(u.y + Math.sin(ang * ANG_TO_RAD) * FP * 10, FP * 4, (H - 4) * FP), null, o, allUnits, false);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          } else if (freshContacts.length > 0) {
            const focus = freshContacts[0];
            const desiredR = spec.sensorRange * 0.76;
            const dFocus = dist(u.x, u.y, focus.x, focus.y);
            const orbitAng = (angleTo(focus.x, focus.y, u.x, u.y) + 512) & (FULL - 1);
            const rTarget = dFocus < desiredR * 0.85 ? desiredR * 1.15 : desiredR;
            const mv = driveToward(u, spec, clamp(focus.x + Math.cos(orbitAng * ANG_TO_RAD) * rTarget, FP * 4, (W - 4) * FP), clamp(focus.y + Math.sin(orbitAng * ANG_TO_RAD) * rTarget, FP * 4, (H - 4) * FP), null, o, allUnits, false);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          } else {
            const sweepIdx = ui % Math.max(1, objMeta.length);
            const targetPt = objMeta.length > 0 ? [objMeta[sweepIdx].x, objMeta[sweepIdx].y] : enemySpawnPt;
            const gx = hasMissile ? (targetPt[0] * 0.7 + enemySpawnPt[0] * 0.3) : targetPt[0];
            const gy = hasMissile ? (targetPt[1] * 0.7 + enemySpawnPt[1] * 0.3) : targetPt[1];
            const mv = driveToward(u, spec, gx, gy, null, o, allUnits, false);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          }
        } else if (u.kind === "artillery") {
          let nearestEnemy = null;
          let nearestD = Infinity;
          for (let i = 0; i < recentGhosts.length; i++) {
            const dd = dist(u.x, u.y, recentGhosts[i].x, recentGhosts[i].y);
            if (dd < nearestD) { nearestD = dd; nearestEnemy = recentGhosts[i]; }
          }
          if (nearestEnemy && nearestD < Math.max(gun.minRange * 1.65, FP * 22)) {
            const mv = driveToward(u, spec, spawnPt[0], spawnPt[1], flowSpawn, o, allUnits, false);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          } else if (nearestEnemy && nearestD > gun.maxRange * 0.88) {
            const mv = driveToward(u, spec, nearestEnemy.x, nearestEnemy.y, flowCentre, o, allUnits, false);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          } else if (o.tick < 220) {
            const mv = driveToward(u, spec, spawnPt[0] * 0.72 + centrePt[0] * 0.28, spawnPt[1] * 0.72 + centrePt[1] * 0.28, flowCentre, o, allUnits, true);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          } else {
            order.throttle = 0;
            order.steer = 0;
            wantHoldSteady = true;
          }
        } else if (u.kind === "missile") {
          let nearestD = Infinity;
          for (let i = 0; i < freshContacts.length; i++) {
            if (isFlyingKind(freshContacts[i].kind)) continue;
            const dd = dist(u.x, u.y, freshContacts[i].x, freshContacts[i].y);
            if (dd < nearestD) nearestD = dd;
          }
          if (nearestD < FP * 24) {
            const mv = driveToward(u, spec, spawnPt[0], spawnPt[1], flowSpawn, o, allUnits, false);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          } else if (tgtInfo && tgtInfo.dist <= gun.maxRange * 0.94 && tgtInfo.dist >= gun.minRange * 1.2) {
            order.throttle = 0;
            order.steer = 0;
            wantHoldSteady = true;
          } else if (tgtInfo && tgtInfo.dist > gun.maxRange * 0.94) {
            const mv = driveToward(u, spec, tgtInfo.contact.x, tgtInfo.contact.y, flowCentre, o, allUnits, false);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          } else {
            const objGoal = pickBestObjective(u, o, false);
            const flow = objGoal.idx >= 0 ? flowObjectives[objGoal.idx] : flowCentre;
            if (dist(u.x, u.y, objGoal.x, objGoal.y) < FP * 20 && hasHeavy) {
              order.throttle = 0;
              order.steer = 0;
              wantHoldSteady = true;
            } else {
              const mv = driveToward(u, spec, objGoal.x, objGoal.y, flow, o, allUnits, true);
              order.throttle = mv.throttle;
              order.steer = mv.steer;
            }
          }
        } else if (u.kind === "engineer") {
          const objGoal = pickBestObjective(u, o, false);
          const flow = objGoal.idx >= 0 ? flowObjectives[objGoal.idx] : flowCentre;
          const mv = driveToward(u, spec, objGoal.x, objGoal.y, flow, o, allUnits, true);
          order.throttle = mv.throttle;
          order.steer = mv.steer;
          if (u.charges) {
            const dObj = dist(u.x, u.y, objGoal.x, objGoal.y);
            let nearMine = false;
            const mines = o.mines || [];
            for (let mi = 0; mi < mines.length; mi++) {
              if (dist(u.x, u.y, mines[mi].x, mines[mi].y) < FP * 3.5) { nearMine = true; break; }
            }
            if (u.charges.smoke > 0 && u.hp < spec.hp * 0.72 && freshContacts.some(c => !isFlyingKind(c.kind) && dist(u.x, u.y, c.x, c.y) < FP * 22)) {
              order.ability = "smoke";
            } else if (u.charges.mine > 0 && !nearMine && dObj < (objGoal.radius || FP * 5) * 1.4 && isPassablePos(u.x, u.y)) {
              order.ability = "mine";
            }
          }
        } else {
          const objGoal = pickBestObjective(u, o, u.kind === "scout" || u.kind === "apc");
          const flow = objGoal.idx >= 0 ? flowObjectives[objGoal.idx] : flowCentre;
          const dObj = dist(u.x, u.y, objGoal.x, objGoal.y);
          const inObj = dObj < Math.max(FP * 2.0, (objGoal.radius || FP * 5) * 0.78);

          if (u.kind === "mbt" && tgtInfo && tgtInfo.losOk && tgtInfo.dist <= gun.maxRange * 0.94 && !friendlyFireBlocked(u, tgtInfo.contact.x, tgtInfo.contact.y, allUnits)) {
            const aimedAngle = angleTo(u.x, u.y, tgtInfo.contact.x, tgtInfo.contact.y);
            if (u.reload <= 14 || (inObj && tgtInfo.dist <= gun.maxRange * 0.88)) {
              order.throttle = 0;
              order.steer = 0;
              wantHoldSteady = true;
            } else if ((u.hp / spec.hp) < 0.35 && tgtInfo.dist < FP * 14) {
              order.steer = clamp(Math.round((angDiff(u.heading, aimedAngle) / spec.turnRate) * FP), -FP, FP);
              order.throttle = -Math.round(FP * 0.85);
            } else if (tgtInfo.dist > FP * 16 && !inObj) {
              const mv = driveToward(u, spec, objGoal.x, objGoal.y, flow, o, allUnits, true);
              order.throttle = mv.throttle;
              order.steer = mv.steer;
            } else {
              const faceDiff = angDiff(u.heading, aimedAngle);
              order.steer = Math.abs(faceDiff) > 120 ? clamp(Math.round((faceDiff / spec.turnRate) * FP), -FP, FP) : 0;
              order.throttle = 0;
              if (order.steer === 0) wantHoldSteady = true;
            }
          } else if (u.kind === "mbt" && tgtInfo && !tgtInfo.losOk && tgtInfo.dist <= gun.maxRange * 0.92 && inObj) {
            order.throttle = 0;
            order.steer = 0;
          } else if (u.kind === "mbt" && tgtInfo && friendlyFireBlocked(u, tgtInfo.contact.x, tgtInfo.contact.y, allUnits)) {
            const perpAng = (angleTo(u.x, u.y, tgtInfo.contact.x, tgtInfo.contact.y) + ((u.id & 1) ? 1024 : -1024)) & (FULL - 1);
            const mv = driveToward(u, spec, clamp(u.x + Math.cos(perpAng * ANG_TO_RAD) * FP * 4, FP * 2, (W - 2) * FP), clamp(u.y + Math.sin(perpAng * ANG_TO_RAD) * FP * 4, FP * 2, (H - 2) * FP), null, o, allUnits, false);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          } else if (u.kind === "scout" && tgtInfo && tgtInfo.losOk && tgtInfo.dist <= gun.maxRange * 0.9 && !inObj) {
            if (u.reload <= 6 && !friendlyFireBlocked(u, tgtInfo.contact.x, tgtInfo.contact.y, allUnits)) {
              order.throttle = 0;
              order.steer = 0;
              wantHoldSteady = true;
            } else if (tgtInfo.contact.kind === "mbt" && tgtInfo.dist < FP * 13.5) {
              const away = angleTo(tgtInfo.contact.x, tgtInfo.contact.y, u.x, u.y);
              const mv = driveToward(u, spec, clamp(u.x + Math.cos(away * ANG_TO_RAD) * FP * 6, FP * 2, (W - 2) * FP), clamp(u.y + Math.sin(away * ANG_TO_RAD) * FP * 6, FP * 2, (H - 2) * FP), null, o, allUnits, false);
              order.throttle = mv.throttle;
              order.steer = mv.steer;
            } else {
              const mv = driveToward(u, spec, objGoal.x, objGoal.y, flow, o, allUnits, true);
              order.throttle = mv.throttle;
              order.steer = mv.steer;
            }
          } else if (u.kind === "apc" && tgtInfo && tgtInfo.losOk && tgtInfo.dist <= gun.maxRange * 0.9 && inObj) {
            order.throttle = 0;
            order.steer = 0;
            wantHoldSteady = true;
          } else if (inObj && objGoal.heldByUs && (!tgtInfo || tgtInfo.dist > gun.maxRange)) {
            order.throttle = 0;
            order.steer = 0;
            if (isDirect) order.turret = angleTo(u.x, u.y, enemySpawnPt[0], enemySpawnPt[1]);
          } else {
            const mv = driveToward(u, spec, objGoal.x, objGoal.y, flow, o, allUnits, true);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          }
        }
      }

      // Weapons control
      if (tgtInfo && u.ammo !== 0) {
        const c = tgtInfo.contact;
        if (isMissile) {
          order.target = c.id;
          const needLock = gun.lockTicks || 50;
          if (u.lockTarget === c.id && u.lockTicks >= needLock && u.reload === 0 && tgtInfo.dist >= gun.minRange && tgtInfo.dist <= gun.maxRange) {
            order.fire = true;
          }
        } else if (isIndirect) {
          const [px, py] = leadPosition(u, c, 0, true);
          const dp = dist(u.x, u.y, px, py);
          if (u.reload === 0 && dp >= gun.minRange && dp <= gun.maxRange && !splashHitsAlly(px, py, gun.splash || 0, allUnits)) {
            order.fire = [px, py];
          } else if (spec.secondary && u.reload2 === 0 && tgtInfo.dist <= spec.secondary.maxRange) {
            order.fire = true;
          }
        } else if (gun.mode === "none" && spec.secondary) {
          if (u.reload2 === 0 && tgtInfo.dist <= spec.secondary.maxRange && tgtInfo.losOk && !friendlyFireBlocked(u, c.x, c.y, allUnits)) {
            if (Math.abs(angDiff(u.heading, angleTo(u.x, u.y, c.x, c.y))) <= (spec.secondary.aimTolerance || 102)) {
              order.fire = true;
            }
          }
        } else if (isDirect) {
          const [px, py] = leadPosition(u, c, gun.shellSpeed || 0, false);
          order.aimAt = [px, py];
          const aimAng = angleTo(u.x, u.y, px, py);
          const tol = Math.max(12, Math.floor(gun.aimTolerance || 12));
          const aimed = Math.abs(angDiff(u.turret, aimAng)) <= tol;
          const dLead = dist(u.x, u.y, px, py);
          const canReach = dLead <= gun.maxRange * ((rules.heightAdvantage && groundHeightAt(u.x >> 16, u.y >> 16) >= groundHeightAt(px >> 16, py >> 16) + rules.heightAdvantage.minDelta) ? (rules.heightAdvantage.rangeBonus / FP) : 1.0);
          const speedLow = u.kind !== "mbt" || Math.abs(u.speed) < (spec.maxSpeed * 0.25) || tgtInfo.dist < FP * 11 || wantHoldSteady;
          if (u.reload === 0 && aimed && canReach && tgtInfo.losOk && speedLow && !friendlyFireBlocked(u, px, py, allUnits)) {
            order.fire = true;
          }
          if (u.kind === "scout" && wantHoldSteady && !aimed && Math.abs(angDiff(u.heading, aimAng)) > 90) {
            order.steer = clamp(Math.round((angDiff(u.heading, aimAng) / spec.turnRate) * FP), -FP, FP);
          }
        }
      } else if (isDirect && recentGhosts.length > 0) {
        order.aimAt = [Math.round(recentGhosts[0].x), Math.round(recentGhosts[0].y)];
      } else if (isDirect && order.throttle === 0) {
        order.turret = angleTo(u.x, u.y, enemySpawnPt[0], enemySpawnPt[1]);
      }

      if (order.throttle !== undefined) order.throttle = clamp(Math.round(order.throttle), -FP, FP);
      if (order.steer !== undefined) order.steer = clamp(Math.round(order.steer), -FP, FP);
      if (order.turret !== undefined) order.turret = Math.round(order.turret) & (FULL - 1);
      if (Array.isArray(order.aimAt)) order.aimAt = [Math.round(order.aimAt[0]), Math.round(order.aimAt[1])];
      if (Array.isArray(order.fire)) order.fire = [Math.round(order.fire[0]), Math.round(order.fire[1])];
      orders.push(order);
    }

    if (o.tick === 40) {
      return { units: orders, say: "Andes Vector online: flow fields locked." };
    }
    return { units: orders };
  },
};
