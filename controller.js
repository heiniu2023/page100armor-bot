// battle.training Armor controller — "combined arms" v1 (Season 3)
// Draft: MBT + missile carrier + scout + drone (12 pts).
// Drone spots (36-tile sensor) and feeds missile locks; MBT halt-and-shoots at
// zero dispersion with front armor to the threat; scout rushes a flank point
// from tick 0; missile carrier fires guided rounds from behind the MBT line.
// Movement uses BFS distance fields precomputed in hello() over tiles the
// rules say a hull can enter (terrainSpeed > 0), so cities/bridges work.

const FP = 65536;
const FULL = 4096;

let R = null, MAP = null, SIDE = 0, W = 0, H = 0;
let passGrid = null;          // Uint8Array passable
let heightGrid = null;
let fields = [];              // per-objective BFS distance fields
let spawnField = null;
let centreIdx = -1;
let spawnPt = [0, 0], enemySpawnPt = [0, 0];
let seen = new Map();         // enemy id -> {kind,x,y,vx,vy,hpFrac,lastTick}
let missileTargetId = 0, missileTargetLost = 0;
let retreatUntil = new Map(); // unit id -> tick
let losCache = new Map();     // per-tick LOS memo

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tileOf(x, y) { return [Math.floor(x / FP), Math.floor(y / FP)]; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

function bfsField(gx, gy) {
  const f = new Int32Array(W * H).fill(-1);
  const q = new Int32Array(W * H);
  let qh = 0, qt = 0;
  const start = gy * W + gx;
  f[start] = 0; q[qt++] = start;
  while (qh < qt) {
    const cur = q[qh++];
    const cx = cur % W, cy = (cur / W) | 0;
    const d = f[cur] + 1;
    if (cx > 0 && f[cur - 1] < 0 && passGrid[cur - 1]) { f[cur - 1] = d; q[qt++] = cur - 1; }
    if (cx < W - 1 && f[cur + 1] < 0 && passGrid[cur + 1]) { f[cur + 1] = d; q[qt++] = cur + 1; }
    if (cy > 0 && f[cur - W] < 0 && passGrid[cur - W]) { f[cur - W] = d; q[qt++] = cur - W; }
    if (cy < H - 1 && f[cur + W] < 0 && passGrid[cur + W]) { f[cur + W] = d; q[qt++] = cur + W; }
  }
  return f;
}

// steer along a BFS field toward its goal; returns order fields or null if arrived
function followField(u, field, spec) {
  const [tx, ty] = tileOf(u.x, u.y);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return null;
  const cur = field[ty * W + tx];
  if (cur <= 0) return null;
  let bx = tx, by = ty, best = cur;
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = tx + dx, ny = ty + dy;
    if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
    const v = field[ny * W + nx];
    if (v >= 0 && v < best) { best = v; bx = nx; by = ny; }
  }
  const gx = bx * FP + FP / 2, gy = by * FP + FP / 2;
  const want = angleTo(u.x, u.y, gx, gy);
  const d = angDiff(u.heading, want);
  const steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
  const ad = Math.abs(d);
  const throttle = ad > 900 ? Math.round(FP * 0.15) : ad > 450 ? Math.round(FP * 0.55) : FP;
  return { steer, throttle };
}

function driveToward(u, gx, gy, spec) {
  // free-space steering (drone / short hops): fan around impassable tiles
  let want = angleTo(u.x, u.y, gx, gy);
  if (u.kind !== "drone") {
    const offs = [0, 256, -256, 512, -512, 1024, -1024, 1536, -1536];
    for (const off of offs) {
      const a = (want + off) & (FULL - 1);
      const rad = (a / FULL) * 2 * Math.PI;
      const px = u.x + Math.cos(rad) * FP * 1.6, py = u.y + Math.sin(rad) * FP * 1.6;
      const [tx, ty] = tileOf(px, py);
      if (tx >= 0 && ty >= 0 && tx < W && ty < H && passGrid[ty * W + tx]) { want = a; break; }
    }
  }
  const d = angDiff(u.heading, want);
  const steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
  const ad = Math.abs(d);
  const throttle = ad > 900 ? Math.round(FP * 0.2) : ad > 450 ? Math.round(FP * 0.6) : FP;
  return { steer, throttle };
}

function losClear(ax, ay, bx, by) {
  const key = ax + "," + ay + ">" + bx + "," + by;
  const hit = losCache.get(key);
  if (hit !== undefined) return hit;
  const r = losClearRaw(ax, ay, bx, by);
  losCache.set(key, r);
  return r;
}

function losClearRaw(ax, ay, bx, by) {
  const d = dist(ax, ay, bx, by);
  const steps = Math.max(1, Math.floor(d / FP));
  const [atx, aty] = tileOf(ax, ay);
  const h0 = heightGrid[aty * W + atx] || 0;
  const [btx, bty] = tileOf(bx, by);
  const h1 = heightGrid[bty * W + btx] || 0;
  let forest = 0;
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const px = ax + (bx - ax) * t, py = ay + (by - ay) * t;
    const [tx, ty] = tileOf(px, py);
    if (tx < 0 || ty < 0 || tx >= W || ty >= H) continue;
    const cls = MAP.terrain[ty * W + tx];
    if (cls === 6 || cls === 8) return false;
    if (cls === 1) { forest++; if (forest >= 4) return false; }
    const hh = heightGrid[ty * W + tx] || 0;
    if (hh > h0 + (h1 - h0) * t + 28) return false;
  }
  return true;
}

function laneBlocked(shooter, tx, ty, units) {
  const dx = tx - shooter.x, dy = ty - shooter.y;
  const len2 = dx * dx + dy * dy;
  if (len2 === 0) return false;
  for (const f of units) {
    if (!f.alive || f.id === shooter.id || f.kind === "drone") continue;
    const px = f.x - shooter.x, py = f.y - shooter.y;
    const t = (px * dx + py * dy) / len2;
    if (t < 0.05 || t > 0.95) continue;
    const perp = Math.abs(px * dy - py * dx) / Math.sqrt(len2);
    if (perp < FP * 1.15) return true;
  }
  return false;
}

function predict(c, fromX, fromY, shellSpeed, ageTicks, turret, turretRate) {
  const d = dist(fromX, fromY, c.x, c.y);
  const sp = shellSpeed && shellSpeed > 0 ? shellSpeed : FP * 2.5;
  let t = (d / sp) * 0.98 + (ageTicks || 0) * 0.5;
  if (turretRate) {
    const slew = Math.abs(angDiff(turret, angleTo(fromX, fromY, c.x, c.y))) / turretRate;
    t += Math.min(slew, 12);
  }
  return [Math.round(c.x + c.vx * t), Math.round(c.y + c.vy * t)];
}

const KIND_VALUE = { mbt: 100, missile: 90, artillery: 85, apc: 70, engineer: 55, scout: 45, drone: 20 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "missile", "scout", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && pick.every(k => d.roster.includes(k))) return pick;
    const alt = ["mbt", "mbt", "scout", "scout"];
    const c2 = alt.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return c2 <= d.budget ? alt : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    W = MAP.width; H = MAP.height;
    passGrid = new Uint8Array(W * H);
    heightGrid = MAP.heights;
    for (let i = 0; i < W * H; i++) passGrid[i] = (R.terrainSpeed[MAP.terrain[i]] ?? 0) > 0 ? 1 : 0;
    spawnPt = [MAP.spawns[SIDE][0] * FP + FP / 2, MAP.spawns[SIDE][1] * FP + FP / 2];
    enemySpawnPt = [MAP.spawns[1 - SIDE][0] * FP + FP / 2, MAP.spawns[1 - SIDE][1] * FP + FP / 2];
    spawnField = bfsField(MAP.spawns[SIDE][0], MAP.spawns[SIDE][1]);
    fields = (h.objectives || []).map(o => {
      const [tx, ty] = tileOf(o.x, o.y);
      return bfsField(clamp(tx, 0, W - 1), clamp(ty, 0, H - 1));
    });
    // centre objective = closest to map centre
    let bd = Infinity; centreIdx = -1;
    (h.objectives || []).forEach((o, i) => {
      const d = dist(o.x, o.y, W * FP / 2, H * FP / 2);
      if (d < bd) { bd = d; centreIdx = i; }
    });
    seen = new Map(); missileTargetId = 0; retreatUntil = new Map();
  },

  tick(o) {
    losCache = new Map();
    const orders = [];
    const tick = o.tick;
    const myScore = o.score[SIDE], foeScore = o.score[1 - SIDE];
    const maxTicks = R.maxTicks || 4800;
    const lateGame = tick > maxTicks - 700;

    // refresh contact memory
    const liveIds = new Set();
    for (const c of o.contacts) {
      liveIds.add(c.id);
      const rad = (c.heading / FULL) * 2 * Math.PI;
      seen.set(c.id, {
        id: c.id, kind: c.kind, x: c.x, y: c.y,
        vx: Math.cos(rad) * c.speed, vy: Math.sin(rad) * c.speed,
        speed: c.speed, hpFrac: c.hpFrac, lastTick: tick,
      });
    }
    for (const [id, s] of seen) if (tick - s.lastTick > 400) seen.delete(id);
    const contacts = [...seen.values()].filter(s => tick - s.lastTick <= 120);

    const alive = o.units.filter(u => u.alive);
    const byKind = k => alive.find(u => u.kind === k);
    const mbt = byKind("mbt"), missile = byKind("missile"), scout = byKind("scout"), drone = byKind("drone");

    // squad focus target: a foe sitting on the centre (esp. an APC at 2x) outranks everything;
    // otherwise lowest effective hp among visible, tie-break by value
    let focus = null, focusScore = Infinity;
    const centreOb = centreIdx >= 0 ? (o.objectives || [])[centreIdx] : null;
    for (const c of contacts) {
      if (tick - c.lastTick > 2) continue;
      const spec = R.units[c.kind];
      const effHp = (c.hpFrac / FP) * (spec ? spec.maxHp : 100);
      let sc = effHp - (KIND_VALUE[c.kind] || 0) * 0.35;
      if (c.kind === "apc") sc -= 150; // kill the scorer before it sets up
      if (centreOb && centreOb.owner === 1 - SIDE && dist(c.x, c.y, centreOb.x, centreOb.y) <= centreOb.radius) {
        sc -= c.kind === "apc" ? 400 : 200;
      } else if (centreOb && centreOb.owner !== SIDE && c.kind === "apc" && dist(c.x, c.y, centreOb.x, centreOb.y) <= centreOb.radius) {
        sc -= 250; // contested centre: still prioritize the APC scorer
      }
      if (sc < focusScore) { focusScore = sc; focus = c; }
    }

    // stale focus (3-40t) for direct-fire fallback when nothing fresh
    let staleFocus = null;
    if (!focus) {
      let bs = Infinity;
      for (const c of contacts) {
        const age = tick - c.lastTick;
        if (age <= 2 || age > 40 || c.kind === "drone") continue;
        const spec = R.units[c.kind];
        const effHp = (c.hpFrac / FP) * (spec ? spec.maxHp : 100);
        const sc = effHp - (KIND_VALUE[c.kind] || 0) * 0.35 + age * 2;
        if (sc < bs) { bs = sc; staleFocus = c; }
      }
    }
    const anyFocus = focus || staleFocus;

    // missile target: the squad focus if it is a heavy; else highest value visible
    if (missile) {
      const cur = contacts.find(c => c.id === missileTargetId && tick - c.lastTick <= 2);
      const focusIsHeavy = focus && focus.kind !== "drone" && focus.kind !== "scout";
      if (focusIsHeavy && missileTargetId !== focus.id && (!cur || focusScore < -150)) {
        missileTargetId = focus.id; missileTargetLost = 0;
      } else if (!cur) {
        missileTargetLost++;
        if (missileTargetLost > 30 || !missileTargetId) {
          let best = null, bs = -1;
          for (const c of contacts) {
            if (tick - c.lastTick > 2 || c.kind === "drone") continue;
            const s = (KIND_VALUE[c.kind] || 0) - dist(missile.x, missile.y, c.x, c.y) / FP * 0.4;
            if (s > bs) { bs = s; best = c; }
          }
          missileTargetId = best ? best.id : 0;
          missileTargetLost = 0;
        }
      } else missileTargetLost = 0;
    }

    const objs = o.objectives || [];
    const centreOpen = tick >= (R.hill && R.hill.centreOpensAt ? R.hill.centreOpensAt : 500) || !(R.hill && R.hill.centreOpensAt);
    const flankIdxs = objs.map((_, i) => i).filter(i => i !== centreIdx);

    function nearestFlankFor(u) {
      let bi = -1, bd = Infinity;
      for (const i of flankIdxs) {
        const ob = objs[i];
        if (ob.owner === SIDE && ob.state === "held") continue;
        const d = dist(u.x, u.y, ob.x, ob.y);
        if (d < bd) { bd = d; bi = i; }
      }
      return bi;
    }
    function nearestContact(u, maxTiles) {
      let best = null, bd = Infinity;
      for (const c of contacts) {
        if (tick - c.lastTick > 2) continue;
        const d = dist(u.x, u.y, c.x, c.y);
        if (d < bd) { bd = d; best = c; }
      }
      return bd <= maxTiles * FP ? { c: best, d: bd } : null;
    }

    for (const u of alive) {
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const gun = spec.gun || {};
      const hpFrac = u.hp / u.maxHp;

      // --- artillery dodge ---
      let dodging = false;
      for (const inc of o.incoming || []) {
        if (inc.ticks <= 22 && dist(u.x, u.y, inc.x, inc.y) < FP * 3.6) {
          const away = angleTo(inc.x, inc.y, u.x, u.y) + 1024;
          const rad = (away / FULL) * 2 * Math.PI;
          const mv = driveToward(u, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, spec);
          order.steer = mv.steer; order.throttle = FP;
          dodging = true;
          break;
        }
      }

      // --- retreat / resupply triggers ---
      const needAmmo = (u.kind === "mbt" && u.ammo >= 0 && u.ammo <= 2) || (u.kind === "missile" && u.ammo === 0);
      const near = nearestContact(u, 40);
      if (hpFrac < 0.34 && near && near.d < (gun.maxRange || FP * 20) && u.kind !== "drone") {
        retreatUntil.set(u.id, tick + 70);
      }
      const retreating = needAmmo || tick < (retreatUntil.get(u.id) || 0);

      // --- movement by role ---
      if (!dodging && o.canMove) {
        if (retreating) {
          const mv = followField(u, spawnField, spec);
          if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; }
          else { order.throttle = 0; }
        } else if (u.kind === "drone") {
          // keep the nearest contact in sensor view from a safe standoff
          let gx, gy;
          const scoutClose = contacts.find(k => tick - k.lastTick <= 2 && ((k.kind === "scout" && dist(u.x, u.y, k.x, k.y) <= FP * 17) || (k.kind === "apc" && dist(u.x, u.y, k.x, k.y) <= FP * 15)));
          if (scoutClose && mbt) {
            // flee to a point behind the MBT (spawn side), not onto the MBT itself
            const fx = mbt.x + (spawnPt[0] - mbt.x) * 0.12, fy = mbt.y + (spawnPt[1] - mbt.y) * 0.12;
            const mv = driveToward(u, fx, fy, spec);
            order.steer = mv.steer; order.throttle = FP;
          } else if (near) {
            const c = near.c;
            // v7: an enemy missile carrier in range can snipe the drone and
            // blind the team; widen standoff and keep orbiting to break locks
            const want = c.kind === "mbt" || c.kind === "artillery" ? 13 : c.kind === "engineer" ? 16 : 23;
            const ang = angleTo(c.x, c.y, u.x, u.y);
            const rad = (ang / FULL) * 2 * Math.PI;
            gx = c.x + Math.cos(rad) * FP * want;
            gy = c.y + Math.sin(rad) * FP * want;
            // drift sideways so the picture keeps changing; flip sides vs
            // slow heavies (better lock geometry on a sitting APC/MBT),
            // steady offset vs fast kiters so we don't lose track or cross fire
            const scoutThreat = contacts.some(k => tick - k.lastTick <= 2 && k.kind === "scout" && dist(u.x, u.y, k.x, k.y) <= FP * 32);
            const heavy = c.kind === "apc" || c.kind === "artillery" || (c.kind === "mbt" && !scoutThreat);
            const dir = heavy ? ((tick >> 6) % 2 === 0 ? 1 : -1) : 1;
            gx += Math.cos(rad + Math.PI / 2) * FP * 4 * dir;
            gy += Math.sin(rad + Math.PI / 2) * FP * 4 * dir;
          } else if (centreIdx >= 0 && objs[centreIdx]) {
            gx = objs[centreIdx].x; gy = objs[centreIdx].y;
          } else { gx = enemySpawnPt[0]; gy = enemySpawnPt[1]; }
          const mv = driveToward(u, gx, gy, spec);
          order.steer = mv.steer;
          order.throttle = dist(u.x, u.y, gx, gy) < FP * 2 ? 0 : mv.throttle;
        } else if (u.kind === "scout") {
          const fi = nearestFlankFor(u);
          const centreFoeHeld = centreIdx >= 0 && objs[centreIdx] && objs[centreIdx].owner === 1 - SIDE;
          const contestCentre = centreFoeHeld && tick > 500 && hpFrac > 0.3 && (lateGame ? myScore <= foeScore : true);
          const engage = near && near.d < FP * 19;
          if (contestCentre) {
            // sit inside the centre radius on the far side from the enemy heavy: stops their scoring
            const ob = objs[centreIdx];
            const heavy = contacts.filter(c => tick - c.lastTick <= 2 && (c.kind === "mbt" || c.kind === "missile"))
              .sort((a, b) => dist(u.x, u.y, a.x, a.y) - dist(u.x, u.y, b.x, b.y))[0];
            let gx = ob.x, gy = ob.y;
            if (heavy) {
              const ang = angleTo(heavy.x, heavy.y, ob.x, ob.y);
              const rad = (ang / FULL) * 2 * Math.PI;
              gx = ob.x + Math.cos(rad) * ob.radius * 0.75;
              gy = ob.y + Math.sin(rad) * ob.radius * 0.75;
            }
            if (dist(u.x, u.y, gx, gy) < FP * 1.5) order.throttle = 0;
            else {
              const mv = driveToward(u, gx, gy, spec);
              order.steer = mv.steer; order.throttle = mv.throttle;
            }
          } else if (engage) {
            // kite: hold 15-17 tiles, strafe; brake at the fire moment
            if (u.reload <= 2 && focus && dist(u.x, u.y, focus.x, focus.y) <= (gun.maxRange || FP * 18)) {
              order.throttle = 0;
              const want = angleTo(u.x, u.y, focus.x, focus.y);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
            } else {
            const c = near.c;
            const dTiles = near.d / FP;
            const ang = angleTo(c.x, c.y, u.x, u.y);
            const rad = (ang / FULL) * 2 * Math.PI;
            const wantD = c.kind === "mbt" ? 17 : 15;
            const gx = c.x + Math.cos(rad) * FP * wantD + Math.cos(rad + Math.PI / 2) * FP * (dTiles < wantD ? 3 : 6);
            const gy = c.y + Math.sin(rad) * FP * wantD + Math.sin(rad + Math.PI / 2) * FP * (dTiles < wantD ? 3 : 6);
            const mv = driveToward(u, gx, gy, spec);
            order.steer = mv.steer; order.throttle = mv.throttle;
            }
          } else if (fi >= 0) {
            const mv = followField(u, fields[fi], spec);
            if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; } else order.throttle = 0;
          } else if (centreIdx >= 0 && centreOpen) {
            const mv = followField(u, fields[centreIdx], spec);
            if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; } else order.throttle = 0;
          } else order.throttle = 0;
        } else if (u.kind === "missile") {
          const tgt = contacts.find(c => c.id === missileTargetId);
          const threat = near && near.d < FP * 13;
          if (threat) {
            const mv = followField(u, spawnField, spec);
            if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; }
          } else if (tgt && tick - tgt.lastTick <= 40) {
            const dTiles = dist(u.x, u.y, tgt.x, tgt.y) / FP;
            if (dTiles > 32) {
              const mv = driveToward(u, tgt.x, tgt.y, spec);
              order.steer = mv.steer; order.throttle = mv.throttle;
            } else if (dTiles < 18) {
              const ang = angleTo(tgt.x, tgt.y, u.x, u.y);
              const rad = (ang / FULL) * 2 * Math.PI;
              const mv = driveToward(u, u.x + Math.cos(rad) * FP * 8, u.y + Math.sin(rad) * FP * 8, spec);
              order.steer = mv.steer; order.throttle = mv.throttle;
            } else order.throttle = 0;
          } else {
            // no lock target: sit on the nearest flank we don't hold (every hull scores),
            // staying within missile range of the centre fight when possible
            let gi = nearestFlankFor(u);
            if (gi >= 0 && fields[gi]) {
              const ob = objs[gi];
              if (dist(u.x, u.y, ob.x, ob.y) <= ob.radius * 0.8) order.throttle = 0;
              else {
                const mv = followField(u, fields[gi], spec);
                if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; } else order.throttle = 0;
              }
            } else {
              const anchor = mbt || u;
              const gx = anchor.x + (spawnPt[0] - anchor.x) * 0.18;
              const gy = anchor.y + (spawnPt[1] - anchor.y) * 0.18;
              if (dist(u.x, u.y, gx, gy) > FP * 3) {
                const mv = driveToward(u, gx, gy, spec);
                order.steer = mv.steer; order.throttle = mv.throttle;
              } else order.throttle = 0;
            }
          }
        } else if (u.kind === "mbt") {
          const engage = focus && dist(u.x, u.y, focus.x, focus.y) <= (gun.maxRange || FP * 30) * 1.05 && losClear(u.x, u.y, focus.x, focus.y);
          const onCentre = centreIdx >= 0 && objs[centreIdx] && dist(u.x, u.y, objs[centreIdx].x, objs[centreIdx].y) <= objs[centreIdx].radius;
          if (engage) {
            const dTiles = dist(u.x, u.y, focus.x, focus.y) / FP;
            const apcOnCentre = focus.kind === "apc" && centreIdx >= 0 && objs[centreIdx] && dist(focus.x, focus.y, objs[centreIdx].x, objs[centreIdx].y) <= objs[centreIdx].radius;
            if (apcOnCentre && dTiles > 13) {
              // close point-blank on the centre scorer: faster kill, body contests
              const mv = driveToward(u, focus.x, focus.y, spec);
              order.steer = mv.steer; order.throttle = mv.throttle;
            } else if (onCentre && dTiles * FP <= (gun.maxRange || FP * 30)) {
              order.throttle = 0;
              const want = angleTo(u.x, u.y, focus.x, focus.y);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
            } else if (dTiles > 25) {
              // close to the 19-25 band; never chase light kiters off the hill
              if ((focus.kind === "scout" || focus.kind === "drone") && (onCentre || dTiles > 28)) {
                order.throttle = 0;
                const want = angleTo(u.x, u.y, focus.x, focus.y);
                const d = angDiff(u.heading, want);
                order.steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
              } else {
                const mv = driveToward(u, focus.x, focus.y, spec);
                order.steer = mv.steer; order.throttle = mv.throttle;
              }
            } else if (dTiles < 14) {
              // back off slowly, front armor to the threat
              const want = angleTo(u.x, u.y, focus.x, focus.y);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
              order.throttle = (focus.kind === "mbt" && missile) ? 0 : (Math.abs(d) < 300 ? -Math.round(FP * 0.45) : 0);
            } else {
              // halt for zero dispersion vs slow targets; creep vs fast kiters
              const want = angleTo(u.x, u.y, focus.x, focus.y);
              const d = angDiff(u.heading, want);
              order.steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
              order.throttle = (focus.speed || 0) > FP * 0.55 ? Math.round(FP * 0.3) : 0;
            }
          } else if (focus && tick - focus.lastTick > 2 && tick - focus.lastTick < 120 && (o.smokes || []).some(s => dist(focus.x, focus.y, s.x, s.y) < s.radius + FP * 2)) {
            // target hid in smoke: sidestep to regain line of sight
            const ang = angleTo(u.x, u.y, focus.x, focus.y) + 1024;
            const rad = (ang / FULL) * 2 * Math.PI;
            const mv = driveToward(u, u.x + Math.cos(rad) * FP * 7, u.y + Math.sin(rad) * FP * 7, spec);
            order.steer = mv.steer; order.throttle = mv.throttle;
          } else {
            let gi = -1;
            if (centreIdx >= 0) gi = centreIdx; // race the centre from tick 0
            else gi = nearestFlankFor(u);
            if (gi >= 0 && fields[gi]) {
              const ob = objs[gi];
              const inside = dist(u.x, u.y, ob.x, ob.y) <= ob.radius * 0.85;
              if (inside && !focus) { order.throttle = 0; }
              else {
                const mv = followField(u, fields[gi], spec);
                if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; } else order.throttle = 0;
              }
            } else order.throttle = 0;
          }
        } else {
          // fallback for any other kind (apc/engineer/artillery if draft fell back)
          const gi = nearestFlankFor(u);
          if (gi >= 0 && fields[gi]) {
            const mv = followField(u, fields[gi], spec);
            if (mv) { order.steer = mv.steer; order.throttle = mv.throttle; } else order.throttle = 0;
          } else order.throttle = 0;
        }
      }

      // --- weapons ---
      if (u.kind === "missile") {
        const tgt = contacts.find(c => c.id === missileTargetId && tick - c.lastTick <= 2);
        if (tgt) {
          order.target = tgt.id;
          const d = dist(u.x, u.y, tgt.x, tgt.y);
          const lockNeed = gun.lockTicks || 50;
          if (u.lockTarget === tgt.id && u.lockTicks >= lockNeed && u.reload === 0 && u.ammo !== 0 &&
              d >= (gun.minRange || FP * 6) && d <= (gun.maxRange || FP * 40)) {
            order.fire = true;
          }
        }
      } else if (gun.mode === "direct" && anyFocus && tick - anyFocus.lastTick <= 20) {
        const age = tick - anyFocus.lastTick;
        const d = dist(u.x, u.y, anyFocus.x, anyFocus.y);
        const inRange = d <= (gun.maxRange || FP * 18);
        const [px, py] = predict(anyFocus, u.x, u.y, gun.shellSpeed, age, u.turret, spec.turretRate);
        order.aimAt = [px, py];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, px, py))) <= (gun.aimTolerance || 120);
        if (u.reload === 0 && aimed && inRange && losClear(u.x, u.y, px, py) && !laneBlocked(u, px, py, o.units)) {
          order.fire = true;
        }
        // secondary MG vs drones at close range
        if (spec.secondary && anyFocus.kind === "drone" && u.reload2 === 0 && d <= spec.secondary.maxRange) order.fire = true;
      } else if (gun.mode === "indirect") {
        // artillery fallback: shell the focus target's predicted position
        if (focus && u.reload === 0 && u.ammo !== 0) {
          const d = dist(u.x, u.y, focus.x, focus.y);
          if (d >= (gun.minRange || FP * 10) && d <= (gun.maxRange || FP * 60)) {
            const flight = 40 + d / FP; // ~2s + 0.05s/tile at 20Hz
            order.fire = [Math.round(focus.x + focus.vx * flight * 0.8), Math.round(focus.y + focus.vy * flight * 0.8)];
          }
        }
        if (spec.secondary && near && u.reload2 === 0 && near.d <= spec.secondary.maxRange) order.fire = true;
      } else if (spec.secondary && near && u.reload2 === 0 && near.d <= spec.secondary.maxRange) {
        order.fire = true;
      }

      if (u.blocked && o.canMove && !dodging) { order.throttle = -FP; order.steer = FP; }
      orders.push(order);
    }

    const out = { units: orders };
    if (tick % 200 === 0) out.say = "drone spots, missile locks, mbt holds the centre";
    return out;
  },
};
