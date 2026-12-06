// Rubik's Cube solver for make.fun "Build the best Rubik's Cube solver, 6 December 2026".
// One program answers 10 instances (i001..i010): reads /input/<id>/cube.txt (54-letter
// facelet string, Kociemba order U,R,F,D,L,B), writes /output/<id>/solution.txt.
// Method: Herbert Kociemba's two-phase algorithm, implemented from scratch here
// (cubie model, twist/flip/slice + corner/edge/slice coordinates, BFS pruning tables,
// iterative-deepening search), with three forward and three inverse frames and
// goal-side suffixes. Deterministic: node budgets only, never the clock.
// Node 22 runs this file as-is (plain JavaScript, no TypeScript-only syntax).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const TF = false;
const TIE = false;
const FAST = true;
const MEMO = true;
const SPLIT = 1 / 6;
const DEPTH = 12;
const FRAMES = 'six';
const RADIUS = 0;
const P2_SLACK = Infinity;
const SUFFIX = 0.25;
// --- Quarter-turn tables, derived from 3D geometry and verified against the published
// cubejs tables (all six faces match exactly). Convention: T.cp[to] is the source
// POSITION of the cubie that moves to `to`; T.co[to] its orientation delta there.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
// Compose tables: apply A then B. C.cp[to] = A.cp[B.cp[to]]; C.co[to] = (A.co[B.cp[to]] + B.co[to]) % 3.
function composeTables(A, B) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) { const s = B.cp[to]; cp[to] = A.cp[s]; co[to] = (A.co[s] + B.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const s = B.ep[to]; ep[to] = A.ep[s]; eo[to] = (A.eo[s] + B.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
// The 18 moves: m = face*3 + power (0 quarter, 1 half, 2 counter-quarter).
const MOVE = [];
for (let f = 0; f < 6; f++) {
  let t = BASIC[f];
  MOVE.push(t);
  t = composeTables(t, BASIC[f]); MOVE.push(t);
  t = composeTables(t, BASIC[f]); MOVE.push(t);
}
const CP = MOVE.map(m => m.cp), CO = MOVE.map(m => m.co), EP = MOVE.map(m => m.ep), EO = MOVE.map(m => m.eo);
const moveFace = (m) => (m / 3) | 0;
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const invMove = (m) => { const f = (m / 3) | 0, p = m % 3; return f * 3 + (p === 0 ? 2 : p === 2 ? 0 : 1); };

// --- Facelet maps (Kociemba order, faces U,R,F,D,L,B) ---
const fidx = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fidx('U', 9), fidx('R', 1), fidx('F', 3)], [fidx('U', 7), fidx('F', 1), fidx('L', 3)],
  [fidx('U', 1), fidx('L', 1), fidx('B', 3)], [fidx('U', 3), fidx('B', 1), fidx('R', 3)],
  [fidx('D', 3), fidx('F', 9), fidx('R', 7)], [fidx('D', 1), fidx('L', 9), fidx('F', 7)],
  [fidx('D', 7), fidx('B', 9), fidx('L', 7)], [fidx('D', 9), fidx('R', 9), fidx('B', 7)],
];
const EDGE_FACELET = [
  [fidx('U', 6), fidx('R', 2)], [fidx('U', 8), fidx('F', 2)], [fidx('U', 4), fidx('L', 2)], [fidx('U', 2), fidx('B', 2)],
  [fidx('D', 6), fidx('R', 8)], [fidx('D', 2), fidx('F', 8)], [fidx('D', 4), fidx('L', 8)], [fidx('D', 8), fidx('B', 8)],
  [fidx('F', 6), fidx('R', 4)], [fidx('F', 4), fidx('L', 6)], [fidx('B', 6), fidx('L', 4)], [fidx('B', 4), fidx('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// --- Cube state: cp/co (8 corners), ep/eo (12 edges) ---
function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) { return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() }; }
function applyMove(c, m) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const mcp = CP[m], mco = CO[m], mep = EP[m], meo = EO[m];
  for (let to = 0; to < 8; to++) { const s = mcp[to]; cp[to] = c.cp[s]; co[to] = (c.co[s] + mco[to]) % 3; }
  for (let to = 0; to < 12; to++) { const s = mep[to]; ep[to] = c.ep[s]; eo[to] = (c.eo[s] + meo[to]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}
function applyMoves(c, moves) { for (const m of moves) applyMove(c, m); return c; }
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j; c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j; c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}
function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const mm = /^([URFDLB])([2']?)$/.exec(tok);
    if (mm === null) return null;
    out.push(FACES.indexOf(mm[1]) * 3 + (mm[2] === '' ? 0 : mm[2] === '2' ? 1 : 2));
  }
  return out;
}

// ---------- combinatorics ----------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) { CNK.push(new Array(13).fill(0)); for (let k = 0; k <= n; k++) CNK[n][k] = k === 0 || k === n ? 1 : CNK[n - 1][k - 1] + CNK[n - 1][k]; }
function permRankOriginal(p) {
  const n = p.length; let rank = 0; const used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) { let c = 0; for (let v = 0; v < p[i]; v++) if (!used[v]) c++; rank += c * FACT[n - 1 - i]; used[p[i]] = true; }
  return rank;
}
const POPCOUNT = Uint8Array.from({length: 256}, (_, value) => {
  let count = 0;
  for (let bits = value; bits; bits &= bits - 1) count++;
  return count;
});
function permRankFast(p) {
  let available = (1 << p.length) - 1;
  let rank = 0;
  for (let i = 0; i < p.length; i++) {
    const bit = 1 << p[i];
    rank = rank * (p.length - i) + POPCOUNT[available & (bit - 1)];
    available ^= bit;
  }
  return rank;
}
const permRank = FAST ? permRankFast : permRankOriginal;
function permUnrank(rank, n) {
  const avail = []; for (let v = 0; v < n; v++) avail.push(v);
  const p = new Array(n);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; const idx = (rank / f) | 0; rank -= idx * f; p[i] = avail.splice(idx, 1)[0]; }
  return p;
}
// Rank of 4 sorted positions (0..11) among 12 slots, reversed so home slots {8,9,10,11} rank 0.
function sliceRankOfSlots(s) {
  let rank = 0;
  for (let i = 0; i < 4; i++) rank += CNK[11 - s[3 - i]][i + 1];
  return rank;
}
function sliceSlotsOfRank(rank) {
  const q = new Array(4);
  for (let i = 3; i >= 0; i--) { let n = i; while (CNK[n + 1][i + 1] <= rank) n++; q[i] = n; rank -= CNK[n][i + 1]; }
  const s = new Array(4);
  for (let i = 0; i < 4; i++) s[3 - i] = 11 - q[i];
  return s;
}
function sliceOfEp(ep) {
  const s = [];
  for (let p = 0; p < 12; p++) if (ep[p] >= 8) s.push(p);
  return sliceRankOfSlots(s);
}
function epOfSliceRank(rank) {
  const s = sliceSlotsOfRank(rank);
  const ep = new Array(12); let next = 0;
  for (let p = 0; p < 12; p++) { if (s.includes(p)) ep[p] = 8 + s.indexOf(p); else ep[p] = next++; }
  return ep;
}
// ---------- coordinates ----------
function twistOf(co) { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + co[i]; return t; }
function coOfTwist(t) {
  const co = new Array(8); let sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; sum += co[i]; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipOf(eo) { let f = 0; for (let i = 10; i >= 0; i--) f = f * 2 + eo[i]; return f; }
function eoOfFlip(f) {
  const eo = new Array(12); let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = f % 2; f = (f / 2) | 0; sum += eo[i]; }
  eo[11] = sum % 2;
  return eo;
}
function coordsOf(c) {
  return {
    tw: twistOf(c.co), fl: flipOf(c.eo), sl: sliceOfEp(c.ep),
    cp: permRank(c.cp), ep: permRank(c.ep.slice(0, 8)), sp: permRank(c.ep.slice(8, 12).map(v => v - 8)),
  };
}
// ---------- coordinate move tables (built once at startup) ----------
const TWIST_N = 2187, FLIP_N = 2048, SLICE_N = 495, CP_N = 40320, EP_N = 40320, SP_N = 24;
const twistMove = new Int16Array(TWIST_N * 18);
const flipMove = new Int16Array(FLIP_N * 18);
const sliceMove = new Int16Array(SLICE_N * 18);
const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U,U2,U',D,D2,D',R2,L2,F2,B2
const cpMove = new Int32Array(CP_N * 10); // ranks reach 40319 > Int16 max 32767
const epMove = new Int32Array(EP_N * 10); // (same)
const spMove = new Int16Array(SP_N * 10);
function buildCoordTables() {
  for (let tw = 0; tw < TWIST_N; tw++) {
    const co = coOfTwist(tw);
    for (let m = 0; m < 18; m++) {
      const nc = new Array(8);
      for (let to = 0; to < 8; to++) nc[to] = (co[CP[m][to]] + CO[m][to]) % 3;
      twistMove[tw * 18 + m] = twistOf(nc);
    }
  }
  for (let fl = 0; fl < FLIP_N; fl++) {
    const eo = eoOfFlip(fl);
    for (let m = 0; m < 18; m++) {
      const ne = new Array(12);
      for (let to = 0; to < 12; to++) ne[to] = (eo[EP[m][to]] + EO[m][to]) % 2;
      flipMove[fl * 18 + m] = flipOf(ne);
    }
  }
  for (let sl = 0; sl < SLICE_N; sl++) {
    const ep = epOfSliceRank(sl);
    for (let m = 0; m < 18; m++) {
      const ne = new Array(12);
      for (let to = 0; to < 12; to++) ne[to] = ep[EP[m][to]];
      sliceMove[sl * 18 + m] = sliceOfEp(ne);
    }
  }
  for (let cp = 0; cp < CP_N; cp++) {
    const p = permUnrank(cp, 8);
    for (let pi = 0; pi < 10; pi++) {
      const m = P2[pi];
      const np = new Array(8);
      for (let to = 0; to < 8; to++) np[to] = p[CP[m][to]];
      cpMove[cp * 10 + pi] = permRank(np);
    }
  }
  for (let ep = 0; ep < EP_N; ep++) {
    const e = permUnrank(ep, 8);
    const full = e.concat([8, 9, 10, 11]);
    for (let pi = 0; pi < 10; pi++) {
      const m = P2[pi];
      const ne = new Array(8);
      for (let to = 0; to < 8; to++) ne[to] = full[EP[m][to]];
      epMove[ep * 10 + pi] = permRank(ne);
    }
  }
  for (let sp = 0; sp < SP_N; sp++) {
    const s = permUnrank(sp, 4);
    const full = [0, 1, 2, 3, 4, 5, 6, 7].concat(s.map(v => v + 8));
    for (let pi = 0; pi < 10; pi++) {
      const m = P2[pi];
      const ne = new Array(4);
      for (let to = 0; to < 4; to++) ne[to] = full[EP[m][8 + to]] - 8;
      spMove[sp * 10 + pi] = permRank(ne);
    }
  }
}
// ---------- pruning tables (BFS from solved, built once at startup) ----------
let prunTS, prunFS, prunTF, prunCPSP, prunEPSP;
function bfsPair(nA, nB, nMoves, moveA, moveB) {
  const table = new Int8Array(nA * nB).fill(-1);
  const q = new Int32Array(nA * nB);
  let qh = 0, qt = 0;
  table[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const idx = q[qh++]; const d = table[idx];
    const a = (idx / nB) | 0, b = idx % nB;
    const ab = a * nMoves, bb = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ni = moveA[ab + m] * nB + moveB[bb + m];
      if (table[ni] === -1) { table[ni] = d + 1; q[qt++] = ni; }
    }
  }
  return table;
}
function buildPruneTables() {
  prunTS = bfsPair(TWIST_N, SLICE_N, 18, twistMove, sliceMove);
  prunFS = bfsPair(FLIP_N, SLICE_N, 18, flipMove, sliceMove);
  if (TF) prunTF = bfsPair(TWIST_N, FLIP_N, 18, twistMove, flipMove);
  prunCPSP = bfsPair(CP_N, SP_N, 10, cpMove, spMove);
  prunEPSP = bfsPair(EP_N, SP_N, 10, epMove, spMove);
  if (RADIUS) buildNearG1();
}

let nearKeys, nearDistances, nearMask;
function nearSlot(key) {
  let slot = Math.imul(key ^ (key >>> 16), 0x85ebca6b) & nearMask;
  while (nearKeys[slot] && nearKeys[slot] !== key + 1) slot = (slot + 1) & nearMask;
  return slot;
}
function buildNearG1() {
  nearMask = (1 << (RADIUS === 6 ? 22 : 19)) - 1;
  nearKeys = new Uint32Array(nearMask + 1);
  nearDistances = new Uint8Array(nearMask + 1);
  const queue = new Uint32Array(nearMask + 1);
  nearKeys[0] = 1;
  let tail = 1;
  let layerEnd = 1;
  for (let depth = 1, head = 0; depth <= RADIUS; depth++, layerEnd = tail) {
    for (; head < layerEnd; head++) {
      const key = queue[head];
      const slice = key % SLICE_N;
      const pair = Math.floor(key / SLICE_N);
      const flip = pair % FLIP_N;
      const twist = pair >>> 11;
      for (let move = 0; move < 18; move++) {
        const next = (twistMove[twist * 18 + move] * FLIP_N + flipMove[flip * 18 + move]) * SLICE_N + sliceMove[slice * 18 + move];
        const slot = nearSlot(next);
        if (nearKeys[slot]) continue;
        if (tail > nearMask / 2) throw new Error('near-G1 table capacity exceeded');
        nearKeys[slot] = next + 1;
        nearDistances[slot] = depth;
        queue[tail++] = next;
      }
    }
  }
}

// ---------- search ----------
const BUDGET = Symbol('budget');
let nodes = 0, nodeLimit = 0;
let best = null, bestLen = Infinity; // best solution (original frame) found for current cube
let tried2 = new Map(); // phase-2 state key -> largest phase-2 bound proven impossible
function checkBudget() { if (nodes > nodeLimit) throw BUDGET; }
function isOpposite(f1, f2) { return (f1 < 3 && f2 === f1 + 3) || (f2 < 3 && f1 === f2 + 3); }
function h1of(tw, fl, sl, remaining = Infinity) {
  const a = prunTS[tw * 495 + sl], b = prunFS[fl * 495 + sl];
  let bound = a > b ? a : b;
  if (TF) bound = Math.max(bound, prunTF[tw * FLIP_N + fl]);
  if (!RADIUS || bound > RADIUS || bound > remaining) return bound;
  const slot = nearSlot((tw * FLIP_N + fl) * SLICE_N + sl);
  return nearKeys[slot] ? nearDistances[slot] : RADIUS + 1;
}
function h2of(cp, ep, sp) {
  const a = prunCPSP[cp * 24 + sp], b = prunEPSP[ep * 24 + sp];
  return a > b ? a : b;
}
// Phase-2 DFS (10 moves). Returns move list or null. Throws BUDGET.
// Candidate lists use preallocated scratch buffers (one slot per depth) instead of
// per-node array allocation: the DFS visits millions of nodes and allocation dominates.
const S2N = 10, S2D = 32;
const s2h = new Int32Array(S2D * S2N), s2pi = new Int32Array(S2D * S2N);
const s2cp = new Int32Array(S2D * S2N), s2ep = new Int32Array(S2D * S2N), s2sp = new Int32Array(S2D * S2N);
function dfs2(cp, ep, sp, depth, maxDepth, path, prevFace) {
  nodes++; checkBudget();
  const h = h2of(cp, ep, sp);
  if (depth + h > maxDepth) return null;
  if (h === 0) return path.slice();
  const base = depth * S2N;
  let n = 0;
  for (let pi = 0; pi < 10; pi++) {
    const m = P2[pi], f = moveFace(m);
    if (f === prevFace) continue;
    if (prevFace >= 0 && isOpposite(f, prevFace) && f < prevFace) continue;
    const ncp = cpMove[cp * 10 + pi], nep = epMove[ep * 10 + pi], nsp = spMove[sp * 10 + pi];
    const nh = h2of(ncp, nep, nsp);
    if (depth + 1 + nh > maxDepth) continue;
    s2h[base + n] = nh; s2pi[base + n] = pi; s2cp[base + n] = ncp; s2ep[base + n] = nep; s2sp[base + n] = nsp; n++;
  }
  for (let i = 1; i < n; i++) { // insertion sort by heuristic (n <= 10)
    const hh = s2h[base + i], pp = s2pi[base + i], cc = s2cp[base + i], ee = s2ep[base + i], ss = s2sp[base + i];
    let j = i - 1;
    while (j >= 0 && s2h[base + j] > hh) {
      s2h[base + j + 1] = s2h[base + j]; s2pi[base + j + 1] = s2pi[base + j]; s2cp[base + j + 1] = s2cp[base + j]; s2ep[base + j + 1] = s2ep[base + j]; s2sp[base + j + 1] = s2sp[base + j];
      j--;
    }
    s2h[base + j + 1] = hh; s2pi[base + j + 1] = pp; s2cp[base + j + 1] = cc; s2ep[base + j + 1] = ee; s2sp[base + j + 1] = ss;
  }
  for (let k = 0; k < n; k++) {
    const pi = s2pi[base + k];
    path.push(P2[pi]);
    const r = dfs2(s2cp[base + k], s2ep[base + k], s2sp[base + k], depth + 1, maxDepth, path, moveFace(P2[pi]));
    if (r) return r;
    path.pop();
  }
  return null;
}
function solvePhase2(cp, ep, sp, maxD2) {
  const h = h2of(cp, ep, sp);
  for (let d = h; d <= maxD2; d++) {
    const r = dfs2(cp, ep, sp, 0, d, [], -1);
    if (r) return r;
  }
  return null;
}
// Phase-1 DFS (18 moves). onSolved(path1, depth1) -> true to stop the whole search.
// Same preallocated-scratch design as dfs2 (one slot per depth, <= 12).
const S1N = 18, S1D = 16;
const s1h = new Int32Array(S1D * S1N), s1m = new Int32Array(S1D * S1N);
const s1tw = new Int32Array(S1D * S1N), s1fl = new Int32Array(S1D * S1N), s1sl = new Int32Array(S1D * S1N);
function dfs1(tw, fl, sl, depth, maxDepth, path, prevFace, onSolved, knownH) {
  nodes++; checkBudget();
  const h = FAST ? knownH : h1of(tw, fl, sl);
  if (depth + h > maxDepth) return false;
  if (h === 0) {
    if (onSolved(path, depth)) return true;
  }
  if (FAST && depth === maxDepth) return false;
  const base = depth * S1N;
  let n = 0;
  for (let m = 0; m < 18; m++) {
    const f = moveFace(m);
    if (f === prevFace) continue;
    if (prevFace >= 0 && isOpposite(f, prevFace) && f < prevFace) continue;
    const ntw = twistMove[tw * 18 + m], nfl = flipMove[fl * 18 + m], nsl = sliceMove[sl * 18 + m];
    const nh = h1of(ntw, nfl, nsl, maxDepth - depth - 1);
    if (depth + 1 + nh > maxDepth) continue;
    const order = TIE ? nh * 16 + Math.min(prunTS[ntw * 495 + nsl], prunFS[nfl * 495 + nsl]) : nh;
    s1h[base + n] = order; s1m[base + n] = m; s1tw[base + n] = ntw; s1fl[base + n] = nfl; s1sl[base + n] = nsl; n++;
  }
  for (let i = 1; i < n; i++) { // insertion sort by heuristic (n <= 18)
    const hh = s1h[base + i], mm = s1m[base + i], tt = s1tw[base + i], ff = s1fl[base + i], ss = s1sl[base + i];
    let j = i - 1;
    while (j >= 0 && s1h[base + j] > hh) {
      s1h[base + j + 1] = s1h[base + j]; s1m[base + j + 1] = s1m[base + j]; s1tw[base + j + 1] = s1tw[base + j]; s1fl[base + j + 1] = s1fl[base + j]; s1sl[base + j + 1] = s1sl[base + j];
      j--;
    }
    s1h[base + j + 1] = hh; s1m[base + j + 1] = mm; s1tw[base + j + 1] = tt; s1fl[base + j + 1] = ff; s1sl[base + j + 1] = ss;
  }
  for (let k = 0; k < n; k++) {
    const m = s1m[base + k];
    path.push(m);
    const known = TIE ? s1h[base + k] >>> 4 : s1h[base + k];
    if (dfs1(s1tw[base + k], s1fl[base + k], s1sl[base + k], depth + 1, maxDepth, path, moveFace(m), onSolved, known)) return true;
    path.pop();
  }
  return false;
}
// Search one orientation (cube already transformed). mapFn maps a solution of this
// cube back to a solution of the original cube; extra = length added by mapFn (0 or 1).
// capTotal = max accepted final length. Updates module best/bestLen. Throws BUDGET.
function searchOrientation(cube, mapFn, extra, capTotal) {
  const init = coordsOf(cube);
  const h1 = h1of(init.tw, init.fl, init.sl);
  for (let d1 = h1; d1 <= DEPTH; d1++) {
    if (d1 + extra >= bestLen || d1 + extra > capTotal) break;
    const stop = dfs1(init.tw, init.fl, init.sl, 0, d1, [], -1, (path1, depth1) => {
      const c2 = cloneCube(cube); applyMoves(c2, path1);
      const k2 = coordsOf(c2);
      const key = (k2.cp * 40320 + k2.ep) * 24 + k2.sp;
      const prevD = tried2.get(key);
      let maxD2 = Math.min(capTotal - depth1 - extra, bestLen - 1 - depth1 - extra);
      if (best && Number.isFinite(P2_SLACK)) maxD2 = Math.min(maxD2, h2of(k2.cp, k2.ep, k2.sp) + P2_SLACK);
      if (maxD2 < 0) return false;
      if (MEMO) {
        if (prevD !== undefined && prevD >= maxD2) return false;
      } else {
        if (prevD !== undefined && prevD <= depth1) return false;
        tried2.set(key, depth1);
      }
      const sol2 = solvePhase2(k2.cp, k2.ep, k2.sp, maxD2);
      if (MEMO) tried2.set(key, sol2 ? sol2.length - 1 : maxD2);
      if (sol2) {
        const total = mapFn(path1.concat(sol2));
        if (total.length < bestLen) { best = total; bestLen = total.length; }
        if (bestLen <= 14) return true; // par >= 14, so this is a guaranteed 1000-point solution
      }
      return false;
    }, h1);
    if (stop || bestLen <= 14) break;
  }
}
// ---------- whole-cube rotations ----------
// A rotation relabels the faces, so the rotated cube's centres no longer read U/R/F/D/L/B.
// Parsing its facelet string with the standard scheme would read corner/edge orientations
// against the WRONG U/D axis (the 'U'/'D' colours are no longer on the U/D faces), and the
// search would then "solve" a state that is not the cube. So rotateCube relabels the colours
// by the rotation's face map first (the colour of the face that was f becomes the name of the
// face it rotated to), and only then parses with the standard fromFacelets.
// Facelet position (x,y,z), each in {-1,0,1}, for face f (0..5 = U,R,F,D,L,B), row r, col c (0-based).
function faceletPos(f, r, c) {
  switch (f) {
    case 0: return [c - 1, 1, r - 1];
    case 1: return [1, 1 - r, 1 - c];
    case 2: return [c - 1, 1 - r, 1];
    case 3: return [c - 1, -1, 1 - r];
    case 4: return [-1, 1 - r, c - 1];
    default: return [1 - c, 1 - r, -1];
  }
}
const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function faceOfNormal(n) { for (let f = 0; f < 6; f++) if (NORMALS[f][0] === n[0] && NORMALS[f][1] === n[1] && NORMALS[f][2] === n[2]) return f; return -1; }
function posToRC(f, p) {
  switch (f) {
    case 0: return [p[2] + 1, p[0] + 1];
    case 1: return [1 - p[1], 1 - p[2]];
    case 2: return [1 - p[1], p[0] + 1];
    case 3: return [1 - p[2], p[0] + 1];
    case 4: return [1 - p[1], p[2] + 1];
    default: return [1 - p[1], 1 - p[0]];
  }
}
function matVec(R, v) {
  return [
    R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
    R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
    R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
  ];
}
function cross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
// All 24 rotation matrices (columns = images of e1, e2, e3), each with its facelet
// permutation and its move-conjugation map.
const ROTATIONS = [];
{
  const AXES = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
  for (const a of AXES) for (const b of AXES) {
    if (a[0] * b[0] + a[1] * b[1] + a[2] * b[2] !== 0) continue; // must be perpendicular
    const c = cross(a, b);
    const R = [[a[0], b[0], c[0]], [a[1], b[1], c[1]], [a[2], b[2], c[2]]];
    const perm = new Array(54);
    for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let cc = 0; cc < 3; cc++) {
      const p = faceletPos(f, r, cc), n = NORMALS[f];
      const p2 = matVec(R, p), n2 = matVec(R, n);
      const f2 = faceOfNormal(n2), rc = posToRC(f2, p2);
      perm[f2 * 9 + rc[0] * 3 + rc[1]] = f * 9 + r * 3 + cc;
    }
    // invFace[f'] = original face whose normal R maps to normal(f').
    const invFace = new Array(6);
    for (let f2 = 0; f2 < 6; f2++) {
      // R^T(n') = (dot(R(e1),n'), dot(R(e2),n'), dot(R(e3),n'))
      const n = NORMALS[f2];
      const v = [a[0] * n[0] + a[1] * n[1] + a[2] * n[2], b[0] * n[0] + b[1] * n[1] + b[2] * n[2], c[0] * n[0] + c[1] * n[1] + c[2] * n[2]];
      invFace[f2] = faceOfNormal(v);
    }
    const conj = new Array(18);
    for (let m = 0; m < 18; m++) conj[m] = invFace[(m / 3) | 0] * 3 + (m % 3);
    // faceMap[f] = face that f rotates to; colorMap relabels the colour of face f
    // to the name of the face it rotated to.
    const faceMap = new Array(6);
    for (let f = 0; f < 6; f++) faceMap[f] = faceOfNormal(matVec(R, NORMALS[f]));
    const colorMap = {};
    for (let f = 0; f < 6; f++) colorMap[FACES[f]] = FACES[faceMap[f]];
    ROTATIONS.push({ perm, conj, colorMap });
  }
}
function rotateCube(cube, rot) {
  const s = toFacelets(cube);
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = rot.colorMap[s[rot.perm[i]]];
  return fromFacelets(out.join(''));
}
function invertCube(cube) {
  const inverse = cloneCube(cube);
  for (let i = 0; i < 8; i++) {
    inverse.cp[cube.cp[i]] = i;
    inverse.co[cube.cp[i]] = (3 - cube.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inverse.ep[cube.ep[i]] = i;
    inverse.eo[cube.ep[i]] = cube.eo[i];
  }
  return inverse;
}
function invertMoves(moves) {
  return moves.reverse().map(move => move + 2 - 2 * (move % 3));
}
const AXIS_FRAMES = [...new Map(ROTATIONS.slice().reverse().map(rot => [moveFace(rot.conj[0]) % 3, rot])).values()];
const FORWARD_AXIS_FRAMES = [ROTATIONS[0], ...AXIS_FRAMES.filter(rot => moveFace(rot.conj[0]) % 3 !== 0)];
const TWELVE_FORWARD = [...FORWARD_AXIS_FRAMES, ...FORWARD_AXIS_FRAMES.map(rot =>
  ROTATIONS.find(candidate => moveFace(candidate.conj[0]) === (moveFace(rot.conj[0]) + 3) % 6))];
// ---------- per-cube driver ----------
function solveCube(cube, budget) {
  best = null; bestLen = Infinity; tried2 = new Map();
  const base = nodes;
  const limitB = base + Math.floor(budget * (1 - SUFFIX));
  const limitA = base + Math.floor((limitB - base) * SPLIT);
  const limitC = base + budget;
  const ident = (sol) => sol;
  try {
    nodeLimit = limitA;
    searchOrientation(cube, ident, 0, 22);
  } catch (e) { if (e !== BUDGET) throw e; }
  if (bestLen <= 14) return best;
  const frames = FRAMES === 'six' ? [...FORWARD_AXIS_FRAMES, ...AXIS_FRAMES]
    : FRAMES === 'twelve' ? [...TWELVE_FORWARD, ...TWELVE_FORWARD] : ROTATIONS;
  for (let oi = 1; SPLIT < 1 && oi < frames.length && bestLen > 14 && nodes < limitB; oi++) {
    const rot = frames[oi];
    const inverse = (FRAMES === 'six' && oi >= 3) || (FRAMES === 'twelve' && oi >= 6);
    const rcube = rotateCube(inverse ? invertCube(cube) : cube, rot);
    const slice = Math.ceil((limitB - nodes) / (frames.length - oi));
    nodeLimit = Math.min(nodes + Math.max(slice, 0), limitB);
    try {
      searchOrientation(rcube, (sol) => {
        const mapped = sol.map(m => rot.conj[m]);
        return inverse ? invertMoves(mapped) : mapped;
      }, 0, 22);
    } catch (e) { if (e !== BUDGET) throw e; }
  }
  if (bestLen <= 14) return best;
  if (SUFFIX) {
    const roots = FORWARD_AXIS_FRAMES.flatMap(rot => {
      const rcube = rotateCube(cube, rot);
      return MOVE.flatMap((table, move) => {
        if (P2.includes(move)) return [];
        const root = composeTables(table, rcube);
        const bound = h1of(twistOf(root.co), flipOf(root.eo), sliceOfEp(root.ep));
        return [{ root, move, rot, bound }];
      }).sort((left, right) => left.bound - right.bound).slice(0, 2);
    }).sort((left, right) => left.bound - right.bound);
    for (let index = 0; index < roots.length && bestLen > 14 && nodes < limitC; index++) {
      const { root, move, rot } = roots[index];
      nodeLimit = nodes + Math.ceil((limitC - nodes) / (roots.length - index));
      try {
        searchOrientation(root, sol => sol.concat(move).map(turn => rot.conj[turn]), 1, 22);
      } catch (error) { if (error !== BUDGET) throw error; }
    }
  }
  if (!best) {
    nodeLimit = limitC;
    try {
      searchOrientation(cube, ident, 0, 28);
    } catch (e) { if (e !== BUDGET) throw e; }
  }
  return best;
}

// ---------- driver ----------
const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
// Total node budget for the whole group; no wall-clock reads.
const TOTAL_BUDGET = Number(process.env.MAKEFUN_TOTAL_BUDGET ?? '75000000');
function main() {
  buildCoordTables();
  buildPruneTables();
  const ids = readdirSync(INPUT_DIR, { withFileTypes: true })
    .filter((d) => d.isDirectory())
    .map((d) => d.name)
    .sort();
  let remaining = TOTAL_BUDGET;
  for (let k = 0; k < ids.length; k++) {
    const id = ids[k];
    const cube = fromFacelets(readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim());
    let moves = [];
    if (cube) {
      const budget = Math.max(1, Math.floor(remaining / (ids.length - k)));
      const spent0 = nodes;
      try {
        moves = solveCube(cube, budget) ?? [];
      } catch (e) {
        moves = best ?? [];
      }
      remaining -= (nodes - spent0);
      if (remaining < 0) remaining = 0;
    }
    mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
    writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), moves.length ? moves.map(moveName).join(' ') + '\n' : '');
  }
}
main();
