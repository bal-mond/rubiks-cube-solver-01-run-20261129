// Rubik's Cube solver, written from scratch on Herbert Kociemba's two-phase
// algorithm (as described in his Cube Explorer documentation).
//
// Design:
//   * Cubie model: corner/edge permutation + orientation, in Kociemba's
//     facelet order (U,R,F,D,L,B). The face-turn tables and the facelet
//     layout are the competition's stated interface (kit cube.mjs); the
//     solver itself - coordinates, move tables, pruning tables, search -
//     is built here from the algorithm, not copied from any solver.
//   * Phase 1 coordinates: corner twist (3^7), edge flip (2^11) and the
//     UD-slice coordinate (C(12,4)). Pruning tables slice x twist,
//     slice x flip and twist x flip, built by BFS at startup.
//   * Phase 2 coordinates: corner permutation (8!), permutation of the 8
//     non-slice edges (8!) and slice-edge permutation (4!), with pruning
//     tables slice x corner-perm and slice x edge-perm, also BFS-built.
//   * Search: IDA* over phase 1 (18 moves, same-face and commuting
//     opposite-face pruning), enumerating many phase-1 solutions up to
//     depth 14; every phase-1 solution is completed by an IDA* phase-2
//     search (10 moves) and the shortest total solution wins.
//   * Determinism: every search is bounded by FIXED NODE COUNTS, never by
//     the wall clock. No Date, no Math.random, no environment reads affect
//     the result, so two executions write byte-identical outputs.
//   * Every solution is verified by replaying it on the cubie model before
//     it is written out.
//
// Run locally:  MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
// (plain JavaScript inside a .ts file: Node 22 type-stripping runs it as is.)

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// Set true only while developing locally (prints per-cube lengths and node
// counts to stderr). The shipped file runs with this false.
const DEBUG = false;

// ---------------------------------------------------------------------------
// Cube model. Faces U R F D L B (indices 0..5); corners URF UFL ULB UBR DFR
// DLF DBL DRB (0..7); edges UR UF UL UB DR DF DL DB FR FL BL BR (0..11).
// A move is face*3+power: power 0 quarter turn, 1 half turn, 2 counter turn.
// A cubie transform T applied to a state S gives S' with
//   S'.cp[to] = S.cp[T.cp[to]],  S'.co[to] = (S.co[T.cp[to]] + T.co[to]) % 3
// and the same for edges (orientation mod 2).
// ---------------------------------------------------------------------------
const FACES = 'URFDLB';
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U,R,F,D,L,B

// The six clockwise quarter turns (cubie permutation + orientation change).
const BASIC_CP = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const BASIC_CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const BASIC_EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const BASIC_EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

// Compose two cubie transforms: apply A, then B.
function composeMove(A, B) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    const f = B.cp[to];
    cp[to] = A.cp[f];
    co[to] = (A.co[f] + B.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const f = B.ep[to];
    ep[to] = A.ep[f];
    eo[to] = A.eo[f] ^ B.eo[to];
  }
  return { cp, co, ep, eo };
}

// The 18 moves: for each face, quarter, half, counter-quarter turn.
const MOVES = [];
for (let f = 0; f < 6; f++) {
  const b = { cp: BASIC_CP[f], co: BASIC_CO[f], ep: BASIC_EP[f], eo: BASIC_EO[f] };
  const b2 = composeMove(b, b);
  MOVES.push(b, b2, composeMove(b2, b));
}

// Phase-2 moves only: U/D any turn, R/L/F/B half turns.
// (indices into MOVES: U=0,1,2  D=9,10,11  R2=4  F2=7  L2=13  B2=16)
const P2 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------------------
// Facelet string <-> cubie state. Facelet positions are Kociemba's net:
// faces U,R,F,D,L,B in order, 9 facelets each, row by row.
// ---------------------------------------------------------------------------
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function cubeFromFacelets(s) {
  if (typeof s !== 'string' || s.length !== 54) return null;
  for (let i = 0; i < 54; i++) if (FACES.indexOf(s[i]) < 0) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const seenC = new Array(8).fill(false);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const c0 = s[CORNER_FACELET[i][ori]];
    const c1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const c2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    let j = -1;
    for (let k = 0; k < 8; k++) {
      const cc = CORNER_COLOR[k];
      if (cc[0] === c0 && cc[1] === c1 && cc[2] === c2) { j = k; break; }
    }
    if (j < 0 || seenC[j]) return null;
    seenC[j] = true;
    cp[i] = j;
    co[i] = ori;
  }
  const seenE = new Array(12).fill(false);
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = -1;
    let o = 0;
    for (let k = 0; k < 12; k++) {
      const ec = EDGE_COLOR[k];
      if (ec[0] === a && ec[1] === b) { j = k; break; }
    }
    if (j < 0) {
      for (let k = 0; k < 12; k++) {
        const ec = EDGE_COLOR[k];
        if (ec[0] === b && ec[1] === a) { j = k; o = 1; break; }
      }
    }
    if (j < 0 || seenE[j]) return null;
    seenE[j] = true;
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

function applyMove(c, m) {
  const M = MOVES[m];
  const ncp = new Array(8);
  const nco = new Array(8);
  const nep = new Array(12);
  const neo = new Array(12);
  for (let to = 0; to < 8; to++) {
    const f = M.cp[to];
    ncp[to] = c.cp[f];
    nco[to] = (c.co[f] + M.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const f = M.ep[to];
    nep[to] = c.ep[f];
    neo[to] = c.eo[f] ^ M.eo[to];
  }
  c.cp = ncp;
  c.co = nco;
  c.ep = nep;
  c.eo = neo;
}

function cubeSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---------------------------------------------------------------------------
// Coordinates. Twist: co[0..6] as a base-3 number (co[7] follows from the
// twist sum being 0 mod 3). Flip: eo[0..10] as bits (eo[11] follows from
// the flip sum being even). Slice: the 4 positions holding slice edges
// (FR,FL,BL,BR), ranked colexicographically with binomial coefficients.
// Permutations (corners, the 8 non-slice edges, the 4 slice edges) use the
// factorial number system (Lehmer code).
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push(new Array(13).fill(0));
  for (let k = 0; k <= n; k++) CNK[n][k] = (k === 0 || k === n) ? 1 : CNK[n - 1][k - 1] + CNK[n - 1][k];
}
const cnk = (n, k) => (k < 0 || k > n || n < 0 ? 0 : CNK[n][k]);

function twistOf(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function twistToCo(t, co) {
  let s = 0;
  for (let i = 0; i < 7; i++) {
    co[i] = t % 3;
    s += co[i];
    t = (t / 3) | 0;
  }
  co[7] = (3 - (s % 3)) % 3;
}
function flipOf(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function flipToEo(f, eo) {
  let s = 0;
  for (let i = 0; i < 11; i++) {
    eo[i] = f & 1;
    s += eo[i];
    f >>= 1;
  }
  eo[11] = s & 1;
}
function sliceOf(ep) {
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  return cnk(p[0], 1) + cnk(p[1], 2) + cnk(p[2], 3) + cnk(p[3], 4);
}
function sliceToPos(s) {
  const p = new Array(4);
  let r = s;
  let n = 11;
  while (cnk(n, 4) > r) n--;
  p[3] = n;
  r -= cnk(n, 4);
  n = 10;
  while (cnk(n, 3) > r) n--;
  p[2] = n;
  r -= cnk(n, 3);
  n = 9;
  while (cnk(n, 2) > r) n--;
  p[1] = n;
  r -= cnk(n, 2);
  p[0] = r;
  return p;
}
function permEncode(p, n) {
  let idx = 0;
  for (let i = 0; i < n - 1; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}
function permDecode(idx, n, out) {
  const rem = [];
  for (let i = 0; i < n; i++) rem.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const c = (idx / f) | 0;
    idx -= c * f;
    out[i] = rem[c];
    rem.splice(c, 1);
  }
}

// ---------------------------------------------------------------------------
// Move tables for the coordinates, built by applying the 18 face moves to
// every coordinate value.
// ---------------------------------------------------------------------------
const TWIST_N = 2187;
const FLIP_N = 2048;
const SLICE_N = 495;
const CP_N = 40320;
const EP8_N = 40320;
const SP_N = 24;

const twistMove = new Uint16Array(TWIST_N * 18);
const flipMove = new Uint16Array(FLIP_N * 18);
const sliceMove = new Uint16Array(SLICE_N * 18);
const cpMove2 = new Uint16Array(CP_N * 10);
const epMove2 = new Uint16Array(EP8_N * 10);
const spMove2 = new Uint8Array(SP_N * 10);

{
  const co = new Array(8);
  const nco = new Array(8);
  for (let t = 0; t < TWIST_N; t++) {
    twistToCo(t, co);
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      for (let to = 0; to < 8; to++) nco[to] = (co[M.cp[to]] + M.co[to]) % 3;
      twistMove[t * 18 + m] = twistOf(nco);
    }
  }
}
{
  const eo = new Array(12);
  const neo = new Array(12);
  for (let f = 0; f < FLIP_N; f++) {
    flipToEo(f, eo);
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      for (let to = 0; to < 12; to++) neo[to] = eo[M.ep[to]] ^ M.eo[to];
      flipMove[f * 18 + m] = flipOf(neo);
    }
  }
}
{
  const inSlice = new Array(12);
  for (let s = 0; s < SLICE_N; s++) {
    const pos = sliceToPos(s);
    for (let i = 0; i < 12; i++) inSlice[i] = false;
    for (const p of pos) inSlice[p] = true;
    for (let m = 0; m < 18; m++) {
      const M = MOVES[m];
      const np = [];
      for (let to = 0; to < 12; to++) if (inSlice[M.ep[to]]) np.push(to);
      sliceMove[s * 18 + m] = cnk(np[0], 1) + cnk(np[1], 2) + cnk(np[2], 3) + cnk(np[3], 4);
    }
  }
}
{
  const cp = new Array(8);
  const ncp = new Array(8);
  for (let i = 0; i < CP_N; i++) {
    permDecode(i, 8, cp);
    for (let k = 0; k < 10; k++) {
      const M = MOVES[P2[k]];
      for (let to = 0; to < 8; to++) ncp[to] = cp[M.cp[to]];
      cpMove2[i * 10 + k] = permEncode(ncp, 8);
    }
  }
}
{
  const ep = new Array(8);
  const nep = new Array(8);
  for (let i = 0; i < EP8_N; i++) {
    permDecode(i, 8, ep);
    for (let k = 0; k < 10; k++) {
      const M = MOVES[P2[k]];
      for (let to = 0; to < 8; to++) nep[to] = ep[M.ep[to]];
      epMove2[i * 10 + k] = permEncode(nep, 8);
    }
  }
}
{
  const sp = new Array(4);
  const nsp = new Array(4);
  for (let i = 0; i < SP_N; i++) {
    permDecode(i, 4, sp);
    for (let k = 0; k < 10; k++) {
      const M = MOVES[P2[k]];
      for (let j = 0; j < 4; j++) nsp[j] = sp[M.ep[8 + j] - 8];
      spMove2[i * 10 + k] = permEncode(nsp, 4);
    }
  }
}

// ---------------------------------------------------------------------------
// Pruning tables, built by breadth-first search from the solved coordinate.
//   prunST[slice*2187+twist], prunSF[slice*2048+flip]: phase-1 distance.
//   prunCP[sp*40320+cp], prunEP[sp*40320+ep8]: phase-2 distance.
// Each entry is the exact distance in its coordinate projection, hence an
// admissible heuristic for the full search.
// ---------------------------------------------------------------------------
const prunST = new Int8Array(SLICE_N * TWIST_N).fill(-1);
const prunSF = new Int8Array(SLICE_N * FLIP_N).fill(-1);
const prunCP = new Int8Array(SP_N * CP_N).fill(-1);
const prunEP = new Int8Array(SP_N * EP8_N).fill(-1);

function bfs(prun, moveA, nA, moveB, nB, nMoves, start) {
  const size = nA * nB;
  const q = new Int32Array(size);
  prun[start] = 0;
  q[0] = start;
  let head = 0;
  let tail = 1;
  while (head < tail) {
    const s = q[head++];
    const d = prun[s];
    const a = (s / nB) | 0;
    const b = s % nB;
    const ba = a * nMoves;
    const bb = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveA[ba + m] * nB + moveB[bb + m];
      if (prun[ns] === -1) {
        prun[ns] = d + 1;
        q[tail++] = ns;
      }
    }
  }
}

// The solved cube has slice coordinate 494 (slice edges on positions
// 8,9,10,11), twist 0 and flip 0, so phase-1 BFS starts there; phase-2
// coordinates are 0 when solved.
const SOLVED_SLICE = 494;
bfs(prunST, sliceMove, SLICE_N, twistMove, TWIST_N, 18, SOLVED_SLICE * TWIST_N);
bfs(prunSF, sliceMove, SLICE_N, flipMove, FLIP_N, 18, SOLVED_SLICE * FLIP_N);
bfs(prunCP, spMove2, SP_N, cpMove2, CP_N, 10, 0);
bfs(prunEP, spMove2, SP_N, epMove2, EP8_N, 10, 0);
// A third phase-1 table, twist x flip, tightens the phase-1 heuristic and
// makes the deeper phase-1 enumeration affordable.
const prunTF = new Int8Array(TWIST_N * FLIP_N).fill(-1);
bfs(prunTF, twistMove, TWIST_N, flipMove, FLIP_N, 18, 0);

// ---------------------------------------------------------------------------
// Search. All budgets are fixed node counts, so the result depends only on
// the input cube, never on timing.
// ---------------------------------------------------------------------------
const P1_NODE_BUDGET = 20000000; // phase-1 nodes per cube, all depths together
const P2_CALL_NODE_CAP = 150000; // phase-2 nodes per phase-1 solution tried
const P2_TOTAL_NODE_BUDGET = 10000000; // phase-2 nodes per cube, all calls together

let p1Nodes = 0;
let p1Abort = false;
let p2Nodes = 0;
let p2TotalNodes = 0;
let p2Abort = false;
let p2Found = -1;

let bestLen = Infinity;
let bestMoves = null;
let startCube = null;

let curTw = 0;
let curFl = 0;
let curSl = 0;
const p1Path = new Int8Array(20);
const p2Path = new Int8Array(19);

// Phase-2 IDA* over the 10 subgroup moves. Returns true when a solution of
// length <= maxDepth is found; its length lands in p2Found, moves in p2Path.
function dfs2(depth, maxDepth, prevFace, cp, ep, sp) {
  if (p2Abort) return false;
  p2Nodes++;
  p2TotalNodes++;
  if (p2Nodes > P2_CALL_NODE_CAP || p2TotalNodes > P2_TOTAL_NODE_BUDGET) {
    p2Abort = true;
    return false;
  }
  const h = Math.max(prunCP[sp * CP_N + cp], prunEP[sp * EP8_N + ep]);
  if (depth + h > maxDepth) return false;
  if (h === 0) {
    p2Found = depth;
    return true;
  }
  for (let k = 0; k < 10; k++) {
    const m = P2[k];
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    if (prevFace >= 0 && OPP[prevFace] === f && prevFace > f) continue;
    p2Path[depth] = m;
    if (dfs2(depth + 1, maxDepth, f, cpMove2[cp * 10 + k], epMove2[ep * 10 + k], spMove2[sp * 10 + k])) return true;
    if (p2Abort) return false;
  }
  return false;
}

// Complete one phase-1 solution (p1Path[0..d1)) with a phase-2 search, and
// keep the result if it beats the best solution so far.
function tryPhase2(d1) {
  if (d1 >= bestLen) return;
  if (p2TotalNodes >= P2_TOTAL_NODE_BUDGET) return;
  const c = { cp: startCube.cp.slice(), co: startCube.co.slice(), ep: startCube.ep.slice(), eo: startCube.eo.slice() };
  for (let i = 0; i < d1; i++) applyMove(c, p1Path[i]);
  const cpIdx = permEncode(c.cp, 8);
  const ep8 = new Array(8);
  for (let i = 0; i < 8; i++) ep8[i] = c.ep[i];
  const epIdx = permEncode(ep8, 8);
  const sp4 = new Array(4);
  for (let j = 0; j < 4; j++) sp4[j] = c.ep[8 + j] - 8;
  const spIdx = permEncode(sp4, 4);
  const h2 = Math.max(prunCP[spIdx * CP_N + cpIdx], prunEP[spIdx * EP8_N + epIdx]);
  if (d1 + h2 >= bestLen) return;
  const maxD2 = Math.min(bestLen - 1 - d1, 18);
  p2Nodes = 0;
  for (let d2 = h2; d2 <= maxD2; d2++) {
    p2Abort = false;
    p2Found = -1;
    if (dfs2(0, d2, -1, cpIdx, epIdx, spIdx)) {
      bestLen = d1 + p2Found;
      const mv = [];
      for (let i = 0; i < d1; i++) mv.push(p1Path[i]);
      for (let i = 0; i < p2Found; i++) mv.push(p2Path[i]);
      bestMoves = mv;
      return;
    }
    if (p2Abort) return;
  }
}

// Phase-1 IDA* over the 18 moves, enumerating phase-1 solutions of exactly
// maxDepth moves. Consecutive moves never repeat a face, and commuting
// opposite faces appear in one fixed order (U before D, R before L,
// F before B): every reachable state keeps a path in this canonical form.
function dfs1(depth, maxDepth, prevFace) {
  if (p1Abort) return;
  if (++p1Nodes > P1_NODE_BUDGET) {
    p1Abort = true;
    return;
  }
  const h = Math.max(prunST[curSl * TWIST_N + curTw], prunSF[curSl * FLIP_N + curFl], prunTF[curTw * FLIP_N + curFl]);
  if (depth + h > maxDepth) return;
  if (depth === maxDepth) {
    if (h === 0) tryPhase2(depth);
    return;
  }
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f === prevFace) continue;
    if (prevFace >= 0 && OPP[prevFace] === f && prevFace > f) continue;
    const otw = curTw;
    const ofl = curFl;
    const osl = curSl;
    curTw = twistMove[otw * 18 + m];
    curFl = flipMove[ofl * 18 + m];
    curSl = sliceMove[osl * 18 + m];
    p1Path[depth] = m;
    dfs1(depth + 1, maxDepth, f);
    curTw = otw;
    curFl = ofl;
    curSl = osl;
    if (p1Abort) return;
  }
}

// Solve one cube. Returns the move list (array of move numbers), or null
// when the input is not a cube or no verified solution was found.
function solveCube(facelets) {
  const cube = cubeFromFacelets(facelets);
  if (!cube) return null;
  if (cubeSolved(cube)) return [];
  startCube = cube;
  const tw = twistOf(cube.co);
  const fl = flipOf(cube.eo);
  const sl = sliceOf(cube.ep);
  bestLen = Infinity;
  bestMoves = null;
  p1Nodes = 0;
  p1Abort = false;
  p2TotalNodes = 0;
  const L1 = Math.max(prunST[sl * TWIST_N + tw], prunSF[sl * FLIP_N + fl], prunTF[tw * FLIP_N + fl]);
  for (let d1 = L1; d1 <= 14; d1++) {
    if (d1 >= bestLen) break;
    if (p1Abort) break;
    curTw = tw;
    curFl = fl;
    curSl = sl;
    dfs1(0, d1, -1);
  }
  if (bestMoves) {
    // Verify by replaying the solution on the cubie model.
    const c = { cp: cube.cp.slice(), co: cube.co.slice(), ep: cube.ep.slice(), eo: cube.eo.slice() };
    for (const m of bestMoves) applyMove(c, m);
    if (!cubeSolved(c)) return null;
  }
  if (DEBUG) console.error(`solved len=${bestMoves ? bestMoves.length : 'none'} p1nodes=${p1Nodes} p2nodes=${p2TotalNodes}`);
  return bestMoves;
}

// ---------------------------------------------------------------------------
// Main: answer every instance in the input directory.
// ---------------------------------------------------------------------------
const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

for (const id of readdirSync(INPUT).sort()) {
  const facelets = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8').trim();
  const moves = solveCube(facelets);
  mkdirSync(join(OUTPUT, id), { recursive: true });
  writeFileSync(join(OUTPUT, id, 'solution.txt'), moves ? moves.map(moveName).join(' ') + '\n' : '\n');
}
