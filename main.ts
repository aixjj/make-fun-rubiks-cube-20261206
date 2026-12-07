// Rubik's Cube solver — Kociemba two-phase algorithm, written from scratch.
// One run answers 10 cubes (i001..i010) from /input/<id>/cube.txt and writes
// /output/<id>/solution.txt for each. Deterministic: the search is budgeted by a
// fixed NODE COUNT, never by the wall clock, so two runs write identical bytes.
//
// Method (Herbert Kociemba's two-phase algorithm, reimplemented here):
//   Phase 1 reaches the subgroup <U,D,R2,L2,F2,B2> (corners/edges oriented,
//   UD-slice edges in the slice). Coordinates: corner twist (2187), edge flip
//   (2048), UD-slice positions (495), pruned by JOINT tables (slice,twist) and
//   (slice,flip) built by breadth-first search.
//   Phase 2 solves inside the subgroup. Coordinates: corner permutation
//   (40320), UD-edge permutation (40320), slice-edge permutation (24),
//   pruned by JOINT tables (cornerperm,sliceperm) and (edgeperm,sliceperm).
//   The search iterates the phase-1 depth d1 from 0 upward; at each depth it
//   tries phase 2 with increasing length, keeping the shortest solution found
//   until the node budget is spent. Move order follows the canonical rule:
//   after a face, neither it nor its opposite (in the order U D, R L, F B)
//   may follow, which removes commutative duplicates.
//   Only Node built-ins are used; no network, no clock, no randomness.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Cube model: cubie level, Kociemba's numbering.
// Corners: URF=0 UFL=1 ULB=2 UBR=3 DFR=4 DLF=5 DBL=6 DRB=7
// Edges:   UR=0 UF=1 UL=2 UB=3 DR=4 DF=5 DL=6 DB=7 FR=8 FL=9 BL=10 BR=11
// A move is face*3 + power: power 0 = quarter turn, 1 = half, 2 = counter.
// Applying a move m to a state S: newP[to] = S.P[m.P[to]], newO[to] =
// (S.O[m.P[to]] + m.O[to]) mod (3 or 2).
// ---------------------------------------------------------------------------
const FACES = 'URFDLB';
const POW = ['', '2', "'"];
const moveName = (m: number): string => FACES[(m / 3) | 0] + POW[m % 3];

// The six quarter turns, as cubie permutations and orientation deltas.
// (The standard face-turn definitions of the 3x3x3 cube.)
const BASE_CP = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const BASE_CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const BASE_EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11],
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0],
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11],
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11],
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11],
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7],
];
const BASE_EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

type Move = { cp: number[]; co: number[]; ep: number[]; eo: number[] };

// Compose two moves: apply a, then b.
function mulMove(a: Move, b: Move): Move {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = a.cp[b.cp[i]];
    co[i] = (a.co[b.cp[i]] + b.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = a.ep[b.ep[i]];
    eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

const MOVES: Move[] = [];
for (let f = 0; f < 6; f++) {
  const base: Move = { cp: BASE_CP[f], co: BASE_CO[f], ep: BASE_EP[f], eo: BASE_EO[f] };
  const half = mulMove(base, base);
  MOVES.push(base, half, mulMove(half, base));
}

// Phase-2 moves: U, U2, U', D, D2, D', R2, L2, F2, B2 (indices into MOVES).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const IS_P2 = new Uint8Array(18);
const P2_INDEX = new Int8Array(18).fill(-1);
P2_MOVES.forEach((m, k) => {
  IS_P2[m] = 1;
  P2_INDEX[m] = k;
});

// Moves allowed after a move on face `last` (6 = none): never the same face
// twice running, and never the opposite face after D, L or B (the pairs are
// ordered U D, R L, F B; U/D, R/L, F/B commute, so one order suffices).
const NEXT1: number[][] = [];
const NEXT2: number[][] = [];
for (let last = 0; last <= 6; last++) {
  const l1: number[] = [];
  const l2: number[] = [];
  for (let face = 0; face < 6; face++) {
    if (last !== 6 && (face === last || face === last - 3)) continue;
    for (let p = 0; p < 3; p++) l1.push(face * 3 + p);
    if (face === 0 || face === 3) {
      for (let p = 0; p < 3; p++) l2.push(face * 3 + p);
    } else {
      l2.push(face * 3 + 1);
    }
  }
  NEXT1.push(l1);
  NEXT2.push(l2);
}

// ---------------------------------------------------------------------------
// Facelet string <-> cubie state. Facelet order: U R F D L B, nine per face,
// row by row as seen from outside. Corner/edge facelet positions of the net.
// ---------------------------------------------------------------------------
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

type Cubie = { cp: number[]; co: number[]; ep: number[]; eo: number[] };

function fromFacelets(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const c1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const c2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex(
      (cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === c1 && cc[2] === c2,
    );
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  const ep = new Array(12);
  const eo = new Array(12);
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// Apply a move list to a cubie state (fresh copy).
function applyMoves(c: Cubie, moves: number[]): Cubie {
  const cp = c.cp.slice();
  const co = c.co.slice();
  const ep = c.ep.slice();
  const eo = c.eo.slice();
  for (const m of moves) {
    const mv = MOVES[m];
    const ncp = new Array(8);
    const nco = new Array(8);
    const nep = new Array(12);
    const neo = new Array(12);
    for (let i = 0; i < 8; i++) {
      ncp[i] = cp[mv.cp[i]];
      nco[i] = (co[mv.cp[i]] + mv.co[i]) % 3;
    }
    for (let i = 0; i < 12; i++) {
      nep[i] = ep[mv.ep[i]];
      neo[i] = (eo[mv.ep[i]] + mv.eo[i]) % 2;
    }
    for (let i = 0; i < 8; i++) { cp[i] = ncp[i]; co[i] = nco[i]; }
    for (let i = 0; i < 12; i++) { ep[i] = nep[i]; eo[i] = neo[i]; }
  }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------------------
// Coordinates. Twist: corner orientations, base 3, first 7 corners (2187).
// Flip: edge orientations, base 2, first 11 edges (2048). Slice: the 4 UD-slice
// edges' positions among the 12, ranked by binomial coefficients (495), with
// the solved state at 0. Permutations: Lehmer code / factorial number system.
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3991680, 479001600];
const CNK: number[][] = [];
for (let n = 0; n <= 12; n++) {
  CNK.push(new Array(13).fill(0));
  CNK[n][0] = 1;
  for (let k = 1; k <= n; k++) CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
}

function twistOf(co: number[]): number {
  let c = 0;
  for (let i = 0; i < 7; i++) c = c * 3 + co[i];
  return c;
}
function twistToCo(c: number, co: number[]): void {
  let s = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = c % 3;
    s += co[i];
    c = (c / 3) | 0;
  }
  co[7] = (3 - (s % 3)) % 3;
}
function flipOf(eo: number[]): number {
  let c = 0;
  for (let i = 0; i < 11; i++) c = c * 2 + eo[i];
  return c;
}
function flipToEo(c: number, eo: number[]): void {
  let s = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = c % 2;
    s += eo[i];
    c = (c / 2) | 0;
  }
  eo[11] = s % 2;
}
function sliceOf(ep: number[]): number {
  const p: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  const rank = CNK[p[0]][1] + CNK[p[1]][2] + CNK[p[2]][3] + CNK[p[3]][4];
  return 494 - rank;
}
function sliceToPos(c: number, p: number[]): void {
  let rank = 494 - c;
  let n = 11;
  while (CNK[n][4] > rank) n--;
  p[3] = n;
  rank -= CNK[n][4];
  n = p[3] - 1;
  while (CNK[n][3] > rank) n--;
  p[2] = n;
  rank -= CNK[n][3];
  n = p[2] - 1;
  while (CNK[n][2] > rank) n--;
  p[1] = n;
  rank -= CNK[n][2];
  p[0] = rank;
}
function permToCoord(p: number[], n: number): number {
  let c = 0;
  for (let i = 0; i < n; i++) {
    let s = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) s++;
    c += s * FACT[n - 1 - i];
  }
  return c;
}
function coordToPerm(c: number, n: number, p: number[]): void {
  const used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (c / f) | 0;
    c -= d * f;
    let k = -1;
    for (let t = 0; t < n; t++) {
      if (!used[t]) {
        k++;
        if (k === d) {
          p[i] = t;
          used[t] = true;
          break;
        }
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Move tables (generated at startup).
// twistMove[2187][18], flipMove[2048][18], sliceMove[495][18],
// cpMove[40320][18] (corner permutation, all moves),
// cpMove2[40320][10], epMove2[40320][10], spMove2[24][10] (phase-2 moves).
// ---------------------------------------------------------------------------
function buildTables() {
  const twistMove = new Uint16Array(2187 * 18);
  const flipMove = new Uint16Array(2048 * 18);
  const sliceMove = new Uint16Array(495 * 18);
  const cpMove = new Uint16Array(40320 * 18);
  const cpMove2 = new Uint16Array(40320 * 10);
  const epMove2 = new Uint16Array(40320 * 10);
  const spMove2 = new Uint16Array(24 * 10);

  const co = new Array(8);
  const nco = new Array(8);
  for (let c = 0; c < 2187; c++) {
    twistToCo(c, co);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let i = 0; i < 8; i++) nco[i] = (co[mv.cp[i]] + mv.co[i]) % 3;
      twistMove[c * 18 + m] = twistOf(nco);
    }
  }
  const eo = new Array(12);
  const neo = new Array(12);
  for (let c = 0; c < 2048; c++) {
    flipToEo(c, eo);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let i = 0; i < 12; i++) neo[i] = (eo[mv.ep[i]] + mv.eo[i]) % 2;
      flipMove[c * 18 + m] = flipOf(neo);
    }
  }
  const pos = new Array(4);
  const npos = new Array(4);
  for (let c = 0; c < 495; c++) {
    sliceToPos(c, pos);
    const inSlice = new Array(12).fill(false);
    for (const p of pos) inSlice[p] = true;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      let k = 0;
      for (let to = 0; to < 12; to++) if (inSlice[mv.ep[to]]) npos[k++] = to;
      const rank = CNK[npos[0]][1] + CNK[npos[1]][2] + CNK[npos[2]][3] + CNK[npos[3]][4];
      sliceMove[c * 18 + m] = 494 - rank;
    }
  }
  const p8 = new Array(8);
  const np8 = new Array(8);
  for (let c = 0; c < 40320; c++) {
    coordToPerm(c, 8, p8);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      for (let i = 0; i < 8; i++) np8[i] = p8[mv.cp[i]];
      cpMove[c * 18 + m] = permToCoord(np8, 8);
    }
    for (let k = 0; k < 10; k++) {
      const mv = MOVES[P2_MOVES[k]];
      for (let i = 0; i < 8; i++) np8[i] = p8[mv.cp[i]];
      cpMove2[c * 10 + k] = permToCoord(np8, 8);
    }
    for (let k = 0; k < 10; k++) {
      const mv = MOVES[P2_MOVES[k]];
      for (let i = 0; i < 8; i++) np8[i] = p8[mv.ep[i]];
      epMove2[c * 10 + k] = permToCoord(np8, 8);
    }
  }
  const p4 = new Array(4);
  const np4 = new Array(4);
  for (let c = 0; c < 24; c++) {
    coordToPerm(c, 4, p4);
    for (let k = 0; k < 10; k++) {
      const mv = MOVES[P2_MOVES[k]];
      for (let i = 0; i < 4; i++) np4[i] = p4[mv.ep[8 + i] - 8];
      spMove2[c * 10 + k] = permToCoord(np4, 4);
    }
  }
  return { twistMove, flipMove, sliceMove, cpMove, cpMove2, epMove2, spMove2 };
}

// Breadth-first pruning table over a joint coordinate (a, b): state index
// a * bSize + b, moves given by the two move tables. 255 = unreached.
function jointPrun(
  nA: number, bSize: number,
  moveA: Uint16Array, moveB: Uint16Array, nMoves: number,
): Uint8Array {
  const size = nA * bSize;
  const prun = new Uint8Array(size).fill(255);
  prun[0] = 0;
  const queue = new Int32Array(size);
  let qh = 0;
  let qt = 0;
  queue[qt++] = 0;
  while (qh < qt) {
    const s = queue[qh++];
    const d = prun[s] + 1;
    const a = (s / bSize) | 0;
    const b = s - a * bSize;
    const baseA = a * nMoves;
    const baseB = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveA[baseA + m] * bSize + moveB[baseB + m];
      if (prun[ns] === 255) {
        prun[ns] = d;
        queue[qt++] = ns;
      }
    }
  }
  return prun;
}

const T = buildTables();
// Phase-1 heuristic: max of the (slice,twist) and (slice,flip) distances.
const sliceTwist = jointPrun(495, 2187, T.sliceMove, T.twistMove, 18);
const sliceFlip = jointPrun(495, 2048, T.sliceMove, T.flipMove, 18);
// Phase-2 heuristic: max of the (cornerperm,sliceperm) and (edgeperm,sliceperm)
// distances.
const cpSlice = jointPrun(40320, 24, T.cpMove2, T.spMove2, 10);
const epSlice = jointPrun(40320, 24, T.epMove2, T.spMove2, 10);

// Phase-1 heuristic: max of the (slice,twist), (slice,flip) and (twist,flip)
// joint distances.
const twistFlip = jointPrun(2187, 2048, T.twistMove, T.flipMove, 18);
const h1 = (tw: number, fl: number, sl: number): number => {
  const a = sliceTwist[sl * 2187 + tw];
  const b = sliceFlip[sl * 2048 + fl];
  const c = twistFlip[tw * 2048 + fl];
  let m = a > b ? a : b;
  return c > m ? c : m;
};
// Distance to fix the corner permutation using phase-2 moves only.
// Valid lower bound on remaining moves from any state (phase-2 moves are a
// subset of all moves), so it prunes the phase-1 search too.
const cpDist2 = (() => {
  const prun = new Uint8Array(40320).fill(255);
  prun[0] = 0;
  const q = new Int32Array(40320);
  let qh = 0, qt = 0;
  q[qt++] = 0;
  while (qh < qt) {
    const s = q[qh++];
    const d = prun[s] + 1;
    const base = s * 10;
    for (let k = 0; k < 10; k++) {
      const ns = T.cpMove2[base + k];
      if (prun[ns] === 255) { prun[ns] = d; q[qt++] = ns; }
    }
  }
  return prun;
})();
const h2 = (cp: number, ep: number, sp: number): number => {
  const a = cpSlice[cp * 24 + sp];
  const b = epSlice[ep * 24 + sp];
  return a > b ? a : b;
};

// ---------------------------------------------------------------------------
// IDA* search. A shared node counter is the only limit: deterministic.
// The search iterates the phase-1 depth d1 from 0 upward; at each depth it
// tries phase 2 with increasing length, keeping the shortest solution found
// until the node budget is spent.
// ---------------------------------------------------------------------------
let nodeCount = 0;
let nodeCap = 0;
let aborted = false;
let bestLen = 0;
let best: number[] | null = null;

const path1 = new Int8Array(32);
const path2 = new Int8Array(32);

// Scratch edge permutations for replaying a phase-1 prefix (no allocation).
const repA = new Array(12);
const repB = new Array(12);

// Phase-2 coordinates of the state reached by replaying the first `len` moves
// of `path` on `initEp`: UD-edge permutation and slice-edge permutation.
function phase2Coords(initEp: number[], path: Int8Array, len: number): [number, number] {
  for (let i = 0; i < 12; i++) repA[i] = initEp[i];
  let cur = repA;
  let nxt = repB;
  for (let k = 0; k < len; k++) {
    const mv = MOVES[path[k]];
    for (let i = 0; i < 12; i++) nxt[i] = cur[mv.ep[i]];
    const t = cur;
    cur = nxt;
    nxt = t;
  }
  const ep = permToCoord(cur.slice(0, 8), 8);
  const sp = permToCoord(cur.slice(8, 12).map((x) => x - 8), 4);
  return [ep, sp];
}

// Phase-2 exact-length search: solve (cp, ep, sp) in exactly `togo` moves.
function phase2(depth: number, togo: number, cp: number, ep: number, sp: number, last: number): boolean {
  if (++nodeCount > nodeCap) {
    aborted = true;
    return false;
  }
  if (togo === 0) return cp === 0 && ep === 0 && sp === 0;
  if (h2(cp, ep, sp) > togo) return false;
  const next = NEXT2[last];
  for (let i = 0; i < next.length; i++) {
    const m = next[i];
    const k = P2_INDEX[m];
    path2[depth] = m;
    if (phase2(depth + 1, togo - 1, T.cpMove2[cp * 10 + k], T.epMove2[ep * 10 + k], T.spMove2[sp * 10 + k], (m / 3) | 0)) return true;
    if (aborted) return false;
  }
  return false;
}

// Try phase 2 after a phase-1 prefix of length d1 (the cube is in the subgroup).
function tryPhase2(d1: number, cp: number, initEp: number[], last: number): void {
  const [ep, sp] = phase2Coords(initEp, path1, d1);
  const d2min = h2(cp, ep, sp);
  for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
    if (phase2(0, d2, cp, ep, sp, last)) {
      best = [...Array.from(path1.slice(0, d1)), ...Array.from(path2.slice(0, d2))];
      bestLen = d1 + d2;
      return;
    }
    if (aborted) return;
  }
}

// Phase-1 depth-limited search to exactly d1.
function phase1(
  depth: number, d1: number, tw: number, fl: number, sl: number, cp: number,
  initEp: number[], last: number,
): void {
  if (++nodeCount > nodeCap) {
    aborted = true;
    return;
  }
  if (depth === d1) {
    if (tw === 0 && fl === 0 && sl === 0 && (d1 === 0 || !IS_P2[path1[d1 - 1]])) {
      tryPhase2(d1, cp, initEp, last);
    }
    return;
  }
  const lb = h1(tw, fl, sl);
  if (depth + lb > d1) return;
  // Total-length bound: from here the cube still needs >= max(h1, cpDist2)
  // moves to become solved, so prune if that cannot beat the incumbent.
  const lb2 = cpDist2[cp];
  const lbm = lb > lb2 ? lb : lb2;
  if (depth + lbm >= bestLen) return;
  const next = NEXT1[last];
  for (let i = 0; i < next.length; i++) {
    const m = next[i];
    path1[depth] = m;
    phase1(
      depth + 1, d1, T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m],
      T.sliceMove[sl * 18 + m], T.cpMove[cp * 18 + m], initEp, (m / 3) | 0,
    );
    if (aborted) return;
  }
}

type SolveResult = { moves: number[] | null; nodes: number; capped: boolean };

// The shortest solution up to maxLen within the node cap (best found so far
// when the cap is hit). limitLen (default: no limit) only accepts solutions
// strictly shorter than limitLen — used to share the incumbent across the
// six orientations of the multi-axis search.
function solveCube(init: Cubie, maxLen: number, cap: number, limitLen = 99, d1Start = -1, d1End = 99): SolveResult {
  const tw = twistOf(init.co);
  const fl = flipOf(init.eo);
  const sl = sliceOf(init.ep);
  const cp = permToCoord(init.cp, 8);
  nodeCount = 0;
  nodeCap = cap;
  aborted = false;
  best = null;
  bestLen = maxLen + 1 < limitLen ? maxLen + 1 : limitLen;
  const d1min = d1Start >= 0 ? d1Start : h1(tw, fl, sl);
  const d1max = d1End < bestLen ? d1End : bestLen;
  for (let d1 = d1min; d1 < d1max && !aborted; d1++) {
    phase1(0, d1, tw, fl, sl, cp, init.ep, 6);
  }
  return { moves: best, nodes: nodeCount, capped: aborted };
}


// ---------------------------------------------------------------------------
// Whole-cube rotations (for the six-axis search). A rotation is a permutation
// of the 54 facelet positions plus a face map. Built from 3D coordinates:
// x = right, y = up, z = out of F. Facelet (face, r, c):
//   U: x=c-1, y=1, z=r-1 | R: x=1, y=1-r, z=1-c | F: z=1, y=1-r, x=c-1
//   D: y=-1, z=1-r, x=c-1 | L: x=-1, y=1-r, z=c-1 | B: z=-1, y=1-r, x=1-c
// ---------------------------------------------------------------------------
function faceletXYZ(f: number, r: number, c: number): [number, number, number] {
  if (f === 0) return [c - 1, 1, r - 1];
  if (f === 1) return [1, 1 - r, 1 - c];
  if (f === 2) return [c - 1, 1 - r, 1];
  if (f === 3) return [c - 1, -1, 1 - r];
  if (f === 4) return [-1, 1 - r, c - 1];
  return [1 - c, 1 - r, -1];
}
const FACE_NORMAL: [number, number, number][] = [
  [0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1],
];
function faceFromNormal(n: [number, number, number]): number {
  for (let f = 0; f < 6; f++) {
    const m = FACE_NORMAL[f];
    if (m[0] === n[0] && m[1] === n[1] && m[2] === n[2]) return f;
  }
  return -1;
}
function xyzToRC(f: number, x: number, y: number, z: number): [number, number] {
  if (f === 0) return [z + 1, x + 1];
  if (f === 1) return [1 - y, 1 - z];
  if (f === 2) return [1 - y, x + 1];
  if (f === 3) return [1 - z, x + 1];
  if (f === 4) return [1 - y, z + 1];
  return [1 - y, 1 - x];
}
type Rot = { perm: number[]; faceMap: number[]; invFaceMap: number[] };
function makeRot(rot: (x: number, y: number, z: number) => [number, number, number]): Rot {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const f = (i / 9) | 0, r = ((i % 9) / 3) | 0, c = i % 3;
    const [x, y, z] = faceletXYZ(f, r, c);
    const [x2, y2, z2] = rot(x, y, z);
    const n = FACE_NORMAL[f];
    const [nx, ny, nz] = rot(n[0], n[1], n[2]);
    const f2 = faceFromNormal([nx, ny, nz]);
    const [r2, c2] = xyzToRC(f2, x2, y2, z2);
    perm[i] = f2 * 9 + r2 * 3 + c2;
  }
  const faceMap = new Array(6);
  for (let f = 0; f < 6; f++) {
    const n = FACE_NORMAL[f];
    const [nx, ny, nz] = rot(n[0], n[1], n[2]);
    faceMap[f] = faceFromNormal([nx, ny, nz]);
  }
  const invFaceMap = new Array(6);
  for (let f = 0; f < 6; f++) invFaceMap[faceMap[f]] = f;
  return { perm, faceMap, invFaceMap };
}
function composeRot(a: Rot, b: Rot): Rot {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) perm[i] = b.perm[a.perm[i]];
  const faceMap = new Array(6);
  for (let f = 0; f < 6; f++) faceMap[f] = b.faceMap[a.faceMap[f]];
  const invFaceMap = new Array(6);
  for (let f = 0; f < 6; f++) invFaceMap[faceMap[f]] = f;
  return { perm, faceMap, invFaceMap };
}
const ROT_X = makeRot((x, y, z): [number, number, number] => [x, -z, y]);
const ROT_Z = makeRot((x, y, z): [number, number, number] => [-y, x, z]);
const IDENTITY_ROT: Rot = {
  perm: Array.from({ length: 54 }, (_, i) => i),
  faceMap: [0, 1, 2, 3, 4, 5],
  invFaceMap: [0, 1, 2, 3, 4, 5],
};
// Six orientations: each face as U (U, B, D, F, R, L). A different axis gives
// a different two-phase optimum; the best of six is typically 1-2 moves
// shorter than a single axis.
const ROTATIONS: Rot[] = [
  IDENTITY_ROT,
  ROT_X,
  composeRot(ROT_X, ROT_X),
  composeRot(composeRot(ROT_X, ROT_X), ROT_X),
  ROT_Z,
  composeRot(composeRot(ROT_Z, ROT_Z), ROT_Z),
];
// Rotate the cube (stickers move by rot.perm), then relabel colours so the
// result is again in canonical form (the face now on top is called U, ...):
// a sticker from old face f now sits on face rot.faceMap[f], so its colour
// is renamed FACES[f] -> FACES[faceMap[f]]. The solver then treats that face
// as its U/D axis, and a solution move on face f' maps back to the original
// cube as a move on face rot.invFaceMap[f'] (same power).
function rotateFacelets(s: string, rot: Rot): string {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[rot.perm[i]] = s[i];
  const rename: Record<string, string> = {};
  for (let f = 0; f < 6; f++) rename[FACES[f]] = FACES[rot.faceMap[f]];
  return out.map((ch) => rename[ch]).join('');
}

// Node budget per orientation. The first (identity) orientation gets a solid
// budget so a good solution always exists; later orientations only need to
// beat the incumbent, so they prune harder and usually cost less.
const FIRST_ORI_NODES = 10_000_000;
const PER_ORI_NODES = 8_000_000;

// Solve one cube from all six orientations, keeping the shortest solution
// (mapped back to the original frame). Deterministic: fixed orientation
// order, fixed node budgets, no clock.
function solveCubeMulti(facelets: string): number[] | null {
  let bestMoves: number[] | null = null;
  let bestLen = 99;
  for (let o = 0; o < 6; o++) {
    const rot = ROTATIONS[o];
    const rc = fromFacelets(rotateFacelets(facelets, rot));
    if (rc === null) continue;
    const cap = o === 0 ? FIRST_ORI_NODES : PER_ORI_NODES;
    const r = solveCube(rc, 22, cap, bestLen);
    if (r.moves && r.moves.length < bestLen) {
      bestLen = r.moves.length;
      bestMoves = r.moves.map((m) => rot.invFaceMap[(m / 3) | 0] * 3 + (m % 3));
      if (bestLen <= 16) break; // near-perfect; further orientations are unlikely to help
    }
  }
  return bestMoves;
}

// ---------------------------------------------------------------------------
// Driver: one generous search per cube. solveCube keeps improving the solution
// until its node cap is spent, so a single pass is the best use of budget.
// ---------------------------------------------------------------------------
const VERBOSE = false;

function main(): void {
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const ids = readdirSync(I).sort();
  const cubes = new Map<string, Cubie>();
  for (const id of ids) {
    const s = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const c = fromFacelets(s);
    if (c === null) throw new Error(`${id}/cube.txt names no cube`);
    cubes.set(id, c);
  }

  const solved = new Map<string, number[]>();
  // Six-axis search per cube: each orientation is a fresh two-phase search
  // sharing the incumbent length, so later orientations only hunt for
  // strictly shorter solutions.
  const facelets = new Map<string, string>();
  for (const id of ids) {
    facelets.set(id, readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  }
  for (const id of ids) {
    const moves = solveCubeMulti(facelets.get(id)!);
    if (moves) solved.set(id, moves);
    if (VERBOSE) console.error(`${id} multi moves=${moves ? moves.length : '-'}`);
  }
  // Safety net for anything still unsolved: one full single-axis search.
  for (const id of ids) {
    if (solved.has(id)) continue;
    const r = solveCube(cubes.get(id)!, 22, 100_000_000);
    if (r.moves) solved.set(id, r.moves);
    if (VERBOSE) console.error(`${id} safety moves=${r.moves ? r.moves.length : '-'} nodes=${r.nodes}`);
  }

  for (const id of ids) {
    const moves = solved.get(id) ?? [];
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
    if (VERBOSE) console.error(`${id} final=${moves.length}`);
  }
}

if (process.argv[1] && process.argv[1].endsWith('main.ts')) main();

export { fromFacelets, applyMoves, MOVES, twistOf, twistToCo, flipOf, flipToEo, sliceOf, sliceToPos, permToCoord, coordToPerm, solveCube, solveCubeMulti, rotateFacelets, ROTATIONS, T, sliceTwist, sliceFlip, cpSlice, epSlice };
