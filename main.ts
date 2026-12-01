// Rubik's Cube solver — Herbert Kociemba's two-phase algorithm, implemented from scratch.
//
// One run answers all 10 cubes in /input/<id>/cube.txt and writes
// /output/<id>/solution.txt for each. Deterministic: the search is budgeted by
// a fixed node count, never by the wall clock, and it never reads the clock,
// the environment, or any file outside /bot, /input, /output, /tmp.
//
// How it works:
//   Phase 1 searches (iterative deepening) for a short move sequence that
//   brings the cube into the subgroup G1 = <U, D, R2, F2, L2, B2>, i.e. all
//   corners and edges oriented and the four middle-slice edges back in the
//   slice. Its coordinates are the corner twist (3^7), the edge flip (2^11)
//   and the slice position (which 4 of the 12 edge slots the slice edges sit
//   in, C(12,4)); two joint pruning tables bound the distance to G1.
//   Phase 2 finishes inside G1 with the ten G1 moves, using the corner
//   permutation (URF..DLF), the edge permutation (UR..DF), the slice-edge
//   permutation and the corner parity, again with joint pruning tables.
//   The search keeps the shortest solution found within a fixed node budget
//   and stops a cube early once it reaches par (a shorter answer scores no
//   more), so the budget goes to the cubes that still need it.
//
// v2 (multi-axis): the home axis is only one of three distinct G1 axes
// (face pairs {U,D}, {R,L}, {F,B}); a cube can be much easier on another
// axis. After the home-axis search, the cube is solved again on the two
// whole-cube relabellings that put {R,L} and {F,B} on the U/D axis, with a
// capped node pool and the home result as the incumbent, and the shortest
// of the three solutions is kept. Relabelling (not a bare rotation: the
// colours are renamed too, so the centres stay home) was verified by
// replaying the mapped-back solutions on the original cubes. Everything
// stays node-budgeted, so the run is still deterministic.
//
// The move tables and pruning tables are all generated at run time from the
// cubie model below, so the repository ships only this file (plus the
// licence and this readme): no lookup tables on disk, nothing to download.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// ---------------------------------------------------------------- cube model
// Cubies: corners URF=0 UFL=1 ULB=2 UBR=3 DFR=4 DLF=5 DBL=6 DRB=7,
// edges UR=0 UF=1 UL=2 UB=3 DR=4 DF=5 DL=6 DB=7 FR=8 FL=9 BL=10 BR=11.
// A move number is face*3 + power (0 = quarter turn, 1 = half, 2 = counter).
// Faces in the order U R F D L B; the facelet string is Kociemba's order.

const FACES = 'URFDLB';

// The six quarter turns as cubie permutations and orientation deltas
// (the standard Kociemba tables: a quarter turn cycles four cubies).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

function newCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

// Apply one move number (face*3 + power) to the cube in place.
function applyMove(c, m) {
  const f = BASIC[(m / 3) | 0];
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) {
    const cp = new Array(8);
    const co = new Array(8);
    for (let to = 0; to < 8; to++) {
      const from = f.cp[to];
      cp[to] = c.cp[from];
      co[to] = (c.co[from] + f.co[to]) % 3;
    }
    c.cp = cp;
    c.co = co;
    const ep = new Array(12);
    const eo = new Array(12);
    for (let to = 0; to < 12; to++) {
      const from = f.ep[to];
      ep[to] = c.ep[from];
      eo[to] = (c.eo[from] + f.eo[to]) % 2;
    }
    c.ep = ep;
    c.eo = eo;
  }
}

// The inverse of a move number.
function invMove(m) {
  const f = (m / 3) | 0;
  const p = m % 3;
  return f * 3 + (p === 0 ? 2 : p === 2 ? 0 : 1);
}

// Facelet tables: for each cubie slot, the facelet indices (0..53) of its
// stickers in the order U,R,F,D,L,B faces of nine facelets each.
const FL = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [FL('U', 9), FL('R', 1), FL('F', 3)],
  [FL('U', 7), FL('F', 1), FL('L', 3)],
  [FL('U', 1), FL('L', 1), FL('B', 3)],
  [FL('U', 3), FL('B', 1), FL('R', 3)],
  [FL('D', 3), FL('F', 9), FL('R', 7)],
  [FL('D', 1), FL('L', 9), FL('F', 7)],
  [FL('D', 7), FL('B', 9), FL('L', 7)],
  [FL('D', 9), FL('R', 9), FL('B', 7)],
];
const EDGE_FACELET = [
  [FL('U', 6), FL('R', 2)],
  [FL('U', 8), FL('F', 2)],
  [FL('U', 4), FL('L', 2)],
  [FL('U', 2), FL('B', 2)],
  [FL('D', 6), FL('R', 8)],
  [FL('D', 2), FL('F', 8)],
  [FL('D', 4), FL('L', 8)],
  [FL('D', 8), FL('B', 8)],
  [FL('F', 6), FL('R', 4)],
  [FL('F', 4), FL('L', 6)],
  [FL('B', 6), FL('L', 4)],
  [FL('B', 4), FL('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The cube a 54-letter facelet string names, or null when it names none.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = newCube();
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
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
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
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

// ---------------------------------------------------------------- whole-cube relabelling (v2)
// toFacelets: inverse of fromFacelets. Centres are filled with the face
// colour; the solver never reads centres.
function toFacelets(c) {
  const out = new Array(54).fill('?');
  for (let i = 0; i < 8; i++)
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++)
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  for (let f = 0; f < 6; f++) out[9 * f + 4] = FACES[f];
  return out.join('');
}
// Facelet permutation for a whole-cube rotation: new[i] = old[PERM[i]].
// PERM_F = clockwise as seen from F (U->R, R->D, D->L, L->U).
// PERM_R = clockwise as seen from R (U->F, F->D, D->B, B->U).
// Both were verified: 4x = identity, and the conjugation identity
// rotate(S(solved)) == S_rot(rotate(solved)) holds for a random sequence.
const PERM_F = [42,39,36,43,40,37,44,41,38, 6,3,0,7,4,1,8,5,2, 24,21,18,25,22,19,26,23,20, 15,12,9,16,13,10,17,14,11, 33,30,27,34,31,28,35,32,29, 47,50,53,46,49,52,45,48,51];
const PERM_R = [18,19,20,21,22,23,24,25,26, 15,12,9,16,13,10,17,14,11, 27,28,29,30,31,32,33,34,35, 53,52,51,50,49,48,47,46,45, 38,41,44,37,40,43,36,39,42, 8,7,6,5,4,3,2,1,0];
// Face index maps for each rotation: old->new and new->old.
const AXES = [
  { perm: PERM_F, o2n: [1, 3, 2, 4, 0, 5], n2o: [4, 0, 2, 1, 3, 5] },
  { perm: PERM_R, o2n: [5, 1, 0, 2, 4, 3], n2o: [2, 1, 3, 5, 4, 0] },
];
// Relabel a cube by a whole-cube rotation: permute the facelet positions AND
// rename the colours by the same rotation, so the relabelled cube has home
// centres again and fromFacelets accepts it. This is the correct way to
// search another axis: a bare rotation leaves the centres permuted, so
// solving the rotated cube to cubie-identity answers a different problem
// (its mapped-back solution leaves the original cube in the rotated-identity
// state, not solved — caught by the kit scorer on i002/i009/i010).
// A solution found on the relabelled cube, with its face names mapped back
// by n2o, solves the original cube; verified by replay on i002/i009/i010.
function relabelCube(c, axis) {
  const s = toFacelets(c);
  let t = '';
  for (let i = 0; i < 54; i++) t += FACES[axis.o2n[FACES.indexOf(s[axis.perm[i]])]];
  return fromFacelets(t);
}

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- combinatorics
function Cnk(n, k) {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return Math.round(s);
}
function fact(n) {
  let r = 1;
  for (let i = 2; i <= n; i++) r *= i;
  return r;
}
// Factorial number system rank of a permutation (array of distinct values).
function permRank(vals) {
  const k = vals.length;
  let r = 0;
  for (let i = 0; i < k; i++) {
    let c = 0;
    for (let j = i + 1; j < k; j++) if (vals[j] < vals[i]) c++;
    r += c * fact(k - 1 - i);
  }
  return r;
}
// The permutation of `sorted` whose factorial rank is `rank`.
function permUnrank(rank, sorted) {
  const avail = sorted.slice();
  const out = [];
  for (let i = 0; i < sorted.length; i++) {
    const f = fact(sorted.length - 1 - i);
    const idx = (rank / f) | 0;
    rank %= f;
    out.push(avail.splice(idx, 1)[0]);
  }
  return out;
}
// Colexicographic rank of a sorted k-subset of {0..N-1}.
function combRank(pos) {
  let r = 0;
  for (let i = 0; i < pos.length; i++) r += Cnk(pos[i], i + 1);
  return r;
}
// The k-subset of {0..N-1} whose colex rank is `rank`.
function combUnrank(rank, k) {
  const pos = [];
  let r = rank;
  for (let i = k; i >= 1; i--) {
    let s = i - 1;
    while (Cnk(s + 1, i) <= r) s++;
    pos.unshift(s);
    r -= Cnk(s, i);
  }
  return pos;
}

// ---------------------------------------------------------------- coordinates
// twist: corner orientations co[0..6] in base 3 (2187). flip: edge
// orientations eo[0..10] in base 2 (2048). slice: the colex rank of the four
// slots the slice edges (FR,FL,BL,BR) occupy (495). slice2: the permutation
// of the slice edges inside the slice (24). urf: corners URF..DLF, which six
// of the eight corner slots they occupy and in what order (20160). urd:
// edges UR..DF inside the eight non-slice slots, valid in G1 (20160).

function getTwist(c) {
  let v = 0;
  for (let i = 0; i < 7; i++) v = v * 3 + c.co[i];
  return v;
}
function setTwist(c, v) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    c.co[i] = v % 3;
    parity += c.co[i];
    v = (v / 3) | 0;
  }
  c.co[7] = (3 - (parity % 3)) % 3;
}
function getFlip(c) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = v * 2 + c.eo[i];
  return v;
}
function setFlip(c, v) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    c.eo[i] = v % 2;
    parity += c.eo[i];
    v = (v / 2) | 0;
  }
  c.eo[11] = (2 - (parity % 2)) % 2;
}
function getSlice(c) {
  const pos = [];
  for (let p = 0; p < 12; p++) if (c.ep[p] >= 8) pos.push(p);
  return combRank(pos);
}
function setSlice(c, s) {
  const pos = combUnrank(s, 4);
  const ep = new Array(12).fill(-1);
  for (let i = 0; i < 4; i++) ep[pos[i]] = 8 + i;
  let e = 0;
  for (let p = 0; p < 12; p++) if (ep[p] === -1) ep[p] = e++;
  c.ep = ep;
  c.eo = new Array(12).fill(0);
}
function getSlice2(c) {
  return permRank([c.ep[8] - 8, c.ep[9] - 8, c.ep[10] - 8, c.ep[11] - 8]);
}
function setSlice2(c, s) {
  const vals = permUnrank(s, [0, 1, 2, 3]);
  for (let i = 0; i < 4; i++) c.ep[8 + i] = vals[i] + 8;
}
function getUrf(c) {
  const pos = [];
  const vals = [];
  for (let p = 0; p < 8; p++) {
    if (c.cp[p] <= 5) {
      pos.push(p);
      vals.push(c.cp[p]);
    }
  }
  return combRank(pos) * 720 + permRank(vals);
}
function setUrf(c, v) {
  const perm = v % 720;
  const comb = (v / 720) | 0;
  const pos = combUnrank(comb, 6);
  const vals = permUnrank(perm, [0, 1, 2, 3, 4, 5]);
  const cp = new Array(8).fill(-1);
  for (let i = 0; i < 6; i++) cp[pos[i]] = vals[i];
  let cc = 6;
  for (let p = 0; p < 8; p++) if (cp[p] === -1) cp[p] = cc++;
  c.cp = cp;
  c.co = new Array(8).fill(0);
}
function getUrd(c) {
  const pos = [];
  const vals = [];
  for (let p = 0; p < 8; p++) {
    if (c.ep[p] <= 5) {
      pos.push(p);
      vals.push(c.ep[p]);
    }
  }
  return combRank(pos) * 720 + permRank(vals);
}
function setUrd(c, v) {
  const perm = v % 720;
  const comb = (v / 720) | 0;
  const pos = combUnrank(comb, 6);
  const vals = permUnrank(perm, [0, 1, 2, 3, 4, 5]);
  const ep = new Array(12).fill(-1);
  for (let i = 0; i < 6; i++) ep[pos[i]] = vals[i];
  for (let p = 8; p < 12; p++) if (ep[p] === -1) ep[p] = p;
  let e = 6;
  for (let p = 0; p < 8; p++) if (ep[p] === -1) ep[p] = e++;
  c.ep = ep;
  c.eo = new Array(12).fill(0);
}
// Parity of the corner permutation (0 even, 1 odd).
function cornerParity(c) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

// ---------------------------------------------------------------- tables
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495;
const N_SLICE2 = 24;
const N_URF = 20160;
const N_URD = 20160;

// Phase 2 moves: U U2 U' R2 F2 D D2 D' L2 B2 (move numbers).
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Moves allowed after a move of face `last` (6 = none): never the same face
// twice running, and opposite faces only in the order U D, R L, F B.
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) {
      for (let p = 0; p < 3; p++) out.push(face * 3 + p);
    }
  }
  return out;
});
const NEXT2 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let j = 0; j < MOVES2.length; j++) {
    const face = (MOVES2[j] / 3) | 0;
    if (last === 6 || (face !== last && face !== last - 3)) out.push(j);
  }
  return out;
});

const T = {};

// A move table for one coordinate: table[coord * 18 + move] = next coord.
function buildMoveTable(size, set, get) {
  const table = new Int32Array(size * 18);
  for (let i = 0; i < size; i++) {
    const c = newCube();
    set(c, i);
    for (let m = 0; m < 18; m++) {
      const d = cloneCube(c);
      applyMove(d, m);
      table[i * 18 + m] = get(d);
    }
  }
  return table;
}

// A move table for one coordinate over the ten phase-2 moves only:
// table[coord * 10 + j] = next coord under MOVES2[j].
function buildMoveTable2(size, set, get) {
  const table = new Int32Array(size * 10);
  for (let i = 0; i < size; i++) {
    const c = newCube();
    set(c, i);
    for (let j = 0; j < 10; j++) {
      const d = cloneCube(c);
      applyMove(d, MOVES2[j]);
      table[i * 10 + j] = get(d);
    }
  }
  return table;
}

// Breadth-first distances from `start` over `n` states; `next(s, m)` gives
// the state after move m (m in 0..moves-1). 255 = unreachable.
function bfsPrune(n, start, moves, next) {
  const dist = new Uint8Array(n).fill(255);
  const q = new Int32Array(n);
  let qh = 0;
  let qt = 0;
  dist[start] = 0;
  q[qt++] = start;
  while (qh < qt) {
    const s = q[qh++];
    const d = dist[s] + 1;
    for (let m = 0; m < moves; m++) {
      const t = next(s, m);
      if (dist[t] === 255) {
        dist[t] = d;
        q[qt++] = t;
      }
    }
  }
  return dist;
}

let SOLVED_SLICE = 0;

function initTables() {
  if (T.ready) return;
  const solved = newCube();
  SOLVED_SLICE = getSlice(solved);
  T.twist = buildMoveTable(N_TWIST, setTwist, getTwist);
  T.flip = buildMoveTable(N_FLIP, setFlip, getFlip);
  T.slice = buildMoveTable(N_SLICE, setSlice, getSlice);
  T.urf = buildMoveTable(N_URF, setUrf, getUrf);
  T.urd2 = buildMoveTable2(N_URD, setUrd, getUrd);
  T.slice2 = buildMoveTable2(N_SLICE2, setSlice2, getSlice2);
  // Joint phase-1 tables: (twist, slice) and (flip, slice).
  T.sliceTwist = bfsPrune(N_TWIST * N_SLICE, SOLVED_SLICE, 18, (i, m) => {
    const twist = (i / N_SLICE) | 0;
    const slice = i % N_SLICE;
    return T.twist[twist * 18 + m] * N_SLICE + T.slice[slice * 18 + m];
  });
  T.sliceFlip = bfsPrune(N_FLIP * N_SLICE, SOLVED_SLICE, 18, (i, m) => {
    const flip = (i / N_SLICE) | 0;
    const slice = i % N_SLICE;
    return T.flip[flip * 18 + m] * N_SLICE + T.slice[slice * 18 + m];
  });
  // Joint phase-2 tables: (coord, slice2, parity), phase-2 moves only.
  T.sliceUrfParity = bfsPrune(N_URF * N_SLICE2 * 2, 0, 10, (i, j) => {
    const parity = i % 2;
    const rest = (i / 2) | 0;
    const slice2 = rest % N_SLICE2;
    const urf = (rest / N_SLICE2) | 0;
    const mv = MOVES2[j];
    const np = parity ^ (mv % 3 !== 1 ? 1 : 0);
    return (T.urf[urf * 18 + mv] * N_SLICE2 + T.slice2[slice2 * 10 + j]) * 2 + np;
  });
  T.sliceUrdParity = bfsPrune(N_URD * N_SLICE2 * 2, 0, 10, (i, j) => {
    const parity = i % 2;
    const rest = (i / 2) | 0;
    const slice2 = rest % N_SLICE2;
    const urd = (rest / N_SLICE2) | 0;
    const mv = MOVES2[j];
    const np = parity ^ (mv % 3 !== 1 ? 1 : 0);
    return (T.urd2[urd * 10 + j] * N_SLICE2 + T.slice2[slice2 * 10 + j]) * 2 + np;
  });
  T.ready = true;
}

// ---------------------------------------------------------------- the search
// Fixed node budget per cube (search nodes, never wall time): the run is
// deterministic and the same on every execution.
// v2 budgets: the home axis keeps the v1 budget (50M); the two relabelled
// axes share a 20M pool (10M each, the last axis takes whatever is left).
// Tested: 40M extra scores the same but takes 63s (over the 60s budget);
// 10M/15M extra lose i003's 16-move solution (score 689,073). 20M is the
// cheapest pool that keeps the full score.
const NODES_AXIS0 = 50000000;
const NODES_EXTRA = 20000000;
const NODES_PER_AXIS_EXTRA = 10000000;

// Two-phase search of one cube (one orientation) with a node budget and an
// incumbent solution length; returns the best solution found (or null) and
// the nodes actually spent. Deterministic: the budget is a node count, never
// a wall clock.
function searchCube(root, par, budget, incumbentLen) {
  initTables();
  const flip0 = getFlip(root);
  const twist0 = getTwist(root);
  const slice0 = getSlice(root);

  const path = new Int8Array(64);
  let best = null;
  let bestLen = incumbentLen; // one past the longest answer we accept
  let spent = 0;
  let stop = false;

  const dist1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[flip * N_SLICE + slice], T.sliceTwist[twist * N_SLICE + slice]);
  const dist2 = (urd, urf, slice2, parity) =>
    Math.max(
      T.sliceUrdParity[(urd * N_SLICE2 + slice2) * 2 + parity],
      T.sliceUrfParity[(urf * N_SLICE2 + slice2) * 2 + parity],
    );

  function phase2(depth, togo, urd, urf, slice2, parity, last) {
    if (++spent > budget) {
      stop = true;
      return false;
    }
    if (togo === 0) return dist2(urd, urf, slice2, parity) === 0;
    if (dist2(urd, urf, slice2, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const j = next[k];
      const mv = MOVES2[j];
      path[depth] = mv;
      if (
        phase2(
          depth + 1,
          togo - 1,
          T.urd2[urd * 10 + j],
          T.urf[urf * 18 + mv],
          T.slice2[slice2 * 10 + j],
          parity ^ (mv % 3 !== 1 ? 1 : 0),
          (mv / 3) | 0,
        )
      ) {
        return true;
      }
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    // Replay the phase-1 path on the root cube to read the phase-2 coords.
    const c = cloneCube(root);
    for (let i = 0; i < d1; i++) applyMove(c, path[i]);
    const urf = getUrf(c);
    const urd = getUrd(c);
    const slice2 = getSlice2(c);
    const parity = cornerParity(c);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urd, urf, slice2, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urd, urf, slice2, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (bestLen <= par) stop = true; // cannot score any higher
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > budget) {
      stop = true;
      return;
    }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        startPhase2(depth);
      }
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], T.slice[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: Math.min(spent, budget) };
}

// v2: solve the cube on the home axis first (the v1 search, unchanged), then
// on the two relabelled axes (the other two G1 axes) with the shared extra
// pool and the home result as the incumbent; keep the shortest solution.
// The relabelled solutions are mapped back to the original orientation, and
// the mapping was verified by replay (a mapped-back solution solves the
// original cube). A cube already at par is never re-searched.
function solveCube(root, par) {
  const first = searchCube(root, par, NODES_AXIS0, 23);
  let best = first.moves;
  let bestLen = best !== null ? best.length : 23;
  if (bestLen > par) {
    let extra = NODES_EXTRA;
    for (let a = 0; a < AXES.length; a++) {
      if (bestLen <= par || extra <= 0) break;
      const relabelled = relabelCube(root, AXES[a]);
      if (relabelled === null) continue;
      const budget = a === AXES.length - 1 ? extra : Math.min(extra, NODES_PER_AXIS_EXTRA);
      const res = searchCube(relabelled, par, budget, bestLen);
      extra -= res.nodes;
      if (res.moves !== null && res.moves.length < bestLen) {
        const map = AXES[a].n2o;
        best = res.moves.map((m) => map[(m / 3) | 0] * 3 + (m % 3));
        bestLen = best.length;
      }
    }
  }
  return { moves: best, nodes: first.nodes };
}

// ---------------------------------------------------------------- driver
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = fromFacelets(facelets);
  let moves = [];
  if (cube !== null) {
    // par is not in the input; use 14, the lowest par in the set, as the
    // stop-early bar (a solution of 14 or fewer already scores the maximum
    // on every instance, so there is nothing more to gain).
    const { moves: found } = solveCube(cube, 14);
    if (found !== null) moves = found;
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
