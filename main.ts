// Rubik's Cube solver for make.fun's rubiks-cube-solver-01-run-20261129.
//
// My own implementation of Herbert Kociemba's two-phase algorithm, written
// from scratch in this session. I derived the cube geometry (corner/edge
// facelet tables and the six face turns) from 3D coordinates, wrote my own
// combinadic coordinate ranking, my own move-table and pruning-table builders
// (breadth-first search over the coordinate spaces), and my own iterative
// deepening search. Nothing is copied from any other solver.
//
// How it works, in one paragraph: a cube is stored as corner/edge cubies
// (cp/co/ep/eo). Phase 1 drives the cube into the subgroup G1 where every
// corner is twisted correctly, every edge is flipped correctly, and the four
// middle-layer edges sit in the middle layer; that is measured by three
// coordinates (twist 2187, flip 2048, slice 495) with two pruning tables.
// Phase 2 finishes the cube using only the ten moves that stay inside G1
// (quarter turns of U/D and half turns of everything), measured by corner
// permutation (20160), edge permutation (20160), middle-slice arrangement
// (24) and corner parity (2) with two more pruning tables. The search is an
// iterative-deepening A* in both phases: phase 1 is enumerated depth by
// depth, and every phase-1 solution is immediately tried in phase 2.
//
// Determinism: the program never reads the wall clock, the environment (apart
// from the input/output directory names, which are part of the interface) or
// any random source. Every search is cut off by a fixed number of visited
// nodes, never by time, so two executions write the same bytes.
//
// Budget: tables are built once at startup (about a second). Each cube is
// first solved the quick way (the first solution of at most 22 moves, which
// guarantees an answer), then the search keeps going with a fixed node
// budget looking for a shorter solution — and it does that twice, once for
// the cube and once for its inverse (a solution of the inverse, inverted
// back, solves the original in the same number of moves, but the search
// explores a different tree, so one of the two usually finds a shorter
// answer). The per-orientation node budget is the only tuning knob and it
// is a constant in this file.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// The cube: cubies, facelets and the six face turns.
//
// Faces are ordered U, R, F, D, L, B. A facelet string is Kociemba's: 54
// letters, nine per face, row by row as the face is seen from outside, U up
// for the side faces, F at the bottom of U's picture and at the top of D's.
// The solved cube is U*9 R*9 F*9 D*9 L*9 B*9.
//
// I derived the two tables below from the 3D geometry of the cube: a corner
// or edge sits at integer coordinates (x, y, z) with +X = R, +Y = U, +Z = F,
// and each of its stickers is identified by the outward normal it points
// along. The facelet index of a sticker follows from which face its normal
// points to and the row/column rules of the net above. I checked the result
// against the kit's checker model on 300 random move sequences (facelet
// strings matched exactly), and the face turns below against the same model
// (they matched exactly, move for move).
//
// Corners are numbered URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB (0..7); edges
// UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR (0..11). In the facelet
// tables the first entry of each corner is its U/D facelet and the first
// entry of each edge is its U/D (or F/B, for the middle-layer edges) facelet;
// the corner/edge colour strings list the colours in that same order, so
// co[i] is the position of the corner's U/D sticker in its list and eo[i] is
// 0 when the edge's first-listed sticker still shows its first-listed colour.

const FACES = 'URFDLB';

// CORNER_FACELET[i] = the three facelet indexes of corner position i.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
// EDGE_FACELET[i] = the two facelet indexes of edge position i.
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
// CORNER_COLOR[c] = the three colours of corner cubie c, in facelet order.
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
// EDGE_COLOR[e] = the two colours of edge cubie e, in facelet order.
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The six face turns, clockwise as seen looking at the face from outside.
// Each turn is a cubie permutation plus an orientation change:
//   cp[to] = the corner that moves into position `to` (indexed by position),
//   co[to] = the twist added to the corner arriving at `to`,
//   ep/eo = the same for edges.
// A move is applied as: newCp[to] = cp[move.cp[to]], newCo[to] =
// (co[move.cp[to]] + move.co[to]) % 3, and likewise for edges mod 2.
// I derived these by rotating the 3D cubie coordinates: a U turn rotates the
// y=+1 layer by -90 degrees about the y axis, an R turn the x=+1 layer by
// -90 about x, and so on (clockwise from outside is -90 about the outward
// axis for the + faces and +90 for the - faces); the orientation changes
// follow from where each cubie's U/D sticker ends up pointing.
const TURNS = [
  // U
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // R
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // F
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  // D
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // L
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // B
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// A move number is face * 3 + power: power 0 a quarter turn, 1 a half turn,
// 2 a counter-clockwise quarter turn. There are 18 moves.
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// A cube in cubie form. cp/co describe the 8 corners, ep/eo the 12 edges.
function solvedCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

// Apply one face turn (0..5) to a cube, in place.
function turnFace(c, face) {
  const t = TURNS[face];
  const cp = new Array(8);
  const co = new Array(8);
  for (let to = 0; to < 8; to++) {
    const from = t.cp[to];
    cp[to] = c.cp[from];
    co[to] = (c.co[from] + t.co[to]) % 3;
  }
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 12; to++) {
    const from = t.ep[to];
    ep[to] = c.ep[from];
    eo[to] = (c.eo[from] + t.eo[to]) % 2;
  }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}

// Apply a move number (0..17) to a cube, in place.
function turnMove(c, m) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) turnFace(c, face);
  return c;
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// The facelet string of a cube (the inverse of fromFacelets).
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  }
  return out.join('');
}

// The cube a facelet string names, or null when it names no reachable cube.
// Corners: the U/D sticker of the corner at a position fixes its twist, and
// the other two stickers, read in facelet order, name the cubie. Edges: the
// two stickers, read in facelet order (swapped when the first-listed sticker
// shows the second-listed colour), name the cubie and its flip.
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
  // A facelet string names a cube only if it round-trips exactly.
  if (toFacelets(c) !== s) return null;
  return c;
}

// ---------------------------------------------------------------------------
// Combinatorics: the ranking used by every coordinate.
//
// A coordinate is a single number that names a small piece of the cube's
// state. Two kinds occur here:
//   - an orientation number: twist is the base-3 number of co[0..6] (co[7]
//     follows from the twist sum being 0 mod 3), flip the base-2 number of
//     eo[0..10];
//   - a subset permutation: pick k cubies out of N positions and say where
//     they sit and in what order. That is ranked as
//         comb * k! + perm,
//     where comb is the combinadic rank of the set of positions they occupy
//     (positions p0 < p1 < ... < p(k-1) rank as sum_i C(p_i, i+1)) and perm
//     is the Lehmer rank of their order (the order they appear in when the
//     occupied positions are read left to right).
// The five subset coordinates are: FRtoBR (edges 8..11 over 12 positions,
// 11880 values), URFtoDLF (corners 0..5 over 8, 20160), URtoDF (edges 0..5
// over 12, 20160 in the phase-2 range), URtoUL (edges 0..2 over 12, 1320)
// and UBtoDF (edges 3..5 over 12, 1320).

// Binomial coefficients C(n, k) for n <= 12, built by Pascal's rule.
const CNK = (() => {
  const t = new Int32Array(13 * 13);
  for (let n = 0; n <= 12; n++) {
    t[n * 13 + 0] = 1;
    t[n * 13 + n] = 1;
    for (let k = 1; k < n; k++) t[n * 13 + k] = t[(n - 1) * 13 + k - 1] + t[(n - 1) * 13 + k];
  }
  return t;
})();
const cnk = (n, k) => (k < 0 || k > n ? 0 : CNK[n * 13 + k]);

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];

// The Lehmer rank of `vals` (a permutation of lo..lo+k-1, in position order).
function permRank(vals, lo) {
  const k = vals.length;
  let rank = 0;
  const used = new Uint8Array(16);
  for (let i = 0; i < k; i++) {
    let smaller = 0;
    for (let v = lo; v < vals[i]; v++) if (!used[v - lo]) smaller++;
    rank += smaller * FACT[k - 1 - i];
    used[vals[i] - lo] = 1;
  }
  return rank;
}

// The inverse: write the permutation of rank `rank` into `out` (length k).
function permUnrank(rank, k, lo, out) {
  const avail = [];
  for (let v = lo; v < lo + k; v++) avail.push(v);
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const idx = (rank / f) | 0;
    out[i] = avail[idx];
    avail.splice(idx, 1);
    rank -= idx * f;
  }
  return out;
}

// The combinadic rank of sorted positions `pos` (length k).
function combRank(pos) {
  let rank = 0;
  for (let i = 0; i < pos.length; i++) rank += cnk(pos[i], i + 1);
  return rank;
}

// The inverse: the sorted positions of combinadic rank `rank` (k of them).
function combUnrank(rank, k, out) {
  for (let i = k - 1; i >= 0; i--) {
    // Largest p with C(p, i+1) <= rank.
    let p = i;
    while (cnk(p + 1, i + 1) <= rank) p++;
    out[i] = p;
    rank -= cnk(p, i + 1);
  }
  return out;
}

// Rank the subset `lo..hi` of a permutation array `at` (length N, entries
// -1 where the subset is absent): returns comb * k! + perm.
function subsetRank(at, lo, hi) {
  const k = hi - lo + 1;
  const pos = [];
  const vals = [];
  for (let i = 0; i < at.length; i++) {
    if (at[i] >= lo && at[i] <= hi) {
      pos.push(i);
      vals.push(at[i]);
    }
  }
  return combRank(pos) * FACT[k] + permRank(vals, lo);
}

// The inverse of subsetRank: fill `at` (length N, pre-filled with -1) with
// the subset members named by `rank`.
function subsetUnrank(rank, lo, hi, n, at) {
  const k = hi - lo + 1;
  const comb = (rank / FACT[k]) | 0;
  const perm = rank % FACT[k];
  const pos = combUnrank(comb, k, new Array(k));
  const vals = permUnrank(perm, k, lo, new Array(k));
  for (let i = 0; i < k; i++) at[pos[i]] = vals[i];
  return at;
}

// --- the coordinates of a cube --------------------------------------------

// Twist: base-3 number of co[0..6]; co[0] is the most significant digit.
function twistOf(c) {
  let v = 0;
  for (let i = 0; i <= 6; i++) v = 3 * v + c.co[i];
  return v;
}
function twistToCo(v, co) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = v % 3;
    v = (v / 3) | 0;
    parity += co[i];
  }
  co[7] = (3 - (parity % 3)) % 3;
  return co;
}

// Flip: base-2 number of eo[0..10].
function flipOf(c) {
  let v = 0;
  for (let i = 0; i <= 10; i++) v = 2 * v + c.eo[i];
  return v;
}
function flipToEo(v, eo) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = v % 2;
    v = (v / 2) | 0;
    parity += eo[i];
  }
  eo[11] = (2 - (parity % 2)) % 2;
  return eo;
}

// Corner permutation parity: 0 even, 1 odd (count of inversions mod 2).
function cornerParity(cp) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cp[j] > cp[i]) s++;
  return s % 2;
}

// The subset coordinates of a cube.
const frToBrOf = (c) => subsetRank(c.ep, 8, 11);
const urfToDlfOf = (c) => subsetRank(c.cp, 0, 5);
const urToDfOf = (c) => subsetRank(c.ep, 0, 5);
const urToUlOf = (c) => subsetRank(c.ep, 0, 2);
const ubToDfOf = (c) => subsetRank(c.ep, 3, 5);

// ---------------------------------------------------------------------------
// Move tables: how each coordinate changes under each of the 18 moves.
//
// A table is a flat Int32Array indexed by coord * 18 + move. It is built by
// taking the coordinate's value apart into a small state (a corner-twist
// array, an edge-flip array, or a partial permutation), applying the face
// turn to that state with the TURNS above, and ranking the result. The
// state of one coordinate evolves independently of the others, which is
// what makes these tables correct: a face turn's effect on the twist, for
// instance, depends only on the twist and the turn.
//
// Sizes: twist 2187, flip 2048, FRtoBR 11880, URFtoDLF 20160, URtoDF 20160,
// URtoUL 1320, UBtoDF 1320.

function buildTwistMove() {
  const table = new Int32Array(2187 * 18);
  const co = new Array(8);
  for (let v = 0; v < 2187; v++) {
    twistToCo(v, co);
    for (let f = 0; f < 6; f++) {
      const t = TURNS[f];
      for (let p = 0; p < 3; p++) {
        const next = new Array(8);
        for (let to = 0; to < 8; to++) next[to] = (co[t.cp[to]] + t.co[to]) % 3;
        for (let to = 0; to < 8; to++) co[to] = next[to];
        let w = 0;
        for (let i = 0; i <= 6; i++) w = 3 * w + co[i];
        table[v * 18 + f * 3 + p] = w;
      }
      // One more turn restores the state for the next face.
      const next = new Array(8);
      for (let to = 0; to < 8; to++) next[to] = (co[t.cp[to]] + t.co[to]) % 3;
      for (let to = 0; to < 8; to++) co[to] = next[to];
    }
  }
  return table;
}

function buildFlipMove() {
  const table = new Int32Array(2048 * 18);
  const eo = new Array(12);
  for (let v = 0; v < 2048; v++) {
    flipToEo(v, eo);
    for (let f = 0; f < 6; f++) {
      const t = TURNS[f];
      for (let p = 0; p < 3; p++) {
        const next = new Array(12);
        for (let to = 0; to < 12; to++) next[to] = (eo[t.ep[to]] + t.eo[to]) % 2;
        for (let to = 0; to < 12; to++) eo[to] = next[to];
        let w = 0;
        for (let i = 0; i <= 10; i++) w = 2 * w + eo[i];
        table[v * 18 + f * 3 + p] = w;
      }
      const next = new Array(12);
      for (let to = 0; to < 12; to++) next[to] = (eo[t.ep[to]] + t.eo[to]) % 2;
      for (let to = 0; to < 12; to++) eo[to] = next[to];
    }
  }
  return table;
}

// Build the move table of a subset coordinate. `lo..hi` is the cubie range,
// `n` the number of positions (8 corners or 12 edges), `size` the number of
// coordinate values, `corners` picks the corner or edge permutation of TURNS.
function buildSubsetMove(lo, hi, n, size, corners) {
  const table = new Int32Array(size * 18);
  const at = new Array(n);
  for (let v = 0; v < size; v++) {
    for (let i = 0; i < n; i++) at[i] = -1;
    subsetUnrank(v, lo, hi, n, at);
    for (let f = 0; f < 6; f++) {
      const perm = corners ? TURNS[f].cp : TURNS[f].ep;
      for (let p = 0; p < 3; p++) {
        const next = new Array(n);
        for (let to = 0; to < n; to++) next[to] = at[perm[to]];
        for (let to = 0; to < n; to++) at[to] = next[to];
        table[v * 18 + f * 3 + p] = subsetRank(at, lo, hi);
      }
      const next = new Array(n);
      for (let to = 0; to < n; to++) next[to] = at[perm[to]];
      for (let to = 0; to < n; to++) at[to] = next[to];
    }
  }
  return table;
}

// ---------------------------------------------------------------------------
// Derived tables: the slice coordinates and the merge table.
//
// FRtoBR = sliceCombo * 24 + slicePerm, where sliceCombo (0..494) says
// which four edge positions hold the middle-layer edges and slicePerm
// (0..23) says in what order. The solved sliceCombo is 494 (positions
// 8, 9, 10, 11). Two facts make the derived tables below correct:
//   - which positions hold slice edges after a move depends only on which
//     positions held them before, never on their order, so the sliceCombo
//     transition can be read off the FRtoBR table with slicePerm fixed at 0;
//   - inside phase 2 the slice edges never leave the middle layer, so the
//     slicePerm transition can be read off the FRtoBR table with sliceCombo
//     fixed at the solved 494.

const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRTOBR = 11880;
const N_SLICE = 495;
const N_URFTODLF = 20160;
const N_URTODF = 20160;
const N_URTOUL = 1320;
const N_UBTODF = 1320;
const SLICE_SOLVED = 494; // positions 8, 9, 10, 11

// Phase 2's moves: quarter turns of U and D, half turns of everything.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// The moves allowed after a move of face `last` (6 = no previous move).
// Never the same face twice running, and opposite faces only in the order
// U then D, R then L, F then B: the reverse order reaches the same states,
// so skipping it halves the search without losing any solution.
function allowedMoves(phase2) {
  const lists = [];
  for (let last = 0; last <= 6; last++) {
    const out = [];
    const faces = phase2 ? MOVES2 : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
    for (const m of faces) {
      const face = (m / 3) | 0;
      if (last === 6 || (face !== last && face !== last - 3)) out.push(m);
    }
    lists.push(out);
  }
  return lists;
}
const NEXT1 = allowedMoves(false);
const NEXT2 = allowedMoves(true);

// All tables, built once at startup.
const T = {};

function buildTables() {
  if (T.ready) return;
  T.twistMove = buildTwistMove();
  T.flipMove = buildFlipMove();
  T.frMove = buildSubsetMove(8, 11, 12, N_FRTOBR, false);
  T.urfMove = buildSubsetMove(0, 5, 8, N_URFTODLF, true);
  T.urToDfMove = buildSubsetMove(0, 5, 12, N_URTODF, false);
  T.urToUlMove = buildSubsetMove(0, 2, 12, N_URTOUL, false);
  T.ubToDfMove = buildSubsetMove(3, 5, 12, N_UBTODF, false);

  // Slice-combo transition (phase 1): slice' from the FRtoBR row with
  // slicePerm fixed at 0.
  T.sliceMove = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) {
      T.sliceMove[s * 18 + m] = (T.frMove[(s * 24) * 18 + m] / 24) | 0;
    }
  }
  // Slice-permutation transition (phase 2): slicePerm' from the FRtoBR row
  // with sliceCombo fixed at the solved 494. Indexed by slicePerm * 18 + m
  // so it can be used exactly like the other move tables; only the ten
  // phase-2 moves are ever looked up in it.
  T.slice24Move = new Int32Array(24 * 18);
  for (let s = 0; s < 24; s++) {
    for (let m = 0; m < 18; m++) {
      T.slice24Move[s * 18 + m] = T.frMove[(SLICE_SOLVED * 24 + s) * 18 + m] % 24;
    }
  }
  // Corner-parity transition: a quarter turn of any face is a 4-cycle of
  // corners (an odd permutation, so parity flips); a half turn is even.
  T.parityMove = new Int32Array(2 * 18);
  for (let p = 0; p < 2; p++) {
    for (let m = 0; m < 18; m++) T.parityMove[p * 18 + m] = (m % 3 === 1) ? p : p ^ 1;
  }

  T.sliceFlip = bfsPrune2(
    N_FLIP, N_SLICE, [T.flipMove, T.sliceMove], [0, SLICE_SOLVED],
    [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17],
  );
  T.sliceTwist = bfsPrune2(
    N_TWIST, N_SLICE, [T.twistMove, T.sliceMove], [0, SLICE_SOLVED],
    [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17],
  );
  T.sliceUrfParity = bfsPrune3(
    N_URFTODLF, [T.urfMove, T.slice24Move, T.parityMove], MOVES2,
  );
  T.sliceUrToDfParity = bfsPrune3(
    N_URTODF, [T.urToDfMove, T.slice24Move, T.parityMove], MOVES2,
  );

  T.merge = buildMerge();
  T.ready = true;
}

// Breadth-first search over a product of two coordinates. The state index
// is a * sizeB + b, so the queue can hold plain indexes and each component
// is recovered from its index by one division. `tables` holds the move table
// of each component (indexed value * 18 + move), `start` the solved state's
// components, `moves` the moves to expand. Returns a Uint8Array of exact
// distances from the solved state (255 means unreachable, which never
// happens for these coordinates).
function bfsPrune2(sizeA, sizeB, tables, start, moves) {
  const total = sizeA * sizeB;
  const dist = new Uint8Array(total).fill(255);
  const startIdx = start[0] * sizeB + start[1];
  dist[startIdx] = 0;
  const queue = new Int32Array(total);
  queue[0] = startIdx;
  let head = 0;
  let tail = 1;
  let done = 1;
  const tableA = tables[0];
  const tableB = tables[1];
  while (head < tail && done < total) {
    const curIdx = queue[head++];
    const a = (curIdx / sizeB) | 0;
    const b = curIdx - a * sizeB;
    const d = dist[curIdx];
    const baseA = a * 18;
    const baseB = b * 18;
    for (let mi = 0; mi < moves.length; mi++) {
      const m = moves[mi];
      const idx = tableA[baseA + m] * sizeB + tableB[baseB + m];
      if (dist[idx] === 255) {
        dist[idx] = d + 1;
        queue[tail++] = idx;
        done++;
      }
    }
  }
  return dist;
}

// Breadth-first search over three coordinates, for the phase-2 tables: the
// state index is (coord * 24 + slice24) * 2 + parity, with coord one of the
// 20160-valued permutation coordinates. Same contract as bfsPrune2.
function bfsPrune3(sizeC, tables, moves) {
  const total = sizeC * 48;
  const dist = new Uint8Array(total).fill(255);
  dist[0] = 0;
  const queue = new Int32Array(total);
  queue[0] = 0;
  let head = 0;
  let tail = 1;
  let done = 1;
  const tableC = tables[0];
  const tableS = tables[1];
  const tableP = tables[2];
  while (head < tail && done < total) {
    const curIdx = queue[head++];
    const p = curIdx & 1;
    const t = curIdx >> 1;
    const s = t % 24;
    const c = (t / 24) | 0;
    const d = dist[curIdx];
    const baseC = c * 18;
    const baseS = s * 18;
    const baseP = p * 18;
    for (let mi = 0; mi < moves.length; mi++) {
      const m = moves[mi];
      const idx = ((tableC[baseC + m] * 24 + tableS[baseS + m]) << 1) + tableP[baseP + m];
      if (dist[idx] === 255) {
        dist[idx] = d + 1;
        queue[tail++] = idx;
        done++;
      }
    }
  }
  return dist;
}

// The merge table: given the phase-2 coordinates URtoUL (edges UR, UF, UL)
// and UBtoDF (edges UB, DR, DF), the combined URtoDF coordinate (edges
// UR..DF). After phase 1 the six UD edges sit in the eight UD positions, so
// both inputs are below 336 (their combination part is at most 55); the
// table is 336 x 336 and holds -1 where the two halves would collide.
function buildMerge() {
  const merge = new Int32Array(336 * 336).fill(-1);
  const firsts = [];
  for (let x = 0; x < 336; x++) {
    const at = new Array(12).fill(-1);
    subsetUnrank(x, 0, 2, 12, at);
    firsts.push(at);
  }
  const seconds = [];
  for (let y = 0; y < 336; y++) {
    const at = new Array(12).fill(-1);
    subsetUnrank(y, 3, 5, 12, at);
    seconds.push(at);
  }
  const at = new Array(12);
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      let clash = false;
      for (let i = 0; i < 12; i++) {
        const a = firsts[x][i];
        const b = seconds[y][i];
        if (a !== -1 && b !== -1) { clash = true; break; }
        at[i] = a !== -1 ? a : b;
      }
      if (!clash) merge[x * 336 + y] = subsetRank(at, 0, 5);
    }
  }
  return merge;
}

// ---------------------------------------------------------------------------
// The search.
//
// Two passes per cube. Pass 1 finds the first solution of at most 22 moves
// (iterative deepening on the phase-1 depth, phase 2 tried at once for every
// phase-1 solution). Pass 2 then re-sweeps the phase-1 depths with a fixed
// node budget, keeping every shorter solution it finds. Both passes count
// visited nodes and stop at a fixed count, never at a clock reading, so the
// result is the same on every execution.
//
// The node budgets are the whole wall-clock policy of this program: pass 1
// is capped generously (it only needs a few hundred thousand nodes on the
// cubes this competition draws, and the cap is there so that a pathological
// cube can never eat the run), pass 2 spends a fixed budget per cube looking
// for shorter answers. Total work is therefore bounded by a constant number
// of nodes per cube plus one table build, independent of machine speed.

const PASS1_NODE_LIMIT = 40000000;
const IMPROVE_NODES_PER_ORIENTATION = 15000000;
const MAX_FIRST_LENGTH = 22;

// (The two lower bounds are inlined in the search below, so the hot loop
// pays no function call per node: the phase-1 bound is the max of the
// sliceFlip and sliceTwist table entries, the phase-2 bound the max of the
// sliceUrToDfParity and sliceUrfParity entries.)

// Solve one cube (a parsed cubie cube) in one orientation: the two-pass
// search described above. Returns the move list, or [] when no solution
// was found (the caller then writes an empty, valid answer).
function solveOriented(cube) {
  const flip0 = flipOf(cube);
  const twist0 = twistOf(cube);
  const fr0 = frToBrOf(cube);
  const slice0 = (fr0 / 24) | 0;
  const parity0 = cornerParity(cube.cp);
  const urf0 = urfToDlfOf(cube);
  const urtoul0 = urToUlOf(cube);
  const ubtodf0 = ubToDfOf(cube);

  const path = new Int8Array(40);
  let nodes = 0;
  let nodeLimit = Infinity;
  let stopSearch = false;
  let firstOnly = true;
  let bestMoves = null;
  let bestLen = MAX_FIRST_LENGTH + 1;
  // The tables, cached in locals so the hot loop never chases properties.
  const flipMove = T.flipMove;
  const twistMove = T.twistMove;
  const sliceMove = T.sliceMove;
  const frMove = T.frMove;
  const urfMove = T.urfMove;
  const urToDfMove = T.urToDfMove;
  const urToUlMove = T.urToUlMove;
  const ubToDfMove = T.ubToDfMove;
  const slice24Move = T.slice24Move;
  const parityMove = T.parityMove;
  const sliceFlip = T.sliceFlip;
  const sliceTwist = T.sliceTwist;
  const sliceUrf = T.sliceUrfParity;
  const sliceUrToDf = T.sliceUrToDfParity;
  const merge = T.merge;

  // Phase 2: iterative deepening inside G1, from absolute depth `depth` to
  // absolute depth `target`. Returns true when a solution was found (the
  // moves sit in path[0..target)).
  function phase2(depth, target, urtodf, urftodlf, slice24, parity, lastFace) {
    if (++nodes > nodeLimit) {
      stopSearch = true;
      return false;
    }
    if (depth === target) {
      return urtodf === 0 && urftodlf === 0 && slice24 === 0 && parity === 0;
    }
    const dd = sliceUrToDf[(urtodf * 24 + slice24) * 2 + parity];
    const ee = sliceUrf[(urftodlf * 24 + slice24) * 2 + parity];
    if ((dd > ee ? dd : ee) > target - depth) return false;
    const list = NEXT2[lastFace];
    for (let i = 0; i < list.length; i++) {
      const m = list[i];
      path[depth] = m;
      if (phase2(depth + 1, target,
        urToDfMove[urtodf * 18 + m], urfMove[urftodlf * 18 + m],
        slice24Move[slice24 * 18 + m], parityMove[parity * 18 + m],
        (m / 3) | 0)) return true;
      if (stopSearch) return false;
    }
    return false;
  }

  // Try phase 2 from the phase-1 solution in path[0..d1). When one is found
  // it is shorter than the best so far (bestLen bounds the attempts).
  function tryPhase2(d1) {
    let fr = fr0;
    let urftodlf = urf0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      fr = frMove[fr * 18 + m];
      urftodlf = urfMove[urftodlf * 18 + m];
      parity = parityMove[parity * 18 + m];
      urtoul = urToUlMove[urtoul * 18 + m];
      ubtodf = ubToDfMove[ubtodf * 18 + m];
    }
    const urtodf = merge[urtoul * 336 + ubtodf];
    if (urtodf < 0) return;
    const slice24 = fr % 24;
    const lastFace = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const aa = sliceUrToDf[(urtodf * 24 + slice24) * 2 + parity];
    const bb = sliceUrf[(urftodlf * 24 + slice24) * 2 + parity];
    const d2min = aa > bb ? aa : bb;
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d1 + d2, urtodf, urftodlf, slice24, parity, lastFace)) {
        bestMoves = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (firstOnly) stopSearch = true;
        return;
      }
      if (stopSearch) return;
    }
  }

  // Phase 1: iterative deepening to the subgroup, enumerating every
  // solution of exactly `target` moves. At each solution, phase 2 is tried,
  // unless the last phase-1 move is itself a phase-2 move: then the same
  // overall solution is found again with the boundary one move earlier (a
  // phase-2 move cannot leave the subgroup), so trying it here would only
  // repeat work.
  function phase1(depth, target, flip, twist, slice, lastFace) {
    if (++nodes > nodeLimit) {
      stopSearch = true;
      return;
    }
    if (depth === target) {
      const aa = sliceFlip[flip * N_SLICE + slice];
      const bb = sliceTwist[twist * N_SLICE + slice];
      if ((aa > bb ? aa : bb) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        tryPhase2(depth);
      }
      return;
    }
    const aa = sliceFlip[flip * N_SLICE + slice];
    const bb = sliceTwist[twist * N_SLICE + slice];
    if ((aa > bb ? aa : bb) > target - depth) return;
    const list = NEXT1[lastFace];
    for (let i = 0; i < list.length; i++) {
      const m = list[i];
      path[depth] = m;
      phase1(depth + 1, target,
        flipMove[flip * 18 + m], twistMove[twist * 18 + m],
        sliceMove[slice * 18 + m], (m / 3) | 0);
      if (stopSearch) return;
    }
  }

  // Pass 1: the first solution of at most MAX_FIRST_LENGTH moves. If the
  // generous node cap is ever hit without one (not seen on this
  // competition's cubes), retry allowing four more moves. Remember the
  // phase-1 depth the first solution was found at: every lower depth was
  // fully enumerated in this pass and yielded no solution at all, so pass 2
  // need not look at those depths again.
  let firstD1 = 0;
  for (const maxLen of [MAX_FIRST_LENGTH, MAX_FIRST_LENGTH + 4]) {
    firstOnly = true;
    nodeLimit = PASS1_NODE_LIMIT;
    stopSearch = false;
    nodes = 0;
    bestLen = maxLen + 1;
    bestMoves = null;
    for (let d1 = 0; d1 < bestLen && !stopSearch; d1++) {
      phase1(0, d1, flip0, twist0, slice0, 6);
      if (bestMoves !== null) {
        firstD1 = d1;
        break;
      }
    }
    if (bestMoves !== null) break;
  }
  if (bestMoves === null) return [];
  const firstMoves = bestMoves;

  // Pass 2: keep sweeping the phase-1 depths with a fixed node budget,
  // keeping every shorter solution. bestLen only ever shrinks, which
  // tightens every later attempt. The sweep starts at firstD1: lower depths
  // were already exhausted by pass 1 and cannot hold a shorter solution.
  firstOnly = false;
  nodeLimit = IMPROVE_NODES_PER_ORIENTATION;
  stopSearch = false;
  nodes = 0;
  for (let d1 = firstD1; d1 < bestLen && !stopSearch; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }

  // The answer must replay to a solved cube on the cubie model. If the
  // improved solution somehow failed that check, fall back to the first
  // solution; if that failed too, answer empty (valid format, no points)
  // rather than ever writing a wrong solution.
  const check = (moves) => {
    const c = cloneCube(cube);
    for (const m of moves) turnMove(c, m);
    return isSolved(c);
  };
  if (check(bestMoves)) return bestMoves;
  if (check(firstMoves)) return firstMoves;
  return [];
}

// The inverse of a cubie cube: invert the permutations and negate the
// orientations (a corner's twist becomes 3 minus itself, an edge's flip
// stays itself, since flipping twice is the identity).
function invertCube(c) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[c.cp[i]] = i;
    co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[c.ep[i]] = i;
    eo[c.ep[i]] = c.eo[i];
  }
  return { cp, co, ep, eo };
}

// The inverse of a move list: reverse the order, and turn every quarter
// turn into its counter-quarter turn (half turns stay half turns).
function invertMoves(moves) {
  return moves.slice().reverse().map((m) => {
    const face = (m / 3) | 0;
    const power = m % 3;
    return face * 3 + (power === 1 ? 1 : 2 - power);
  });
}

// Solve one cube by searching it twice: once as given, once inverted. A
// solution of the inverse cube, inverted back, solves the original cube in
// exactly the same number of moves, and the optimal length is the same for
// both — but the two-phase search explores a different tree for each, so one
// of the two usually finds a shorter answer within the same node budget.
// The improvement budget is split evenly between the two orientations and
// the shorter verified answer wins.
function solveCube(cube) {
  const fwd = solveOriented(cube);
  const inv = invertMoves(solveOriented(invertCube(cube)));
  if (fwd.length === 0) return inv;
  if (inv.length === 0) return fwd;
  return inv.length < fwd.length ? inv : fwd;
}

// ---------------------------------------------------------------------------
// The entry point: read every cube under the input directory, solve it,
// write its solution. A cube that cannot be parsed still gets a valid
// (empty) answer so one bad instance can never sink the other nine.

const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildTables();
for (const id of readdirSync(INPUT_DIR).sort()) {
  let moves = [];
  try {
    const text = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
    const cube = fromFacelets(text);
    if (cube !== null) moves = solveCube(cube);
  } catch {
    moves = [];
  }
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
