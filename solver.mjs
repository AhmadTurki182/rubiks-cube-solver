// Rubik's Cube two-phase solver — my own implementation of Kociemba's
// two-phase algorithm (public algorithm; see Herbert Kociemba's Cube
// Explorer and the min2phase / kociemba references named in the bounty).
// Written from scratch in this session: cubie model, coordinates, move
// tables, pruning tables (BFS) and a node-budgeted IDA* search that keeps
// looking for shorter solutions after the first one. Deterministic: the
// search counts nodes, never the clock, so two runs write identical bytes.

const FACES = 'URFDLB';

// Corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR.
const C_N = 8;
const E_N = 12;

// The six clockwise quarter turns as cubie permutations + orientation deltas.
// cp[to] = which corner moves to slot `to`; co[to] = twist added there (and
// likewise ep / eo for edges). Standard cube geometry.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const moveFace = (m) => (m / 3) | 0;
const movePower = (m) => m % 3;

// Facelet layout (Kociemba order U R F D L B, nine facelets each).
const fIdx = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fIdx('U', 9), fIdx('R', 1), fIdx('F', 3)], [fIdx('U', 7), fIdx('F', 1), fIdx('L', 3)],
  [fIdx('U', 1), fIdx('L', 1), fIdx('B', 3)], [fIdx('U', 3), fIdx('B', 1), fIdx('R', 3)],
  [fIdx('D', 3), fIdx('F', 9), fIdx('R', 7)], [fIdx('D', 1), fIdx('L', 9), fIdx('F', 7)],
  [fIdx('D', 7), fIdx('B', 9), fIdx('L', 7)], [fIdx('D', 9), fIdx('R', 9), fIdx('B', 7)],
];
const EDGE_FACELET = [
  [fIdx('U', 6), fIdx('R', 2)], [fIdx('U', 8), fIdx('F', 2)], [fIdx('U', 4), fIdx('L', 2)], [fIdx('U', 2), fIdx('B', 2)],
  [fIdx('D', 6), fIdx('R', 8)], [fIdx('D', 2), fIdx('F', 8)], [fIdx('D', 4), fIdx('L', 8)], [fIdx('D', 8), fIdx('B', 8)],
  [fIdx('F', 6), fIdx('R', 4)], [fIdx('F', 4), fIdx('L', 6)], [fIdx('B', 6), fIdx('L', 4)], [fIdx('B', 4), fIdx('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Scratch for Cube.quarter (single-threaded use).
const Q_CP = new Array(8);
const Q_CO = new Array(8);
const Q_EP = new Array(12);
const Q_EO = new Array(12);

class Cube {
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  // Apply one clockwise quarter turn of face `face` (0..5) to this cube.
  // Writes through scratch arrays so table generation allocates nothing.
  quarter(face) {
    const m = BASIC[face];
    for (let to = 0; to < 8; to++) {
      const from = m.cp[to];
      Q_CP[to] = this.cp[from];
      Q_CO[to] = (this.co[from] + m.co[to]) % 3;
    }
    for (let to = 0; to < 12; to++) {
      const from = m.ep[to];
      Q_EP[to] = this.ep[from];
      Q_EO[to] = (this.eo[from] + m.eo[to]) % 2;
    }
    for (let i = 0; i < 8; i++) { this.cp[i] = Q_CP[i]; this.co[i] = Q_CO[i]; }
    for (let i = 0; i < 12; i++) { this.ep[i] = Q_EP[i]; this.eo[i] = Q_EO[i]; }
    return this;
  }
  // Apply move number m (face * 3 + power: 0 quarter, 1 half, 2 counter).
  turn(m) {
    const n = (m % 3) + 1;
    for (let k = 0; k < n; k++) this.quarter((m / 3) | 0);
    return this;
  }
  apply(moves) {
    for (const m of moves) this.turn(m);
    return this;
  }
  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
  toFacelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++) {
      for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = CORNER_COLOR[this.cp[i]][n];
    }
    for (let i = 0; i < 12; i++) {
      for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = EDGE_COLOR[this.ep[i]][n];
    }
    return out.join('');
  }
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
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
    if (c.toFacelets() !== s) return null;
    return c;
  }
}

// Corner permutation parity (0 even, 1 odd).
function cornerParity(cube) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cube.cp[j] > cube.cp[i]) s++;
  return s % 2;
}

// ---------------------------------------------------------------- combinatorics

function cnk(n, k) {
  if (k < 0 || k > n || n < 0) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i > n - k; i--, j++) { s = (s * i) / j; }
  return s;
}
function fact(n) {
  let r = 1;
  for (let i = 2; i <= n; i++) r *= i;
  return r;
}

// Scratch arrays reused by every coordinate call, so the hot paths allocate
// nothing. All coordinate work here is single-threaded.
const SCRATCH_POS = new Array(12);
const SCRATCH_VALS = new Array(12);
const SCRATCH_REM = new Array(12);

// Lehmer code of `vals` (a permutation of consecutive values), base factorial.
function lehmerRank(vals, k) {
  let b = 0;
  for (let j = 0; j < k; j++) {
    let d = 0;
    for (let t = j + 1; t < k; t++) if (vals[t] < vals[j]) d++;
    b += d * fact(k - 1 - j);
  }
  return b;
}
// Inverse: writes the permutation into `out` (length k), values start..end.
function lehmerUnrank(b, start, k, out) {
  for (let v = 0; v < k; v++) SCRATCH_REM[v] = start + v;
  let len = k;
  for (let j = 0; j < k; j++) {
    const f = fact(k - 1 - j);
    const d = (b / f) | 0;
    b %= f;
    out[j] = SCRATCH_REM[d];
    for (let t = d; t < len - 1; t++) SCRATCH_REM[t] = SCRATCH_REM[t + 1];
    len--;
  }
}

// Rank of an increasing position list under the forward combinadic:
// rank = sum_j C(pos[j], j + 1). Unrank by the greedy largest choice,
// writing into `out`.
function combRankFwd(pos, k) {
  let a = 0;
  for (let j = 0; j < k; j++) a += cnk(pos[j], j + 1);
  return a;
}
function combUnrankFwd(a, k, out) {
  for (let j = k - 1; j >= 0; j--) {
    let p = j;
    while (cnk(p + 1, j + 1) <= a) p++;
    a -= cnk(p, j + 1);
    out[j] = p;
  }
}
// Reverse combinadic (positions counted from the top of the cube):
// with q[i] = n - 1 - pos[k - 1 - i], rank = sum_i C(q[i], i + 1).
function combRankRev(pos, k, n) {
  let a = 0;
  for (let i = 0; i < k; i++) a += cnk(n - 1 - pos[k - 1 - i], i + 1);
  return a;
}
function combUnrankRev(a, k, n, out) {
  for (let i = k - 1; i >= 0; i--) {
    let q = i;
    while (cnk(q + 1, i + 1) <= a) q++;
    a -= cnk(q, i + 1);
    out[k - 1 - i] = n - 1 - q;
  }
}

// A permutation coordinate: the k cubies `start..end` among the slots of
// `slots` (default: every slot). index = combRank * k! + lehmerRank.
// `fromEnd` picks the reverse combinadic, under which the solved slice set
// ranks 0 (used for FRtoBR). URtoDF tracks its six edges only inside the
// eight non-slice slots, which is where they live in phase 2 (size 20,160);
// get() answers -1 when the cube is outside that range, a case the search
// never asks about (phase 2 only ever applies its own ten moves).
function permCoord(isCorner, start, end, fromEnd, slots) {
  const n = isCorner ? C_N : E_N;
  const name = isCorner ? 'cp' : 'ep';
  const k = end - start + 1;
  const fk = fact(k);
  const slotList = slots ?? Array.from({ length: n }, (_, i) => i);
  const m = slotList.length;
  const size = cnk(m, k) * fk;
  return {
    size,
    get(cube) {
      const perm = cube[name];
      let c = 0;
      for (let j = 0; j < m; j++) {
        const slot = slotList[j];
        if (perm[slot] >= start && perm[slot] <= end) { SCRATCH_POS[c] = j; SCRATCH_VALS[c] = perm[slot]; c++; }
      }
      if (c !== k) return -1;
      const a = fromEnd ? combRankRev(SCRATCH_POS, k, m) : combRankFwd(SCRATCH_POS, k);
      return a * fk + lehmerRank(SCRATCH_VALS, k);
    },
    set(cube, index) {
      const b = index % fk;
      const a = (index / fk) | 0;
      lehmerUnrank(b, start, k, SCRATCH_VALS);
      if (fromEnd) combUnrankRev(a, k, m, SCRATCH_POS); else combUnrankFwd(a, k, SCRATCH_POS);
      const perm = cube[name];
      for (let j = 0; j < n; j++) perm[j] = -1;
      for (let j = 0; j < k; j++) perm[slotList[SCRATCH_POS[j]]] = SCRATCH_VALS[j];
      // Fill the rest with the untracked cubies, in increasing order.
      let v = 0;
      for (let j = 0; j < n; j++) {
        if (perm[j] === -1) {
          while (v >= start && v <= end) v++;
          perm[j] = v++;
        }
      }
      return cube;
    },
  };
}

const COORD = {
  twist: {
    size: 2187,
    get(cube) {
      let v = 0;
      for (let i = 0; i <= 6; i++) v = 3 * v + cube.co[i];
      return v;
    },
    set(cube, index) {
      let parity = 0;
      let t = index;
      for (let i = 6; i >= 0; i--) {
        const ori = t % 3;
        t = (t / 3) | 0;
        cube.co[i] = ori;
        parity += ori;
      }
      cube.co[7] = (3 - (parity % 3)) % 3;
      return cube;
    },
  },
  flip: {
    size: 2048,
    get(cube) {
      let v = 0;
      for (let i = 0; i <= 10; i++) v = 2 * v + cube.eo[i];
      return v;
    },
    set(cube, index) {
      let parity = 0;
      let t = index;
      for (let i = 10; i >= 0; i--) {
        const ori = t % 2;
        t = (t / 2) | 0;
        cube.eo[i] = ori;
        parity += ori;
      }
      cube.eo[11] = (2 - (parity % 2)) % 2;
      return cube;
    },
  },
  FRtoBR: permCoord(false, 8, 11, true),
  URFtoDLF: permCoord(true, 0, 5, false),
  URtoDF: permCoord(false, 0, 5, false, [0, 1, 2, 3, 4, 5, 6, 7]),
  URtoUL: permCoord(false, 0, 2, false),
  UBtoDF: permCoord(false, 3, 5, false),
};

// Move table for a coordinate: table[i * 18 + m] = coordinate after move m.
function moveTable(coord) {
  const table = new Int32Array(coord.size * 18);
  const cube = new Cube();
  for (let i = 0; i < coord.size; i++) {
    coord.set(cube, i);
    for (let face = 0; face < 6; face++) {
      for (let p = 0; p < 3; p++) {
        cube.quarter(face);
        table[i * 18 + face * 3 + p] = coord.get(cube);
      }
      cube.quarter(face); // fourth quarter turn restores the set state
    }
  }
  return table;
}

// ---------------------------------------------------------------- pruning tables

const N_SLICE = 495; // C(12,4): which slots hold the four slice edges
const N_SLICE2 = 24; // 4!: their arrangement inside the slice
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U U2 U' R2 F2 D D2 D' L2 B2
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// A quarter or counter turn flips corner parity; a half turn keeps it.
const parityAfter = (parity, m) => ((m % 3) === 1 ? parity : parity ^ 1);

// Breadth-first distances from 0 over `moves`, following `next(i, m)`.
function pruningTable(size, moves, next) {
  const dist = new Uint8Array(size).fill(255);
  dist[0] = 0;
  const queue = [0];
  let head = 0;
  let done = 1;
  while (head < queue.length) {
    const i = queue[head++];
    const d = dist[i];
    for (let k = 0; k < moves.length; k++) {
      const j = next(i, moves[k]);
      if (dist[j] === 255) {
        dist[j] = d + 1;
        queue.push(j);
        done++;
        if (done === size) return dist;
      }
    }
  }
  return dist;
}

const T = {};
let tablesReady = false;

function initTables() {
  if (tablesReady) return;
  T.twist = moveTable(COORD.twist);
  T.flip = moveTable(COORD.flip);
  T.FRtoBR = moveTable(COORD.FRtoBR);
  T.URFtoDLF = moveTable(COORD.URFtoDLF);
  T.URtoDF = moveTable(COORD.URtoDF);
  T.URtoUL = moveTable(COORD.URtoUL);
  T.UBtoDF = moveTable(COORD.UBtoDF);
  // Merge the two 3-edge coordinates into the 6-edge one (only valid in G1,
  // where each 3-edge coordinate is below 336 = C(8,3) * 3!).
  T.merge = new Int32Array(336 * 336).fill(-1);
  const a = new Cube();
  const b = new Cube();
  const comb = new Cube();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      COORD.URtoUL.set(a, x);
      COORD.UBtoDF.set(b, y);
      // Combine: slots holding edges 0..2 come from a, slots holding 3..5
      // from b; a shared slot means this pair names no real cube.
      let bad = false;
      const ep = new Array(12).fill(-1);
      for (let j = 0; j < 12; j++) {
        if (a.ep[j] >= 0 && a.ep[j] <= 2) ep[j] = a.ep[j];
        if (b.ep[j] >= 3 && b.ep[j] <= 5) {
          if (ep[j] !== -1) { bad = true; break; }
          ep[j] = b.ep[j];
        }
      }
      if (bad) continue;
      let next = 6;
      for (let j = 0; j < 12; j++) if (ep[j] === -1) ep[j] = next++;
      comb.ep = ep;
      // URtoDF.get only reads slots holding edges 0..5, so the filler above
      // (edges 6..11 in order) cannot change the result.
      T.merge[x * 336 + y] = COORD.URtoDF.get(comb);
    }
  }
  const all18 = Array.from({ length: 18 }, (_, m) => m);
  // Slice transition, depending on the slice rank alone (arrangement 0):
  // sliceTrans[slice * 18 + m] is the slice rank after move m.
  T.sliceTrans = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) T.sliceTrans[s * 18 + m] = (T.FRtoBR[s * 24 * 18 + m] / 24) | 0;
  }
  // Arrangement transition inside the solved slice (phase-2 moves only).
  T.arrTrans = new Int32Array(N_SLICE2 * 18);
  for (let s = 0; s < N_SLICE2; s++) {
    for (let m = 0; m < 18; m++) T.arrTrans[s * 18 + m] = T.FRtoBR[s * 18 + m];
  }
  T.sliceTwist = pruningTable(N_SLICE * 2187, all18, (i, m) => {
    const slice = i % N_SLICE;
    const twist = (i / N_SLICE) | 0;
    return T.twist[twist * 18 + m] * N_SLICE + T.sliceTrans[slice * 18 + m];
  });
  T.sliceFlip = pruningTable(N_SLICE * 2048, all18, (i, m) => {
    const slice = i % N_SLICE;
    const flip = (i / N_SLICE) | 0;
    return T.flip[flip * 18 + m] * N_SLICE + T.sliceTrans[slice * 18 + m];
  });
  T.sliceURFtoDLFParity = pruningTable(N_SLICE2 * 20160 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const s = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.URFtoDLF[c * 18 + m] * N_SLICE2 + T.arrTrans[s * 18 + m]) * 2 + parityAfter(parity, m);
  });
  T.sliceURtoDFParity = pruningTable(N_SLICE2 * 20160 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const s = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.URtoDF[c * 18 + m] * N_SLICE2 + T.arrTrans[s * 18 + m]) * 2 + parityAfter(parity, m);
  });
  tablesReady = true;
}

// ---------------------------------------------------------------- the search

// Moves allowed after a move of face `last` (6 = none yet): never the same
// face twice running, and opposite faces only in the order U D, R L, F B
// (so D may follow U, but U may not follow D).
function allowedFaces(last) {
  const out = [];
  for (let face = 0; face < 6; face++) {
    if (last !== 6 && face === last) continue;
    if (last !== 6 && last >= 3 && face === last - 3) continue;
    out.push(face);
  }
  return out;
}
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last <= 6; last++) {
  const faces = allowedFaces(last);
  const l1 = [];
  for (const face of faces) for (let p = 0; p < 3; p++) l1.push(face * 3 + p);
  NEXT1.push(l1);
  NEXT2.push(MOVES2.filter((m) => faces.includes(moveFace(m))));
}

// Solve one cube. Keeps searching after its first solution for shorter ones
// until `nodeBudget` search nodes are spent, so the answer is a function of
// the budget alone — never of the clock. Returns {moves, nodes}; moves is
// null only when no solution of at most 22 moves fits the budget.
export function solveCube(cube, nodeBudget) {
  initTables();
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);

  const path = new Int8Array(64);
  let best = null;
  let bestLen = 23; // only solutions of at most 22 moves count
  let spent = 0;
  let stop = false;

  const h1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[N_SLICE * flip + slice], T.sliceTwist[N_SLICE * twist + slice]);
  const h2 = (urtodf, urftodlf, fr, parity) =>
    Math.max(
      T.sliceURtoDFParity[(N_SLICE2 * urtodf + fr) * 2 + parity],
      T.sliceURFtoDLFParity[(N_SLICE2 * urftodlf + fr) * 2 + parity],
    );

  function phase2(depth, togo, urtodf, urftodlf, fr, parity, last) {
    if (++spent > nodeBudget) { stop = true; return false; }
    if (togo === 0) return h2(urtodf, urftodlf, fr, parity) === 0;
    if (h2(urtodf, urftodlf, fr, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        T.URtoDF[urtodf * 18 + m], T.URFtoDLF[urftodlf * 18 + m],
        T.FRtoBR[fr * 18 + m], parityAfter(parity, m), moveFace(m))) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0;
    let fr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = T.URFtoDLF[urftodlf * 18 + m];
      fr = T.FRtoBR[fr * 18 + m];
      parity = parityAfter(parity, m);
      urtoul = T.URtoUL[urtoul * 18 + m];
      ubtodf = T.UBtoDF[ubtodf * 18 + m];
    }
    const urtodf = T.merge[urtoul * 336 + ubtodf];
    if (urtodf < 0) return; // no real cube merges here; defensive only
    const last = d1 === 0 ? 6 : moveFace(path[d1 - 1]);
    const d2min = h2(urtodf, urftodlf, fr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, fr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodeBudget) { stop = true; return; }
    if (togo === 0) {
      // In the subgroup, and the last phase-1 move is not itself a phase-2
      // move (that solution belongs to a shorter phase 1 instead).
      if (h1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (h1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1,
        T.flip[flip * 18 + m], T.twist[twist * 18 + m],
        (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0, moveFace(m));
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
    if (bestLen <= 14) break; // 14 moves already earns the full 1,000 points
  }
  return { moves: best, nodes: spent };
}

export { Cube, moveName, cornerParity, initTables, COORD, T };
