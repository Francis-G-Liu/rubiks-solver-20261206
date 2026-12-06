// Rubik's Cube solver for make.fun rubiks-cube-solver-01 (run 20261206).
//
// Approach: a two-phase (Kociemba-style) search written from scratch.
//   * The cube model is derived geometrically: every facelet has a 3D
//     position and an outward normal, and a face turn is a -90 degree
//     rotation of one layer about the face normal. Cubie permutations and
//     orientations are read off that geometry, so no move table is copied
//     from anywhere.
//   * Phase 1 drives twist, flip and UD-slice coordinates to the subgroup
//     G1 = <U,D,R2,L2,F2,B2>; phase 2 solves inside G1 with corner-perm,
//     UD-edge-perm and slice-perm coordinates. All move tables and BFS
//     pruning tables are generated at startup.
//   * Shortening: phase-1 solutions are enumerated depth by depth; each is
//     finished with an optimal phase-2 search bounded by the best total so
//     far. The same search also runs on the inverse cube and on the cube
//     conjugated by rotations that move the UD axis to the RL and FB axes,
//     which give different two-phase decompositions. A final pass replaces
//     short windows of the move sequence by shorter sequences with the
//     same cubie effect.
//   * Determinism: work is budgeted by search-node counts, never by the
//     clock, so two runs write identical bytes.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';

// ---------------------------------------------------------------- geometry
// Facelet index = face*9 + row*3 + col, faces U,R,F,D,L,B (Kociemba order).
// Each facelet gets a cubie position (x,y,z) in {-1,0,1}^3 and a normal.
const NORMALS = [
  [0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1],
];
function faceletPos(face, row, col) {
  switch (face) {
    case 0: return [col - 1, 1, row - 1];        // U: row 0 is the B side
    case 1: return [1, 1 - row, 1 - col];        // R: col 0 is the F side
    case 2: return [col - 1, 1 - row, 1];        // F
    case 3: return [col - 1, -1, 1 - row];       // D: row 0 is the F side
    case 4: return [-1, 1 - row, col - 1];       // L: col 0 is the B side
    default: return [1 - col, 1 - row, -1];      // B: col 0 is the R side
  }
}
const FPOS = [];   // position of each facelet
const FNORM = [];  // normal of each facelet
const FIDX = new Map(); // "x,y,z|nx,ny,nz" -> facelet index
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const i = f * 9 + r * 3 + c;
      FPOS[i] = faceletPos(f, r, c);
      FNORM[i] = NORMALS[f];
      FIDX.set(FPOS[i].join(',') + '|' + NORMALS[f].join(','), i);
    }
  }
}
const faceletAt = (p, n) => FIDX.get(p.join(',') + '|' + n.join(','));

// Rotate vector v by -90 degrees about unit axis a (a clockwise turn seen
// from the tip of a): v' = a*(a.v) - a x v.
function rotCW(a, v) {
  const d = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
  return [
    a[0] * d - (a[1] * v[2] - a[2] * v[1]),
    a[1] * d - (a[2] * v[0] - a[0] * v[2]),
    a[2] * d - (a[0] * v[1] - a[1] * v[0]),
  ];
}
// Rotate by +90 degrees about a: v' = a*(a.v) + a x v.
function rotCCW(a, v) {
  const d = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
  return [
    a[0] * d + (a[1] * v[2] - a[2] * v[1]),
    a[1] * d + (a[2] * v[0] - a[0] * v[2]),
    a[2] * d + (a[0] * v[1] - a[1] * v[0]),
  ];
}

// Facelet permutation of a move: PERM[m][src] = dest facelet index.
// Move number m = face*3 + power, power 0 = quarter CW, 1 = half, 2 = CCW.
const PERM = [];
for (let face = 0; face < 6; face++) {
  const a = NORMALS[face];
  const cw = new Array(54);
  for (let i = 0; i < 54; i++) {
    const p = FPOS[i];
    if (p[0] * a[0] + p[1] * a[1] + p[2] * a[2] === 1) {
      cw[i] = faceletAt(rotCW(a, p), rotCW(a, FNORM[i]));
    } else {
      cw[i] = i;
    }
  }
  PERM[face * 3] = cw;
  const half = new Array(54);
  const ccw = new Array(54);
  for (let i = 0; i < 54; i++) {
    half[i] = cw[cw[i]];
    ccw[i] = cw[half[i]];
  }
  PERM[face * 3 + 1] = half;
  PERM[face * 3 + 2] = ccw;
}
function applyPermToString(s, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = s[i];
  return out.join('');
}
const SOLVED_STR = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// ------------------------------------------------------------------- cubies
// Corner positions: URF UFL ULB UBR DFR DLF DBL DRB.
// Edge positions:   UR UF UL UB DR DF DL DB FR FL BL BR.
const CPOS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EPOS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
const posKey = (p) => p.join(',');
const CIDX = new Map(CPOS.map((p, i) => [posKey(p), i]));
const EIDX = new Map(EPOS.map((p, i) => [posKey(p), i]));
const axisNormal = (p, ax) => {
  const n = [0, 0, 0];
  n[ax] = p[ax];
  return n;
};
const colorOfNormal = (n) =>
  n[1] === 1 ? 'U' : n[1] === -1 ? 'D' :
  n[0] === 1 ? 'R' : n[0] === -1 ? 'L' :
  n[2] === 1 ? 'F' : 'B';

// For each corner position, its three facelets in an order whose first entry
// is the U/D facelet and whose normals have determinant -1; with that fixed
// handedness, corner orientations add modulo 3 under moves.
const CTRIPLE = CPOS.map((p) => {
  const ny = axisNormal(p, 1);
  const nx = axisNormal(p, 0);
  const nz = axisNormal(p, 2);
  // det(ny, a, b) = ny . (a x b); pick the order giving -1.
  const cross = [
    nx[1] * nz[2] - nx[2] * nz[1],
    nx[2] * nz[0] - nx[0] * nz[2],
    nx[0] * nz[1] - nx[1] * nz[0],
  ];
  const det = ny[0] * cross[0] + ny[1] * cross[1] + ny[2] * cross[2];
  const rest = det === -1 ? [nx, nz] : [nz, nx];
  return [ny, rest[0], rest[1]].map((n) => faceletAt(p, n));
});
// Colours of each home corner's stickers, in its triple order.
const CCOLOR = CPOS.map((p, i) =>
  CTRIPLE[i].map((fi) => colorOfNormal(FNORM[fi])),
);
// For each edge position, its two facelets: primary first (the U/D facelet
// for UD edges, the F/B facelet for slice edges).
const EPAIR = EPOS.map((p) => {
  const axes = [0, 1, 2].filter((ax) => p[ax] !== 0);
  const primaryAx = p[1] !== 0 ? 1 : 2;
  const otherAx = axes.find((ax) => ax !== primaryAx);
  return [faceletAt(p, axisNormal(p, primaryAx)), faceletAt(p, axisNormal(p, otherAx))];
});
const ECOLOR = EPOS.map((p, i) => EPAIR[i].map((fi) => colorOfNormal(FNORM[fi])));

function cubieFromFacelets(s) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const t = CTRIPLE[i];
    let ori = 0;
    while (ori < 3 && s[t[ori]] !== 'U' && s[t[ori]] !== 'D') ori++;
    const cols = [s[t[0]], s[t[1]], s[t[2]]];
    const home = [
      cols.includes('R') ? 1 : -1,
      cols[ori] === 'U' ? 1 : -1,
      cols.includes('F') ? 1 : -1,
    ];
    cp[i] = CIDX.get(posKey(home));
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const c0 = s[EPAIR[i][0]];
    const c1 = s[EPAIR[i][1]];
    const home = [0, 0, 0];
    for (const c of [c0, c1]) {
      if (c === 'R') home[0] = 1; else if (c === 'L') home[0] = -1;
      else if (c === 'U') home[1] = 1; else if (c === 'D') home[1] = -1;
      else if (c === 'F') home[2] = 1; else home[2] = -1;
    }
    const id = EIDX.get(posKey(home));
    ep[i] = id;
    const primary = id < 8
      ? (c0 === 'U' || c0 === 'D' ? c0 : c1)
      : (c0 === 'F' || c0 === 'B' ? c0 : c1);
    eo[i] = c0 === primary ? 0 : 1;
  }
  return { cp, co, ep, eo };
}
function faceletsFromCubie(c) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACES[f];
  for (let i = 0; i < 8; i++) {
    const cols = CCOLOR[c.cp[i]];
    for (let k = 0; k < 3; k++) out[CTRIPLE[i][k]] = cols[(k - c.co[i] + 3) % 3];
  }
  for (let i = 0; i < 12; i++) {
    const cols = ECOLOR[c.ep[i]];
    out[EPAIR[i][0]] = cols[c.eo[i]];
    out[EPAIR[i][1]] = cols[1 - c.eo[i]];
  }
  return out.join('');
}
const solvedCubie = () => ({
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
});
// Cubie form of each of the 18 moves, read off the geometric facelet model.
const CMOVE = PERM.map((perm) => cubieFromFacelets(applyPermToString(SOLVED_STR, perm)));
function applyMove(c, m) {
  const mv = CMOVE[m];
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const from = mv.cp[i];
    cp[i] = c.cp[from];
    co[i] = (c.co[from] + mv.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const from = mv.ep[i];
    ep[i] = c.ep[from];
    eo[i] = (c.eo[from] + mv.eo[i]) & 1;
  }
  return { cp, co, ep, eo };
}
function invertCubie(c) {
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

// -------------------------------------------------------------- coordinates
const Cnk = (n, k) => {
  if (k < 0 || n < k) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
};
function twistCoord(c) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + c.co[i];
  return t;
}
function flipCoord(c) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + c.eo[i];
  return f;
}
function sliceCoord(c) {
  let rank = 0;
  let k = 0;
  for (let i = 0; i < 12; i++) {
    if (c.ep[i] >= 8) {
      k++;
      rank += Cnk(i, k);
    }
  }
  return rank;
}
const SLICE_GOAL = 494; // slice edges on positions 8..11
function permRank(p) {
  let rank = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    rank = rank * (n - i) + smaller;
  }
  return rank;
}
function permUnrank(rank, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const out = new Array(n);
  const fact = [1];
  for (let i = 1; i <= n; i++) fact[i] = fact[i - 1] * i;
  for (let i = 0; i < n; i++) {
    const f = fact[n - 1 - i];
    const k = Math.floor(rank / f);
    rank -= k * f;
    out[i] = avail.splice(k, 1)[0];
  }
  return out;
}
const cornerCoord = (c) => permRank(c.cp);
const edgeCoord = (c) => permRank(c.ep.slice(0, 8));
const slicePermCoord = (c) => permRank(c.ep.slice(8).map((e) => e - 8));

// Move tables. Phase-2 moves: U,U2,U',D,D2,D',R2,L2,F2,B2.
const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const ALLMOVES = Array.from({ length: 18 }, (_, i) => i);
// Builders write representatives into reused arrays and apply moves into a
// reused scratch cubie, so building the tables allocates almost nothing.
function buildMoveTable(size, fillRep, coord, moves) {
  const tab = new Uint16Array(size * moves.length);
  const rep = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  const tmp = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  for (let v = 0; v < size; v++) {
    fillRep(v, rep);
    for (let mi = 0; mi < moves.length; mi++) {
      const mv = CMOVE[moves[mi]];
      for (let i = 0; i < 8; i++) {
        const from = mv.cp[i];
        tmp.cp[i] = rep.cp[from];
        tmp.co[i] = (rep.co[from] + mv.co[i]) % 3;
      }
      for (let i = 0; i < 12; i++) {
        const from = mv.ep[i];
        tmp.ep[i] = rep.ep[from];
        tmp.eo[i] = (rep.eo[from] + mv.eo[i]) & 1;
      }
      tab[v * moves.length + mi] = coord(tmp);
    }
  }
  return tab;
}
const fillIdentity = (r) => {
  for (let i = 0; i < 8; i++) { r.cp[i] = i; r.co[i] = 0; }
  for (let i = 0; i < 12; i++) { r.ep[i] = i; r.eo[i] = 0; }
};
const twistMove = buildMoveTable(2187, (t, r) => {
  fillIdentity(r);
  let sum = 0;
  for (let i = 6; i >= 0; i--) { r.co[i] = t % 3; sum += r.co[i]; t = Math.floor(t / 3); }
  r.co[7] = (3 - (sum % 3)) % 3;
}, (c) => twistCoord(c), ALLMOVES);
const flipMove = buildMoveTable(2048, (f, r) => {
  fillIdentity(r);
  let sum = 0;
  for (let i = 10; i >= 0; i--) { r.eo[i] = f & 1; sum += r.eo[i]; f >>= 1; }
  r.eo[11] = sum & 1;
}, (c) => flipCoord(c), ALLMOVES);
const sliceMove = buildMoveTable(495, (rank, r) => {
  fillIdentity(r);
  const pos = [];
  let rr = rank;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (Cnk(p + 1, k) <= rr) p++;
    pos[k - 1] = p;
    rr -= Cnk(p, k);
  }
  let si = 8;
  let ui = 0;
  for (let i = 0; i < 12; i++) r.ep[i] = pos.includes(i) ? si++ : ui++;
}, (c) => sliceCoord(c), ALLMOVES);
const cornerMove = buildMoveTable(40320, (rank, r) => {
  fillIdentity(r);
  const p = permUnrank(rank, 8);
  for (let i = 0; i < 8; i++) r.cp[i] = p[i];
}, (c) => cornerCoord(c), P2MOVES);
const edgeMove = buildMoveTable(40320, (rank, r) => {
  fillIdentity(r);
  const p = permUnrank(rank, 8);
  for (let i = 0; i < 8; i++) r.ep[i] = p[i];
}, (c) => edgeCoord(c), P2MOVES);
const slicePermMove = buildMoveTable(24, (rank, r) => {
  fillIdentity(r);
  const p = permUnrank(rank, 4);
  for (let i = 0; i < 4; i++) r.ep[8 + i] = 8 + p[i];
}, (c) => slicePermCoord(c), P2MOVES);
const cornerMoveAll = buildMoveTable(40320, (rank, r) => {
  fillIdentity(r);
  const p = permUnrank(rank, 8);
  for (let i = 0; i < 8; i++) r.cp[i] = p[i];
}, (c) => cornerCoord(c), ALLMOVES);

// BFS pruning tables over coordinate pairs.
function buildPruning(sizeA, moveA, nMovesA, sizeB, moveB, nMovesB, startA, startB) {
  const dist = new Uint8Array(sizeA * sizeB).fill(255);
  const qa = new Int32Array(sizeA * sizeB);
  const qb = new Int32Array(sizeA * sizeB);
  let head = 0;
  let tail = 0;
  dist[startA * sizeB + startB] = 0;
  qa[tail] = startA;
  qb[tail] = startB;
  tail++;
  while (head < tail) {
    const a = qa[head];
    const b = qb[head];
    head++;
    const d = dist[a * sizeB + b] + 1;
    const aBase = a * nMovesA;
    const bBase = b * nMovesB;
    for (let mi = 0; mi < nMovesA; mi++) {
      const na = moveA[aBase + mi];
      const nb = moveB[bBase + mi];
      const idx = na * sizeB + nb;
      if (dist[idx] === 255) {
        dist[idx] = d;
        qa[tail] = na;
        qb[tail] = nb;
        tail++;
      }
    }
  }
  return dist;
}
const prunSliceTwist = buildPruning(495, sliceMove, 18, 2187, twistMove, 18, SLICE_GOAL, 0);
const prunSliceFlip = buildPruning(495, sliceMove, 18, 2048, flipMove, 18, SLICE_GOAL, 0);
const prunCornerSlice = buildPruning(40320, cornerMove, 10, 24, slicePermMove, 10, 0, 0);
const prunEdgeSlice = buildPruning(40320, edgeMove, 10, 24, slicePermMove, 10, 0, 0);
// BFS distance of the corner permutation alone in the full group: a
// total-length bound used to prune phase 1 and to order its children.
// (A joint (corner,slice) table proved no stronger in practice and cost
// several seconds to build.)
const cornerDistAll = (() => {
  const dist = new Uint8Array(40320).fill(255);
  const q = new Int32Array(40320);
  let head = 0;
  let tail = 0;
  dist[0] = 0;
  q[tail++] = 0;
  while (head < tail) {
    const a = q[head++];
    const d = dist[a] + 1;
    const base = a * 18;
    for (let m = 0; m < 18; m++) {
      const na = cornerMoveAll[base + m];
      if (dist[na] === 255) {
        dist[na] = d;
        q[tail++] = na;
      }
    }
  }
  return dist;
})();
const h1 = (slice, twist, flip) => {
  const a = prunSliceTwist[slice * 2187 + twist];
  const b = prunSliceFlip[slice * 2048 + flip];
  return a > b ? a : b;
};
const h2 = (corner, edge, sliceP) => {
  const a = prunCornerSlice[corner * 24 + sliceP];
  const b = prunEdgeSlice[edge * 24 + sliceP];
  return a > b ? a : b;
};

// ------------------------------------------------------------------- search
const faceOfMove = (m) => Math.floor(m / 3);
const axisOfFace = (f) => f % 3; // U/D -> 0, R/L -> 1, F/B -> 2
// Skip a move when the previous move was on the same axis and this face does
// not come after it in the axis order: same-axis turns commute or merge, so
// one canonical order covers every sequence once.
const prunedByAxis = (face, prevFace) =>
  prevFace >= 0 && axisOfFace(face) === axisOfFace(prevFace) && face <= prevFace;
const FACE_OF_MOVE = new Int8Array(18);
for (let m = 0; m < 18; m++) FACE_OF_MOVE[m] = Math.floor(m / 3);
// AXIS_OK[prevFace+1][m]: whether move m may follow a move on prevFace.
const AXIS_OK = [];
for (let pf = -1; pf < 6; pf++) {
  const row = new Uint8Array(18);
  for (let m = 0; m < 18; m++) row[m] = prunedByAxis(FACE_OF_MOVE[m], pf) ? 0 : 1;
  AXIS_OK[pf + 1] = row;
}

function mergeAdjacent(moves) {
  const out = [];
  for (const m of moves) {
    const face = faceOfMove(m);
    const q = (m % 3) + 1;
    if (out.length > 0 && faceOfMove(out[out.length - 1]) === face) {
      const prev = out.pop();
      const nq = ((prev % 3) + 1 + q) % 4;
      if (nq !== 0) out.push(face * 3 + (nq - 1));
    } else {
      out.push(m);
    }
  }
  return out;
}

// Phase 2: bounded DFS inside G1. Finds a finish of length <= limit
// (children tried in order of increasing phase-2 heuristic), or null.
// Looping the limit upward from the heuristic gives an optimal finish.
const P2_FACE = P2MOVES.map((m) => Math.floor(m / 3));
function searchPhase2Bounded(corner, edge, sliceP, limit, ctr) {
  if (h2(corner, edge, sliceP) > limit) return null;
  const path = [];
  let found = null;
  const order = new Int8Array(10);
  const childH = new Int8Array(10);
  // Transposition table: state -> largest remaining depth already proven
  // to have no finish. Different move orders reaching the same state are
  // searched once.
  const tt = new Map();
  const dfs = (c, e, s, remaining, prevFace) => {
    if (found !== null) return;
    ctr.nodes++;
    if (ctr.nodes > ctr.limit) return;
    if (c === 0 && e === 0 && s === 0) {
      found = path.slice();
      return;
    }
    if (remaining === 0) return;
    if (h2(c, e, s) > remaining) return;
    const ttKey = (c * 40320 + e) * 24 + s;
    const ttSeen = tt.get(ttKey);
    if (ttSeen !== undefined && remaining <= ttSeen) return;
    let n = 0;
    for (let mi = 0; mi < 10; mi++) {
      const face = P2_FACE[mi];
      if (prunedByAxis(face, prevFace)) continue;
      const hh = h2(cornerMove[c * 10 + mi], edgeMove[e * 10 + mi], slicePermMove[s * 10 + mi]);
      if (hh > remaining - 1) continue;
      let j = n++;
      while (j > 0 && childH[j - 1] > hh) {
        order[j] = order[j - 1];
        childH[j] = childH[j - 1];
        j--;
      }
      order[j] = mi;
      childH[j] = hh;
    }
    for (let k = 0; k < n; k++) {
      const mi = order[k];
      path.push(P2MOVES[mi]);
      dfs(cornerMove[c * 10 + mi], edgeMove[e * 10 + mi], slicePermMove[s * 10 + mi], remaining - 1, P2_FACE[mi]);
      path.pop();
      if (found !== null || ctr.nodes > ctr.limit) return;
    }
    if (ttSeen === undefined || remaining > ttSeen) tt.set(ttKey, remaining);
  };
  dfs(corner, edge, sliceP, limit, -1);
  return found;
}
function searchPhase2Optimal(corner, edge, sliceP, maxDepth, ctr) {
  for (let limit = h2(corner, edge, sliceP); limit <= maxDepth; limit++) {
    const sol = searchPhase2Bounded(corner, edge, sliceP, limit, ctr);
    if (sol !== null) return sol;
    if (ctr.nodes > ctr.limit) return null;
  }
  return null;
}

// Moves allowed after each previous face (axis-canonical pruning).
const MOVES_BY_PREV = [];
for (let pf = -1; pf < 6; pf++) {
  const list = [];
  for (let m = 0; m < 18; m++) if (!prunedByAxis(FACE_OF_MOVE[m], pf)) list.push(m);
  MOVES_BY_PREV[pf + 1] = list;
}

// Two-phase solve of one cubie. A quick pass at the smallest phase-1 depth
// gives an initial total; then target-bounded searches look for a total
// of T = best-1, best-2, ... : phase-1 DFS pruned by f = depth +
// (corner,slice) distance <= T, each G1 leaf finished by a bounded
// phase-2 search. `ctr` is a shared {nodes, limit} work counter; only a
// solution strictly shorter than `bestBound` is returned.
function rankFrom(arr, offset, n, base) {
  let rank = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    const v = arr[offset + i] - base;
    for (let j = i + 1; j < n; j++) if (arr[offset + j] - base < v) smaller++;
    rank = rank * (n - i) + smaller;
  }
  return rank;
}
function solveTwoPhase(cubie, ctr, bestBound, phase2Cache) {
  const t0 = twistCoord(cubie);
  const f0 = flipCoord(cubie);
  const s0 = sliceCoord(cubie);
  const c0 = cornerCoord(cubie);
  if (t0 === 0 && f0 === 0 && s0 === SLICE_GOAL) {
    const only2 = searchPhase2Optimal(c0, edgeCoord(cubie), slicePermCoord(cubie), bestBound - 1, ctr);
    return only2 !== null && only2.length < bestBound ? only2 : null;
  }
  let best = bestBound;
  let bestMoves = null;
  if (phase2Cache === undefined) phase2Cache = new Map();
  const ep0 = Int8Array.from(cubie.ep);
  const epTmp = new Int8Array(12);
  const epScr = new Int8Array(12);
  const path = [];
  let curD1 = 0;
  let curT = Infinity;
  let tFound = false;

  const leafCoords = (cr) => {
    epTmp.set(ep0);
    for (let i = 0; i < path.length; i++) {
      const mv = CMOVE[path[i]];
      for (let j = 0; j < 12; j++) epScr[j] = epTmp[mv.ep[j]];
      epTmp.set(epScr);
    }
    const sp = rankFrom(epTmp, 8, 4, 8);
    const er = rankFrom(epTmp, 0, 8, 0);
    return { sp, er, hh: h2(cr, er, sp) };
  };

  const finishLeafOptimal = (cr, sp, er, hh, p1) => {
    if (curD1 + hh > best) return;
    const key = (cr * 40320 + er) * 24 + sp;
    const cached = phase2Cache.get(key);
    let p2 = null;
    if (cached !== undefined && cached.moves !== undefined) {
      p2 = cached.moves;
    } else if (cached !== undefined && cached.lb > best - curD1) {
      return;
    } else {
      const maxDepth = best === Infinity ? 24 : best - curD1;
      p2 = searchPhase2Optimal(cr, er, sp, maxDepth, ctr);
      if (p2 !== null) {
        phase2Cache.set(key, { moves: p2 });
      } else if (ctr.nodes <= ctr.limit) {
        phase2Cache.set(key, { lb: maxDepth + 1 });
      }
    }
    if (p2 !== null) {
      const merged = mergeAdjacent(p1.concat(p2));
      if (merged.length < best) {
        best = merged.length;
        bestMoves = merged;
        if (curT === Infinity) curT = best;
      }
    }
  };

  const finishLeafBounded = (cr, sp, er, hh, p1) => {
    if (curD1 + hh > curT) return;
    const key = (cr * 40320 + er) * 24 + sp;
    const cached = phase2Cache.get(key);
    let p2 = null;
    if (cached !== undefined && cached.moves !== undefined) {
      if (cached.moves.length <= curT - curD1) p2 = cached.moves;
      else return;
    } else if (cached !== undefined && cached.lb > curT - curD1) {
      return;
    } else {
      p2 = searchPhase2Bounded(cr, er, sp, curT - curD1, ctr);
      if (p2 !== null) {
        // Cache the exact length only when it is provably optimal for
        // this state (bounded search found it at the heuristic limit).
        if (p2.length === hh) phase2Cache.set(key, { moves: p2 });
      } else if (ctr.nodes <= ctr.limit) {
        phase2Cache.set(key, { lb: curT - curD1 + 1 });
      }
    }
    if (p2 !== null) {
      const merged = mergeAdjacent(p1.concat(p2));
      if (merged.length < best) {
        best = merged.length;
        bestMoves = merged;
      }
      tFound = true;
    }
  };

  const processLeaf = (cr) => {
    const { sp, er, hh } = leafCoords(cr);
    if (curT === Infinity) {
      finishLeafOptimal(cr, sp, er, hh, path.slice());
    } else {
      finishLeafBounded(cr, sp, er, hh, path.slice());
    }
  };

  // Phase-1 DFS. Children are expanded into per-depth buffers and tried
  // in order of increasing (phase-1 heuristic, (corner,slice) distance),
  // which reaches promising leaves early in target-bounded searches.
  const C_mv = new Int8Array(25 * 18);
  const C_tw = new Int32Array(25 * 18);
  const C_fl = new Int32Array(25 * 18);
  const C_sl = new Int32Array(25 * 18);
  const C_co = new Int32Array(25 * 18);
  const C_key = new Int32Array(25 * 18);
  const C_ord = new Int8Array(25 * 18);
  const dfs1 = (tw, fl, sl, co, remaining, prevFace, depth) => {
    ctr.nodes++;
    if (ctr.nodes > ctr.limit || tFound) return;
    if (remaining === 0) {
      if (tw === 0 && fl === 0 && sl === SLICE_GOAL) processLeaf(co);
      return;
    }
    const rem1 = remaining - 1;
    const depth1 = depth + 1;
    const tBase = tw * 18;
    const fBase = fl * 18;
    const sBase = sl * 18;
    const cBase = co * 18;
    const base = depth * 18;
    const moves = MOVES_BY_PREV[prevFace + 1];
    let n = 0;
    for (let i = 0; i < moves.length; i++) {
      const m = moves[i];
      const nt = twistMove[tBase + m];
      const nf = flipMove[fBase + m];
      const ns = sliceMove[sBase + m];
      let hh = prunSliceTwist[ns * 2187 + nt];
      if (hh > rem1) continue;
      const hb = prunSliceFlip[ns * 2048 + nf];
      if (hb > rem1) continue;
      if (hb > hh) hh = hb;
      const nc = cornerMoveAll[cBase + m];
      const dc = cornerDistAll[nc];
      if (depth1 + dc > curT) continue;
      const slot = base + n;
      C_mv[slot] = m;
      C_tw[slot] = nt;
      C_fl[slot] = nf;
      C_sl[slot] = ns;
      C_co[slot] = nc;
      C_key[slot] = hh * 32 + dc;
      let j = n++;
      while (j > 0 && C_key[base + C_ord[base + j - 1]] > C_key[slot]) {
        C_ord[base + j] = C_ord[base + j - 1];
        j--;
      }
      C_ord[base + j] = n - 1;
    }
    for (let k = 0; k < n; k++) {
      const slot = base + C_ord[base + k];
      path.push(C_mv[slot]);
      dfs1(C_tw[slot], C_fl[slot], C_sl[slot], C_co[slot], rem1, FACE_OF_MOVE[C_mv[slot]], depth1);
      path.pop();
      if (ctr.nodes > ctr.limit || tFound) return;
    }
  };

  const h10 = h1(s0, t0, f0);
  // Quick pass: smallest phase-1 depth with optimal finishes, interleaved
  // so the best bound tightens the (corner,slice) prune as soon as the
  // first finish lands (curT tracks best during this pass).
  curT = Infinity;
  curD1 = h10;
  dfs1(t0, f0, s0, c0, h10, -1, 0);
  if (bestMoves === null && ctr.nodes > ctr.limit) return null;
  // Target-bounded searches for strictly shorter totals.
  while (best > 14 && ctr.nodes <= ctr.limit) {
    curT = best - 1;
    tFound = false;
    for (let d1 = h10; d1 <= curT && !tFound && ctr.nodes <= ctr.limit; d1++) {
      curD1 = d1;
      dfs1(t0, f0, s0, c0, d1, -1, 0);
    }
    if (!tFound) break;
  }
  return bestMoves;
}

// ------------------------------------------------- variants by conjugation
// Whole-cube rotations moving the UD axis to the RL axis (about F) and to
// the FB axis (about R). Solving a rotated cube and mapping the moves back
// gives a different two-phase decomposition of the same cube.
function rotationVariant(rotFn) {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) perm[i] = faceletAt(rotFn(FPOS[i]), rotFn(FNORM[i]));
  const mapBack = new Array(6);
  for (let g = 0; g < 6; g++) {
    for (let f = 0; f < 6; f++) {
      const rn = rotFn(NORMALS[f]);
      if (rn[0] === NORMALS[g][0] && rn[1] === NORMALS[g][1] && rn[2] === NORMALS[g][2]) mapBack[g] = f;
    }
  }
  return { perm, mapBack };
}
const VARIANTS = [
  { rot: null, inv: false, share: 0.34 },
  { rot: null, inv: true, share: 0.22 },
  { rot: rotationVariant((v) => rotCCW([0, 0, 1], v)), inv: false, share: 0.16 },
  { rot: rotationVariant((v) => rotCCW([1, 0, 0], v)), inv: false, share: 0.16 },
  { rot: rotationVariant((v) => rotCCW([0, 0, 1], v)), inv: true, share: 0.06 },
  { rot: rotationVariant((v) => rotCCW([1, 0, 0], v)), inv: true, share: 0.06 },
];
function variantFacelets(s, variant) {
  if (variant.rot === null) return s;
  const t = applyPermToString(s, variant.rot.perm);
  const rename = {};
  for (let f = 0; f < 6; f++) rename[t[f * 9 + 4]] = FACES[f];
  return t.split('').map((ch) => rename[ch]).join('');
}
const invertMoves = (moves) =>
  moves.slice().reverse().map((m) => faceOfMove(m) * 3 + (2 - (m % 3)));
function variantSolutionBack(moves, variant) {
  let out = moves;
  if (variant.inv) out = invertMoves(out);
  if (variant.rot !== null) {
    out = out.map((m) => variant.rot.mapBack[faceOfMove(m)] * 3 + (m % 3));
  }
  return out;
}
function solvesString(s, moves) {
  let cur = s;
  for (const m of moves) cur = applyPermToString(cur, PERM[m]);
  return cur === SOLVED_STR;
}

// ------------------------------------------- window shortening of a solution
const effectKey = (c) => String.fromCharCode(...c.cp, ...c.co, ...c.ep, ...c.eo);
const SHORT_MAP = new Map();
{
  // Depth-first enumeration of move sequences up to length 5, maintaining
  // the cubie in place; the map keeps the shortest sequence per effect.
  const cp = Int8Array.from([0, 1, 2, 3, 4, 5, 6, 7]);
  const co = new Int8Array(8);
  const ep = Int8Array.from([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]);
  const eo = new Int8Array(12);
  const sCp = Array.from({ length: 6 }, () => new Int8Array(8));
  const sCo = Array.from({ length: 6 }, () => new Int8Array(8));
  const sEp = Array.from({ length: 6 }, () => new Int8Array(12));
  const sEo = Array.from({ length: 6 }, () => new Int8Array(12));
  const tCp = new Int8Array(8);
  const tCo = new Int8Array(8);
  const tEp = new Int8Array(12);
  const tEo = new Int8Array(12);
  const seq = [];
  const keyOf = () => String.fromCharCode(...cp, ...co, ...ep, ...eo);
  SHORT_MAP.set(keyOf(), []);
  const dfs = (depth, prevFace) => {
    if (depth === 5) return;
    for (let m = 0; m < 18; m++) {
      if (prunedByAxis(FACE_OF_MOVE[m], prevFace)) continue;
      sCp[depth].set(cp); sCo[depth].set(co); sEp[depth].set(ep); sEo[depth].set(eo);
      const mv = CMOVE[m];
      for (let i = 0; i < 8; i++) {
        const from = mv.cp[i];
        tCp[i] = cp[from];
        tCo[i] = (co[from] + mv.co[i]) % 3;
      }
      for (let i = 0; i < 12; i++) {
        const from = mv.ep[i];
        tEp[i] = ep[from];
        tEo[i] = (eo[from] + mv.eo[i]) & 1;
      }
      cp.set(tCp); co.set(tCo); ep.set(tEp); eo.set(tEo);
      seq.push(m);
      const key = keyOf();
      if (!SHORT_MAP.has(key)) SHORT_MAP.set(key, seq.slice());
      dfs(depth + 1, FACE_OF_MOVE[m]);
      seq.pop();
      cp.set(sCp[depth]); co.set(sCo[depth]); ep.set(sEp[depth]); eo.set(sEo[depth]);
    }
  };
  dfs(0, -1);
}
function shortenWindows(moves) {
  let cur = mergeAdjacent(moves);
  let changed = true;
  while (changed) {
    changed = false;
    outer: for (let w = Math.min(8, cur.length); w >= 3; w--) {
      for (let i = 0; i + w <= cur.length; i++) {
        let c = solvedCubie();
        for (let k = i; k < i + w; k++) c = applyMove(c, cur[k]);
        const rep = SHORT_MAP.get(effectKey(c));
        if (rep !== undefined && rep.length < w) {
          cur = mergeAdjacent(cur.slice(0, i).concat(rep, cur.slice(i + w)));
          changed = true;
          break outer;
        }
      }
    }
  }
  return cur;
}

// -------------------------------------------------------------------- driver
const NODE_BUDGET_PER_CUBE = 2800000;
const POLISH_BUDGET_PER_CUBE = 900000;

// Polish a solution: for each split point, re-solve the cube reached after
// the prefix with a bound below the current suffix length. A fresh search
// on that nearer cube often finds a shorter finish than the suffix it
// replaces. Deterministic: split points and budgets are fixed by the cube.
function polishSolution(faceletStr, cubie, solution, nodeBudget, cacheId, cacheInv) {
  let best = solution;
  const ctr = { nodes: 0, limit: nodeBudget };
  for (let round = 0; round < 4 && ctr.nodes < nodeBudget; round++) {
    let improved = false;
    // Cubie states along the current solution.
    const states = [cubie];
    for (const m of best) states.push(applyMove(states[states.length - 1], m));
    for (let k = 3; k < best.length && ctr.nodes < nodeBudget; k++) {
      const suffixLen = best.length - k;
      if (suffixLen <= 2) break;
      const share = Math.max(120000, Math.floor((nodeBudget - ctr.nodes) / Math.max(1, best.length - k)));
      const target = states[k];
      // Identity and inverse finishes for the split cube.
      ctr.limit = ctr.nodes + Math.floor(share * 0.6);
      let finish = solveTwoPhase(target, ctr, suffixLen, cacheId);
      if (finish === null) {
        ctr.limit = ctr.nodes + Math.floor(share * 0.4);
        const invSol = solveTwoPhase(invertCubie(target), ctr, suffixLen, cacheInv);
        if (invSol !== null) finish = invertMoves(invSol);
      }
      if (finish !== null && finish.length < suffixLen) {
        const candidate = mergeAdjacent(best.slice(0, k).concat(finish));
        if (candidate.length < best.length && solvesString(faceletStr, candidate)) {
          best = candidate;
          improved = true;
          break;
        }
      }
    }
    if (!improved) break;
  }
  return best;
}

function solveCube(faceletStr) {
  const cubie = cubieFromFacelets(faceletStr);
  let best = null;
  const ctr = { nodes: 0, limit: 0 };
  const frameCaches = new Map();
  const cacheFor = (variant) => {
    const key = (variant.rot === null ? 'ud' : variant.rot === VARIANTS[2].rot ? 'rl' : 'fb') + (variant.inv ? 'i' : '');
    if (!frameCaches.has(key)) frameCaches.set(key, new Map());
    return frameCaches.get(key);
  };
  for (const variant of VARIANTS) {
    const bound = best === null ? Infinity : best.length;
    if (bound <= 14) break;
    const vs = variantFacelets(faceletStr, variant);
    let vc = cubieFromFacelets(vs);
    if (variant.inv) vc = invertCubie(vc);
    ctr.limit = ctr.nodes + Math.floor(NODE_BUDGET_PER_CUBE * variant.share);
    const sol = solveTwoPhase(vc, ctr, bound, cacheFor(variant));
    if (sol !== null) {
      const back = mergeAdjacent(variantSolutionBack(sol, variant));
      if (solvesString(faceletStr, back) && (best === null || back.length < best.length)) {
        best = back;
      }
    }
  }
  if (best === null) {
    // Should not happen: the first variant always finds a solution well
    // inside its budget. Fall back to an unbounded identity search.
    best = solveTwoPhase(cubie, { nodes: 0, limit: 100000000 }, Infinity) || [];
  }
  best = shortenWindows(best);
  best = polishSolution(faceletStr, cubie, best, POLISH_BUDGET_PER_CUBE, cacheFor(VARIANTS[0]), cacheFor(VARIANTS[1]));
  best = shortenWindows(best);
  return best;
}
const moveName = (m) => FACES[faceOfMove(m)] + ['', '2', "'"][m % 3];

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const s = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const moves = solveCube(s);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
