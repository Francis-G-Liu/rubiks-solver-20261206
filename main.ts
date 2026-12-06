// Rubik's Cube solver for make.fun rubiks-cube-solver-01 (run 20261206), v2.
//
// A two-phase (Kociemba-style) solver written from scratch in this session.
//   * The cube model is derived from 3D geometry: each facelet carries a
//     cubie position and an outward normal, a face turn is a -90 degree
//     rotation of one layer about the face normal, and every cubie move
//     table is read off that geometry.
//   * Phase 1 drives twist, flip and UD-slice coordinates into the subgroup
//     G1 = <U,D,R2,L2,F2,B2>; phase 2 finishes inside G1 with corner-perm,
//     UD-edge-perm and slice-perm coordinates. Move tables, BFS pruning
//     tables (slice x twist, slice x flip, twist x flip, corner x slice,
//     edge x slice, a corner/edge subset table for phase 2) and pattern
//     databases (6 corners with orientation, 5 edges with orientation) are
//     all generated at startup and used as admissible lower bounds.
//   * Search: an opening pass at the smallest phase-1 depths with optimal
//     phase-2 finishes, then target-bounded rounds that look for strictly
//     shorter totals. Phase-1 children are ordered by their total-length
//     lower bound so promising leaves come first; phase-2 finishes use a
//     transposition table and a cache shared across the whole run.
//   * The same search runs on the inverse cube and on the cube conjugated
//     by rotations moving the UD axis to the RL and FB axes (six frames).
//     Work is allocated in two passes over the set: a first pass solves
//     every cube, later rounds spend the remaining node budget on the
//     cubes with the longest solutions. A polish pass re-solves suffixes
//     (and, through the inverse, prefixes) of the best solution in several
//     frames, and a window pass replaces short move windows by shorter
//     sequences with the same cubie effect (meet-in-the-middle lookup).
//   * Determinism: work is budgeted by search-node counts, never by the
//     clock, so two runs write identical bytes.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';

// ------------------------------------------------------------- geometry
// Facelet index = face*9 + row*3 + col, faces U,R,F,D,L,B (Kociemba order).
const NORMALS = [
  [0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1],
];
function faceletPos(face, row, col) {
  switch (face) {
    case 0: return [col - 1, 1, row - 1];        // U: row 0 on the B side
    case 1: return [1, 1 - row, 1 - col];        // R: col 0 on the F side
    case 2: return [col - 1, 1 - row, 1];        // F
    case 3: return [col - 1, -1, 1 - row];       // D: row 0 on the F side
    case 4: return [-1, 1 - row, col - 1];       // L: col 0 on the B side
    default: return [1 - col, 1 - row, -1];      // B: col 0 on the R side
  }
}
const FPOS = [];
const FNORM = [];
const FIDX = new Map();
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
// Rotate v by -90 degrees about unit axis a (clockwise seen from a's tip):
// v' = a*(a.v) - a x v.  By +90 degrees: v' = a*(a.v) + a x v.
function rotCW(a, v) {
  const d = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
  return [
    a[0] * d - (a[1] * v[2] - a[2] * v[1]),
    a[1] * d - (a[2] * v[0] - a[0] * v[2]),
    a[2] * d - (a[0] * v[1] - a[1] * v[0]),
  ];
}
function rotCCW(a, v) {
  const d = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
  return [
    a[0] * d + (a[1] * v[2] - a[2] * v[1]),
    a[1] * d + (a[2] * v[0] - a[0] * v[2]),
    a[2] * d + (a[0] * v[1] - a[1] * v[0]),
  ];
}
// PERM[m][src] = dest facelet. Move m = face*3 + power (0=CW, 1=half, 2=CCW).
const PERM = [];
for (let face = 0; face < 6; face++) {
  const a = NORMALS[face];
  const cw = new Array(54);
  for (let i = 0; i < 54; i++) {
    const p = FPOS[i];
    cw[i] = (p[0] * a[0] + p[1] * a[1] + p[2] * a[2] === 1)
      ? faceletAt(rotCW(a, p), rotCW(a, FNORM[i])) : i;
  }
  const half = new Array(54);
  const ccw = new Array(54);
  for (let i = 0; i < 54; i++) { half[i] = cw[cw[i]]; ccw[i] = cw[half[i]]; }
  PERM[face * 3] = cw;
  PERM[face * 3 + 1] = half;
  PERM[face * 3 + 2] = ccw;
}
function applyPermToString(s, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = s[i];
  return out.join('');
}
const SOLVED_STR = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// --------------------------------------------------------------- cubies
// Corners: URF UFL ULB UBR DFR DLF DBL DRB.
// Edges:   UR UF UL UB DR DF DL DB FR FL BL BR.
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
// Corner facelet triples: U/D facelet first, then the other two in the
// order whose normals have determinant -1, so orientations add mod 3.
const CTRIPLE = CPOS.map((p) => {
  const ny = axisNormal(p, 1);
  const nx = axisNormal(p, 0);
  const nz = axisNormal(p, 2);
  const cross = [
    nx[1] * nz[2] - nx[2] * nz[1],
    nx[2] * nz[0] - nx[0] * nz[2],
    nx[0] * nz[1] - nx[1] * nz[0],
  ];
  const det = ny[0] * cross[0] + ny[1] * cross[1] + ny[2] * cross[2];
  const rest = det === -1 ? [nx, nz] : [nz, nx];
  return [ny, rest[0], rest[1]].map((n) => faceletAt(p, n));
});
const CCOLOR = CPOS.map((p, i) => CTRIPLE[i].map((fi) => colorOfNormal(FNORM[fi])));
// Edge facelet pairs: primary facelet first (U/D for UD edges, F/B for slice).
const EPAIR = EPOS.map((p) => {
  const primaryAx = p[1] !== 0 ? 1 : 2;
  const otherAx = [0, 1, 2].find((ax) => ax !== primaryAx && p[ax] !== 0);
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
function composeCubie(p, q) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const from = q.cp[i];
    cp[i] = p.cp[from];
    co[i] = (p.co[from] + q.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const from = q.ep[i];
    ep[i] = p.ep[from];
    eo[i] = (p.eo[from] + q.eo[i]) & 1;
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

// ---------------------------------------------------------- coordinates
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
const SLICE_GOAL = 494;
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

// ------------------------------------------------------------ move tables
const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U,U2,U',D,D2,D',R2,L2,F2,B2
const ALLMOVES = Array.from({ length: 18 }, (_, i) => i);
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

// --------------------------------------------------------- pruning tables
function buildPruning(sizeA, moveA, sizeB, moveB, startA, startB, nMoves) {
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
    const aBase = a * nMoves;
    const bBase = b * nMoves;
    for (let mi = 0; mi < nMoves; mi++) {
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
const prunSliceTwist = buildPruning(495, sliceMove, 2187, twistMove, SLICE_GOAL, 0, 18);
const prunSliceFlip = buildPruning(495, sliceMove, 2048, flipMove, SLICE_GOAL, 0, 18);
const prunTwistFlip = buildPruning(2187, twistMove, 2048, flipMove, 0, 0, 18);
const prunCornerSlice = buildPruning(40320, cornerMove, 24, slicePermMove, 0, 0, 10);
const prunEdgeSlice = buildPruning(40320, edgeMove, 24, slicePermMove, 0, 0, 10);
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

// ------------------------------------------- subset pattern databases
// Partial-permutation ranking: positions of nT tracked cubies among nPos.
const Pnk = (n, k) => {
  let r = 1;
  for (let i = 0; i < k; i++) r *= n - i;
  return r;
};
function partialEncode(posOf, nPos) {
  const nT = posOf.length;
  let mask = (1 << nPos) - 1;
  let idx = 0;
  for (let t = 0; t < nT; t++) {
    const p = posOf[t];
    let a = 0;
    let mm = mask & ((1 << p) - 1);
    while (mm !== 0) { mm &= mm - 1; a++; }
    idx += a * Pnk(nPos - t - 1, nT - t - 1);
    mask &= ~(1 << p);
  }
  return idx;
}
function partialDecode(idx, nPos, nT, out) {
  let mask = (1 << nPos) - 1;
  for (let t = 0; t < nT; t++) {
    const block = Pnk(nPos - t - 1, nT - t - 1);
    let a = Math.floor(idx / block);
    idx -= a * block;
    let p = -1;
    let mm = mask;
    while (mm !== 0) {
      const low = mm & -mm;
      p = 31 - Math.clz32(low);
      if (a === 0) break;
      a--;
      mm &= mm - 1;
    }
    out[t] = p;
    mask &= ~(1 << p);
  }
  return out;
}
// Destination position of a cubie now at p under move m, and the orientation
// delta a cubie receives when it arrives at position i under move m.
const cornerDst = CMOVE.map((mv) => {
  const dst = new Array(8);
  for (let i = 0; i < 8; i++) dst[mv.cp[i]] = i;
  return dst;
});
const edgeDst = CMOVE.map((mv) => {
  const dst = new Array(12);
  for (let i = 0; i < 12; i++) dst[mv.ep[i]] = i;
  return dst;
});
// PDB over (positions of tracked cubies, their orientations), BFS over the
// 18 moves. kind: 'c' corners (8 positions, base 3) or 'e' edges (12, base 2).
function buildSubsetPDB(kind, tracked) {
  const nPos = kind === 'c' ? 8 : 12;
  const base = kind === 'c' ? 3 : 2;
  const nT = tracked.length;
  const permSize = Pnk(nPos, nT);
  let oriSize = 1;
  for (let i = 0; i < nT; i++) oriSize *= base;
  const dstTab = kind === 'c' ? cornerDst : edgeDst;
  const deltaTab = CMOVE.map((mv) => (kind === 'c' ? mv.co : mv.eo));
  const permMove = new Uint32Array(permSize * 18);
  const deltaPat = new Uint32Array(permSize * 18);
  const posOf = new Array(nT);
  const newPos = new Array(nT);
  for (let pi = 0; pi < permSize; pi++) {
    partialDecode(pi, nPos, nT, posOf);
    for (let m = 0; m < 18; m++) {
      const dst = dstTab[m];
      const delta = deltaTab[m];
      let pat = 0;
      let mult = 1;
      for (let t = 0; t < nT; t++) {
        const np = dst[posOf[t]];
        newPos[t] = np;
        pat += delta[np] * mult;
        mult *= base;
      }
      permMove[pi * 18 + m] = partialEncode(newPos, nPos);
      deltaPat[pi * 18 + m] = pat;
    }
  }
  const oriAdd = new Uint32Array(oriSize * oriSize);
  const digA = new Array(nT);
  const digB = new Array(nT);
  for (let o = 0; o < oriSize; o++) {
    let x = o;
    for (let t = 0; t < nT; t++) { digA[t] = x % base; x = Math.floor(x / base); }
    for (let p = 0; p < oriSize; p++) {
      let y = p;
      for (let t = 0; t < nT; t++) { digB[t] = y % base; y = Math.floor(y / base); }
      let v = 0;
      let mult = 1;
      for (let t = 0; t < nT; t++) {
        v += ((digA[t] + digB[t]) % base) * mult;
        mult *= base;
      }
      oriAdd[o * oriSize + p] = v;
    }
  }
  const size = permSize * oriSize;
  const dist = new Uint8Array(size).fill(255);
  const qp = new Int32Array(size);
  const qo = new Int32Array(size);
  let head = 0;
  let tail = 0;
  dist[0] = 0;
  qp[tail] = 0;
  qo[tail] = 0;
  tail++;
  while (head < tail) {
    const pi = qp[head];
    const oi = qo[head];
    head++;
    const d = dist[pi * oriSize + oi] + 1;
    const pBase = pi * 18;
    const oBase = oi * oriSize;
    for (let m = 0; m < 18; m++) {
      const npi = permMove[pBase + m];
      const noi = oriAdd[oBase + deltaPat[pBase + m]];
      const ns = npi * oriSize + noi;
      if (dist[ns] === 255) {
        dist[ns] = d;
        qp[tail] = npi;
        qo[tail] = noi;
        tail++;
      }
    }
  }
  return { permMove, deltaPat, oriAdd, dist, oriSize, tracked, kind };
}
const pdbC6 = buildSubsetPDB('c', [0, 1, 2, 3, 4, 5]);
const pdbE5 = buildSubsetPDB('e', [0, 1, 2, 3, 4]);
function pdbCoord(pdb, c) {
  const nT = pdb.tracked.length;
  const posOf = new Array(nT);
  let ori = 0;
  let mult = 1;
  if (pdb.kind === 'c') {
    for (let t = 0; t < nT; t++) {
      posOf[t] = c.cp.indexOf(pdb.tracked[t]);
      ori += c.co[posOf[t]] * mult;
      mult *= 3;
    }
    return [partialEncode(posOf, 8), ori];
  }
  for (let t = 0; t < nT; t++) {
    posOf[t] = c.ep.indexOf(pdb.tracked[t]);
    ori += c.eo[posOf[t]] * mult;
    mult *= 2;
  }
  return [partialEncode(posOf, 12), ori];
}
const pdbDist = (pdb, pi, oi) => pdb.dist[pi * pdb.oriSize + oi];

// Phase-2 subset table: positions of corners 0..4 (8P5) x positions of UD
// edges 0..3 among the 8 UD positions (8P4), BFS over the 10 G1 moves.
const C5_SIZE = Pnk(8, 5);
const E4_SIZE = Pnk(8, 4);
const prunC5E4 = (() => {
  const cMove = new Uint32Array(C5_SIZE * 10);
  const eMove = new Uint32Array(E4_SIZE * 10);
  const posOf = new Array(5);
  const newPos = new Array(5);
  for (let pi = 0; pi < C5_SIZE; pi++) {
    partialDecode(pi, 8, 5, posOf);
    for (let mi = 0; mi < 10; mi++) {
      const dst = cornerDst[P2MOVES[mi]];
      for (let t = 0; t < 5; t++) newPos[t] = dst[posOf[t]];
      cMove[pi * 10 + mi] = partialEncode(newPos, 8);
    }
  }
  const posOf4 = new Array(4);
  const newPos4 = new Array(4);
  for (let pi = 0; pi < E4_SIZE; pi++) {
    partialDecode(pi, 8, 4, posOf4);
    for (let mi = 0; mi < 10; mi++) {
      const dst = edgeDst[P2MOVES[mi]];
      for (let t = 0; t < 4; t++) newPos4[t] = dst[posOf4[t]];
      eMove[pi * 10 + mi] = partialEncode(newPos4, 8);
    }
  }
  const dist = new Uint8Array(C5_SIZE * E4_SIZE).fill(255);
  const qa = new Int32Array(C5_SIZE * E4_SIZE);
  const qb = new Int32Array(C5_SIZE * E4_SIZE);
  let head = 0;
  let tail = 0;
  dist[0] = 0;
  qa[tail] = 0;
  qb[tail] = 0;
  tail++;
  while (head < tail) {
    const a = qa[head];
    const b = qb[head];
    head++;
    const d = dist[a * E4_SIZE + b] + 1;
    for (let mi = 0; mi < 10; mi++) {
      const na = cMove[a * 10 + mi];
      const nb = eMove[b * 10 + mi];
      const idx = na * E4_SIZE + nb;
      if (dist[idx] === 255) {
        dist[idx] = d;
        qa[tail] = na;
        qb[tail] = nb;
        tail++;
      }
    }
  }
  return dist;
})();
const cornerSubsetOf = new Uint32Array(40320);
const edgeSubsetOf = new Uint32Array(40320);
for (let c = 0; c < 40320; c++) {
  const cp = permUnrank(c, 8);
  const posOf = [0, 1, 2, 3, 4].map((t) => cp.indexOf(t));
  cornerSubsetOf[c] = partialEncode(posOf, 8);
  const ep = permUnrank(c, 8);
  const epos = [0, 1, 2, 3].map((t) => ep.indexOf(t));
  edgeSubsetOf[c] = partialEncode(epos, 8);
}

const h1Of = (sl, tw, fl) => {
  let h = prunSliceTwist[sl * 2187 + tw];
  const b = prunSliceFlip[sl * 2048 + fl];
  if (b > h) h = b;
  const d = prunTwistFlip[tw * 2048 + fl];
  if (d > h) h = d;
  return h;
};
// BFS ball around the solved state in G1 (radius 8): exact phase-2
// distances for the states it holds, and a floor of 9 for every state
// outside it. Hash table keyed by (corner*40320+edge, slicePerm).
const BALL_R = 8;
const BALL_SLOTS = 1 << 24;
const BALL_MASK = BALL_SLOTS - 1;
const ballK1 = new Int32Array(BALL_SLOTS).fill(-1);
const ballDM = new Uint16Array(BALL_SLOTS); // slicePerm | dist<<5 | moveIdx<<9
function ballSlot(k1, s) {
  let slot = ((Math.imul(k1, 2654435761) ^ Math.imul(s + 1, 40503)) >>> 0) & BALL_MASK;
  for (;;) {
    const k = ballK1[slot];
    if (k === -1) return slot;
    if (k === k1 && (ballDM[slot] & 31) === s) return slot;
    slot = (slot + 1) & BALL_MASK;
  }
}
function ballLookup(c, e, s) {
  const slot = ballSlot(c * 40320 + e, s);
  if (ballK1[slot] === -1) return -1;
  return (ballDM[slot] >> 5) & 15;
}
function ballChain(c, e, s) {
  const out = [];
  while (c !== 0 || e !== 0 || s !== 0) {
    const slot = ballSlot(c * 40320 + e, s);
    const mi = (ballDM[slot] >> 9) & 15;
    out.push(P2MOVES[mi]);
    c = cornerMove[c * 10 + mi];
    e = edgeMove[e * 10 + mi];
    s = slicePermMove[s * 10 + mi];
  }
  return out;
}
{
  const P2_INV_MI = P2MOVES.map((m) => {
    const inv = (m % 3) === 1 ? m : Math.floor(m / 3) * 3 + (2 - (m % 3));
    return P2MOVES.indexOf(inv);
  });
  const qk = new Int32Array(BALL_SLOTS);
  const qs = new Uint8Array(BALL_SLOTS);
  let tail = 0;
  ballK1[ballSlot(0, 0)] = 0;
  ballDM[ballSlot(0, 0)] = 0 | (0 << 5) | (15 << 9);
  qk[tail] = 0;
  qs[tail] = 0;
  tail++;
  let levelStart = 0;
  for (let dist = 1; dist <= BALL_R; dist++) {
    const levelEnd = tail;
    for (let qi = levelStart; qi < levelEnd; qi++) {
      const k1 = qk[qi];
      const s = qs[qi];
      const c = Math.floor(k1 / 40320);
      const e = k1 - c * 40320;
      const cBase = c * 10;
      const eBase = e * 10;
      const sBase = s * 10;
      for (let mi = 0; mi < 10; mi++) {
        const nc = cornerMove[cBase + mi];
        const ne = edgeMove[eBase + mi];
        const ns = slicePermMove[sBase + mi];
        const nk1 = nc * 40320 + ne;
        const slot = ballSlot(nk1, ns);
        if (ballK1[slot] === -1) {
          ballK1[slot] = nk1;
          ballDM[slot] = ns | (dist << 5) | (P2_INV_MI[mi] << 9);
          qk[tail] = nk1;
          qs[tail] = ns;
          tail++;
        }
      }
    }
    levelStart = levelEnd;
  }
}
const h2Of = (c, e, sp) => {
  let h = prunCornerSlice[c * 24 + sp];
  const b = prunEdgeSlice[e * 24 + sp];
  if (b > h) h = b;
  const d = prunC5E4[cornerSubsetOf[c] * E4_SIZE + edgeSubsetOf[e]];
  if (d > h) h = d;
  const bd = ballLookup(c, e, sp);
  const bh = bd < 0 ? BALL_R + 1 : bd;
  if (bh > h) h = bh;
  return h;
};

// ---------------------------------------------------------------- search
const FACE_OF_MOVE = new Int8Array(18);
for (let m = 0; m < 18; m++) FACE_OF_MOVE[m] = Math.floor(m / 3);
const axisOfFace = (f) => f % 3; // U/D -> 0, R/L -> 1, F/B -> 2
// Same-axis turns commute or merge; keep one canonical order per axis pair.
const prunedByAxis = (face, prevFace) =>
  prevFace >= 0 && axisOfFace(face) === axisOfFace(prevFace) && face <= prevFace;
const MOVES_BY_PREV = [];
for (let pf = -1; pf < 6; pf++) {
  const list = [];
  for (let m = 0; m < 18; m++) if (!prunedByAxis(FACE_OF_MOVE[m], pf)) list.push(m);
  MOVES_BY_PREV[pf + 1] = list;
}
function mergeAdjacent(moves) {
  const out = [];
  for (const m of moves) {
    const face = FACE_OF_MOVE[m];
    const q = (m % 3) + 1;
    if (out.length > 0 && FACE_OF_MOVE[out[out.length - 1]] === face) {
      const prev = out.pop();
      const nq = ((prev % 3) + 1 + q) % 4;
      if (nq !== 0) out.push(face * 3 + (nq - 1));
    } else {
      out.push(m);
    }
  }
  return out;
}

// Phase-2 transposition tables, one per frame, persistent across searches:
// an entry (state, prevFace) -> r records that no finish of length <= r
// exists from that state under that previous-face restriction, which stays
// true for every later search in the same frame. Open addressing with a
// generation stamp; entries are only written by searches that completed
// their subtree without hitting the node budget.
const TT_SIZE = 1 << 19;
const TT_MASK = TT_SIZE - 1;
const TTs = Array.from({ length: 6 }, () => ({
  k1: new Int32Array(TT_SIZE),
  k2: new Int32Array(TT_SIZE),
  gen: new Int32Array(TT_SIZE),
  val: new Int8Array(TT_SIZE),
  cur: 1,
}));
function ttSlot(tt, k1, k2) {
  let slot = ((Math.imul(k1, 2654435761) ^ Math.imul(k2 + 1, 40503)) >>> 0) & TT_MASK;
  for (let probe = 0; probe < 12; probe++) {
    if (tt.gen[slot] !== tt.cur) return slot;
    if (tt.k1[slot] === k1 && tt.k2[slot] === k2) return slot;
    slot = (slot + 1) & TT_MASK;
  }
  return slot;
}
function ttGet(tt, k1, k2) {
  const slot = ttSlot(tt, k1, k2);
  if (tt.gen[slot] !== tt.cur || tt.k1[slot] !== k1 || tt.k2[slot] !== k2) return -1;
  return tt.val[slot];
}
function ttSet(tt, k1, k2, val) {
  const slot = ttSlot(tt, k1, k2);
  tt.gen[slot] = tt.cur;
  tt.k1[slot] = k1;
  tt.k2[slot] = k2;
  tt.val[slot] = val;
}
const P2_FACE = P2MOVES.map((m) => Math.floor(m / 3));
// Bounded phase-2 DFS: a finish of length <= limit, or null. Children are
// tried in order of increasing heuristic.
const P2_ORD = new Int8Array(24 * 10);
const P2_CH = new Int8Array(24 * 10);
function searchP2Bounded(c0, e0, s0, limit, ctr, frameIdx) {
  const bd0 = ballLookup(c0, e0, s0);
  if (bd0 >= 0) return bd0 <= limit ? ballChain(c0, e0, s0) : null;
  if (h2Of(c0, e0, s0) > limit) return null;
  const tt = TTs[frameIdx];
  const path = [];
  let found = null;
  const dfs = (c, e, s, remaining, prevFace, depth) => {
    if (found !== null) return;
    ctr.nodes++;
    if (ctr.nodes > ctr.limit) return;
    if (c === 0 && e === 0 && s === 0) {
      found = path.slice();
      return;
    }
    if (remaining === 0) return;
    const bd = ballLookup(c, e, s);
    if (bd >= 0) {
      if (bd <= remaining) found = path.concat(ballChain(c, e, s));
      return;
    }
    if (h2Of(c, e, s) > remaining) return;
    const k1 = c * 40320 + e;
    const k2 = s * 7 + (prevFace + 1);
    if (ttGet(tt, k1, k2) >= remaining) return;
    const base = depth * 10;
    let n = 0;
    for (let mi = 0; mi < 10; mi++) {
      const face = P2_FACE[mi];
      if (prunedByAxis(face, prevFace)) continue;
      const hh = h2Of(cornerMove[c * 10 + mi], edgeMove[e * 10 + mi], slicePermMove[s * 10 + mi]);
      if (hh > remaining - 1) continue;
      let j = n++;
      while (j > 0 && P2_CH[base + j - 1] > hh) {
        P2_ORD[base + j] = P2_ORD[base + j - 1];
        P2_CH[base + j] = P2_CH[base + j - 1];
        j--;
      }
      P2_ORD[base + j] = mi;
      P2_CH[base + j] = hh;
    }
    for (let k = 0; k < n; k++) {
      const mi = P2_ORD[base + k];
      path.push(P2MOVES[mi]);
      dfs(cornerMove[c * 10 + mi], edgeMove[e * 10 + mi], slicePermMove[s * 10 + mi], remaining - 1, P2_FACE[mi], depth + 1);
      path.pop();
      if (found !== null || ctr.nodes > ctr.limit) return;
    }
    ttSet(tt, k1, k2, remaining);
  };
  dfs(c0, e0, s0, limit, -1, 0);
  return found;
}
// Two-phase solve of one cubie in one frame. Returns {moves, proven, lb}:
// moves is a solution strictly shorter than bestBound (null when none was
// found within the node budget), proven says this frame's two-phase
// optimum is settled at the returned length (or at bestBound when moves
// is null). phase2Cache (shared per frame across the run) maps a G1 state
// key to {moves, opt} or {lb}. frameState.provenLB persists across calls
// for the same cube and frame: tRound/nextD1 record d1 progress inside
// the current target round, and provenOpt records a settled frame
// optimum, so later calls resume instead of restarting.
function solveTwoPhase(cubie, ctr, bestBound, phase2Cache, frameIdx, frameState) {
  if (frameState === undefined) frameState = { tRound: -1, nextD1: 0, provenOpt: 0 };
  const t0 = twistCoord(cubie);
  const f0 = flipCoord(cubie);
  const s0 = sliceCoord(cubie);
  const c0 = cornerCoord(cubie);
  const [c6p0, c6o0] = pdbCoord(pdbC6, cubie);
  const [e5p0, e5o0] = pdbCoord(pdbE5, cubie);
  const h10 = h1Of(s0, t0, f0);
  let lb = h10;
  const dcd0 = cornerDistAll[c0];
  if (dcd0 > lb) lb = dcd0;
  const d60 = pdbDist(pdbC6, c6p0, c6o0);
  if (d60 > lb) lb = d60;
  const d50 = pdbDist(pdbE5, e5p0, e5o0);
  if (d50 > lb) lb = d50;
  if (bestBound <= lb || (frameState.provenOpt > 0 && bestBound <= frameState.provenOpt)) {
    return { moves: null, proven: true, lb };
  }
  let best = bestBound;
  let bestMoves = null;
  let proven = false;
  const path = [];
  let curD1 = 0;
  let bound = Infinity; // totals must be <= bound (target mode) ...
  let tFound = false;
  // Edge array maintained along the phase-1 path (saved per depth); the
  // corner permutation travels as a coordinate instead.
  const epArr = Int8Array.from(cubie.ep);
  const epStack = Array.from({ length: 26 }, () => new Int8Array(12));
  const epTmp = new Int8Array(12);

  const cacheLookup = (key, limit) => {
    const ent = phase2Cache.get(key);
    if (ent === undefined) return { state: 'miss' };
    if (ent.moves !== undefined && ent.moves.length <= limit) return { state: 'hit', moves: ent.moves };
    if (ent.opt) return { state: 'fail' };
    if (ent.lb !== undefined && ent.lb > limit) return { state: 'fail' };
    return { state: 'miss' };
  };
  const cacheStoreFound = (key, moves, hh) => {
    const ent = phase2Cache.get(key);
    const opt = moves.length === hh;
    if (ent === undefined || ent.moves === undefined || moves.length < ent.moves.length) {
      phase2Cache.set(key, { moves, opt });
    } else if (opt && !ent.opt) {
      ent.opt = true;
    }
  };
  const cacheStoreFail = (key, lbv) => {
    if (phase2Cache.size > 1800000) return;
    const ent = phase2Cache.get(key);
    if (ent === undefined) phase2Cache.set(key, { lb: lbv });
    else if (ent.moves === undefined && (ent.lb === undefined || lbv > ent.lb)) ent.lb = lbv;
  };

  const acceptFinish = (p2) => {
    const merged = mergeAdjacent(path.concat(p2));
    if (merged.length < best) {
      best = merged.length;
      bestMoves = merged;
      return true;
    }
    return false;
  };
  // Leaf finish for the opening pass: a bounded phase-2 search (no
  // optimality proof per leaf; the target rounds do the proving).
  const finishOpening = (co, er, sp, hh) => {
    const limit = best === Infinity ? hh + 4 : best - curD1 - 1;
    if (hh > limit) return;
    const key = (co * 40320 + er) * 24 + sp;
    const look = cacheLookup(key, limit);
    let p2 = null;
    if (look.state === 'hit') {
      p2 = look.moves;
    } else if (look.state === 'fail') {
      return;
    } else {
      p2 = searchP2Bounded(co, er, sp, limit, ctr, frameIdx);
      if (p2 !== null) cacheStoreFound(key, p2, hh);
      else if (ctr.nodes <= ctr.limit) cacheStoreFail(key, limit + 1);
    }
    if (p2 !== null) acceptFinish(p2);
  };
  // Leaf finish bounded by the current target: a finish of length
  // <= bound - curD1 improves the total to <= bound.
  const finishBounded = (co, er, sp, hh) => {
    const limit = bound - curD1;
    if (hh > limit) return;
    const key = (co * 40320 + er) * 24 + sp;
    const look = cacheLookup(key, limit);
    let p2 = null;
    if (look.state === 'hit') {
      p2 = look.moves;
    } else if (look.state === 'fail') {
      return;
    } else {
      p2 = searchP2Bounded(co, er, sp, limit, ctr, frameIdx);
      if (p2 !== null) cacheStoreFound(key, p2, hh);
      else if (ctr.nodes <= ctr.limit) cacheStoreFail(key, limit + 1);
    }
    if (p2 !== null) {
      acceptFinish(p2);
      tFound = true;
    }
  };
  let mode = 'open'; // 'open' (optimal finishes) or 'target' (bounded)
  const processLeaf = (co, er, sp, hh) => {
    if (mode === 'open') finishOpening(co, er, sp, hh);
    else finishBounded(co, er, sp, hh);
  };

  const C_mv = new Int8Array(26 * 18);
  const C_tw = new Int32Array(26 * 18);
  const C_fl = new Int32Array(26 * 18);
  const C_sl = new Int32Array(26 * 18);
  const C_co = new Int32Array(26 * 18);
  const C_c6p = new Int32Array(26 * 18);
  const C_c6o = new Int32Array(26 * 18);
  const C_e5p = new Int32Array(26 * 18);
  const C_e5o = new Int32Array(26 * 18);
  const C_er = new Int32Array(26 * 18);
  const C_sp = new Int32Array(26 * 18);
  const C_hh = new Int32Array(26 * 18);
  const C_key = new Int32Array(26 * 18);
  const C_ord = new Int8Array(26 * 18);
  const leafEp = new Int8Array(12);
  const dfs1 = (tw, fl, sl, co, c6p, c6o, e5p, e5o, remaining, prevFace, depth, ler, lsp, lhh) => {
    ctr.nodes++;
    if (ctr.nodes > ctr.limit || tFound) return;
    if (remaining === 0) {
      if (tw === 0 && fl === 0 && sl === SLICE_GOAL) {
        if (lhh >= 0) {
          processLeaf(co, ler, lsp, lhh);
        } else {
          const er = rankFrom(epArr, 0, 8, 0);
          const sp = rankFrom(epArr, 8, 4, 8);
          processLeaf(co, er, sp, h2Of(co, er, sp));
        }
      }
      return;
    }
    const rem1 = remaining - 1;
    const depth1 = depth + 1;
    const tBase = tw * 18;
    const fBase = fl * 18;
    const sBase = sl * 18;
    const cBase = co * 18;
    const c6Base = c6p * 18;
    const e5Base = e5p * 18;
    const base = depth * 18;
    const moves = MOVES_BY_PREV[prevFace + 1];
    let n = 0;
    for (let i = 0; i < moves.length; i++) {
      const m = moves[i];
      const nt = twistMove[tBase + m];
      const nf = flipMove[fBase + m];
      const ns = sliceMove[sBase + m];
      let lbc = prunSliceTwist[ns * 2187 + nt];
      if (lbc > rem1) continue;
      const hb = prunSliceFlip[ns * 2048 + nf];
      if (hb > rem1) continue;
      if (hb > lbc) lbc = hb;
      const ht = prunTwistFlip[nt * 2048 + nf];
      if (ht > rem1) continue;
      if (ht > lbc) lbc = ht;
      const h1c = lbc;
      const nc = cornerMoveAll[cBase + m];
      const dcd = cornerDistAll[nc];
      if (dcd > lbc) lbc = dcd;
      const nc6p = pdbC6.permMove[c6Base + m];
      const nc6o = pdbC6.oriAdd[c6o * pdbC6.oriSize + pdbC6.deltaPat[c6Base + m]];
      const d6 = pdbC6.dist[nc6p * pdbC6.oriSize + nc6o];
      if (d6 > lbc) lbc = d6;
      const ne5p = pdbE5.permMove[e5Base + m];
      const ne5o = pdbE5.oriAdd[e5o * pdbE5.oriSize + pdbE5.deltaPat[e5Base + m]];
      const d5 = pdbE5.dist[ne5p * pdbE5.oriSize + ne5o];
      if (d5 > lbc) lbc = d5;
      if (depth1 + lbc > bound) continue;
      const slot = base + n;
      C_mv[slot] = m;
      C_tw[slot] = nt;
      C_fl[slot] = nf;
      C_sl[slot] = ns;
      C_co[slot] = nc;
      C_c6p[slot] = nc6p;
      C_c6o[slot] = nc6o;
      C_e5p[slot] = ne5p;
      C_e5o[slot] = ne5o;
      if (rem1 === 0) {
        // Last phase-1 move: score the leaf by its phase-2 lower bound so
        // the most promising leaves are finished first, and skip leaves
        // that cannot beat the bound.
        if (nt !== 0 || nf !== 0 || ns !== SLICE_GOAL) continue;
        const mv = CMOVE[m];
        for (let j = 0; j < 12; j++) leafEp[j] = epArr[mv.ep[j]];
        const er = rankFrom(leafEp, 0, 8, 0);
        const sp = rankFrom(leafEp, 8, 4, 8);
        const hh = h2Of(nc, er, sp);
        if (depth1 + hh > bound) continue;
        C_er[slot] = er;
        C_sp[slot] = sp;
        C_hh[slot] = hh;
        C_key[slot] = hh * 64 + h1c;
      } else {
        C_hh[slot] = -1;
        C_key[slot] = lbc * 64 + h1c;
      }
      let j = n++;
      while (j > 0 && C_key[base + C_ord[base + j - 1]] > C_key[slot]) {
        C_ord[base + j] = C_ord[base + j - 1];
        j--;
      }
      C_ord[base + j] = n - 1;
    }
    for (let k = 0; k < n; k++) {
      const slot = base + C_ord[base + k];
      const m = C_mv[slot];
      epStack[depth].set(epArr);
      const mv = CMOVE[m];
      for (let i = 0; i < 12; i++) epTmp[i] = epArr[mv.ep[i]];
      epArr.set(epTmp);
      path.push(m);
      dfs1(C_tw[slot], C_fl[slot], C_sl[slot], C_co[slot], C_c6p[slot], C_c6o[slot], C_e5p[slot], C_e5o[slot], rem1, FACE_OF_MOVE[m], depth1, C_er[slot], C_sp[slot], C_hh[slot]);
      path.pop();
      epArr.set(epStack[depth]);
      if (ctr.nodes > ctr.limit || tFound) return;
    }
  };
  const runD1 = (d1) => {
    curD1 = d1;
    path.length = 0;
    epArr.set(cubie.ep);
    dfs1(t0, f0, s0, c0, c6p0, c6o0, e5p0, e5o0, d1, -1, 0, 0, 0, -1);
  };

  // Opening pass: smallest phase-1 depths with bounded finishes. h10 is
  // only a lower bound on the phase-1 depth, so when no finish has been
  // found yet the depth widens until one lands (a phase-1 solution of
  // length <= 12 always exists). The bound tracks best-1 in target mode
  // so the total-length prune tightens as soon as a finish lands.
  mode = 'open';
  bound = Infinity;
  runD1(h10);
  for (let d1 = h10 + 1; best === Infinity && d1 <= 12 && ctr.nodes <= ctr.limit; d1++) {
    runD1(d1);
  }
  if (bestMoves === null && bestBound === Infinity) {
    // No finish inside the budget at the smallest depth: widen once with
    // bounded finishes so the cube always gets an answer.
    mode = 'target';
    bound = 24;
    tFound = false;
    for (let d1 = h10; d1 <= 12 && !tFound && ctr.nodes <= ctr.limit; d1++) runD1(d1);
    if (bestMoves !== null) {
      best = bestMoves.length;
    }
    return { moves: bestMoves, proven: false, lb };
  }
  if (ctr.nodes > ctr.limit) return { moves: bestMoves, proven: false, lb };
  // Target rounds, descending: look for a total of best-1, then repeat.
  // Improvements land early (the first rounds are cheap), and the hard
  // round is the last one. frameState persists d1 progress inside the
  // current round, so a later call with a fresh budget resumes the round
  // instead of re-enumerating phase-1 depths that already completed.
  mode = 'target';
  while (best > lb && ctr.nodes <= ctr.limit) {
    bound = best - 1;
    tFound = false;
    const startD1 = frameState.tRound === bound ? frameState.nextD1 : h10;
    for (let d1 = startD1; d1 <= bound && !tFound && ctr.nodes <= ctr.limit; d1++) {
      runD1(d1);
      if (!tFound) {
        frameState.tRound = bound;
        frameState.nextD1 = ctr.nodes <= ctr.limit ? d1 + 1 : d1;
      }
    }
    if (!tFound) {
      if (ctr.nodes <= ctr.limit) {
        proven = true;
        frameState.provenOpt = best;
      }
      break;
    }
    frameState.tRound = -1;
    frameState.nextD1 = 0;
  }
  if (best <= lb) proven = true;
  return { moves: bestMoves, proven, lb };
}

// ------------------------------------------------- frames (conjugation)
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
const ROT_RL = rotationVariant((v) => rotCCW([0, 0, 1], v));
const ROT_FB = rotationVariant((v) => rotCCW([1, 0, 0], v));
// Six frames: 3 axes x {cube, inverse cube}.
const FRAMES = [
  { rot: null, inv: false },
  { rot: null, inv: true },
  { rot: ROT_RL, inv: false },
  { rot: ROT_FB, inv: false },
  { rot: ROT_RL, inv: true },
  { rot: ROT_FB, inv: true },
];
function variantFacelets(s, rot) {
  if (rot === null) return s;
  const t = applyPermToString(s, rot.perm);
  const rename = {};
  for (let f = 0; f < 6; f++) rename[t[f * 9 + 4]] = FACES[f];
  return t.split('').map((ch) => rename[ch]).join('');
}
const invertMoves = (moves) =>
  moves.slice().reverse().map((m) => FACE_OF_MOVE[m] * 3 + (2 - (m % 3)));
function frameCubie(faceletStr, frame) {
  let c = cubieFromFacelets(variantFacelets(faceletStr, frame.rot));
  if (frame.inv) c = invertCubie(c);
  return c;
}
function frameSolutionBack(moves, frame) {
  let out = moves;
  if (frame.inv) out = invertMoves(out);
  if (frame.rot !== null) {
    out = out.map((m) => frame.rot.mapBack[FACE_OF_MOVE[m]] * 3 + (m % 3));
  }
  return out;
}
function solvesString(s, moves) {
  let cur = s;
  for (const m of moves) cur = applyPermToString(cur, PERM[m]);
  return cur === SOLVED_STR;
}
// One phase-2 cache per frame, shared by every cube and polish call.
const frameCaches = FRAMES.map(() => new Map());

// ------------------------------------------- window shortening (MITM)
const effectKeyOf = (cp, co, ep, eo) => String.fromCharCode(...cp, ...co, ...ep, ...eo);
const SEQ_MAP5 = new Map(); // effect -> shortest sequence of length <= 5
const LIST2 = []; // {seq, invEff} for distinct effects of length <= 2
{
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
  const seen2 = new Map();
  const record = () => {
    const key = effectKeyOf(cp, co, ep, eo);
    const cur = SEQ_MAP5.get(key);
    if (cur === undefined || seq.length < cur.length) SEQ_MAP5.set(key, seq.slice());
    if (seq.length <= 2) {
      const prev = seen2.get(key);
      if (prev === undefined || seq.length < prev.seq.length) {
        seen2.set(key, {
          seq: seq.slice(),
          invEff: invertCubie({
            cp: Array.from(cp), co: Array.from(co), ep: Array.from(ep), eo: Array.from(eo),
          }),
        });
      }
    }
  };
  record();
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
      record();
      dfs(depth + 1, FACE_OF_MOVE[m]);
      seq.pop();
      cp.set(sCp[depth]); co.set(sCo[depth]); ep.set(sEp[depth]); eo.set(sEo[depth]);
    }
  };
  dfs(0, -1);
  for (const v of seen2.values()) LIST2.push(v);
  LIST2.sort((a, b) => a.seq.length - b.seq.length);
}
function windowEffect(moves, i, w) {
  let c = solvedCubie();
  for (let k = i; k < i + w; k++) c = applyMove(c, moves[k]);
  return c;
}
function shortenWindows(moves) {
  let cur = mergeAdjacent(moves);
  let changed = true;
  let guard = 0;
  while (changed && guard++ < 40) {
    changed = false;
    outer: for (let w = Math.min(10, cur.length); w >= 4; w--) {
      for (let i = 0; i + w <= cur.length; i++) {
        const eff = windowEffect(cur, i, w);
        let rep = SEQ_MAP5.get(effectKeyOf(eff.cp, eff.co, eff.ep, eff.eo));
        let repLen = rep === undefined ? Infinity : rep.length;
        if (repLen >= w) {
          // Meet in the middle: rep = a (<=2) followed by b (<=5).
          for (const a of LIST2) {
            if (a.seq.length + 1 >= repLen) continue;
            const bEff = composeCubie(a.invEff, eff);
            const b = SEQ_MAP5.get(effectKeyOf(bEff.cp, bEff.co, bEff.ep, bEff.eo));
            if (b !== undefined && a.seq.length + b.length < repLen) {
              repLen = a.seq.length + b.length;
              rep = a.seq.concat(b);
              if (repLen <= 5) break;
            }
          }
        }
        if (rep !== undefined && repLen < w) {
          cur = mergeAdjacent(cur.slice(0, i).concat(rep, cur.slice(i + w)));
          changed = true;
          break outer;
        }
      }
    }
  }
  return cur;
}

// ---------------------------------------------------------------- polish
// Window re-solve polish: for a window of w moves with cubie effect E, any
// sequence with the same effect can replace it. Solving E as a scrambled
// cube gives a sequence S with effect E^-1, so invert(S) is a replacement;
// when it is shorter than the window (or merges with a neighbour), the
// whole solution shortens. Suffix and prefix re-solves are the special
// cases where the window touches an end. E is only w moves from solved,
// so its two-phase searches are cheap; windows are tried widest first.
function cubieLB(c) {
  let lb = h1Of(sliceCoord(c), twistCoord(c), flipCoord(c));
  const dcd = cornerDistAll[cornerCoord(c)];
  if (dcd > lb) lb = dcd;
  const [c6p, c6o] = pdbCoord(pdbC6, c);
  const d6 = pdbDist(pdbC6, c6p, c6o);
  if (d6 > lb) lb = d6;
  const [e5p, e5o] = pdbCoord(pdbE5, c);
  const d5 = pdbDist(pdbE5, e5p, e5o);
  if (d5 > lb) lb = d5;
  return lb;
}
function polishWindows(faceletStr, solution, ctr) {
  let best = solution;
  const frameOrder = [0, 1, 2, 3];
  const frameShare = [0.45, 0.3, 0.125, 0.125];
  let improved = true;
  let rounds = 0;
  while (improved && rounds++ < 3 && ctr.nodes < ctr.limit) {
    improved = false;
    outer: for (let w = Math.min(best.length, 14); w >= 5; w--) {
      for (let i = 0; i + w <= best.length; i++) {
        if (ctr.nodes >= ctr.limit) break outer;
        const eff = windowEffect(best, i, w);
        if (cubieLB(eff) > w) continue;
        const effStr = faceletsFromCubie(eff);
        const windowBudget = 26000;
        for (let fi = 0; fi < frameOrder.length; fi++) {
          const frame = FRAMES[frameOrder[fi]];
          const sub = { nodes: ctr.nodes, limit: ctr.nodes + Math.floor(windowBudget * frameShare[fi]) };
          const fc = frameCubie(effStr, frame);
          const res = solveTwoPhase(fc, sub, w + 1, frameCaches[frameOrder[fi]], frameOrder[fi]);
          ctr.nodes = sub.nodes;
          if (res.moves !== null) {
            const sol = mergeAdjacent(frameSolutionBack(res.moves, frame));
            const rep = invertMoves(sol);
            if (rep.length <= w) {
              const candidate = mergeAdjacent(best.slice(0, i).concat(rep, best.slice(i + w)));
              if (candidate.length < best.length && solvesString(faceletStr, candidate)) {
                best = candidate;
                improved = true;
                break outer;
              }
            }
          }
          if (ctr.nodes >= ctr.limit) break;
        }
      }
    }
  }
  return best;
}

// ---------------------------------------------------------------- driver
const BUDGET_A_PER_CUBE = 1500000;
const POLISH_A_PER_CUBE = 300000;
const TOTAL_NODE_BUDGET = 36000000;
const CHUNK = 2600000;
const FRAME_SHARE_A = [0.3, 0.2, 0.18, 0.18, 0.07, 0.07];
const FRAME_SHARE_B = [0.28, 0.2, 0.2, 0.2, 0.06, 0.06];

function runFrames(state, budget, shares) {
  let used = 0;
  let remaining = budget;
  let shareLeft = shares.reduce((a, b) => a + b, 0);
  let allProven = true;
  for (let fi = 0; fi < FRAMES.length; fi++) {
    const bound = state.best === null ? Infinity : state.best.length;
    if (bound <= state.lb) break;
    const frameBudget = Math.floor(remaining * shares[fi] / shareLeft);
    shareLeft -= shares[fi];
    const ctr = { nodes: 0, limit: frameBudget };
    const fc = frameCubie(state.s, FRAMES[fi]);
    const res = solveTwoPhase(fc, ctr, bound, frameCaches[fi], fi, state.frameStates[fi]);
    used += ctr.nodes;
    remaining -= ctr.nodes;
    if (!res.proven) allProven = false;
    if (res.lb > state.lb) state.lb = res.lb;
    if (res.moves !== null) {
      const back = mergeAdjacent(frameSolutionBack(res.moves, FRAMES[fi]));
      if (solvesString(state.s, back) && (state.best === null || back.length < state.best.length)) {
        state.best = back;
      }
    }
  }
  return { used, allProven };
}

function solveAll(states) {
  let totalUsed = 0;
  // Pass A: solve every cube.
  for (const state of states) {
    const r = runFrames(state, BUDGET_A_PER_CUBE, FRAME_SHARE_A);
    totalUsed += r.used;
    state.proven = r.allProven;
    if (state.best === null) {
      // Fallback: unbounded identity-frame search (should not happen).
      const ctr = { nodes: 0, limit: 200000000 };
      const res = solveTwoPhase(state.cubie, ctr, Infinity, frameCaches[0], 0, state.frameStates[0]);
      totalUsed += ctr.nodes;
      state.best = res.moves === null ? [] : res.moves;
    }
    state.best = shortenWindows(state.best);
    const pctr = { nodes: 0, limit: POLISH_A_PER_CUBE };
    state.best = polishWindows(state.s, state.best, pctr);
    totalUsed += pctr.nodes;
    state.best = shortenWindows(state.best);
    state.chunk = CHUNK;
  }
  // Pass B: spend the remaining budget worst-first, a few cubes per round
  // so the longest solutions keep receiving work. A cube's chunk doubles
  // while it fails to improve, so deep target proofs can complete instead
  // of restarting from scratch every round.
  let guard = 0;
  while (totalUsed < TOTAL_NODE_BUDGET && guard++ < 80) {
    const order = states
      .map((st, idx) => ({ st, idx }))
      .filter(({ st }) => st.best.length > st.lb && !st.done)
      .sort((a, b) => (b.st.best.length - a.st.best.length) || (a.idx - b.idx))
      .slice(0, 4);
    if (order.length === 0) break;
    let anyImproved = false;
    for (const { st } of order) {
      if (totalUsed >= TOTAL_NODE_BUDGET) break;
      const before = st.best.length;
      const r = runFrames(st, st.chunk, FRAME_SHARE_B);
      totalUsed += r.used;
      st.proven = r.allProven;
      st.best = shortenWindows(st.best);
      const pctr = { nodes: 0, limit: Math.floor(st.chunk * 0.35) };
      st.best = polishWindows(st.s, st.best, pctr);
      totalUsed += pctr.nodes;
      st.best = shortenWindows(st.best);
      if (st.best.length < before) {
        anyImproved = true;
        st.chunk = CHUNK;
      } else if (st.proven) {
        st.done = true;
      } else {
        st.chunk = Math.min(st.chunk * 2, 14000000);
      }
    }
    if (!anyImproved && order.every(({ st }) => st.done)) break;
  }
  return totalUsed;
}

const moveName = (m) => FACES[FACE_OF_MOVE[m]] + ['', '2', "'"][m % 3];
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(I).sort();
const states = ids.map((id) => {
  const s = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  return {
    id, s, cubie: cubieFromFacelets(s), best: null, lb: 0, proven: false, done: false,
    frameStates: FRAMES.map(() => ({ tRound: -1, nextD1: 0, provenOpt: 0 })),
  };
});
solveAll(states);
for (const state of states) {
  mkdirSync(join(O, state.id), { recursive: true });
  writeFileSync(join(O, state.id, 'solution.txt'), state.best.map(moveName).join(' ') + '\n');
}
