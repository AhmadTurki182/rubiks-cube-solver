// Rubik's Cube solver entry: answers every instance of a set in one run.
// Reads /input/<id>/cube.txt (54-letter facelet string, Kociemba order) and
// writes /output/<id>/solution.txt (moves separated by spaces, half-turn
// metric). The search budget is a fixed node count per cube, never the wall
// clock, so two executions write the same bytes.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, moveName, solveCube } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// Fixed node budget per cube (tuned on the practice set: long enough to
// beat the house baseline's ~22-move answers, short enough that ten cubes
// finish well inside the 60-second wall on one CPU — about 9 seconds
// locally, including the ~2-second table build).
const NODES_PER_CUBE = 20000000;

for (const id of readdirSync(I).sort()) {
  const cube = Cube.fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const { moves } = solveCube(cube, NODES_PER_CUBE);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}
