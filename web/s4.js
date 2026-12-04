// The creep start pose (go2CreepStartPosition), shared by the hero and the walking section.
import { C } from "./constants.js";

/** A (X, Y_MIN), B (X, -Y_MIN), C (X, -Y_MEAN), D (X, Y_MEAN), all at DEFAULT_Z */
export function creepStart() {
  const c = C.creep;
  return [[c.DEFAULT_X, c.Y_MIN, c.DEFAULT_Z], [c.DEFAULT_X, -c.Y_MIN, c.DEFAULT_Z], [c.DEFAULT_X, -c.Y_MEAN, c.DEFAULT_Z], [c.DEFAULT_X, c.Y_MEAN, c.DEFAULT_Z]];
}
