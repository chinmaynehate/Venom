// Replays testvectors.json (written by crosscheck.py from the *Python* getInverse) through the JS
// port in ik.js (venom-web checkout) and reports mismatches.  Usage: node site-tools/verify/check_js.mjs [vectors.json]
// Exit code 1 on any mismatch.
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { dirname, join } from "node:path";
import { pathToFileURL } from "node:url";
import { resolve as resolvePath } from "node:path";
const web = resolvePath(process.env.VENOM_WEB ?? new URL("../../../venom-web", import.meta.url).pathname);
const { getInverse, ikTrace, LINKS_ORIGINAL } = await import(pathToFileURL(join(web, "js", "ik.js")).href);

const here = dirname(fileURLToPath(import.meta.url));
const file = process.argv[2] ?? join(here, "testvectors.json");
const { tolerance_deg, vectors } = JSON.parse(readFileSync(file, "utf8"));

// Targets within ~1e-3 cm^2 of the reach boundary (disc ~ 0) are ill-conditioned: the angles go like
// sqrt(disc), so a 1-ulp difference between Python's and V8's sin/cos moves them by up to ~1e-6 deg and can
// flip the reachable flag.  Those are reported separately; everything else must match to the tolerance.
const ILL = 1e-6;   // cm^2, on the discriminant A^2+B^2-D^2 (Python-side value)
const ill = { n: 0, flagMismatch: 0, maxErr: 0, maxAbsDisc: 0, flipped: [] };
let maxErr = 0, maxErr2 = 0, flagMismatch = [], angleMismatch = [], nOk = 0, nFail = 0;
const byCat = {};
for (const v of vectors) {
  const js = getInverse(v.x, v.y, v.z, LINKS_ORIGINAL);
  const c = (byCat[v.cat] ??= { n: 0, ok: 0, maxErr: 0 });
  c.n++;
  const isIll = Math.abs(v.disc) < ILL;
  if (isIll) { ill.n++; }
  if (js.ok !== v.ok) {
    if (isIll) { ill.flagMismatch++; ill.maxAbsDisc = Math.max(ill.maxAbsDisc, Math.abs(v.disc)); ill.flipped.push(v.disc); continue; }
    flagMismatch.push({ v, js }); continue;
  }
  if (!v.ok) { nFail++; continue; }
  nOk++; c.ok++;
  const e = Math.max(Math.abs(js.th1 - v.th1), Math.abs(js.th2 - v.th2), Math.abs(js.th3 - v.th3));
  if (isIll) { ill.maxErr = Math.max(ill.maxErr, e); } else {
    maxErr = Math.max(maxErr, e); c.maxErr = Math.max(c.maxErr, e);
    if (e > tolerance_deg) angleMismatch.push({ v, js, e });
  }
  // second solution (th12 / th13), from the source patched to return it
  const t = ikTrace(v.x, v.y, v.z, LINKS_ORIGINAL);
  const e2 = Math.max(Math.abs(t.th12 - v.th12), Math.abs(t.th13 - v.th13));
  if (!isIll) {
    maxErr2 = Math.max(maxErr2, e2);
    if (e2 > tolerance_deg) angleMismatch.push({ v, which: "second solution", e: e2 });
  }
}
const out = {
  vectors: vectors.length, reachable: nOk, unreachable: nFail,
  well_conditioned_max_abs_error_deg_used_solution: maxErr,
  well_conditioned_max_abs_error_deg_other_solution: maxErr2,
  ill_conditioned_disc_below_1e6: { count: ill.n, flag_flips: ill.flagMismatch, max_abs_error_deg: ill.maxErr,
    largest_abs_disc_of_a_flip: ill.maxAbsDisc },
  reachability_flag_mismatches: flagMismatch.length, angle_mismatches: angleMismatch.length,
  by_category: byCat,
};
console.log(JSON.stringify(out, null, 2));
if (flagMismatch.length) console.log("FLAG MISMATCHES (first 5):", JSON.stringify(flagMismatch.slice(0, 5)));
if (angleMismatch.length) console.log("ANGLE MISMATCHES (first 5):", JSON.stringify(angleMismatch.slice(0, 5)));
process.exit(flagMismatch.length || angleMismatch.length ? 1 : 0);
