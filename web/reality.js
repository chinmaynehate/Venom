// reality.js -- "Reality check": real footage next to the simulation, per scenario, plus a wall of every hardware take.
const R = (n, label, s, short) => ({ src: `assets/video/real/${n}.mp4`, poster: `assets/video/real/${n}.jpg`, label, s, short });
const S = (n, label, short) => ({ src: `assets/img/${n}.mp4`, poster: `assets/img/${n}.jpg`, label, short });

export const SCENARIOS = [
  {
    id: "slope", name: "Slope", date: "Feb 2019 · indoors",
    real: [
      R("tilt_a", "Glass sheet, take 1", 20, "Glass 1"), R("tilt_b", "Glass sheet, take 2", 20, "Glass 2"), R("tilt_c", "Glass sheet, take 3", 8, "Glass 3"),
      R("step_a", "Cloth-covered slope, take 1", 18, "Cloth 1"), R("step_b", "Cloth-covered slope, take 2", 18, "Cloth 2"), R("step_c", "Cloth-covered slope, take 3", 18, "Cloth 3"),
      R("bench_a", "Glass on a toolbox", 16, "Bench"),
    ],
    sim: [S("terr_slope_stock", "15° ramp, stock gait", "Stock"), S("terr_slope_fix", "15° ramp, levelling on", "Level")],
    notes: [
      ["Hardware", "Creeping up inclines: a tilted glass sheet, a slope covered in cloth, and a glass sheet propped on a toolbox."],
      ["Simulation", "A planar ramp from 5° to 25°. <code>level_body</code> cuts peak tilt from 14° to 6° on 10° and from 19° to 8° on 15°."],
    ],
  },
  {
    id: "open", name: "Open ground", date: "Jul 2019 · outdoors",
    real: [R("plaza_a", "Take 1", 18), R("plaza_b", "Take 2", 14), R("plaza_c", "Take 3", 15), R("plaza_d", "Take 4", 5)],
    sim: [S("terr_gravel", "8 cm gravel field", "Gravel"), S("terr_hill", "Bumpy 10° hill", "Hill"), S("terr_blocks", "Blocks", "Blocks")],
    notes: [
      ["Hardware", "Granite paving beside a kerb, walking on rubber balloon feet."],
      ["Simulation", "Seeded height maps: bumps, blocks, a hill and a 4 × 4 m gravel field, walked with the unmodified code."],
    ],
  },
];

export const GAITS = [
  {
    id: "trot", name: "Trot", date: "Jan 2019 · indoors",
    real: [R("trot_a", "Trot along a taped line", 11, "Trot")],
    sim: [S("sim_trot", "Trot, flat ground", "Trot")],
    notes: [
      ["Hardware", "Trot on a concrete floor beside a taped guide line. Cycle ≈ 1.7 s."],
      ["Simulation", "Diagonal pairs swing together. Cycle 1.5 s, 7.9 cm/s on flat ground."],
    ],
  },
  {
    id: "turn", name: "Creep turn", date: "Jan 2019 · indoors",
    real: [R("turn_a", "Creep turn on a rough floor", 20, "Turn")],
    sim: [S("sim_turn", "Creep turn, left", "Turn")],
    notes: [
      ["Hardware", "Creep turn on a rough floor, the inner legs taking shorter strides. Cycle ≈ 3.9 s."],
      ["Simulation", "Creep turn left at the default turn factor 0.5. Cycle 3.0 s, 2.0 cm/s forward, 1.0 °/s of heading."],
    ],
  },
  {
    id: "spot", name: "Spot rotate", date: "Dec 2018 · indoors",
    real: [{ src: "assets/video/venom_spot_20181214.mp4", poster: "assets/video/venom_spot_20181214.jpg", label: "Early prototype", s: 15, short: "Spot" }],
    sim: [S("sim_spot", "Spot rotate, left", "Spot")],
    notes: [
      ["Hardware", "Spot rotate on the first build: servos on a wooden and aluminium frame, ribbon cables, flat aluminium feet."],
      ["Simulation", "Spot rotate in the simulation. Cycle 3.2 s, 4.5 °/s, and the body stays within 0.2 cm of where it started."],
    ],
  },
  {
    id: "tall", name: "Tall stance", date: "Dec 2018 · indoors",
    real: [R("tall_a", "Tall-stance test", 18, "Tall")],
    sim: [S("sim_tall", "Creep, tall stance", "Tall")],
    notes: [
      ["Hardware", "Body held high on straight legs, walking beside a taped line on a concrete floor."],
      ["Simulation", "Stance z −24: the legs are nearly straight and the body rides at 23.1 cm instead of 16.1 cm. Creep speed 2.3 cm/s."],
    ],
  },
  {
    id: "payload", name: "Creep + payload", date: "Jul 2019 · outdoors",
    real: [R("payload_a", "Outdoors, board on top", 16, "Payload")],
    sim: [S("sim_payload", "Creep, 0.44 kg virtual payload", "Payload"), S("sim_creep", "Creep, no payload", "Bare")],
    notes: [
      ["Hardware", "Dark leg covers, balloon feet and a payload board: battery 350 g, Jetson with wiring and regulator 180 g, fasteners and mast 80 g, about 0.61 kg. Creep cycle ≈ 4.8 s."],
      ["Simulation", "A 0.44 kg virtual payload on top brings the simulation to the real robot's 1.82 kg. Cycle 3.0 s, 2.2 cm/s, peak tilt 0.9°."],
    ],
  },
];

export const STAIRS = {
  id: "stairs", name: "Tall stance", date: "Dec 2018 · indoors",
  real: [R("tall_a", "Tall-stance test", 18, "Tall")],
  sim: [S("sim_tall", "Creep, tall stance z −24", "Tall"), S("terr_stairs_stock", "4 cm stairs, normal stance", "Normal"), S("terr_stairs_fix", "4 cm stairs, stance z −19", "Stairs")],
  notes: [
    ["Hardware", "Body held high on straight legs, walking beside a taped line on a concrete floor."],
    ["Simulation", "Stance z −24 on flat ground, then the 4 cm stairs: the normal stance stalls, a raised stance (z −19, 5 cm lift) clears them."],
  ],
};

export function pick(key) {
  const by = Object.fromEntries([...SCENARIOS, ...GAITS].map((s) => [s.id, s]));
  if (key === "slope") return [by.slope];
  if (key === "stairs") return [STAIRS];
  return [by.open, by.trot, by.turn, by.spot, by.payload];
}

export const ALL = () => [...GAITS, ...SCENARIOS];

export const WALL = [
  ["Slope", "tilt_a", 20, "glass sheet"], ["Slope", "tilt_b", 20, "glass sheet"], ["Slope", "tilt_c", 8, "glass sheet"],
  ["Slope", "step_a", 18, "cloth-covered"], ["Slope", "step_b", 18, "cloth-covered"], ["Slope", "step_c", 18, "cloth-covered"],
  ["Slope", "bench_a", 16, "glass on a toolbox"],
  ["Open ground", "plaza_a", 18, "granite"], ["Open ground", "plaza_b", 14, "granite"], ["Open ground", "plaza_c", 15, "granite"], ["Open ground", "plaza_d", 5, "granite"],
  ["Gait", "tall_a", 18, "very tall stance"], ["Gait", "trot_a", 11, "trot"], ["Gait", "turn_a", 20, "spot rotate"], ["Gait", "payload_a", 16, "creep with a payload"],
];

const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;
const el = (t, c, h) => { const e = document.createElement(t); if (c) e.className = c; if (h != null) e.innerHTML = h; return e; };

/** Play a video only while at least half of it is on screen. */
export function playInView(vs) {
  if (reduce) { vs.forEach((v) => { v.controls = true; v.removeAttribute("autoplay"); }); return; }
  const io = new IntersectionObserver((es) => es.forEach((e) => (e.isIntersecting ? e.target.play().catch(() => {}) : e.target.pause())), { threshold: 0.4 });
  vs.forEach((v) => io.observe(v));
}

const fmt = (t) => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, "0")}`;

function mkVideo(label) { const v = el("video"); v.muted = true; v.loop = true; v.playsInline = true; v.preload = "metadata"; v.setAttribute("aria-label", label); return v; }

function takesRow(takes, tag, onPick) {
  const row = el("div", "rc-takes"); row.append(el("em", "", tag));
  takes.forEach((k, i) => {
    const b = el("button", "rc-take"); b.type = "button"; b.setAttribute("aria-label", `${tag}: ${k.label}`); b.title = k.label;
    b.style.backgroundImage = `url(${k.poster})`; b.innerHTML = `<span>${k.short || k.label.replace(/^Take /, "")}</span>`;
    b.addEventListener("click", () => { onPick(i); [...row.querySelectorAll(".rc-take")].forEach((x, j) => x.setAttribute("aria-pressed", j === i)); });
    row.append(b);
  });
  row.querySelector(".rc-take")?.setAttribute("aria-pressed", "true");
  return row;
}

function buildStage(sc) {
  const stage = el("div", "rc-stage"); stage.dataset.mode = "side";
  const mk = (kind, tagTxt) => { const f = el("figure", `photo-frame rc-fig ${kind}`); const v = mkVideo(tagTxt); f.append(v);
    const cap = el("figcaption", "photo-cap"); const t = el("span", "photo-tag" + (kind === "sim" ? " sim" : ""), tagTxt); const sub = el("span"); cap.append(t, sub); f.append(cap); return { f, v, sub }; };
  const R = mk("real", "Real robot"), S = mk("sim", "Simulation");
  stage.append(R.f, S.f);
  const wipeLine = el("div", "rc-wipe"); wipeLine.setAttribute("aria-hidden", "true"); stage.append(wipeLine);
  const wipe = el("input", "rc-wipe-in"); wipe.type = "range"; wipe.min = 0; wipe.max = 100; wipe.value = 50; wipe.setAttribute("aria-label", "Wipe between real and simulation");
  wipe.addEventListener("input", () => stage.style.setProperty("--x", wipe.value + "%")); stage.style.setProperty("--x", "50%"); stage.append(wipe);

  const ctl = el("div", "rc-ctl");
  const play = el("button", "rc-play", "❚❚"); play.type = "button"; play.setAttribute("aria-label", "Pause both");
  const scrub = el("input", "rc-scrub"); scrub.type = "range"; scrub.min = 0; scrub.max = 1000; scrub.value = 0; scrub.setAttribute("aria-label", "Scrub both clips together");
  const time = el("span", "rc-time", "0:00");
  ctl.append(play, scrub, time);

  let ri = 0, si = 0, paused = false, visible = false;
  const load = (v, k, sub) => { v.poster = k.poster; v.src = k.src; sub.textContent = k.label + (k.s ? ` · ${k.s} s` : ""); };
  const rate = () => { if (R.v.duration && S.v.duration) S.v.playbackRate = Math.min(4, Math.max(0.25, S.v.duration / R.v.duration)); };
  const go = () => { if (reduce || paused || !visible) return; R.v.play().catch(() => {}); S.v.play().catch(() => {}); };
  const stop = () => { R.v.pause(); S.v.pause(); };
  const pickR = (i) => { ri = i; load(R.v, sc.real[i], R.sub); R.v.currentTime = 0; S.v.currentTime = 0; go(); };
  const pickS = (i) => { si = i; load(S.v, sc.sim[i], S.sub); S.v.currentTime = 0; R.v.currentTime = 0; go(); };
  R.v.addEventListener("loadedmetadata", () => { rate(); });
  S.v.addEventListener("loadedmetadata", () => { rate(); });
  load(R.v, sc.real[0], R.sub); load(S.v, sc.sim[0], S.sub);
  // the real clip is the clock: the simulation follows it on the same 0..1 timeline, so both start, loop and scrub together
  const tick = () => {
    requestAnimationFrame(tick);
    if (!visible || !R.v.duration || !S.v.duration) return;
    const p = R.v.currentTime / R.v.duration;
    if (!scrub.matches(":active")) { scrub.value = p * 1000; scrub.style.setProperty("--p", p * 100 + "%"); }
    time.textContent = `${fmt(R.v.currentTime)} / ${fmt(R.v.duration)}`;
    if (!paused && Math.abs(S.v.currentTime / S.v.duration - p) > 0.04) S.v.currentTime = p * S.v.duration;
  };
  tick();
  scrub.addEventListener("input", () => { const p = scrub.value / 1000; scrub.style.setProperty("--p", p * 100 + "%"); if (R.v.duration) R.v.currentTime = p * R.v.duration; if (S.v.duration) S.v.currentTime = p * S.v.duration; });
  play.addEventListener("click", () => { paused = !paused; play.textContent = paused ? "▶" : "❚❚"; play.setAttribute("aria-label", paused ? "Play both" : "Pause both"); paused ? stop() : go(); });
  new IntersectionObserver((e) => { visible = e[0].isIntersecting; visible ? go() : stop(); }, { threshold: 0.35 }).observe(stage);
  const takes = el("div", "rc-takerow");
  if (sc.real.length > 1) takes.append(takesRow(sc.real, "Real", pickR));
  if (sc.sim.length > 1) takes.append(takesRow(sc.sim, "Sim", pickS));
  return { stage, ctl, takes };
}

export function mountReality(root, scenarios = SCENARIOS) {
  const tabs = el("div", "rc-tabs"); tabs.setAttribute("role", "tablist");
  const modes = el("div", "rc-modes"); modes.setAttribute("role", "group"); modes.setAttribute("aria-label", "View");
  [["side", "Side by side"], ["wipe", "Wipe"]].forEach(([m, l]) => { const b = el("button", "", l); b.type = "button"; b.dataset.m = m; b.setAttribute("aria-pressed", m === "side"); modes.append(b); });
  if (scenarios.length < 2) tabs.hidden = true;
  const bar = el("div", "rc-bar"); bar.append(tabs, modes);
  const panel = el("div", "rc-panel");
  root.append(bar, panel);
  let mode = "side";
  const show = (sc) => {
    tabs.querySelectorAll("button").forEach((b) => b.setAttribute("aria-selected", b.dataset.id === sc.id));
    panel.replaceChildren();
    const { stage, ctl, takes } = buildStage(sc); stage.dataset.mode = mode;
    const meta = el("p", "rc-meta", `<b>${sc.name}</b> · hardware footage from ${sc.date}`);
    const notes = el("div", "results-notes"); sc.notes.forEach(([b, t]) => notes.append(el("div", "", `<b>${b}</b><span>${t}</span>`)));
    panel.append(meta, stage, ctl, takes, notes);
  };
  scenarios.forEach((sc) => { const b = el("button", "", sc.name); b.type = "button"; b.dataset.id = sc.id; b.setAttribute("role", "tab"); b.addEventListener("click", () => show(sc)); tabs.append(b); });
  modes.addEventListener("click", (e) => {
    const b = e.target.closest("button"); if (!b) return; mode = b.dataset.m;
    modes.querySelectorAll("button").forEach((x) => x.setAttribute("aria-pressed", x === b));
    const st = panel.querySelector(".rc-stage"); if (st) st.dataset.mode = mode;
  });
  show(scenarios[0]);
}

export function mountWall(root) {
  const cats = ["All", ...new Set(WALL.map((w) => w[0]))];
  const bar = el("div", "rc-tabs");
  const grid = el("div", "wall");
  cats.forEach((c, i) => { const b = el("button", "", c); b.type = "button"; b.setAttribute("aria-selected", i === 0);
    b.addEventListener("click", () => { bar.querySelectorAll("button").forEach((x) => x.setAttribute("aria-selected", x === b)); grid.querySelectorAll(".wall-item").forEach((w) => { w.hidden = !(c === "All" || w.dataset.c === c); if (w.hidden) w.querySelector("video").pause(); }); });
    bar.append(b); });
  const vids = [];
  WALL.forEach(([c, n, s, what]) => {
    const f = el("figure", "wall-item photo-frame"); f.dataset.c = c;
    const v = el("video"); v.src = `assets/video/real/${n}.mp4`; v.poster = `assets/video/real/${n}.jpg`; v.muted = true; v.loop = true; v.playsInline = true; v.preload = "none";
    v.setAttribute("aria-label", `${c} · ${s} s`); vids.push(v);
    f.append(v, el("figcaption", "photo-cap", `<span class="photo-tag">${c}</span><span>${what} · ${s} s</span>`)); grid.append(f);
  });
  root.append(bar, grid); playInView(vids);
}
