import * as THREE from 'three';
import { Line2 } from 'three/examples/jsm/lines/Line2.js';
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js';
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';
import type { Pose, Prediction, SceneConfig, Vec3 } from './data/types';
import { MujocoSim } from './sim/MujocoSim';
import { SceneRenderer, type ViewMode } from './render/SceneRenderer';
import { loadVisualPack } from './render/visualPack';
import { loadPrediction, loadPredictionIndex, pointsInWorld, provenanceLabel } from './data/predictions';
import { fitTrajectoryRansac, objectPoses, matMul3, matToQuat, quatToMat, type RigidFit } from './geometry/se3';
import { canExecute, planPickPlace, type Execution } from './exec/PickPlace';
import { snapEndpoint } from './exec/endpointSnap';
import { recordExecution, type Recording } from './exec/record';
import './playground.css';
import { checkRotation, type RotationCheck } from './exec/rotationCheck';

/** How objects are named in the instructions (body names are internal). */
const LABEL: Record<string, string> = { black_bowl: 'patterned bowl', blue_cup: 'mug' };
const label = (n: string) => LABEL[n] ?? n.replace('_', ' ');
/** Is a resting object inside the target container? (footprint in the target's frame, 1 cm margin) */
const footprint = (kind: 'disc' | 'rect', a: number, b = 0) => (p: number[], t: Pose) => {
  const [w, , , qz] = t.quat;
  const yaw = 2 * Math.atan2(qz, w);
  const dx = p[0] - t.pos[0], dy = p[1] - t.pos[1];
  const lx = Math.cos(-yaw) * dx - Math.sin(-yaw) * dy, ly = Math.sin(-yaw) * dx + Math.cos(-yaw) * dy;
  const inXY = kind === 'disc' ? Math.hypot(lx, ly) <= a - 0.01 : Math.abs(lx) <= a - 0.01 && Math.abs(ly) <= b - 0.01;
  return inXY && p[2] < 0.12;
};
const INSIDE: Record<string, (p: number[], t: Pose) => boolean> = {
  blue_box: footprint('rect', 0.09, 0.07), orange_plate: footprint('disc', 0.1), yellow_bowl: footprint('disc', 0.057),
  black_bowl: footprint('disc', 0.08), white_bowl: footprint('disc', 0.085), white_plate: footprint('rect', 0.08, 0.08),
};

const BASE = new URL(`${import.meta.env.BASE_URL}playground/`, window.location.href);

function el<K extends keyof HTMLElementTagNameMap>(tag: K, cls: string, html = ''): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  e.className = cls;
  e.innerHTML = html;
  return e;
}

const smooth = (u: number) => u * u * (3 - 2 * u);

const clamp01 = (u: number) => Math.min(Math.max(u, 0), 1);
const deg = THREE.MathUtils.degToRad;

// ---- Sequence timing (seconds of display time) ----
const D_TRACKS = 7.0;
const D_POSES = 5.0;
/** Bullet time during the tracks stage: the motion slows to `speed` inside [from, to] of the stage. */
const BULLET = { from: 0.4, to: 0.66, speed: 0.2 };
/** Stage 3 playback speed per execution phase (slow motion around grasp and release). */
const PHASE_SPEED: Record<string, number> = { Approach: 1.4, Grasp: 0.35, Place: 0.5, Release: 0.35, Retreat: 1.2, 'Return home': 1.8 };

/** Track progress for stage-1 time u in [0,1], with a bullet-time slowdown. */
function bulletWarp(u: number): number {
  const seg = (a: number, b: number, v: number) => Math.max(0, Math.min(u, b) - a) * v;
  const total = BULLET.from + (BULLET.to - BULLET.from) * BULLET.speed + (1 - BULLET.to);
  return (seg(0, BULLET.from, 1) + seg(BULLET.from, BULLET.to, BULLET.speed) + seg(BULLET.to, 1, 1)) / total;
}

/** Mount the interactive playground into `root` (the 16:9 viewport element). */
export async function mountPlayground(root: HTMLElement, sceneId = 'pick/orange-apple-pink', predictionsId?: string): Promise<void> {
  const status = root.querySelector<HTMLElement>('.pg-status');
  const setStatus = (t: string) => status && (status.textContent = t);

  setStatus('Loading MuJoCo physics…');
  const config: SceneConfig = await fetch(new URL(`scenes/${sceneId}.json`, BASE)).then((r) => r.json());
  const visuals = Array.isArray(config.visual) ? config.visual : [config.visual];
  const [sim, ...packs] = await Promise.all([
    MujocoSim.load(config, BASE.href),
    ...visuals.map((v) => loadVisualPack(new URL(v, BASE))),
  ]);
  setStatus('Building scene…');

  const viewport = el('div', 'pg-viewport');
  root.appendChild(viewport);
  const view = new SceneRenderer(viewport, sim, packs, BASE);
  if (config.render === 'realistic') await view.useRealisticLook();

  // Settle the scene once; this is the state every run starts from.
  sim.reset();
  for (let i = 0; i < 250; i++) sim.advance(sim.model.opt.timestep);
  sim.paused = true;
  const settled = (sim.data.qpos as Float64Array).slice();
  const setQpos = (q: Float64Array) => {
    (sim.data.qpos as Float64Array).set(q);
    (sim.data.qvel as Float64Array).fill(0);
    sim.mj.mj_forward(sim.model, sim.data);
    view.sync();
  };
  setQpos(settled);

  // ---- Overlay: camera toggle (top-left), task panel (top-right), timeline (bottom) ----
  const badge = el('div', 'pg-badge', '<span class="pg-dot"></span> MuJoCo physics');
  const views = el('div', 'pg-segmented');
  const viewBtns: Partial<Record<ViewMode, HTMLButtonElement>> = {};
  const setView = (v: ViewMode) => {
    view.setView(v);
    (Object.keys(viewBtns) as ViewMode[]).forEach((k) => viewBtns[k]!.classList.toggle('is-active', k === v));
  };
  let running = false; // cinematic playback in progress
  for (const [v, text] of [['orbit', 'Free view'], ['observation', 'Robot camera']] as [ViewMode, string][]) {
    const b = el('button', 'pg-seg', text);
    b.onclick = () => !running && setView(v);
    viewBtns[v] = b;
    views.append(b);
  }
  viewBtns.orbit!.classList.add('is-active');
  const topLeft = el('div', 'pg-top-left');
  topLeft.append(badge, views);

  const panel = el('div', 'pg-panel');
  const timeline = el('div', 'pg-timeline is-idle');
  const playBtn = el('button', 'pg-btn pg-play', 'Play');
  // Segmented scrubber: one section per stage, widths proportional to their durations; fixed layout while dragging.
  const scrub = el('div', 'pg-scrub');
  const parts = ['Tracks', 'Object poses', 'Robot'].map((name) => {
    const part = el('div', 'pg-scrub-part');
    const fill = el('div', 'pg-scrub-fill');
    const text = el('span', 'pg-scrub-label', name);
    part.append(fill, text);
    scrub.append(part);
    return { part, fill, text, name };
  });
  const thumb = el('div', 'pg-scrub-thumb');
  scrub.append(thumb);
  timeline.append(playBtn, scrub);
  const stageLabel = { set textContent(v: string) { void v; } }; // stage names now live in the scrubber
  const tooltip = el('div', 'pg-tooltip');
  root.append(topLeft, panel, timeline, tooltip);

  // ---- Per-task state ----
  type Entry = { instruction: string; file: string; object?: string; target?: string | null; execution?: string; check?: RotationCheck };
  interface Task {
    entry: Entry;
    pred: Prediction;
    world: Vec3[][];
    object: string;
    initial: Pose;
    fits: RigidFit[];
    /** Object poses shown in stages 2 and 3 (endpoint-corrected when `snapped`). */
    rawPoses: Pose[];
    snapped: boolean;
    execPoses: Pose[] | null;
    plan: Execution | null;
    rec: Recording | null;
    error: string | null;
    /** Display time of every recorded frame (slow motion applied). */
    frameT: number[];
    firstFollow: number;
    pathCenter: THREE.Vector3;
    pathExtent: number;
  }
  let task: Task | null = null;
  let S = 0; // global sequence time
  let runClock = 0; // cinematic clock (may run past the end while the camera settles)
  let playing = false; // timeline playback (after the cinematic)
  let shownRaw = true;
  const achievedMat = new LineMaterial({ color: 0x1f4e9e, linewidth: 4, depthTest: false, transparent: true });
  let achieved: Line2 | null = null;
  let achievedN = 0;
  const prov = el('div', 'pg-provenance is-synthetic');
  prov.style.display = 'none';

  const total = () => D_TRACKS + D_POSES + (task?.frameT.length ? task.frameT[task.frameT.length - 1] : 0);

  const predId = predictionsId ?? config.id;
  const index = await loadPredictionIndex(BASE, predId).catch(() => null);
  const entries = (index?.predictions ?? []) as Entry[];

  const prepare = async (entry: Entry): Promise<Task> => {
    const pred = await loadPrediction(BASE, predId, entry.file);
    let world = pointsInWorld(pred);
    setQpos(settled);
    const c0 = [0, 1, 2].map((i) => world.reduce((a, tr) => a + tr[0][i], 0) / world.length);
    const x = sim.data.xpos as Float64Array, q = sim.data.xquat as Float64Array;
    const object = entry.object ?? Object.keys(config.objects).reduce((best, n) => {
      const d = (m: string) => Math.hypot(...[0, 1, 2].map((i) => x[3 * sim.id('body', m) + i] - c0[i]));
      return d(n) < d(best) ? n : best;
    });
    const b = sim.id('body', object);
    const initial: Pose = { pos: [x[3 * b], x[3 * b + 1], x[3 * b + 2]], quat: [q[4 * b], q[4 * b + 1], q[4 * b + 2], q[4 * b + 3]] };
    let { fits } = fitTrajectoryRansac(world);
    let rawPoses = objectPoses(fits, initial);
    // Endpoint depth correction (the real-robot runtime's, also used for execution) is applied ONCE here, so the tracks,
    // the object poses and the robot all show the same, executed motion. Each knot's points move by that knot's
    // correction offset (the rotation is unchanged, so R p + t' = (R p + t) + (t' - t)).
    let snapped = false;
    // No endpoint correction for pouring: the mug is not put down at the end of its motion.
    if (canExecute(object) && entry.check?.type !== 'pour') {
      const sn = snapEndpoint(sim, pred, world, fits, rawPoses, object);
      if (!('error' in sn)) {
        const shift = sn.fits.map((f, k) => [0, 1, 2].map((i) => f.t[i] - fits[k].t[i]));
        world = world.map((tr) => tr.map((p, k) => [p[0] + shift[k][0], p[1] + shift[k][1], p[2] + shift[k][2]] as Vec3));
        [fits, rawPoses, snapped] = [sn.fits, sn.poses, true];
      }
    }
    const box = new THREE.Box3();
    for (const tr of world) for (const p of tr) box.expandByPoint(new THREE.Vector3(...p));
    const t: Task = {
      entry, pred, world, object, initial, fits, rawPoses, execPoses: null, plan: null, rec: null, error: null, snapped,
      frameT: [], firstFollow: 0, pathCenter: box.getCenter(new THREE.Vector3()), pathExtent: box.getSize(new THREE.Vector3()).length(),
    };
    view.tracks.setTracks(world);
    view.ghosts.set(view.bodyGroup(b), rawPoses);
    shownRaw = true;
    prov.textContent = pred.provenance.source.startsWith('ocelot') ? '' : provenanceLabel(pred);
    prov.style.display = prov.textContent ? '' : 'none';
    return t;
  };

  /**
   * Replay a recorded execution of the paper's actual pipeline (trackplan + GraspGen + cuRobo, run offline in MuJoCo
   * on this scene): frames are MuJoCo states, so stage 3 shows exactly what that pipeline did.
   */
  const loadExecution = async (t: Task, file: string) => {
    const ex = await fetch(new URL(`predictions/${predId}/${file}`, BASE)).then((r) => r.json());
    const fps: number = ex.fps;
    const segs: { label: string; start: number }[] = ex.segments;
    const qpos: Float64Array[] = ex.qpos.map((q: number[]) => Float64Array.from(q));
    const seg = qpos.map((_, i) => {
      let k = 0;
      while (k + 1 < segs.length && i >= segs[k + 1].start) k++;
      return k;
    });
    const b = sim.id('body', t.object);
    const x = sim.data.xpos as Float64Array;
    const xq = sim.data.xquat as Float64Array;
    const objQuat: number[][] = [];
    const objPath = qpos.map((q) => {
      setQpos(q);
      objQuat.push([xq[4 * b], xq[4 * b + 1], xq[4 * b + 2], xq[4 * b + 3]]);
      return [x[3 * b], x[3 * b + 1], x[3 * b + 2]];
    });
    setQpos(settled);
    const segments = segs.map((sg, k) => ({ label: sg.label, q: [], grip: 0, dur: ((segs[k + 1]?.start ?? qpos.length) - sg.start) / fps }));
    t.plan = { segments, duration: qpos.length / fps };
    t.rec = { fps, qpos, seg, objPath, objQuat, final: objPath[objPath.length - 1] };
    // Ghosts in stage 3: the object motion the pipeline carried (relative to the object's starting pose).
    const M: number[][][] | undefined = ex.record?.object_motion;
    if (M) {
      const R0 = quatToMat(t.initial.quat), p0 = t.initial.pos;
      t.execPoses = M.map((m) => {
        const R = [m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]];
        const pos: Vec3 = [0, 1, 2].map((r) => R[3 * r] * p0[0] + R[3 * r + 1] * p0[1] + R[3 * r + 2] * p0[2] + m[r][3]) as Vec3;
        return { pos, quat: matToQuat(matMul3(R, R0)) };
      });
    } else t.execPoses = t.rawPoses;
    t.firstFollow = segments.findIndex((sg) => sg.label.startsWith('Follow'));
    let acc = 0;
    t.frameT = seg.map((si) => (acc += 1 / fps / (PHASE_SPEED[segments[si].label] ?? 1)));
  };

  /** Plan (endpoint correction + T_k*G carry) and simulate the execution, recording every frame. */
  const simulate = (t: Task) => {
    if (!canExecute(t.object)) {
      t.error = `No grasp for the ${label(t.object)} in the browser executor.`;
      return;
    }
    setQpos(settled);
    const poses = t.rawPoses, motion = t.fits; // already endpoint-corrected in prepare()
    const plan = planPickPlace(sim, t.object, poses, { place: !t.snapped, motion });
    if ('error' in plan) {
      t.error = plan.error;
      return;
    }
    t.plan = plan;
    t.execPoses = poses;
    t.rec = recordExecution(sim, plan, t.object);
    t.firstFollow = plan.segments.findIndex((s) => s.label.startsWith('Follow'));
    let acc = 0;
    const rec = t.rec;
    t.frameT = rec.seg.map((si) => {
      acc += 1 / rec.fps / (PHASE_SPEED[plan.segments[si].label] ?? 1);
      return acc;
    });
    setQpos(settled);
  };

  // ---- Applying a sequence time S to the scene ----
  const stageOf = (s: number) => (s < D_TRACKS ? 1 : s < D_TRACKS + D_POSES ? 2 : 3);
  const frameAt = (s3: number) => {
    const f = task!.frameT;
    let lo = 0, hi = f.length - 1;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (f[mid] < s3) lo = mid + 1;
      else hi = mid;
    }
    return lo;
  };
  const setGhosts = (raw: boolean) => {
    if (!task || raw === shownRaw) return;
    view.ghosts.set(view.bodyGroup(sim.id('body', task.object)), raw ? task.rawPoses : task.execPoses ?? task.rawPoses);
    shownRaw = raw;
  };
  const setAchieved = (n: number) => {
    if (n === achievedN) return;
    achievedN = n;
    if (achieved) {
      view.scene.remove(achieved);
      achieved.geometry.dispose();
      achieved = null;
    }
    if (!task?.rec || n < 2) return;
    const g = new LineGeometry();
    g.setPositions(task.rec.objPath.slice(0, n).flat());
    achieved = new Line2(g, achievedMat);
    achieved.renderOrder = 6;
    const px = view.renderer.getDrawingBufferSize(new THREE.Vector2());
    achievedMat.resolution.set(px.x, px.y);
    view.scene.add(achieved);
  };
  const stageChips: HTMLButtonElement[] = [];
  const apply = (s: number) => {
    if (!task) return;
    S = Math.min(Math.max(s, 0), total());
    const st = stageOf(S);
    stageChips.forEach((c, i) => c.classList.toggle('is-active', i + 1 === st));
    const K = task.world[0].length;
    if (st === 1) {
      view.tracks.group.visible = true;
      view.ghosts.group.visible = false;
      view.tracks.setTime(bulletWarp(S / D_TRACKS));
      setQpos(settled);
      setAchieved(0);
      stageLabel.textContent = '1 · Point tracks';
    } else if (st === 2) {
      const u = (S - D_TRACKS) / D_POSES;
      view.tracks.group.visible = true;
      view.tracks.setTime(1);
      setGhosts(true);
      view.ghosts.setPoses(task.rawPoses);
      view.ghosts.group.visible = true;
      view.ghosts.setKnot((K - 1) * smooth(clamp01(u * 1.15)));
      setQpos(settled);
      setAchieved(0);
      stageLabel.textContent = '2 · Object poses (SE(3))';
    } else {
      view.tracks.group.visible = false;
      if (!task.rec) {
        view.ghosts.group.visible = true;
        stageLabel.textContent = task.error ?? '';
        return;
      }
      setGhosts(true); // the same (executed) motion as stage 2
      view.ghosts.setPoses(task.rawPoses);
      view.ghosts.group.visible = true;
      const i = frameAt(S - D_TRACKS - D_POSES);
      setQpos(task.rec.qpos[i]);
      const si = task.rec.seg[i];
      const seg = task.plan!.segments[si];
      let knot = 0;
      const nGhost = (task.execPoses ?? task.rawPoses).length;
      if (seg.label.startsWith('Follow')) {
        // one segment per knot (browser executor) or one segment for the whole carry (recorded pipeline)
        const follows = task.plan!.segments.filter((sg) => sg.label.startsWith('Follow')).length;
        if (follows > 1) knot = si - task.firstFollow + 1;
        else {
          const s0 = task.rec.seg.indexOf(si), s1 = task.rec.seg.lastIndexOf(si);
          knot = ((i - s0) / Math.max(s1 - s0, 1)) * (nGhost - 1);
        }
      } else if (si > task.firstFollow) knot = nGhost - 1;
      void K;
      view.ghosts.setKnot(knot);
      setAchieved(i + 1);
      stageLabel.textContent = `3 · Robot: ${seg.label.toLowerCase()}`;
    }
    updateScrub();
  };

  const updateScrub = () => {
    if (!task) return;
    const d = [D_TRACKS, D_POSES, total() - D_TRACKS - D_POSES];
    let acc = 0;
    parts.forEach((p, i) => {
      p.part.style.flexGrow = String(Math.max(d[i], 0.001));
      p.fill.style.width = `${clamp01((S - acc) / d[i]) * 100}%`;
      p.part.classList.toggle('is-active', S >= acc && (S < acc + d[i] || i === 2));
      acc += d[i];
    });
    if (task.rec && S >= D_TRACKS + D_POSES) {
      const lab = task.plan!.segments[task.rec.seg[frameAt(S - D_TRACKS - D_POSES)]].label;
      parts[2].text.textContent = `Robot · ${lab.replace('Follow predicted object motion', 'follow motion').toLowerCase()}`;
    } else parts[2].text.textContent = 'Robot';
    thumb.style.left = `${(S / total()) * 100}%`;
  };

  // ---- Cinematic camera ----
  const home = { pos: view.orbitCamera.position.clone(), look: view.controls.target.clone() };
  const camPos = home.pos.clone();
  const camLook = home.look.clone();
  const sph = (look: THREE.Vector3, r: number, az: number, el: number) =>
    new THREE.Vector3(look.x + r * Math.cos(el) * Math.cos(az), look.y + r * Math.cos(el) * Math.sin(az), look.z + r * Math.sin(el));
  const AZ0 = Math.atan2(home.pos.y - home.look.y, home.pos.x - home.look.x);
  const shot = (s: number): { pos: THREE.Vector3; look: THREE.Vector3 } => {
    const t = task!;
    const st = stageOf(s);
    if (st === 1) {
      const u = s / D_TRACKS;
      const K = t.world[0].length;
      const k = (K - 1) * bulletWarp(u);
      const k0 = Math.floor(k), f = k - k0, k1 = Math.min(k0 + 1, K - 1);
      const head = new THREE.Vector3();
      for (const tr of t.world) head.add(new THREE.Vector3(...tr[k0]).lerp(new THREE.Vector3(...tr[k1]), f));
      head.divideScalar(t.world.length);
      const look = new THREE.Vector3(...t.initial.pos).lerp(head, 0.7);
      const b = clamp01((u - BULLET.from) / (BULLET.to - BULLET.from));
      const inBullet = Math.sin(Math.PI * b);
      const az = AZ0 + deg(-30) + deg(35) * u + deg(80) * smooth(b);
      return { look, pos: sph(look, 0.6 - 0.2 * inBullet, az, deg(24 + 6 * inBullet)) };
    }
    if (st === 2) {
      const u = (s - D_TRACKS) / D_POSES;
      const r = THREE.MathUtils.clamp(1.7 * t.pathExtent, 0.55, 1.1);
      return { look: t.pathCenter.clone(), pos: sph(t.pathCenter, r, AZ0 + deg(85) + deg(40) * u, deg(34)) };
    }
    const s3 = s - D_TRACKS - D_POSES;
    const end = t.frameT[t.frameT.length - 1] ?? 1;
    const u = s3 / end;
    if (u > 0.92) return { pos: home.pos.clone(), look: home.look.clone() }; // settle back to the overview
    const i = t.rec ? frameAt(s3) : 0;
    const obj = t.rec ? new THREE.Vector3(...t.rec.objPath[i]) : t.pathCenter.clone();
    const look = obj.clone().lerp(t.pathCenter, 0.35);
    const lab = t.plan && t.rec ? t.plan.segments[t.rec.seg[i]].label : '';
    const close = lab === 'Grasp' || lab === 'Release' || lab === 'Place';
    // Stay on the table's front side (away from the robot base) so the arm does not block the close-ups.
    return { look, pos: sph(look, close ? 0.6 : 0.9, AZ0 + deg(60) - deg(40) * u, deg(close ? 34 : 30)) };
  };

  // ---- Panel ----
  const runBtn = el('button', 'pg-run', 'Run ▶');
  const stages = el('div', 'pg-layers');
  ['1 · Tracks', '2 · Object poses', '3 · Robot'].forEach((text, i) => {
    const b = el('button', 'pg-seg', text);
    b.onclick = () => {
      if (!task || running) return;
      playing = false;
      playBtn.textContent = 'Play';
      apply([D_TRACKS * 0.999, D_TRACKS + D_POSES * 0.999, total()][i]);
    };
    stageChips.push(b);
    stages.append(b);
  });
  const result = el('div', 'pg-exec');

  const reset = () => {
    running = false;
    playing = false;
    view.cinematic = false;
    playBtn.textContent = 'Play';
    timeline.classList.add('is-idle');
    view.tracks.group.visible = false;
    view.ghosts.group.visible = false;
    setAchieved(0);
    setQpos(settled);
    result.textContent = '';
    stageChips.forEach((c) => c.classList.remove('is-active'));
    stageLabel.textContent = '';
  };

  let selected: Entry | null = null;
  runBtn.onclick = async () => {
    if (!selected) return;
    reset();
    runBtn.disabled = true;
    runBtn.textContent = 'Running…';
    task = await prepare(selected);
    if (selected.execution) await loadExecution(task, selected.execution);
    else simulate(task);
    setView('orbit');
    camPos.copy(view.orbitCamera.position);
    camLook.copy(view.controls.target);
    view.cinematic = true;
    running = true;
    runClock = 0;
    timeline.classList.remove('is-idle');
    apply(0);
  };

  const finish = () => {
    running = false;
    view.cinematic = false;
    view.controls.target.copy(camLook);
    view.controls.update();
    runBtn.disabled = false;
    runBtn.textContent = 'Run again ▶';
    playBtn.textContent = 'Replay';
    const t = task!;
    const tgt = t.entry.target;
    if (t.rec && t.entry.check) {
      const r = checkRotation(t.entry.check, t.rec.objPath, t.rec.objQuat, config.objects);
      result.textContent = `${r.ok ? '✓' : '✗'} ${label(t.object)[0].toUpperCase()}${label(t.object).slice(1)}: ${r.text}.`;
    } else if (t.rec && tgt && config.objects[tgt] && INSIDE[tgt]) {
      result.textContent = INSIDE[tgt](t.rec.final, config.objects[tgt])
        ? `✓ The ${label(t.object)} landed ${/plate/.test(tgt) ? 'on' : 'in'} the ${label(tgt)}.`
        : `✗ The ${label(t.object)} missed the ${label(tgt)}.`;
    } else if (t.error) result.textContent = t.error;
  };

  if (entries.length) {
    panel.append(el('div', 'pg-panel-title', 'Task'));
    const list = el('div', 'pg-instructions');
    const choose = (e: Entry | null) => {
      selected = e;
      task = null;
      reset();
      runBtn.disabled = !selected;
      runBtn.textContent = 'Run ▶';
    };
    if ((index as { ui?: string }).ui === 'pick-place' && entries.every((e) => e.object && e.target)) {
      const uniq = (xs: string[]) => [...new Set(xs)];
      const mk = (opts: string[]) => {
        const sel = document.createElement('select');
        sel.className = 'pg-select';
        for (const o of opts) sel.append(new Option(label(o), o));
        return sel;
      };
      const pick = mk(uniq(entries.map((e) => e.object!)));
      const place = mk(uniq(entries.map((e) => e.target!)));
      const row = el('div', 'pg-pickplace');
      const prep = el('span', '', 'and place it in the');
      row.append(el('span', '', 'Pick the'), pick, prep, place);
      list.append(row);
      const update = () => {
        prep.textContent = `and place it ${/plate/.test(place.value) ? 'on' : 'in'} the`;
        choose(entries.find((e) => e.object === pick.value && e.target === place.value) ?? null);
      };
      pick.onchange = place.onchange = update;
      update();
    } else {
      entries.forEach((e) => {
        const b = el('button', 'pg-chip', e.instruction);
        b.onclick = () => {
          list.querySelectorAll('button').forEach((x) => x.classList.toggle('is-active', x === b));
          choose(e);
        };
        list.append(b);
      });
      (list.querySelector('button') as HTMLButtonElement).click();
    }
    panel.append(list, runBtn, stages, result, prov);
  } else {
    root.classList.add('no-predictions');
  }
  reset();

  const scrubTo = (clientX: number) => {
    const r = scrub.getBoundingClientRect();
    apply(clamp01((clientX - r.left) / r.width) * total());
  };
  scrub.addEventListener('pointerdown', (e) => {
    if (!task || running) return;
    playing = false;
    playBtn.textContent = 'Play';
    scrub.setPointerCapture(e.pointerId);
    scrubTo(e.clientX);
  });
  scrub.addEventListener('pointermove', (e) => {
    if (scrub.hasPointerCapture(e.pointerId)) scrubTo(e.clientX);
  });
  playBtn.onclick = () => {
    if (!task || running) return;
    playing = !playing;
    if (playing && S >= total() - 1e-3) apply(0);
    playBtn.textContent = playing ? 'Pause' : 'Play';
  };

  // Hover readout on the moving track heads.
  const ray = new THREE.Raycaster();
  const mouse = new THREE.Vector2();
  viewport.addEventListener('pointermove', (e) => {
    const r = viewport.getBoundingClientRect();
    mouse.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(mouse, view.activeCamera);
    const hit = view.tracks.group.visible ? ray.intersectObjects(view.tracks.heads(), false)[0] : undefined;
    if (!hit) {
      tooltip.style.opacity = '0';
      return;
    }
    const i = hit.object.userData.track as number;
    tooltip.innerHTML = `<b>Point ${i + 1}</b> · ${(view.tracks.travelled(i, view.tracks.t) * 100).toFixed(1)} cm travelled`;
    tooltip.style.left = `${e.clientX - r.left + 14}px`;
    tooltip.style.top = `${e.clientY - r.top + 14}px`;
    tooltip.style.opacity = '1';
  });
  root.classList.add('is-ready');

  // Hook for tools/capture-observation.mjs (offline OCELOT inference on the exact rendered scene).
  (window as unknown as { __ocelotPlayground: unknown }).__ocelotPlayground = {
    config,
    /** Test hook: jump the sequence to time s (after a run). */
    seek: (s: number) => !running && apply(s),
    stages: () => ({ tracks: D_TRACKS, poses: D_POSES, total: total() }),
    capture: (w?: number, h?: number) => {
      sim.paused = true;
      sim.reset();
      return view.captureObservation(w, h);
    },
    captureWrist: (size?: number) => {
      sim.paused = true;
      sim.reset();
      return view.captureWrist(size);
    },
  };

  let last = performance.now();
  let visible = true;
  new IntersectionObserver(([e]) => (visible = e.isIntersecting)).observe(root);
  const frame = (now: number) => {
    // rAF timestamps can precede `last` on the first frame; never step backwards.
    const dt = Math.min(Math.max(0, (now - last) / 1000), 0.1);
    last = now;
    if (visible) {
      if (running && task) {
        runClock += dt;
        apply(Math.min(runClock, total()));
        const target = shot(S);
        const k = 1 - Math.exp(-dt * 2.2);
        camPos.lerp(target.pos, k);
        camLook.lerp(target.look, k);
        view.orbitCamera.position.copy(camPos);
        view.orbitCamera.lookAt(camLook);
        if (runClock >= total() && (camPos.distanceTo(home.pos) < 0.03 || runClock >= total() + 4)) finish();
      } else if (playing && task) {
        apply(S + dt);
        if (S >= total()) {
          playing = false;
          playBtn.textContent = 'Replay';
        }
      }
      view.render();
    }
    requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
}
