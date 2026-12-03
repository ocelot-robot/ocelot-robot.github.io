import type { SceneConfig } from './data/types';
import { MujocoSim } from './sim/MujocoSim';
import { SceneRenderer, type ViewMode } from './render/SceneRenderer';
import { loadVisualPack } from './render/visualPack';
import { loadPrediction, loadPredictionIndex, pointsInWorld, provenanceLabel } from './data/predictions';
import * as THREE from 'three';
import { fitTrajectory, objectPoses, translationPoses } from './geometry/se3';
import { canExecute, planPickPlace, runExecution } from './exec/PickPlace';
import { snapEndpoint } from './exec/endpointSnap';
import type { Prediction, Vec3 } from './data/types';
import type { RigidFit } from './geometry/se3';
import { Line2 } from 'three/examples/jsm/lines/Line2.js';
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js';
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';
import type { Pose } from './data/types';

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
  black_bowl: footprint('disc', 0.08), white_bowl: footprint('disc', 0.085),
};
import './playground.css';

const BASE = new URL(`${import.meta.env.BASE_URL}playground/`, window.location.href);

function el<K extends keyof HTMLElementTagNameMap>(tag: K, cls: string, html = ''): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  e.className = cls;
  e.innerHTML = html;
  return e;
}

/** Mount the interactive playground into `root` (the 16:9 viewport element). */
export async function mountPlayground(root: HTMLElement, sceneId = 'tabletop_v2'): Promise<void> {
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

  // Overlay UI: view toggle top-left, transport bottom-right.
  const badge = el('div', 'pg-badge', '<span class="pg-dot"></span> Live physics · MuJoCo WASM');
  const views = el('div', 'pg-segmented');
  const mkView = (v: ViewMode, label: string) => {
    const b = el('button', 'pg-seg', label);
    b.onclick = () => {
      view.setView(v);
      views.querySelectorAll('button').forEach((x) => x.classList.toggle('is-active', x === b));
    };
    return b;
  };
  const orbitBtn = mkView('orbit', 'Free view');
  orbitBtn.classList.add('is-active');
  views.append(orbitBtn, mkView('observation', 'Robot camera'));

  const transport = el('div', 'pg-transport');
  const pauseBtn = el('button', 'pg-btn', 'Pause');
  pauseBtn.onclick = () => {
    sim.paused = !sim.paused;
    pauseBtn.textContent = sim.paused ? 'Play' : 'Pause';
  };
  const resetBtn = el('button', 'pg-btn', 'Reset');
  resetBtn.onclick = () => {
    sim.reset();
    view.sync();
  };
  const clock = el('span', 'pg-clock', '0.00 s');
  transport.append(clock, pauseBtn, resetBtn);

  const topLeft = el('div', 'pg-top-left');
  topLeft.append(badge, views);
  root.append(topLeft, transport);

  // ---- Predicted point tracks: instruction list, provenance, timeline, hover readout ----
  const panel = el('div', 'pg-panel');
  const timeline = el('div', 'pg-timeline');
  const playBtn = el('button', 'pg-btn pg-play', 'Play');
  const slider = el('input', 'pg-slider') as HTMLInputElement;
  Object.assign(slider, { type: 'range', min: '0', max: '1000', value: '0' });
  const knotLabel = el('span', 'pg-clock', '');
  timeline.append(playBtn, slider, knotLabel);
  const tooltip = el('div', 'pg-tooltip');
  root.append(panel, timeline, tooltip);

  let playing = false;
  let current: { object: string; target?: string | null; poses: Pose[]; execPoses: Pose[]; pred: Prediction; world: Vec3[][]; fits: RigidFit[] } | null = null;
  let useSnap = true;
  let snapLine: THREE.Line | null = null;
  let stopExec: (() => void) | null = null;
  let achieved: Line2 | null = null;
  const achievedMat = new LineMaterial({ color: 0x1f4e9e, linewidth: 4, depthTest: false, transparent: true });
  const setT = (t: number) => {
    view.tracks.setTime(t);
    view.ghosts.setKnot(view.tracks.knotAt(view.tracks.t));
    slider.value = String(Math.round(t * 1000));
    const n = view.tracks.numKnots;
    knotLabel.textContent = n ? `knot ${Math.round(view.tracks.knotAt(t)) + 1} / ${n}` : '';
  };
  slider.oninput = () => {
    playing = false;
    playBtn.textContent = 'Play';
    setT(Number(slider.value) / 1000);
  };
  playBtn.onclick = () => {
    playing = !playing;
    if (playing && view.tracks.t >= 1) setT(0);
    playBtn.textContent = playing ? 'Pause' : 'Play';
  };

  const index = await loadPredictionIndex(BASE, config.id).catch(() => null);
  if (index?.predictions.length) {
    panel.append(el('div', 'pg-panel-title', 'Instruction'));
    const list = el('div', 'pg-instructions');
    const prov = el('div', 'pg-provenance');
    const layers = el('div', 'pg-layers');
    const fitInfo = el('div', 'pg-provenance');
    const execInfo = el('div', 'pg-exec');
    type Stage = 'tracks' | 'poses' | 'robot';
    let stage: Stage = 'tracks';
    const stageBtns: Record<Stage, HTMLButtonElement> = {
      tracks: el('button', 'pg-seg', '1 · Tracks'),
      poses: el('button', 'pg-seg', '2 · Object poses'),
      robot: el('button', 'pg-seg', '3 · Robot'),
    };
    const clearExecution = () => {
      stopExec?.();
      stopExec = null;
      if (snapLine) {
        view.scene.remove(snapLine);
        snapLine.geometry.dispose();
        snapLine = null;
      }
      if (achieved) {
        view.scene.remove(achieved);
        achieved.geometry.dispose();
        achieved = null;
      }
    };
    const setStage = (st: Stage) => {
      stage = st;
      (Object.keys(stageBtns) as Stage[]).forEach((k) => stageBtns[k].classList.toggle('is-active', k === st));
      view.tracks.group.visible = st === 'tracks' || st === 'poses';
      view.ghosts.group.visible = st !== 'tracks';
      timeline.style.display = st === 'robot' ? 'none' : '';
      execInfo.style.display = st === 'robot' ? '' : 'none';
      clearExecution();
      if (st !== 'robot') {
        sim.reset();
        view.sync();
        return;
      }
      playing = false;
      setT(1); // show the complete predicted motion as ghosts
      execute();
    };
    const execute = () => {
      clearExecution();
      if (!current) return;
      if (!canExecute(current.object)) {
        execInfo.textContent = `The simplified browser executor has no grasp for the ${label(current.object)} yet.`;
        return;
      }
      sim.reset();
      sim.paused = false;
      // Optional execution-side endpoint depth correction (the real-robot runtime's --fix-endpoint-depth).
      let poses = current.execPoses;
      let snapText = 'Endpoint correction off: executing the prediction as is.';
      if (useSnap) {
        const r = snapEndpoint(sim, current.pred, current.world, current.fits, current.execPoses, current.object);
        if ('error' in r) snapText = `Endpoint correction not applied: ${r.error}.`;
        else {
          poses = r.poses;
          snapText = `Endpoint correction: end moved ${(r.info.endShift * 100).toFixed(1)} cm along its camera ray (object bottom ${(r.info.gapBefore * 100).toFixed(1)} → ${(r.info.gapAfter * 100).toFixed(1)} cm above the surface).`;
          const g = new THREE.BufferGeometry().setFromPoints(poses.map((p) => new THREE.Vector3(...p.pos)));
          snapLine = new THREE.Line(g, new THREE.LineDashedMaterial({ color: 0x7a3d12, dashSize: 0.012, gapSize: 0.008, depthTest: false }));
          snapLine.computeLineDistances();
          snapLine.renderOrder = 6;
          view.scene.add(snapLine);
        }
      }
      const snapped = poses !== current.execPoses;
      const plan = planPickPlace(sim, current.object, poses, { place: !snapped });
      if ('error' in plan) {
        execInfo.textContent = `Not executable: ${plan.error}`;
        return;
      }
      const target = current.target;
      const objId = sim.id('body', current.object);
      const pts: number[] = [];
      const phaseEl = el('div', 'pg-exec-phase', '');
      const note = el('div', 'pg-exec-note',
        'Simplified browser execution: top-down grasp, damped least-squares IK, joint interpolation; the object is moved only by physics. The paper uses GraspGen + cuRobo.');
      const legend = el('div', 'pg-exec-legend', '<span class="pg-key pg-key-pred"></span>predicted <span class="pg-key pg-key-snap"></span>corrected <span class="pg-key pg-key-ach"></span>achieved');
      const snapToggle = el('label', 'pg-exec-toggle', `<input type="checkbox" ${useSnap ? 'checked' : ''}> Endpoint depth correction (real-robot runtime)`);
      (snapToggle.querySelector('input') as HTMLInputElement).onchange = (ev) => {
        useSnap = (ev.target as HTMLInputElement).checked;
        execute();
      };
      const snapEl = el('div', 'pg-exec-note', snapText);
      execInfo.replaceChildren(phaseEl, legend, snapToggle, snapEl, note);
      stopExec = runExecution(sim, plan, current.object, (label) => (phaseEl.textContent = `${label}…`), (path) => {
        const end = path[path.length - 1];
        const pred = poses[poses.length - 1].pos;
        const gap = Math.hypot(end[0] - pred[0], end[1] - pred[1], end[2] - pred[2]) * 100;
        let verdict = `Achieved endpoint is ${gap.toFixed(1)} cm from the ${snapped ? 'corrected' : 'predicted'} one.`;
        if (target && config.objects[target]) {
          const t = config.objects[target].pos;
          const d = Math.hypot(end[0] - t[0], end[1] - t[1]) * 100;
          const r = config.objects[target] && target in INSIDE ? INSIDE[target](end, config.objects[target]) : null;
          verdict = `${r === null ? '' : r ? '✓ Success: ' : '✗ Missed: '}the ${label(current!.object)} ended ${d.toFixed(1)} cm from the ${label(target)}'s centre.`;
        }
        phaseEl.textContent = verdict;
        const again = el('button', 'pg-btn pg-again', 'Run again');
        again.onclick = execute;
        execInfo.insertBefore(again, legend);
      });
      // Live trace of the achieved object path.
      const sample = () => {
        if (!stopExec || stage !== 'robot') return;
        const x = sim.data.xpos as Float64Array;
        const p = [x[3 * objId], x[3 * objId + 1], x[3 * objId + 2]];
        const n = pts.length;
        if (!n || Math.hypot(p[0] - pts[n - 3], p[1] - pts[n - 2], p[2] - pts[n - 1]) > 0.004) {
          pts.push(...p);
          if (pts.length >= 6) {
            const g = new LineGeometry();
            g.setPositions(pts);
            if (achieved) {
              achieved.geometry.dispose();
              achieved.geometry = g;
            } else {
              achieved = new Line2(g, achievedMat);
              achieved.renderOrder = 6;
              view.scene.add(achieved);
            }
            const px = view.renderer.getDrawingBufferSize(new THREE.Vector2());
            achievedMat.resolution.set(px.x, px.y);
          }
        }
        requestAnimationFrame(sample);
      };
      requestAnimationFrame(sample);
    };
    (Object.keys(stageBtns) as Stage[]).forEach((k) => (stageBtns[k].onclick = () => setStage(k)));
    layers.append(stageBtns.tracks, stageBtns.poses, stageBtns.robot);
    panel.append(list, layers, execInfo, fitInfo, prov);
    const select = async (i: number, btn?: HTMLButtonElement) => {
      if (stage === 'robot') setStage('tracks');
      if (btn) list.querySelectorAll('button').forEach((b) => b.classList.toggle('is-active', b === btn));
      const pred = await loadPrediction(BASE, config.id, index.predictions[i].file);
      const world = pointsInWorld(pred);
      view.tracks.setTracks(world);
      // Which object do the points belong to? The configured object nearest their knot-0 centroid.
      const c0 = [0, 1, 2].map((i) => world.reduce((a, tr) => a + tr[0][i], 0) / world.length);
      const objName = pred.object ?? Object.keys(config.objects).reduce((best, n) => {
        const d = (m: string) => Math.hypot(...[0, 1, 2].map((i) => sim.data.xpos[3 * sim.id('body', m) + i] - c0[i]));
        return d(n) < d(best) ? n : best;
      });
      const b = sim.id('body', objName);
      const fits = fitTrajectory(world);
      const x = sim.data.xpos, q = sim.data.xquat;
      const initial: Pose = { pos: [x[3 * b], x[3 * b + 1], x[3 * b + 2]], quat: [q[4 * b], q[4 * b + 1], q[4 * b + 2], q[4 * b + 3]] };
      const poses = objectPoses(fits, initial);
      const execPoses = translationPoses(fits, world, initial);
      view.ghosts.set(view.bodyGroup(b), poses);
      current = { object: objName, target: (index.predictions[i] as { target?: string | null }).target, poses, execPoses, pred, world, fits };
      const rms = fits.map((f) => f.rms * 1000).sort((a, b2) => a - b2);
      fitInfo.textContent = `Rigid fit to ${label(objName)}: ${rms[rms.length >> 1].toFixed(1)} mm median RMS`;
      prov.textContent = provenanceLabel(pred);
      prov.classList.toggle('is-synthetic', !pred.provenance.source.startsWith('ocelot'));
      setT(0);
      playing = true;
      playBtn.textContent = 'Pause';
    };
    type Entry = { instruction: string; file: string; object?: string; target?: string | null };
    const entries = index.predictions as Entry[];
    if ((index as { ui?: string }).ui === 'pick-place' && entries.every((e) => e.object && e.target)) {
      // "Pick [object] and place it in [container]": every combination is a precomputed, verified prediction.
      const uniq = (xs: string[]) => [...new Set(xs)];
      const objects = uniq(entries.map((e) => e.object!));
      const targets = uniq(entries.map((e) => e.target!));
      const mk = (opts: string[]) => {
        const sel = document.createElement('select');
        sel.className = 'pg-select';
        for (const o of opts) sel.append(new Option(label(o), o));
        return sel;
      };
      const pick = mk(objects), place = mk(targets);
      const row = el('div', 'pg-pickplace');
      row.append(el('span', '', 'Pick the'), pick, el('span', '', 'and place it in the'), place);
      list.replaceChildren(row);
      const update = () => {
        const i = entries.findIndex((e) => e.object === pick.value && e.target === place.value);
        if (i >= 0) select(i);
      };
      pick.onchange = place.onchange = update;
      update();
    } else {
      entries.forEach((p, i) => {
        const b = el('button', 'pg-chip', p.instruction);
        b.onclick = () => select(i, b);
        list.append(b);
      });
      await select(0, list.querySelector('button')!);
    }
    setStage('tracks');
  } else {
    root.classList.add('no-predictions');
  }

  // Hover readout on the moving track heads.
  const ray = new THREE.Raycaster();
  const mouse = new THREE.Vector2();
  viewport.addEventListener('pointermove', (e) => {
    const r = viewport.getBoundingClientRect();
    mouse.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(mouse, view.activeCamera);
    const hit = ray.intersectObjects(view.tracks.heads(), false)[0];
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
    capture: (w?: number, h?: number) => {
      sim.paused = true;
      sim.reset();
      return view.captureObservation(w, h);
    },
  };

  let last = performance.now();
  let visible = true;
  new IntersectionObserver(([e]) => (visible = e.isIntersecting)).observe(root);
  const frame = (now: number) => {
    // rAF timestamps can precede `last` on the first frame; never step backwards.
    const dt = Math.max(0, (now - last) / 1000);
    last = now;
    if (visible) {
      if (playing && view.tracks.numKnots) {
        const t = Math.min(view.tracks.t + dt / 4, 1); // full motion in 4 s
        setT(t);
        if (t >= 1) {
          playing = false;
          playBtn.textContent = 'Replay';
        }
      }
      sim.advance(dt);
      view.sync();
      view.render();
      clock.textContent = `${sim.time.toFixed(2)} s`;
    }
    requestAnimationFrame(frame);
  };
  view.sync();
  requestAnimationFrame(frame);
}
