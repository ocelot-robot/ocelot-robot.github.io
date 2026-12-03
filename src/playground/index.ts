import type { SceneConfig } from './data/types';
import { MujocoSim } from './sim/MujocoSim';
import { SceneRenderer, type ViewMode } from './render/SceneRenderer';
import { loadVisualPack } from './render/visualPack';
import { loadPrediction, loadPredictionIndex, pointsInWorld, provenanceLabel } from './data/predictions';
import * as THREE from 'three';
import { fitTrajectory, objectPoses } from './geometry/se3';
import './playground.css';

const BASE = new URL(`${import.meta.env.BASE_URL}playground/`, window.location.href);

function el<K extends keyof HTMLElementTagNameMap>(tag: K, cls: string, html = ''): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  e.className = cls;
  e.innerHTML = html;
  return e;
}

/** Mount the interactive playground into `root` (the 16:9 viewport element). */
export async function mountPlayground(root: HTMLElement, sceneId = 'tabletop_default'): Promise<void> {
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
    const toggle = (label: string, obj: THREE.Object3D) => {
      const b = el('button', 'pg-seg is-active', label);
      b.onclick = () => {
        obj.visible = !obj.visible;
        b.classList.toggle('is-active', obj.visible);
      };
      return b;
    };
    layers.append(toggle('Point tracks', view.tracks.group), toggle('Object poses (SE(3))', view.ghosts.group));
    panel.append(list, layers, fitInfo, prov);
    const select = async (i: number, btn: HTMLButtonElement) => {
      list.querySelectorAll('button').forEach((b) => b.classList.toggle('is-active', b === btn));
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
      const poses = objectPoses(fits, {
        pos: [x[3 * b], x[3 * b + 1], x[3 * b + 2]],
        quat: [q[4 * b], q[4 * b + 1], q[4 * b + 2], q[4 * b + 3]],
      });
      view.ghosts.set(view.bodyGroup(b), poses);
      const rms = fits.map((f) => f.rms * 1000).sort((a, b2) => a - b2);
      fitInfo.textContent = `Rigid fit to ${objName.replace('_', ' ')}: ${rms[rms.length >> 1].toFixed(1)} mm median RMS`;
      prov.textContent = provenanceLabel(pred);
      prov.classList.toggle('is-synthetic', !pred.provenance.source.startsWith('ocelot'));
      setT(0);
      playing = true;
      playBtn.textContent = 'Pause';
    };
    index.predictions.forEach((p, i) => {
      const b = el('button', 'pg-chip', p.instruction);
      b.onclick = () => select(i, b);
      list.append(b);
    });
    await select(0, list.querySelector('button')!);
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
