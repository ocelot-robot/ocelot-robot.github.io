import type { SceneConfig } from './data/types';
import { MujocoSim } from './sim/MujocoSim';
import { SceneRenderer, type ViewMode } from './render/SceneRenderer';
import { loadVisualPack } from './render/visualPack';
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
  const [sim, { pack, bin }] = await Promise.all([
    MujocoSim.load(config, BASE.href),
    loadVisualPack(new URL(config.visual, BASE)),
  ]);
  setStatus('Building scene…');

  const viewport = el('div', 'pg-viewport');
  root.appendChild(viewport);
  const view = new SceneRenderer(viewport, sim, pack, bin);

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
    const dt = (now - last) / 1000;
    last = now;
    if (visible) {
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
