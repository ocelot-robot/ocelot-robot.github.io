// Unlisted experiments page: the playground on the lab scene (fixed layout + randomized hard layouts), per checkpoint.
const TOKEN = location.pathname.split('/').filter(Boolean)[0];
const MODELS: { id: string; name: string; ckpt: string }[] = [
  { id: 'released', name: 'Released', ckpt: 'ctrl-lgoff c6' },
  { id: 'libero_ft', name: 'LIBERO fine-tune', ckpt: 'ft-ctrl-lgoff c9, front + wrist camera' },
  { id: 'robotwin_ft', name: 'RoboTwin fine-tune', ckpt: 'ctrl-lgoff-rtdemo-ft c4' },
  { id: 'grounding_c5', name: 'Grounding-only fine-tune', ckpt: 'ft-web-lgoff-g90-noact c5: LIBERO-90 + grounding set + counterfactual twins, no action head, ~635k samples' },
];
const HARD = ['h1', 'h2', 'h3', 'h4', 'h5'];
const HARD_MODELS = ['released', 'grounding_c5'];
const LABEL: Record<string, string> = { black_bowl: 'patterned bowl', blue_box: 'blue box', white_plate: 'white plate', pink_block: 'pink block' };
const label = (n: string) => LABEL[n] ?? n.replace('_', ' ');
const SHORT: Record<string, string> = { 'wrong object': 'obj', 'wrong destination': 'dest', execution: 'exec', 'wrong rotation': 'rot' };
type Row = { instruction?: string; object: string; target: string | null; successes: number; runs: number; seeds?: { seed: number; success: boolean; failure: string; detail?: string }[] };
type Results = { model: string; results: Row[] };

async function results(path: string): Promise<Results | null> {
  const r = await fetch(`/playground/predictions/${TOKEN}/${path}/results.json`);
  return r.ok && (r.headers.get('content-type') ?? '').includes('json') ? r.json() : null;
}
const total = (r: Results | null) => (r ? r.results.reduce((a, x) => [a[0] + x.successes, a[1] + x.runs], [0, 0]) : [0, 0]);
function go(p: Record<string, string>) {
  const q = new URLSearchParams(location.search);
  for (const [k, v] of Object.entries(p)) v ? q.set(k, v) : q.delete(k);
  location.search = q.toString();
}
function pill(parent: HTMLElement, text: string, active: boolean, onclick: () => void, title = '') {
  const b = document.createElement('button');
  b.textContent = text;
  b.title = title;
  b.classList.toggle('is-active', active);
  b.onclick = onclick;
  parent.append(b);
}

async function main() {
  const q = new URLSearchParams(location.search);
  const layout = q.get('layout') ?? 'fixed';
  const hard = layout !== 'fixed';
  const ids = hard ? HARD_MODELS : MODELS.map((m) => m.id);
  const model = ids.includes(q.get('model') ?? '') ? q.get('model')! : 'released';
  const prefix = hard ? `${layout}/` : '';

  // Layout row, with released vs grounding-only totals per layout.
  const lays = document.getElementById('lab-layouts')!;
  const fixedAll = await Promise.all(MODELS.map((m) => results(m.id)));
  const hardAll = await Promise.all(HARD.map((h) => Promise.all(HARD_MODELS.map((m) => results(`${h}/${m}`)))));
  pill(lays, 'Fixed lab layout', !hard, () => go({ layout: '', seed: '' }));
  HARD.forEach((h, i) => {
    const [a, b] = hardAll[i].map((r) => total(r)[0]);
    pill(lays, `Hard ${i + 1} · ${a} vs ${b}`, layout === h, () => go({ layout: h, seed: '' }), 'released vs grounding-only, out of 45');
  });
  const rotAll = await Promise.all(HARD_MODELS.map((m) => results(`rot/${m}`)));
  if (rotAll.every(Boolean)) {
    const [a, b] = rotAll.map((r) => total(r)[0]);
    pill(lays, `Rotation tasks · ${a} vs ${b}`, layout === 'rot', () => go({ layout: 'rot', seed: '' }), `released vs grounding-only, out of ${total(rotAll[0])[1]}`);
  }
  const sum = HARD_MODELS.map((_, j) => hardAll.reduce((a, r) => [a[0] + total(r[j])[0], a[1] + total(r[j])[1]], [0, 0]));
  document.getElementById('lab-hard-sum')!.textContent =
    `All hard layouts: Released ${sum[0][0]}/${sum[0][1]}, Grounding-only fine-tune ${sum[1][0]}/${sum[1][1]}.`;

  // Model row.
  const rotation = layout === 'rot';
  const all = rotation ? rotAll : hard ? hardAll[HARD.indexOf(layout)] : fixedAll;
  const nav = document.getElementById('lab-models')!;
  ids.forEach((id, i) => {
    const m = MODELS.find((x) => x.id === id)!;
    if (!all[i]) return;
    const [s, n] = total(all[i]);
    pill(nav, `${m.name} · ${s}/${n}`, id === model, () => go({ model: id }), m.ckpt);
  });

  // Seed row (hard layouts publish every seed, failures included).
  const cur = all[ids.indexOf(model)]!;
  const seeds = cur.results[0].seeds?.map((s) => s.seed) ?? [];
  const seed = hard ? Number(q.get('seed') ?? seeds[0]) : null;
  const seedRow = document.getElementById('lab-seeds')!;
  if (hard) seeds.forEach((s) => pill(seedRow, `Seed ${s}`, s === seed, () => go({ seed: String(s) })));
  else seedRow.remove();

  // Table: rows = task; one k/5 column per model; on hard layouts also the current model's per-seed outcomes.
  const table = document.getElementById('lab-table')!;
  const shown = ids.filter((_, i) => all[i]);
  const seedHead = hard ? seeds.map((s) => `<th>s${s}</th>`).join('') : '';
  const first = rotation ? '<th>Task</th>' : '<th>Pick</th><th>Place</th>';
  const head = `<thead><tr>${first}${shown.map((id) => `<th>${MODELS.find((m) => m.id === id)!.name}</th>`).join('')}${seedHead}</tr></thead>`;
  const rows = cur.results.map((r) => {
    const cells = shown.map((id) => {
      const x = all[ids.indexOf(id)]!.results.find((y) => (rotation ? y.instruction === r.instruction : y.object === r.object && y.target === r.target))!;
      return `<td class="${x.successes ? 'ok' : 'bad'}">${x.successes}/${x.runs}</td>`;
    });
    const per = hard
      ? r.seeds!.map((s) => `<td class="${s.success ? 'ok' : 'bad'}${s.seed === seed ? ' cur' : ''}" title="${[s.failure || 'success', s.detail].filter(Boolean).join(': ')}">${s.success ? '✓' : '✗ ' + SHORT[s.failure]}</td>`).join('')
      : '';
    const lead = rotation ? `<td style="text-align:left">${r.instruction}</td>` : `<td>${label(r.object)}</td><td>${label(r.target!)}</td>`;
    return `<tr>${lead}${cells.join('')}${per}</tr>`;
  });
  table.innerHTML = head + `<tbody>${rows.join('')}</tbody>`;
  const m = MODELS.find((x) => x.id === model)!;
  document.getElementById('lab-foot')!.textContent = hard
    ? `Playground: ${m.name} · ${m.ckpt} · ${rotation ? 'rotation tasks' : `hard layout ${layout.slice(1)}`}, seed ${seed}. obj = wrong object, ${rotation ? 'rot = rotation not achieved (hover for the measured angle)' : 'dest = wrong destination'}, exec = execution failure.`
    : `Playground: ${m.name} · ${m.ckpt}. Best seed per task.`;

  const root = document.getElementById('playground-root')!;
  const { mountPlayground } = await import('./playground');
  if (hard) await mountPlayground(root, `${TOKEN}/${layout}/${model}`, `${TOKEN}/${layout}/${model}/s${seed}`);
  else await mountPlayground(root, `${TOKEN}/${prefix}${model}`);
}

main().catch((e) => {
  console.error(e);
  const s = document.querySelector('#playground-root .pg-status');
  if (s) s.textContent = 'Could not load.';
});
