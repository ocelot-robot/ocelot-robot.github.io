// Unlisted experiments page: the playground on the lab layout, one prediction set per checkpoint.
const TOKEN = location.pathname.split('/').filter(Boolean)[0];
const MODELS: { id: string; name: string; ckpt: string }[] = [
  { id: 'released', name: 'Released', ckpt: 'ctrl-lgoff c6' },
  { id: 'libero_ft', name: 'LIBERO fine-tune', ckpt: 'ft-ctrl-lgoff c9, front + wrist camera' },
  { id: 'robotwin_ft', name: 'RoboTwin fine-tune', ckpt: 'ctrl-lgoff-rtdemo-ft c4' },
  { id: 'grounding_c5', name: 'Grounding-only fine-tune', ckpt: 'ft-web-lgoff-g90-noact c5: LIBERO-90 + grounding set + counterfactual twins, no action head, ~635k samples' },
];
const LABEL: Record<string, string> = { black_bowl: 'patterned bowl', blue_box: 'blue box', white_plate: 'white plate', pink_block: 'pink block' };
const label = (n: string) => LABEL[n] ?? n.replace('_', ' ');
type Results = { model: string; results: { object: string; target: string; successes: number; runs: number; shown: { seed: number; success: boolean } }[] };

async function results(id: string): Promise<Results | null> {
  const r = await fetch(`/playground/predictions/${TOKEN}/${id}/results.json`);
  return r.ok && (r.headers.get('content-type') ?? '').includes('json') ? r.json() : null;
}

async function main() {
  const model = new URLSearchParams(location.search).get('model') ?? 'released';
  const all = await Promise.all(MODELS.map((m) => results(m.id)));
  const nav = document.getElementById('lab-models')!;
  MODELS.forEach((m, i) => {
    if (!all[i]) return;
    const b = document.createElement('button');
    const tot = all[i]!.results.reduce((a, r) => [a[0] + r.successes, a[1] + r.runs], [0, 0]);
    b.textContent = `${m.name} · ${tot[0]}/${tot[1]}`;
    b.title = m.ckpt;
    b.classList.toggle('is-active', m.id === model);
    b.onclick = () => (location.search = `?model=${m.id}`);
    nav.append(b);
  });

  // Table: rows = task, columns = models.
  const table = document.getElementById('lab-table')!;
  const shown = MODELS.filter((_, i) => all[i]);
  const head = `<thead><tr><th>Pick</th><th>Place</th>${shown.map((m) => `<th>${m.name}</th>`).join('')}</tr></thead>`;
  const first = all.find(Boolean)!;
  const rows = first.results.map((r) => {
    const cells = shown.map((m) => {
      const x = all[MODELS.indexOf(m)]!.results.find((y) => y.object === r.object && y.target === r.target)!;
      return `<td class="${x.successes ? 'ok' : 'bad'}">${x.successes}/${x.runs}</td>`;
    });
    return `<tr><td>${label(r.object)}</td><td>${label(r.target)}</td>${cells.join('')}</tr>`;
  });
  table.innerHTML = head + `<tbody>${rows.join('')}</tbody>`;
  const cur = MODELS.find((m) => m.id === model)!;
  document.getElementById('lab-foot')!.textContent = `Playground: ${cur.name} · ${cur.ckpt}.`;

  const root = document.getElementById('playground-root')!;
  const { mountPlayground } = await import('./playground');
  await mountPlayground(root, `${TOKEN}/${model}`);
}

main().catch((e) => {
  console.error(e);
  const s = document.querySelector('#playground-root .pg-status');
  if (s) s.textContent = 'Could not load.';
});
