/**
 * Animated title: "OBJECT CENTRIC LANGUAGE CONDITIONED TRAJECTORY" -> key letters light up red, the rest fades,
 * and the red letters slide together into "OCELOT"; after a hold it expands back. Loops. Static under
 * prefers-reduced-motion.
 */
const WORDS: [string, number[]][] = [
  ['OBJECT', [0]],
  ['CENTRIC', [0, 1]],
  ['LANGUAGE', [0]],
  ['CONDITIONED', [1]],
  ['TRAJECTORY', [0]],
];
const SCALE = 1.75; // the merged word is shown larger than the phrase

const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

export function mountTitle(h1: HTMLElement): void {
  if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) return; // keep the static "OCELOT"
  h1.setAttribute('aria-label', 'OCELOT: Object-Centric Language-Conditioned Trajectory');
  const wrap = document.createElement('span');
  wrap.className = 'ot-wrap';
  wrap.setAttribute('aria-hidden', 'true');
  const keys: HTMLSpanElement[] = [];
  WORDS.forEach(([word, idx], w) => {
    for (let i = 0; i < word.length; i++) {
      const c = document.createElement('span');
      c.textContent = word[i];
      c.className = idx.includes(i) ? 'ot-c ot-key' : 'ot-c ot-rest';
      if (idx.includes(i)) keys.push(c);
      wrap.appendChild(c);
    }
    if (w < WORDS.length - 1) {
      const sp = document.createElement('span');
      sp.className = 'ot-c ot-rest ot-space';
      sp.textContent = ' ';
      wrap.appendChild(sp);
    }
  });
  h1.replaceChildren(wrap);
  h1.classList.add('ot-ready');

  // Where each key letter must move so that the six letters sit side by side, centred.
  const layout = () => {
    wrap.classList.remove('ot-merged');
    keys.forEach((k) => k.style.setProperty('--dx', '0px'));
    const box = wrap.getBoundingClientRect();
    const rects = keys.map((k) => k.getBoundingClientRect());
    const total = rects.reduce((s, r) => s + r.width, 0);
    let x = box.left + (box.width - total) / 2;
    keys.forEach((k, i) => {
      k.style.setProperty('--dx', `${x - rects[i].left}px`);
      x += rects[i].width;
    });
    wrap.style.setProperty('--scale', String(SCALE));
  };

  let token = 0;
  const run = async () => {
    const my = ++token;
    const alive = () => my === token;
    for (;;) {
      wrap.className = 'ot-wrap';
      await sleep(3400); if (!alive()) return; // phrase (includes the 1.2 s colour return)
      wrap.classList.add('ot-lit');
      await sleep(2200); if (!alive()) return; // highlight (1.2 s) + pause
      wrap.classList.add('ot-faded');
      await sleep(1800); if (!alive()) return; // fade (1.5 s) + pause
      wrap.classList.add('ot-merged');
      await sleep(6000); if (!alive()) return; // merge (1.8 s) + hold
      wrap.classList.remove('ot-merged');
      await sleep(2000); if (!alive()) return; // expand (1.8 s)
      wrap.classList.remove('ot-faded');
      await sleep(1900); if (!alive()) return; // fade back in (1.5 s) + pause
      wrap.classList.remove('ot-lit');
    }
  };

  document.fonts.ready.then(() => {
    layout();
    run();
  });
  let t: number | undefined;
  window.addEventListener('resize', () => {
    clearTimeout(t);
    t = window.setTimeout(() => {
      layout();
      run();
    }, 200);
  });
}
