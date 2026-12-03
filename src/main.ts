import './style.css';
import { mountTitle } from './title';

declare const bulmaCarousel: {
  attach(selector: string, options: Record<string, unknown>): unknown[];
};

document.addEventListener('DOMContentLoaded', () => {
  const title = document.getElementById('ocelot-title');
  if (title) mountTitle(title);
  bulmaCarousel.attach('.results-carousel', {
    slidesToScroll: 1,
    slidesToShow: 3,
    loop: true,
    infinite: true,
    autoplay: false,
  });

  // The playground (MuJoCo WASM + Three.js, a few MB) loads only when it scrolls near the viewport
  // or when the visitor clicks "Launch".
  const root = document.getElementById('playground-root');
  if (!root) return;
  let started = false;
  const start = () => {
    if (started) return;
    started = true;
    import('./playground')
      .then((m) => m.mountPlayground(root, new URLSearchParams(window.location.search).get('scene') ?? undefined))
      .catch((err) => {
        console.error(err);
        const s = root.querySelector('.pg-status');
        if (s) s.textContent = 'The simulator could not be loaded in this browser.';
      });
  };
  root.querySelector('.pg-launch')?.addEventListener('click', start);
  new IntersectionObserver(
    (entries, obs) => {
      if (entries.some((e) => e.isIntersecting)) {
        obs.disconnect();
        start();
      }
    },
    { rootMargin: '300px' },
  ).observe(root);
});
