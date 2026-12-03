import './style.css';

declare const bulmaCarousel: {
  attach(selector: string, options: Record<string, unknown>): unknown[];
};

document.addEventListener('DOMContentLoaded', () => {
  bulmaCarousel.attach('.results-carousel', {
    slidesToScroll: 1,
    slidesToShow: 3,
    loop: true,
    infinite: true,
    autoplay: false,
  });
});
