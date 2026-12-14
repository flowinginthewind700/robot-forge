// The guided tour (spotlight + card), the first-visit 3-step version, the
// loading banners on the stage's ceiling and the back-to-top button.
// ctx: { S, SOFT, reduce, recOf, softGo, readyTick }

import { t as tr, onLang } from './i18n.js';

const $ = (id) => document.getElementById(id);

const TOUR = [
  { t: 'Build your own robot', p: 'One policy moves every robot on this page. Change a robot’s body, pick a motion, and watch the same policy track it, simulated live in your browser.' },
  { el: '#baseBtn|#bases', tab: 'body', t: 'Pick a robot', p: 'Start from one of 15 humanoid robots the policy was trained on.' },
  { el: '#presets', tab: 'body', t: 'Or start from a recipe', p: 'Wide hips, long legs, stocky, Hulk, or a random body drawn the way the training bodies were.' },
  { el: '.side', tab: 'body', t: 'Change the body', p: 'Pick a body part, then drag its sliders. Every slider stays inside the range the training bodies covered.' },
  { el: '#cats', tab: 'motion', t: 'Pick a kind of motion', p: 'Dance, act it out, walk and run, warm up, gestures, jumps, floor work or ball play.' },
  { el: '#motions', tab: 'motion', t: 'Pick a motion', p: 'The robot starts it at once. The dot shows whether the original robot passed the motion in our simulation: round for a pass, square for a fail.' },
  { el: '#monBtn', tab: 'motion', t: 'See how well it tracks', p: 'Monitor draws the reference motion as a see-through blue robot and plots the tracking error.' },
  { t: 'Your turn', p: 'Most bodies you can build here are new to the policy. Drag the 3D view to look around. How to play, at the top, shows this tour again.' }
];

const TOUR3 = [
  { el: '#baseBtn|#bases', tab: 'body', t: 'Pick a robot', p: 'One policy moves all 15 robots. Start from any of them.' },
  { el: '#presets', tab: 'body', t: 'Change its body', p: 'Try a recipe, or pick a body part and drag its sliders.' },
  { el: '#motions', tab: 'motion', t: 'Pick a motion', p: 'The same policy tracks it on the body you built, simulated live in your browser.' }
];

function frameEl() { try { return window.frameElement; } catch (e) { return null; } }

// The part of this page visible in the outer window when it sits in a frame.
function visBand() {
  const fe = frameEl();
  let top = 0, bot = window.innerHeight;
  if (fe) try {
    const fr = fe.getBoundingClientRect(), ph = fe.ownerDocument.defaultView.innerHeight, off = fr.top + fe.clientTop;
    top = Math.max(0, -off); bot = Math.min(bot, ph - off);
  } catch (e) {}
  return [top, Math.max(top, bot)];
}

export function makeTour(ctx) {
  const { S, SOFT, SPLIT, reduce, recOf, softGo, readyTick, setTab } = ctx;

  function tourLoad() {
    const e = $('tourLoad');
    let t = '';
    if (SOFT && !S.softDone) {
      if (S.live.loading) t = tr('tour.load.bg', 'Loading live simulation in the background · {p} %', { p: S.loadPct || 0 });
      else if (S.liveReady === S.base) t = tr('tour.load.ready', 'Live simulation ready: it starts when you finish');
    }
    if (e.textContent !== t) e.textContent = t;
    e.hidden = !t;
  }

  // Bring a control into view; with the sticky stage on a phone, keep the 3D
  // view at the top and scroll the control just under it.
  function showEl(el) {
    const st = SPLIT ? document.querySelector('.viewer') : $('stage').parentNode;
    const sticky = getComputedStyle(st).position === 'sticky', r = el.getBoundingClientRect();
    if (sticky) {
      const above = !!(st.compareDocumentPosition(el) & Node.DOCUMENT_POSITION_PRECEDING);
      if (above) { if (window.scrollY > 0) window.scrollTo(0, 0); return; }
      const h = st.offsetHeight + (SPLIT ? $('etabs').offsetHeight : 0) + 10;
      if (r.top < h || r.bottom > innerHeight) window.scrollBy(0, r.top - h);
      return;
    }
    const band = visBand();
    if (r.top < band[0] || r.bottom > band[1]) el.scrollIntoView({ block: r.height > 0.7 * (band[1] - band[0]) ? 'start' : 'center' });
  }

  const Tour = {
    i: 0, on: false, el: null, timer: 0, steps: TOUR,
    start(steps) {
      this.steps = steps || TOUR;
      this.on = true; this.i = 0;
      $('tour').hidden = false; $('topBtn').hidden = true;
      document.body.classList.add('touring');
      this.show();
      clearInterval(this.timer);
      this.timer = setInterval(() => this.place(), 250);
    },
    end() {
      this.on = false; $('tour').hidden = true;
      clearInterval(this.timer);
      document.body.classList.remove('touring');
      if (this.steps === TOUR3) try { localStorage.setItem('byor_tour3', '1'); } catch (e) {}
      if (SPLIT) setTab('body'); // building the body is the main thing; the motion keeps playing
      if (window.scrollY > 0) window.scrollTo({ top: 0, behavior: reduce ? 'auto' : 'smooth' });
      if (SOFT && S.liveReady === S.base && !S.softDone) softGo();
      else if (SOFT && S.liveReady === S.base) readyTick();
      topWatch();
    },
    go(d) {
      const n = this.i + d;
      if (n < 0) return;
      if (n >= this.steps.length) { this.end(); return; }
      this.i = n; this.show();
    },
    show() {
      const s = this.steps[this.i];
      const pre = (this.steps === TOUR3 ? 'tour3.' : 'tour8.') + this.i;
      if (SPLIT && s.tab) setTab(s.tab);
      let el = null;
      for (const q of (s.el ? s.el.split('|') : [])) {
        const e = document.querySelector(q);
        if (e && !e.hidden && e.getClientRects().length) { el = e; break; }
      }
      this.el = el;
      $('tourStep').textContent = (this.i + 1) + ' / ' + this.steps.length;
      $('tourTitle').textContent = tr(pre + '.t', s.t);
      $('tourText').textContent = tr(pre + '.p', s.p);
      $('tourBack').hidden = this.i === 0;
      $('tourNext').textContent = this.i === this.steps.length - 1 ? tr('tour.start', 'Start playing') : tr('tour.next', 'Next');
      if (el) showEl(el);
      this.place();
      $('tourNext').focus({ preventScroll: true });
    },
    place() {
      if (!this.on) return;
      tourLoad();
      const spot = $('tourSpot'), tip = $('tourTip'), el = this.el;
      const W = innerWidth, H = innerHeight, tw = tip.offsetWidth, th = tip.offsetHeight;
      const box = (e, x, y, w, h) => { e.style.cssText = 'left:' + x + 'px;top:' + y + 'px;width:' + Math.max(0, w) + 'px;height:' + Math.max(0, h) + 'px'; };
      let top, left;
      if (!el) {
        box($('tourD0'), 0, 0, W, H);
        box($('tourD1'), 0, 0, 0, 0); box($('tourD2'), 0, 0, 0, 0); box($('tourD3'), 0, 0, 0, 0);
        spot.style.cssText = 'display:none';
        top = (H - th) / 2; left = (W - tw) / 2;
      } else {
        const r = el.getBoundingClientRect(), p = 6;
        const x0 = Math.max(4, r.left - p), y0 = Math.max(4, r.top - p);
        const x1 = Math.min(W - 4, r.right + p), y1 = Math.min(H - 4, r.bottom + p);
        box($('tourD0'), 0, 0, W, y0); box($('tourD1'), 0, y1, W, H - y1);
        box($('tourD2'), 0, y0, x0, y1 - y0); box($('tourD3'), x1, y0, W - x1, y1 - y0);
        box(spot, x0, y0, x1 - x0, y1 - y0);
        if (y1 + 12 + th <= H) top = y1 + 12;
        else if (y0 - 12 - th >= 0) top = y0 - 12 - th;
        else top = H - th - 12;
        left = Math.min(Math.max(12, (x0 + x1) / 2 - tw / 2), W - tw - 12);
      }
      tip.style.left = Math.round(left) + 'px';
      tip.style.top = Math.round(Math.max(12, top)) + 'px';
    }
  };

  onLang(() => { if (Tour.on) Tour.show(); });

  function tourMaybe() {
    const q = location.search;
    if (/[?&]tour=1/.test(q)) { Tour.start(TOUR); return; }
    if (/[?&]tour=0/.test(q)) return;
    let seen = false;
    try { seen = localStorage.getItem('byor_tour3') === '1'; } catch (e) {}
    if (!seen || /[?&]tour=3/.test(q)) Tour.start(TOUR3);
  }

  // Banners (loading chip, toast, live badge) on the ceiling of the stage view:
  // below every control over that band, between the side panels when wide.
  function placeBanners() {
    const app = document.querySelector('.app'), sw = document.querySelector('.stagewrap'), sr = sw.getBoundingClientRect();
    if (!sr.width) return;
    const box = (e) => (e && !e.hidden && e.getClientRects().length ? e.getBoundingClientRect() : null);
    const band = visBand(), wide = !SPLIT && window.innerWidth > 900;
    let floor = sr.bottom, L = sr.left + 10, R = sr.right - 10;
    let y = Math.max(sr.top, band[0]) + 10, covers = ['#basePop'];
    if (wide) {
      const rail = box($('parts')), side = box(document.querySelector('.side'));
      const dock = box(document.querySelector('.dock')), tb = box(document.querySelector('.top'));
      if (rail) L = Math.max(L, rail.right + 10);
      if (side) R = Math.min(R, side.left - 10);
      if (dock) floor = Math.min(floor, dock.top);
      covers = ['.top', '#basePop'];
      const tbB = tb ? Math.round(tb.bottom - sr.top) + 'px' : '';
      if (tbB && app.style.getPropertyValue('--top-b') !== tbB) app.style.setProperty('--top-b', tbB);
    }
    let h = 0;
    for (const id of ['loadChip', 'toast', 'liveBadge']) { const e = $(id); if (!e.hidden) h = Math.max(h, e.offsetHeight); }
    h = h || 34;
    for (let k = 0; k < 4; k++) {
      let moved = false;
      for (const q of covers) {
        const r = box(document.querySelector(q));
        if (r && r.right > L && r.left < R && r.bottom > y - 2 && r.top < y + h) { y = r.bottom + 8; moved = true; }
      }
      if (!moved) break;
    }
    y = Math.min(y, Math.max(sr.top + 10, floor - h - 10));
    const st = app.style;
    const set = (k, v) => { if (st.getPropertyValue(k) !== v) st.setProperty(k, v); };
    set('--ceil-h', Math.round(h) + 'px');
    set('--ceil-t', Math.round(y - sr.top) + 'px');
    set('--ceil-l', Math.round(L - sr.left) + 'px');
    set('--ceil-r', Math.round(sr.right - R) + 'px');
  }

  function topWatch() {
    const fe = frameEl();
    const show = window.scrollY > 160 || !!(fe && fe.getBoundingClientRect().top < -80);
    const b = $('topBtn');
    const home = !SPLIT && window.innerWidth > 900 ? document.querySelector('.dock') : document.body;
    if (b.parentNode !== home) home.appendChild(b);
    b.hidden = !show || Tour.on;
  }

  function toTop() {
    const how = reduce ? 'auto' : 'smooth', fe = frameEl();
    if (window.scrollY > 0) window.scrollTo({ top: 0, behavior: how });
    if (fe && fe.getBoundingClientRect().top < 0) fe.scrollIntoView({ block: 'start', behavior: how });
  }

  function wireTour() {
    $('tourNext').addEventListener('click', () => Tour.go(1));
    $('tourBack').addEventListener('click', () => Tour.go(-1));
    $('tourSkip').addEventListener('click', () => Tour.end());
    $('guideBtn').addEventListener('click', () => Tour.start(TOUR));
    $('topBtn').addEventListener('click', toTop);
    window.addEventListener('scroll', placeBanners, { passive: true });
    window.addEventListener('resize', placeBanners);
    if (window.ResizeObserver) {
      const ro = new ResizeObserver(placeBanners);
      for (const e of [document.querySelector('.top'), document.querySelector('.stagewrap'), $('basePop'), $('parts'), document.querySelector('.side'), document.querySelector('.dock')]) ro.observe(e);
    }
    $('baseBtn').addEventListener('click', () => setTimeout(placeBanners, 0));
    $('skinBtn').addEventListener('click', () => setTimeout(placeBanners, 0));
    placeBanners();
    window.addEventListener('scroll', topWatch, { passive: true });
    window.addEventListener('resize', topWatch);
    topWatch();
    try {
      if (window.frameElement) {
        const pw = window.parent, onOuter = () => { topWatch(); placeBanners(); };
        pw.addEventListener('scroll', onOuter, { passive: true });
        pw.addEventListener('resize', onOuter);
        window.addEventListener('pagehide', () => { try { pw.removeEventListener('scroll', onOuter); pw.removeEventListener('resize', onOuter); } catch (e) {} });
      }
    } catch (e) {}
    document.addEventListener('keydown', (e) => {
      if (!Tour.on) return;
      if (e.key === 'Escape') Tour.end();
      else if (e.key === 'ArrowRight') { e.preventDefault(); Tour.go(1); }
      else if (e.key === 'ArrowLeft') { e.preventDefault(); Tour.go(-1); }
    }, true);
    window.addEventListener('resize', () => Tour.place());
    window.addEventListener('scroll', () => Tour.place(), { passive: true });
  }

  return { Tour, tourMaybe, wireTour, placeBanners, topWatch, toTop };
}
