/* fire simulation without any DOM: a Doom-style fire with a drifting wind, a breathing flame height and a
   fuel bed that swells and gusts, plus long-lived embers (strokes and text) that are re-lit every frame. */

/* seconds the things stay alive; the last 40% of the lifetime fades out */
export const TTL = { stroke: 25, text: 90 };

const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

/* the row above the fuel bed: smooth travelling bumps and one wandering gust instead of white noise,
   so the flame grows tongues that sway */
function Fuel(pixels, width, height, t, rnd) {
  const gx = width * (0.5 + 0.38 * Math.sin(t * 0.23));
  const gAmp = 0.3 * (0.5 + 0.5 * Math.sin(t * 1.1));

  for(let x = 0; x < width; x++) {
    const d = x - gx;
    const p = 0.72 + 0.18 * Math.sin(x * 0.05 + t * 0.9) + 0.12 * Math.sin(x * 0.13 - t * 1.7) + gAmp * Math.exp(-(d * d) / 1800);
    const v = Math.min(255, (255 - (rnd() % 128)) * clamp(p, 0.3, 1.25));

    pixels[height][x] = v;
    pixels[height + 1][x] = v;
  }
}

/* one step; t in seconds */
export function FireStep(pixels, width, height, t, rnd) {
  Fuel(pixels, width, height, t, rnd);

  /* the flame breathes: a slowly changing decay makes it grow and shrink */
  const breath = 0.5 * Math.sin(t * 0.45) + 0.5 * Math.sin(t * 0.77 + 1.3);
  const k = 245 + Math.round(breath * 5);
  const lean = 0.8 * Math.sin(t * 0.2);

  for(let y = 0; y < height; y++) {
    /* the wind is a wave running up the flame; a whole-pixel shift per row, neighbours differ by at most one */
    const w = Math.round(lean + 1.3 * Math.sin(y * 0.045 - t * 1.3 + 2 * Math.sin(t * 0.3)));
    const row = pixels[y],
      r1 = pixels[y + 1],
      r2 = pixels[y + 2];

    for(let x = 0; x < width; x++) {
      let b = x + w,
        a = b - 1,
        c = b + 1;

      if(a < 0) a += width;
      else if(a >= width) a -= width;
      if(b < 0) b += width;
      else if(b >= width) b -= width;
      if(c < 0) c += width;
      else if(c >= width) c -= width;

      row[x] = ((r1[a] + r1[b] + r1[c] + r2[b]) * k) >>> 10;
    }
  }
}

/* embers: {x, y, born, ttl, size, hot}, times in seconds. Written AFTER the propagation, so a stroke or a glyph
   stays crisp and readable and the fire rises from it, instead of being smeared into a hole. */
export function Ember(list, x, y, now, kind = 'stroke', size = 1, hot = false) {
  list.push({ x, y, born: now, ttl: TTL[kind], size, hot });

  if(list.length > 40000) list.splice(0, list.length - 40000);
}

export function ApplyEmbers(pixels, width, height, list, now, rnd) {
  let n = 0;

  for(let i = 0; i < list.length; i++) {
    const e = list[i],
      age = (now - e.born) / e.ttl;

    if(age >= 1) continue;
    list[n++] = e;

    const f = age < 0.6 ? 1 : (1 - age) / 0.4;
    /* glyphs stay near white-hot and flicker a little, strokes glow like coals */
    const v = Math.round((e.hot ? 200 + (rnd() % 56) : 255 - (rnd() % 128)) * f);

    Put(pixels, width, height, e.x, e.y, v);

    if(e.size > 1) {
      Put(pixels, width, height, e.x - 1, e.y, v);
      Put(pixels, width, height, e.x + 1, e.y, v);
      Put(pixels, width, height, e.x, e.y - 1, v);
      Put(pixels, width, height, e.x, e.y + 1, v);
    }
  }

  list.length = n;
}

function Put(pixels, width, height, x, y, v) {
  if(x >= 0 && x < width && y >= 0 && y < height && v > pixels[y][x]) pixels[y][x] = v;
}
