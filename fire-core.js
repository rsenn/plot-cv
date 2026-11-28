/* fire simulation without any DOM: a Doom-style fire with a drifting wind, a breathing flame height and a
   fuel bed that swells and gusts, plus long-lived embers (strokes and text) that are re-lit every frame. */

/* seconds the things stay alive; the last 40% of the lifetime fades out */
export const TTL = { stroke: 25, text: 90 };

/* a log burns this long (seconds), then smoulders as ash for ASH more */
export const LOG = { burn: 60, ash: 12, w: 16, h: 5 };
const GUST_TTL = 1.4;

/* the fuel bed: one byte per column under the flame, FUEL_BASE is normal.
 * More fuel feeds a taller flame, less a lower one. fire/assembly/index.ts
 * reads the same bytes, so FuelStep and Feed are JS only and FireStep
 * must stay in step with it. */
export const FUEL_BASE = 160;

/* heat decay: a cell hotter than HOT_PIVOT (a quarter of the 4-cell sum
 * scale) loses less, a cooler one more. That gives -4..+11 on k, and k
 * never passes 257 so (sum * k) >>> 10 stays <= 255. Hot cores leap up in
 * thin tongues, the cool edge dies off sooner. Mirrored in index.ts. */
const HOT_PIVOT = 64;
const HOT_SHIFT = 4;

const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

/* the row above the fuel bed: smooth travelling bumps and one wandering gust instead of white noise,
   so the flame grows tongues that sway */
function Fuel(pixels, width, height, t, rnd, fuel) {
  const gx = width * (0.5 + 0.38 * Math.sin(t * 0.23));
  const gAmp = 0.3 * (0.5 + 0.5 * Math.sin(t * 1.1));

  for(let x = 0; x < width; x++) {
    const d = x - gx;
    const p = 0.72 + 0.18 * Math.sin(x * 0.05 + t * 0.9) + 0.12 * Math.sin(x * 0.13 - t * 1.7) + gAmp * Math.exp(-(d * d) / 1800);
    // floor(x + 0.5) here and in index.ts: Math.round and the clamped
    // array round ties differently from AssemblyScript
    const v = Math.min(255, Math.floor((255 - (rnd() % 128)) * clamp(p, 0.3, 1.25) * ((fuel ? fuel[x] : FUEL_BASE) / FUEL_BASE) + 0.5));

    pixels[height][x] = v;
    pixels[height + 1][x] = v;
  }
}

/* one step; t in seconds */
export function FireStep(pixels, width, height, t, rnd, fuel) {
  Fuel(pixels, width, height, t, rnd, fuel);

  /* the flame breathes: a slowly changing decay makes it grow and shrink */
  const breath = 0.5 * Math.sin(t * 0.45) + 0.5 * Math.sin(t * 0.77 + 1.3);
  const k = 245 + Math.floor(breath * 5 + 0.5);
  const lean = 0.8 * Math.sin(t * 0.2);

  for(let y = 0; y < height; y++) {
    /* the wind is a wave running up the flame; a whole-pixel shift per row, neighbours differ by at most one */
    const w = Math.floor(lean + 1.3 * Math.sin(y * 0.045 - t * 1.3 + 2 * Math.sin(t * 0.3)) + 0.5);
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

      const sum = r1[a] + r1[b] + r1[c] + r2[b];
      const kk = Math.min(257, k + (((sum >> 2) - HOT_PIVOT) >> HOT_SHIFT));

      row[x] = (sum * kk) >>> 10;
    }
  }
}

/* embers: {x, y, born, ttl, size, hot}, times in seconds. Written AFTER the propagation, so a stroke or a glyph
   stays crisp and readable and the fire rises from it, instead of being smeared into a hole. */
export function Ember(list, x, y, now, kind = 'stroke', size = 1, hot = false, owner = 0) {
  list.push({ x, y, born: now, ttl: TTL[kind], size, hot, owner });

  if(list.length > 40000) list.splice(0, list.length - 40000);
}

/* who wrote it: 1..254 from the client id, 0 for nobody. The cells an ember
 * sets are marked with it in map (width * height bytes), so that the
 * redraw can tint them. Heat itself stays colourless. */
export function OwnerOf(cid) {
  let h = 2166136261;

  for(let i = 0; i < (cid ?? '').length; i++)
    h = Math.imul(h ^ cid.charCodeAt(i), 16777619);

  return cid ? 1 + ((h >>> 0) % 254) : 0;
}

export function ApplyEmbers(pixels, width, height, list, now, rnd, map) {
  let n = 0;

  for(let i = 0; i < list.length; i++) {
    const e = list[i],
      age = (now - e.born) / e.ttl;

    if(age >= 1) continue;
    list[n++] = e;

    const f = age < 0.6 ? 1 : (1 - age) / 0.4;
    /* glyphs stay near white-hot and flicker a little, strokes glow like coals */
    const v = Math.round((e.hot ? 200 + (rnd() % 56) : 255 - (rnd() % 128)) * f);

    const o = map && e.owner ? e.owner : 0;

    Put(pixels, width, height, e.x, e.y, v, map, o);

    if(e.size > 1) {
      Put(pixels, width, height, e.x - 1, e.y, v, map, o);
      Put(pixels, width, height, e.x + 1, e.y, v, map, o);
      Put(pixels, width, height, e.x, e.y - 1, v, map, o);
      Put(pixels, width, height, e.x, e.y + 1, v, map, o);
    }
  }

  list.length = n;
}

function Put(pixels, width, height, x, y, v, map, owner) {
  if(x >= 0 && x < width && y >= 0 && y < height && v > pixels[y][x]) {
    pixels[y][x] = v;

    if(owner)
      map[y * width + x] = owner;
  }
}

/* oxygen: a puff at (x, y). It multiplies the heat around it, and because the next steps rise from that, the
   flame flares up and the glow climbs. */
export function Gust(list, x, y, now, strength = 1) {
  list.push({ x, y, born: now, strength });
}

export function ApplyGusts(pixels, width, height, list, now) {
  let n = 0;

  for(const g of list) {
    const age = (now - g.born) / GUST_TTL;

    if(age >= 1) continue;
    list[n++] = g;

    const f = (1 - age) * (1 - age) * g.strength,
      r = 14 + 22 * age;                       // the puff spreads while it fades

    for(let y = Math.max(0, Math.floor(g.y - r * 1.6)); y < Math.min(height, g.y + r * 0.6); y++) {
      for(let x = Math.max(0, Math.floor(g.x - r)); x < Math.min(width, g.x + r); x++) {
        const dx = (x - g.x) / r,
          dy = (y - g.y) / (r * 1.1),
          d = Math.exp(-(dx * dx + dy * dy) * 2.5) * f;      // reaches higher than lower: the puff rises
        const v = pixels[y][x];

        if(d > 0.02) pixels[y][x] = Math.min(255, v * (1 + 1.4 * d) + 40 * d);
      }
    }
  }

  list.length = n;
}

/* a log: fuel that burns for a while. It glows hot while it lasts, shrinks, then smoulders as ash. */
export function Log(list, x, y, now, id = Math.random()) {
  list.push({ id, x, y, born: now });

  if(list.length > 200) list.splice(0, list.length - 200);
}

export function ApplyLogs(pixels, width, height, list, now, rnd, fuel) {
  let n = 0;

  for(const l of list) {
    const age = now - l.born;

    if(age >= LOG.burn + LOG.ash) continue;
    list[n++] = l;

    const burning = age < LOG.burn,
      frac = burning ? 1 - age / LOG.burn : 0,
      ash = burning ? 0 : 1 - (age - LOG.burn) / LOG.ash,
      w = Math.max(3, Math.round(LOG.w * (0.4 + 0.6 * frac)));

    // a burning log feeds the flame above it
    if(fuel && burning)
      Feed(fuel, l.x, Math.round(3 * frac));

    for(let ty = 0; ty < LOG.h; ty++) {
      for(let tx = 0; tx < w; tx++) {
        /* hotter in the middle, ragged at the ends; the underside (last row) glows least */
        const mid = 1 - Math.abs(tx - w / 2) / (w / 2 + 1),
          base = burning ? (150 + (rnd() % 106)) * (0.35 + 0.65 * frac) * (0.55 + 0.45 * mid) : (40 + (rnd() % 50)) * ash;

        Put(pixels, width, height, Math.round(l.x - w / 2 + tx), l.y + ty, Math.round(ty == LOG.h - 1 ? base * 0.6 : base));
      }
    }
  }

  list.length = n;
}

/* sparks: now and then one leaves the flame tip, drifts up with a little jitter and fades. dt in seconds. */
export function Sparks(pixels, width, height, list, now, dt, rnd) {
  if(rnd() < 90 && list.length < 60) {
    const x = rnd() % width;
    let y = height - 1;

    while(y > 0 && pixels[y][x] > 90) y--;

    if(y > 8 && y < height - 25) list.push({ x, y, vx: ((rnd() % 21) - 10) * 1.2, vy: -(30 + (rnd() % 40)), born: now, ttl: 1.5 + (rnd() % 20) / 10 });
  }

  let n = 0;

  for(const sp of list) {
    const age = (now - sp.born) / sp.ttl;

    if(age >= 1 || sp.y < 1) continue;
    list[n++] = sp;

    sp.x += (sp.vx + (rnd() % 11) - 5) * dt;
    sp.y += sp.vy * dt;
    sp.vy *= 1 - 0.3 * dt;

    Put(pixels, width, height, Math.round(sp.x), Math.round(sp.y), Math.round((255 - age * 140) * (1 - age * age)));
  }

  list.length = n;
}

/* the fuel bed relaxes to normal, one step per frame */
export function FuelStep(fuel, frame) {
  if(frame % 3)
    return;

  for(let x = 0; x < fuel.length; x++) {
    if(fuel[x] > FUEL_BASE)
      fuel[x]--;
    else if(fuel[x] < FUEL_BASE)
      fuel[x]++;
  }
}

/* add fuel at a column and a little to its neighbours */
export function Feed(fuel, x, amount) {
  for(let d = -2; d <= 2; d++) {
    const i = x + d;

    if(i >= 0 && i < fuel.length)
      fuel[i] = Math.min(255, fuel[i] + (amount >> Math.abs(d)));
  }
}
