/* the hot loop of fire-core.js (FireStep with its fuel row) in AssemblyScript.
   The pixels live in the imported memory from address 0: width * (height + 2) bytes, row after row. The memory is
   shared with JS, which keeps its Uint8ClampedArray views on it; the module's own data starts at 64 KiB
   (memoryBase), so it never touches them. Nothing here allocates, so the memory never grows. */

let scratch: u32 = 0;

/* the same generator as RandomByte() in fire.js */
function rnd(): u32 {
  scratch = <u32>(181 * scratch + 359);
  return (scratch >>> 8) & 0xff;
}

function clamp(v: f64, lo: f64, hi: f64): f64 {
  return v < lo ? lo : v > hi ? hi : v;
}

/* the row above the fuel bed: smooth travelling bumps and one wandering gust instead of white noise */
function fuel(width: i32, height: i32, t: f64): void {
  const gx: f64 = <f64>width * (0.5 + 0.38 * Math.sin(t * 0.23));
  const gAmp: f64 = 0.3 * (0.5 + 0.5 * Math.sin(t * 1.1));
  const row1: usize = <usize>(height * width);
  const row2: usize = row1 + <usize>width;

  for (let x = 0; x < width; x++) {
    const d: f64 = <f64>x - gx;
    const p: f64 = 0.72 + 0.18 * Math.sin(<f64>x * 0.05 + t * 0.9) + 0.12 * Math.sin(<f64>x * 0.13 - t * 1.7) + gAmp * Math.exp(-(d * d) / 1800.0);
    const v: u8 = <u8>Math.min(255.0, Math.round(<f64>(255 - (rnd() % 128)) * clamp(p, 0.3, 1.25)));

    store<u8>(row1 + <usize>x, v);
    store<u8>(row2 + <usize>x, v);
  }
}

/* one step; t in seconds */
export function step(width: i32, height: i32, t: f64): void {
  fuel(width, height, t);

  /* the flame breathes: a slowly changing decay; the wind is a wave running up the flame */
  const breath: f64 = 0.5 * Math.sin(t * 0.45) + 0.5 * Math.sin(t * 0.77 + 1.3);
  const k: u32 = <u32>(245 + <i32>Math.round(breath * 5.0));
  const lean: f64 = 0.8 * Math.sin(t * 0.2);
  const sway: f64 = 2.0 * Math.sin(t * 0.3);

  for (let y = 0; y < height; y++) {
    const w: i32 = <i32>Math.round(lean + 1.3 * Math.sin(<f64>y * 0.045 - t * 1.3 + sway));
    const row: usize = <usize>(y * width);
    const r1: usize = row + <usize>width;
    const r2: usize = r1 + <usize>width;

    for (let x = 0; x < width; x++) {
      let b: i32 = x + w;
      let a: i32 = b - 1;
      let c: i32 = b + 1;

      if (a < 0) a += width;
      else if (a >= width) a -= width;
      if (b < 0) b += width;
      else if (b >= width) b -= width;
      if (c < 0) c += width;
      else if (c >= width) c -= width;

      const sum: u32 = <u32>load<u8>(r1 + <usize>a) + <u32>load<u8>(r1 + <usize>b) + <u32>load<u8>(r1 + <usize>c) + <u32>load<u8>(r2 + <usize>b);

      store<u8>(row + <usize>x, <u8>((sum * k) >>> 10));
    }
  }
}
