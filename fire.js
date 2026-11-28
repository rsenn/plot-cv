import { once, streamify } from './lib/async/events.js';
//import { timer } from './lib/async/helpers.js';
import { ReconnectingWebSocket, WebSocketURL } from './lib/async/websocket.js';
import { HSLA, RGBA } from './lib/color.js';
import { LinkedList } from './lib/container/linkedList.js';
import { CANVAS, crosskit } from './lib/crosskit.js';
import { Element, SVG } from './lib/dom-old.js';
import { Fragment, h, default as React } from './lib/dom/preactComponent.js';
import { Matrix, Point, Rect, Size, TransformationList } from './lib/geom.js';
import { useTrkl } from './lib/hooks/useTrkl.js';
import { List } from './lib/list.js';
import { chainRight, define, getConstructorChain, getPrototypeChain, getset, isCFunction, isFunction, isObject, keys, memoize, properties, propertyLookup, randInt, randStr, tryCatch, tryFunction, unique, } from './lib/misc.js';
//import { AcquireReader, AcquireWriter, ArrayWriter, AsyncRead, AsyncWrite, ByteReader, ChunkReader, CreateTransformStream, CreateWritableStream, DebugTransformStream, isStream, LineBufferStream, LineReader, LogSink, PipeTo, PipeToRepeater, ReadAll, Reader, ReadFromIterator, readStream, RepeaterSink, RepeaterSource, StringReader, TextTransformStream, WritableRepeater, WriteIterator, WriteToRepeater, } from './lib/stream/utils.js';
import trkl from './lib/trkl.js';
import miscfixed6x13 from './static/json/miscfixed6x13.js';
import { wasmBrowserInstantiate } from './wasm-helpers.js';
import { ApplyEmbers, ApplyGusts, ApplyLogs, Ember, Feed, FireStep, FuelStep, FUEL_BASE, Gust, Log, OwnerOf, Sparks } from './fire-core.js';

console.log('fire.js loaded!');

let lsgs = (globalThis.lsgs = getset([key => localStorage.getItem(key), (key, value) => localStorage.setItem(key, value)]));

const lstore = (globalThis.lstore = propertyLookup(
  ...(globalThis.lsgs2 = lsgs.transform(
    tryFunction(
      v => JSON.parse(v ?? ''),
      v => v,
      () => null,
    ),
    o => JSON.stringify(o || null),
  )),
));

// For random numbers, use "x = 181 * x + 359" from
// Tom Dickens "Random Number Generator for Microcontrollers"
// https://web.archive.org/web/20170323204917/http://home.earthlink.net/~tdickens/68hc11/random/68hc11random.html
let scratch = 0;

function RandomByte() {
  const value = 181 * scratch + 359;
  scratch = value >>> 0;
  return (value >>> 8) & 0xff;
}

function Modulo(n, m) {
  return ((n % m) + m) % m;
}

function isNativeObject(obj) {
  return isCFunction(obj.constructor);
}

function Object2JSON(obj) {
  if(typeof obj.tagName == 'string') return ElementName(obj);
  if(obj instanceof EventTarget) return '#' + TargetName(obj).toLowerCase();
}

function CopyObject(obj) {
  let ret = {};

  for(let proto of [obj, ...getPrototypeChain(obj)].reverse()) {
    for(let prop of Object.getOwnPropertyNames(proto)) {
      if(prop == '__proto__') continue;
      if(typeof prop == 'symbol') continue;
      if(isFunction(obj[prop])) continue;

      let v = obj[prop];

      if(isObject(v)) {
        v = Object2JSON(v);

        v ??= isNativeObject(v) ? {} : CopyObject(v);
      }

      ret[prop] = v;
    }
  }

  return ret;
}

function CreatePalette() {
  const colors = new Array(256);

  for(let i = 0; i < 64; i++) {
    const value = i * 4;

    colors[i] = new RGBA(value, 0, 0);
    colors[i + 64] = new RGBA(255, value, 0);
    colors[i + 128] = new RGBA(255, 255, value);
    colors[i + 192] = new RGBA(255, 255, 255);
  }

  return colors;
}

function CreatePaletteHSL() {
  const colors = new Array(256);

  const hues = [new HSLA(0, 100, 0), new HSLA(0, 100, 50), new HSLA(30, 100, 50), new HSLA(60, 100, 50), new HSLA(60, 100, 100), new HSLA(60, 100, 100)];

  const breakpoints = [0, 51, 80, 154, 205, 256];
  console.log('breakpoints:', breakpoints);

  for(let i = 0; i < 256; i++) {
    const hue = (v => (v == -1 ? () => hues.length - 2 : v => v))(breakpoints.findIndex(b => i < b));
    const range = breakpoints[hue] - 1 - breakpoints[hue - 1];

    colors[i] = HSLA.blend(hues[hue - 1], hues[hue], (i - breakpoints[hue - 1]) / range).toRGBA();
  }

  return colors;
}

/* the colour of somebody's strokes and text: hue 90..330 from the owner
 * number, so it never looks like fire. Brightness follows the heat. */
const ownerPalettes = new Map();

function OwnerPalette(owner) {
  let palette = ownerPalettes.get(owner);

  if(!palette) {
    const hue = 90 + ((owner - 1) / 253) * 240;

    ownerPalettes.set(owner, (palette = Array.from({ length: 256 }, (v, heat) => new HSLA(hue, 90, (70 * heat) / 255).toRGBA())));
  }

  return palette;
}

class DrawList extends LinkedList {
  constructor() {
    super();
  }

  insert(item) {
    return this.insertBefore(item, it => it.time > item.time);
  }

  prev(upto = performance.now()) {
    let prev;

    for(let item of this) {
      if(item.time >= upto) return prev;
      prev = item;
    }
  }

  next(upto = performance.now()) {
    for(let item of this) if(item.time >= upto) return item;
  }

  diff(upto = performance.now()) {
    let p = this.prev(upto),
      n = this.next(upto);

    return {
      x: n.x - p.x,
      y: n.y - p.y,
      time: n.time - p.time,
    };
  }

  *dequeue(upto = performance.now()) {
    let head,
      predicate = typeof upto == 'number' ? it => it.time < upto : upto;

    while((head = this.head)) {
      if(!predicate(head)) break;
      yield this.removeHead();
    }
  }

  queue(trail, t = performance.now()) {
    trail[0].time = 0;
    for(let item of trail) {
      t += item.time;
      this.insert({ ...item, time: t });
    }
  }
}

let drawList = (globalThis.drawList = new DrawList());
let fixedList = (globalThis.fixedList = new Array());

function* AllParents(elem) {
  let obj = elem.ownerDocument;

  while(elem) {
    yield elem;
    if(elem.isSameNode(obj)) break;
    elem = elem.parentElement;
  }
}

function getTransformationList(e) {
  let css = Element.getCSS(e);
  if(css.transform) return new TransformationList(css.transform);
}

function DecomposeTransformList(elem) {
  let list = getTransformationList(elem);

  if(list && list.length == 1 && list[0].type == 'matrix') {
    let tl = list.decompose();
    console.log(`Setting '${list}' to ${tl}`);
    elem.style.transform = tl;
  }
}

function drawRect(rect, stroke = '#0f0') {
  let svg = svgLayer;
  const { x, y, width, height } = new Rect(rect);
  return SVG.create('rect', { x, y, width, height, stroke, 'stroke-width': '1', fill: 'none' }, svg);
}

function GetElementMatrix(element) {
  let { transform } = Element.getCSS(element);

  return Matrix.fromCSS(transform || '');
}

function SetCrosshair(pos) {
  let ch = Element.find('#crosshair');
  let rect = Element.getRect(ch);

  console.log('SetCrosshair', { ch, rect, pos });
  rect.x = pos.x - rect.width / 2;
  rect.y = pos.y - rect.height / 2;

  Element.setRect(ch, rect);
}

function EventPositions(eventOrTouch) {
  let positions = unique(
    keys(eventOrTouch, 2)
      .filter(n => typeof n == 'string' && /[XY]$/.test(n))
      .map(n => n.slice(0, -1)),
  );

  return positions.reduce((acc, key) => {
    acc[key] = new Point(eventOrTouch[key + 'X'], eventOrTouch[key + 'Y']);
    return acc;
  }, {});
}

function PositionMatrix(canvas = Element.find('canvas'), rect) {
  rect ??= Element.rect(canvas);
  let vertical = rect.aspect() < 1;
  let topLeft = rect.toPoints()[vertical ? 1 : 0];
  let m = Matrix.identity();

  m = m.scale(canvas.width, canvas.height);

  if(vertical) m = m.rotate(-Math.PI / 2);

  m = m.scale(1 / rect.width, 1 / rect.height);
  m = m.translate(-topLeft.x, -topLeft.y);

  return m;
}

function PositionMatrix2(element = canvasElement) {
  let { rotate } = GetElementMatrix(element).decompose();
  let m = Matrix.identity();

  m = m.scale(element.width, element.height);
  m = m.scale(1 / element.offsetWidth, 1 / element.offsetHeight);

  m = m.rotate(-rotate);

  let { x, y } = element.getBoundingClientRect();

  m = m.translate(-x, -y);

  if(Math.abs(rotate) > Number.EPSILON) m = m.translate(-canvasElement.offsetHeight, 0);

  return m;
}

function PositionProcessor(canvas = Element.find('canvas'), rect) {
  rect ??= Element.rect(canvas);
  let m = PositionMatrix(canvas, rect);
  return pos => new Point(...m.transformPoint(new Point(pos))).round(1);
}

function ProcessPosition(pos) {
  return PositionProcessor()(pos);
}

function TouchTransformer(tfn = (x, y) => [x, y]) {
  return touch => {
    let [x, y] = tfn(touch.clientX, touch.clientY);

    touch.x = x;
    touch.y = y;

    return touch;
  };
}

async function* TouchPrinter(iter) {
  for await(let event of iter) {
    let n = event.touches?.length;
    let t = [];

    for(let i = 0; i < n; i++) {
      const { x, y } = event.touches[i];
      t.push({ x, y });
    }

    console.log('TouchPrinter', ...t);
    yield event;
  }
}

async function* GenericPrinter(iter) {
  for await(let item of iter) {
    console.log('GenericPrinter', item);
    yield item;
  }
}

function Transformer(t) {
  return async function* (iter) {
    for await(let item of iter) yield t(item);
  };
}

function MouseToTouch(event) {
  switch (event.type) {
    case 'mouseup':
      delete event.type;
      Object.defineProperty(event, 'type', { value: 'touchend', configurable: true, enumerable: true });
      break;

    case 'mousedown':
      delete event.type;
      Object.defineProperty(event, 'type', { value: 'touchstart', configurable: true, enumerable: true });
      break;

    case 'mousemove':
      delete event.type;
      Object.defineProperty(event, 'type', { value: 'touchmove', configurable: true, enumerable: true });
      break;
  }

  if(!('touches' in event)) event.touches = [{ clientX: event.clientX, clientY: event.clientY, x: event.x, y: event.y }];

  return event;
}

async function* CatchIterator(it) {
  try {
    for await(let item of it) yield item;
  } catch(error) {
    console.log('CatchIterator ERROR: ' + error.message + '\n' + error.stack);
  }
}

async function* TouchIterator(element, t) {
  let rect = Element.rect(element);
  let ev = MouseToTouch(await once(element, ['mousedown', 'touchstart']));
  let type = ev.type.slice(0, 5);

  let { buttons } = ev;

  globalThis.pressed = true;

  if(!t) {
    let matrix = PositionMatrix2();
    //console.log('TouchIterator', { matrix }, matrix.decompose());
    t = TouchTransformer((x, y) => matrix.transformXY(x, y).map(Math.floor));
  }

  if(ev.touches) [...ev.touches].forEach(t);
  yield ev;

  for await(let event of streamify(['touchend', 'touchmove', 'mouseup', 'mousemove'], element, {
    passive: false,
    capture: true,
  })) {
    if(event.cancelable) event.preventDefault();
    event.stopPropagation();
    MouseToTouch(event);

    if(event.touches) [...event.touches].forEach(t);

    yield event;

    if(event.type.endsWith('end')) break;
  }

  globalThis.pressed = false;
}

async function* MoveIterator(eventIterator) {
  for await(let event of eventIterator) {
    if('touches' in event) {
      if(event.touches.length) {
        let i = 0;

        for(let touch of event.touches) {
          const { force, radiusX, radiusY, ...obj } = touch;
          yield { ...obj, type: 'touch', index: i, force, radiusX, radiusY, buttons: event.buttons };
          ++i;
        }
      }
    } else throw new Error(`No such property: touches`);
  }
}

function main() {
  define(
    globalThis,
    {
      Bresenham,
      LinkedList,
      List,
      AllParents,
      TransformationList,
      getTransformationList,
      DecomposeTransformList,
      drawRect,
      miscfixed6x13,
    },
    properties(
      {
        cid: () => lstore.cid || (lstore.cid = randStr(16, '0123456789abcdef')),
        currentURL: () => new URL(import.meta.url),
        currentFile: () => globalThis.currentURL.pathname.replace(/^\//, ''),
      },
      { memoize: true },
    ),
  );

  /* the pixels live in WebAssembly memory so that the AssemblyScript step (fire/assembly/index.ts) and the JS code
     see the same bytes; until the module is loaded, or if it fails to, fire-core.js does the step in JS */
  const memory = new WebAssembly.Memory({ initial: 2 });
  let wasmStep;

  LoadWASM(memory).then(
    ({ exports }) => (wasmStep = exports.step),
    error => console.log('WASM not available, using JS:', error.message),
  );

  document.addEventListener('contextmenu', event => event.preventDefault());

  const width = 320;
  const height = 200;
  const parent = document.body;

  crosskit.init({
    renderer: CANVAS,
    parent,
    w: width,
    h: height,
    alpha: false,
  });

  function Reparent(canvas = document.getElementsByTagName('canvas')[0]) {
    canvas.parentElement.removeChild(canvas);
    document.getElementById('canvas').appendChild(canvas);
  }

  Reparent();

  crosskit.clear();
  crosskit.rect({
    x: 0,
    y: 0,
    width,
    height,
    fill: 'black',
    stroke: 'black',
    angle: 0,
  });

  const buffer = memory.buffer;
  const palette = CreatePalette();
  const paletteHSL = CreatePaletteHSL();

  const pixels = Array.from({ length: height + 2 }).map((v, i) => new Uint8ClampedArray(buffer, i * width, width));
  const gusts = [], logs = [], sparks = [];                 // oxygen puffs, burning logs, rising sparks (fire-core.js)
  let lastNow = performance.now() / 1000;
  // the fuel bed sits right behind the pixels, the wasm step reads it
  const fuel = new Uint8Array(buffer, width * (height + 2), width);
  let frame = 0;

  fuel.fill(FUEL_BASE);

  // who wrote each cell, see OwnerOf
  const ownerMap = new Uint8Array(width * height);
  const me = OwnerOf(globalThis.cid);
  const embers = (globalThis.embers = []);                 // strokes and text that keep glowing for a while (fire-core.js)
  const { context } = crosskit;
  const image = context.createImageData(width, height);
  const fps = 50;
  const matrix = new Matrix().translate(160, 100).scale(0.5);

  const animationFrame = (minDelay = 0) => {
    if(minDelay <= 0) return new Promise(resolve => requestAnimationFrame(resolve));
    const start = performance.now();

    return new Promise(resolve => {
      requestAnimationFrame(animationFrame);

      function animationFrame(t) {
        if(t - start >= minDelay) resolve(t);
        requestAnimationFrame(animationFrame);
      }
    });
  };

  async function Loop() {
    const delay = 1000 / fps;
    const log = (t, name) => globalThis.doLog && console.log(`${name} timing: ${t.toFixed(3)}ms`);
    const fire = (...args) => Fire(...args);
    const redraw = (...args) => Redraw(...args);

    await once(window, 'load');

    Init();

    for(;;) {
      fire();
      redraw();
      await animationFrame(delay);
    }
  }

  function DrawPixel(draw, value = 255 - 0x10) {
    try {
      pixels[draw.y][draw.x] = value;

      if(draw.size > 1) {
        if(draw.x > 0) pixels[draw.y][draw.x - 1] = value;
        if(draw.x < 319) pixels[draw.y][draw.x + 1] = value;
        if(draw.y > 0) pixels[draw.y - 1][draw.x] = value;

        if(draw.y < 199) pixels[draw.y + 1][draw.x] = value;
      }
    } catch(e) {}
  }

  function Fire() {
    const now = performance.now() / 1000;

    const dt = Math.min(0.1, now - lastNow);

    lastNow = now;

    FuelStep(fuel, frame++);

    if(wasmStep) wasmStep(width, height, now);
    else FireStep(pixels, width, height, now, RandomByte, fuel);

    ownerMap.fill(0);

    for(let draw of drawList.dequeue()) {
      // drawing feeds the flame under the stroke
      Feed(fuel, draw.x, 6);
      Ember(embers, draw.x, draw.y, now, 'stroke', draw.size, false, draw.owner ?? me);
    }

    ApplyLogs(pixels, width, height, logs, now, RandomByte, fuel);
    ApplyGusts(pixels, width, height, gusts, now);
    Sparks(pixels, width, height, sparks, now, dt, RandomByte);
    ApplyEmbers(pixels, width, height, embers, now, RandomByte, ownerMap);

    for(let group of fixedList) for (let draw of group) DrawPixel(draw, (randInt() & 0xff) | 0x80);
  }

  async function Redraw() {
    const { data } = image;

    let i = 0;
    let t = [...matrix];

    for(let y = 0; y < height; y++) {
      for(let x = 0; x < width; x++) {
        const o = ownerMap[y * width + x],
          c = (o ? OwnerPalette(o) : palette)[pixels[y][x]];
        data[i++] = c.r;
        data[i++] = c.g;
        data[i++] = c.b;
        data[i++] = c.a;
      }
    }

    context.putImageData(image, 0, 0);
  }

  let element, rect, rc, mouseTransform;

  function Draw(x, y, time = performance.now()) {
    return drawList.insert({ x, y, time });
  }

  function FixedPoints(points = []) {
    fixedList.push(points.map(({ x, y }) => ({ x, y, time: performance.now() })));
  }

  function* Bresenham(x0, y0, x1, y1) {
    var dx = Math.abs(x1 - x0),
      dy = Math.abs(y1 - y0),
      sx = x0 < x1 ? 1 : -1,
      sy = y0 < y1 ? 1 : -1,
      err = dx - dy;

    while(x0 != x1 || y0 != y1) {
      var e2 = 2 * err;

      if(e2 > dy * -1) {
        err -= dy;
        x0 += sx;
      }

      if(e2 < dx) {
        err += dx;
        y0 += sy;
      }

      yield [x0, y0];
    }
  }

  function Blaze(x, y, r) {
    let v = pixels[y][x];
    r ??= 255 - v;

    PutArray(x - 1, y - 1, [
      [0, r, 0],
      [r, r, r],
      [0, r, 0],
    ]);
  }

  function PutArray(x, y, a) {
    let rows = a.length;
    let cols = a[0].length;
    let w = pixels[0].length;
    let h = pixels.length;

    for(let ty = 0; ty < rows; ++ty) for (let tx = 0; tx < cols; ++tx) pixels[(y + ty) % h][(x + tx) % w] += a[ty][tx] / 2;
  }

  /* a glyph becomes long-lived embers: it stays readable for a while instead of being smeared into the fire */
  function PutText(key, x, y, owner = me) {
    const a = miscfixed6x13[key];
    const now = performance.now() / 1000;

    for(let ty = 0; ty < a.length * 2; ++ty) for (let tx = 0; tx < a[0].length * 2; ++tx) if(a[ty >> 1][tx >> 1] > 64) Ember(embers, x + tx, y + ty, now, 'text', 1, true, owner);
  }

  /* a tap blows oxygen into the fire, a still long press puts a log on it; both are shown to the others, too */
  function AddGust(x, y, remote) {
    Gust(gusts, x, y, performance.now() / 1000);
    if(!remote) SendWS({ type: 'gust', cid: globalThis.cid, x, y });
  }

  function AddLog(x, y, remote) {
    Log(logs, x, y, performance.now() / 1000);
    if(!remote) SendWS({ type: 'log', cid: globalThis.cid, x, y });
  }

  Object.assign(globalThis, { randInt, Draw, FixedPoints, Bresenham, RandomByte, Blaze, PutText, AddGust, AddLog });

  NewWS({
    onOpen() {
      console.log('WS connected!');

      const { cid } = globalThis;

      SendWS({ type: 'hello', cid });
      /*SendWS({ type: 'rects', cid, rects: GetRects() });*/
    },
  });

  /* the corner shows whether the others can see what we do */
  const status = document.getElementById('status');

  if(status)
    setInterval(() => {
      const now = Date.now(),
        rs = globalThis.ws?.readyState,
        state = rs === 1 ? 'on' : rs === 0 ? 'wait' : 'off',
        n = net.others;

      for(const [id, t] of net.pending) if(now - t > 30000) net.pending.delete(id);

      const lost = [...net.pending.values()].filter(t => now - t > 3000).length;

      status.dataset.state = state;
      status.textContent = (state == 'on' ? (n === null ? '' : n == 0 ? 'alone' : n == 1 ? '1 other' : n + ' others') : state == 'wait' ? 'connecting' : 'offline') + (lost ? ` \u00b7 ${lost} not delivered` : '');
    }, 500);

  let str = '';
  let xpos = 0;

  function KeyHandler(key, pressed) {
    console.log('KeyHandler', { xpos, key, pressed });

    if(key == 'Shift') {
      globalThis.shiftPressed = pressed;
    } else if(pressed && key in miscfixed6x13) {
      PutText(key, xpos, 100);
      SendWS({ type: 'text', cid: globalThis.cid, key, x: xpos, y: 100 });
      xpos += 14;
      if(xpos > width - 14) xpos = 0;
    }
  }

  (async () => {
    for await(let e of streamify(['keydown', 'keyup'], window, { passive: false })) {
      const { type, key, keyCode, repeat, ctrlKey, shiftKey, altKey, metaKey } = (globalThis.keyEvent = e);

      if(!ctrlKey && !altKey && !metaKey) if (e.cancelable) e.preventDefault();

      KeyHandler(key, type.endsWith('down'));
    }
  })();

  InputHandler();

  //
  async function InputHandler() {
    const timegen = (() => {
      let t = Date.now();
      let prev = 0;

      return Object.assign(
        () => {
          let tmp = t;
          t = Date.now() - prev;
          prev += t;
          return t;
        },
        { start: t },
      );
    })();

    const trail = (globalThis.trail = []);

    for(;;) {
      let prev,
        pt,
        start = timegen(),
        last,
        t0,
        right = false,
        iter = chainRight(MoveIterator, /*GenericPrinter, */ TouchIterator)(window);

      for await(let ev of iter) {
        globalThis.movement = ev;

        //console.log(ev);

        let a;

        if(ev.buttons & 2) fixedList.push((a = []));
        let add = ev.buttons & 2 ? pt => a.push(pt) : pt => drawList.insert(pt);

        if(gfxRect.inside(ev)) {
          let pt = (globalThis.mousePos = new Point(ev));
          let diff = pt,
            t;

          if(prev) diff = pt.diff(prev);

          let time = timegen();
          let obj = { ...pt, time };

          trail.push(obj);
          t0 ??= Date.now();
          if(ev.buttons & 2) right = true;

          if(prev) {
            for(let [x, y] of Bresenham(prev.x, prev.y, pt.x, pt.y)) add({ x, y, time });
          } else add(obj);

          last = t;

          try {
          } catch(e) {}

          prev = pt;
        }
      }

      if(trail.length && !right) {
        const a = trail[0],
          b = trail[trail.length - 1],
          held = Date.now() - t0;

        if(Math.hypot(b.x - a.x, b.y - a.y) < 6) {
          if(held < 300) AddGust(a.x, a.y);
          else if(held >= 600) AddLog(a.x, a.y);
        }
      }

      SendTrail();

      function SendTrail(start = timegen.start) {
        if(trail.length) {
          trail[0].time = 0;
          const payload = (globalThis.payload = { type: 'blaze', cid: globalThis.cid, start, trail: [...trail] });

          //console.log('SendTrail', payload);

          SendWS(payload);
        }

        trail.splice(0, trail.length);
        start = undefined;
        prev = undefined;
      }
    }
  }

  tryCatch(
    () => Loop(),
    () => null,
    error => SendWS({ type: 'exception', cid: globalThis.cid, message: error.message, stack: error.stack }),
  );
}

function Init() {
  // window.canvas = element = document.querySelector('canvas');

  define(
    globalThis,
    properties(
      {
        canvasElement: () => Element.find('canvas'),
        divElement: () => Element.find('body > div:first-child'),
        htmlElement: () => document.documentElement,
        gfxRect: () => new Rect(0, 0, canvasElement.width, canvasElement.height),
      },
      { memoize: true },
    ),
    properties({
      windowRect: () => new Rect(0, 0, window.innerWidth, window.innerHeight),
      windowSize: () => new Size(window.innerWidth, window.innerHeight),
      scrollPos: () => new Point(window.scrollX, window.scrollY),
      bodyRect: () => Element.rect('body').round(0),
      canvasRect: () => Element.rect('canvas').round(0),
    }),
    properties({
      transform: [() => new TransformationList(Element.getCSS('body > div:first-child').transform), value => Element.setCSS('body > div:first-child', { transform: value + '' })],
    }),
  );

  const SetLocked = ToggleClass(htmlElement, 'is-locked');
  const SetPressed = ToggleClass(canvasElement, 'pressed');

  define(globalThis, properties({ pressed: [SetPressed, SetPressed] }));

  globalThis.circle = trkl(new Point(0, 0));
  globalThis.points = trkl([]);

  const SVGPolyline = ({ points, ...props }) => h('polyline', { points: points.map(pt => [...pt].join(',')).join(' '), ...props });

  const SVGComponent = ({ circle, points, ...props }) => {
    let rect = new Rect(0, 0, canvasElement.width, canvasElement.height);

    const { r = 10, x, y, width = '1', stroke = '#0f0', fill = `rgba(80,80,80,0.3)` } = useTrkl(circle);

    return h(
      'svg',
      {
        version: '1.1',
        xmlns: 'http://www.w3.org/2000/svg',
        viewBox: [...rect].join(' '),
        width: rect.width,
        height: rect.height,
      },
      [
        h('circle', {
          cx: x,
          cy: y,
          r,
          stroke,
          'stroke-width': width,
          fill,
        }),
        h(SVGPolyline, { points: useTrkl(points), stroke, 'stroke-width': width }),
      ],
    );
  };

  /*  let svgContainer = (globalThis.svgContainer = Element.create('div', { class: 'overlay' }, document.body));

  render(h(SVGComponent, { circle: globalThis.circle, points: globalThis.points }), svgContainer);

  globalThis.svgElement = svgContainer.firstElementChild;*/

  //  Element.setCSS(svgContainer, { position: 'absolute', left: canvasRect.x + 'px', top: canvasRect.y + 'px' });
  /*  rect = canvasRect;
    mouseTransform = PositionProcessor();*/

  (async function() {
    ResizeHandler();

    for await(let event of streamify(['orientationchange', 'resize'], window)) {
      ResizeHandler();
    }
  })();

  syncHeight();
  window.addEventListener('resize', syncHeight);

  SetLocked(true);
}

function ResizeHandler() {
  let { width, height } = Element.rect('body');

  console.log('ResizeHandler', { width, height });

  if(globalThis.svgElement)
    Element.setCSS(globalThis.svgElement, {
      width: canvasElement.offsetWidth + 'px',
      height: canvasElement.offsetHeight + 'px',
      transform: 'rotate(90deg)',
    });
}

function ParseJSON(s) {
  let r;
  try {
    r = JSON.parse(s);
  } catch(error) {
    console.log('JSON parse error: ' + error.message + '\n' + error.stack);
  }
  return r;
}

function ReplayTrail(trail, time = performance.now() + 20, owner) {
  let prev,
    ret = [];

  for(let pt of trail) {
    // console.log('ReplayTrail', {pt});

    if(prev) {
      let index = ret.length;
      let i = 0;
      for(let [x, y] of Bresenham(prev.x, prev.y, pt.x, pt.y)) {
        /*      if(i++ > 0) */ ret.push({ x, y, time: 0, size: 2, owner });
      }
      if(ret[index] !== undefined) {
        ret[index].time = pt.time;
      }
      if(ret[ret.length - 1]) ret[ret.length - 1].size = 2;
    } else {
      pt.size = 2;
      pt.owner = owner;
      ret.push(pt);
    }
    prev = pt;
  }

  if(ret[0] !== undefined) {
    ret[0].time = 0;
    drawList.queue(ret, time);
  }
}

function NewWS(handlers) {
  let url = WebSocketURL('/ws/' + encodeURIComponent(new URLSearchParams(location.search).get('room') || currentFile));
  let rws = new ReconnectingWebSocket(url, 'lws-mirror-protocol', handlers ?? {});

  define(globalThis, {
    get ws() {
      return rws.socket;
    },
  });

  (async function() {
    let chunks = '',
      data;

    for await(let chunk of rws) {
      chunks += chunk;

      if(/}\s*$/.test(chunks)) {
        if(!(data = ParseJSON(chunks))) {
          chunks = chunks.slice(chunks.indexOf('{'));
          continue;
        }

        // an ack names our own message, which is seen already
        if(data.type != 'ack' && data.id && Seen(data.id)) {
          chunks = '';
          continue;
        }

        if(!['event', 'ack', 'presence'].includes(data.type)) if (!data.cid || globalThis.cid != data.cid) console.log('WS receive:', data);

        switch (data.type) {
          case 'event':
            break;
          case 'blaze': {
            ReplayTrail(data.trail, undefined, OwnerOf(data.cid));
            break;
          }
          case 'ack': {
            net.pending.delete(data.id);
            break;
          }
          case 'presence': {
            if(Number.isFinite(data.n)) net.others = Math.max(0, data.n - 1);
            break;
          }
          case 'gust':
          case 'log': {
            if(Number.isFinite(data.x) && Number.isFinite(data.y)) globalThis[data.type == 'gust' ? 'AddGust' : 'AddLog'](data.x, data.y, true);
            break;
          }
          case 'text': {
            if(typeof data.key == 'string' && data.key.length == 1) globalThis.PutText(data.key, data.x | 0, data.y | 0, OwnerOf(data.cid));
            break;
          }
          case 'eval': {
            if(data.cid && globalThis.cid != data.cid) break;

            let result, exception;

            try {
              result = eval(data.code);
            } catch(error) {
              exception = error;
            }

            SendWS({ type: 'result', ...(exception ? { error: exception.message } : { result }) });
            break;
          }
          default: {
            console.log('WS received:', data);
            break;
          }
        }

        chunks = '';
      }
    }
  })();

  return rws;
}

function MakeUUID(rng = Math.random) {
  return [8, 4, 4, 4, 12].map(n => randStr(n, '0123456789abcdef'), rng).join('-');
}

function MakeClientID(rng = Math.random) {
  return [4, 4, 4, 4].map(n => randStr(n, ['ABCDEFGHIJKLMNOPQRSTUVWXYZ', 'abcdefghijklmnopqrstuvwxyz', '.-$'][randInt(0, 3)]), rng).join('');
}

async function LoadWASM(memory, file = 'static/wasm/fire.wasm') {
  let t = Date.now();
  let {
    module,
    instance: { exports },
  } = await wasmBrowserInstantiate(file, { env: { memory, abort: () => console.log('WASM abort') } });

  console.log(`WASM module loaded. Took ${Date.now() - t}ms`);

  return (globalThis.wasm = { module, exports });
}

function ElementName(e) {
  let s = e.outerHTML.substring(1).substring(0, e.tagName.length);
  if(e.id) s += '#' + e.id;
  return s;
}

function TargetName(e) {
  return getConstructorChain(e)[0].name.replace('HTML', '');
}

function GetRects() {
  let rects = [];

  for(let element of [...AllParents(Element.find('canvas'))]) rects.push([ElementName(element), Element.rect(element), new Point(element.scrollLeft, element.scrollTop)]);

  rects.push(['window', new Rect(0, 0, window.innerWidth, window.innerHeight), new Point(window.scrollX, window.scrollY)]);

  return rects;
}

/* network state shared with the status corner
 *  - seen: ids of messages already shown, so a replay after a reconnect
 *    or a reload shows nothing twice
 *  - pending: id -> time sent, until the server acks it
 *  - others: how many are in the room besides us, from presence
 */
const net = (globalThis.net = { seq: 0, sid: randStr(4, '0123456789abcdef'), seen: new Set(), pending: new Map(), others: null });
const IDENTIFIED = new Set(['blaze', 'text', 'log', 'gust']);

/* true if the id was seen before, else remembers it */
function Seen(id) {
  if(net.seen.has(id))
    return true;

  net.seen.add(id);

  if(net.seen.size > 3000)
    net.seen.delete(net.seen.values().next().value);

  return false;
}

function SendWS(msg) {
  if(!('cid' in msg)) msg = { cid: globalThis.cid, ...msg };

  if(IDENTIFIED.has(msg.type)) {
    msg.id ??= `${msg.cid.slice(0, 8)}${net.sid}.${++net.seq}`;
    Seen(msg.id);
    // stays pending when we are offline, then it counts as not delivered
    net.pending.set(msg.id, Date.now());
  }

  if(!globalThis.ws || ws.readyState != ws.OPEN) return;

  //console.log('WS send:',msg);

  if(typeof msg != 'string') msg = JSON.stringify(msg);

  return ws.send(msg);
}

function ToggleClass(element, name) {
  return (...args) => element.classList[args.length > 0 ? (args[0] ? 'add' : 'remove') : 'contains'](name);
}

function syncHeight() {
  htmlElement.style.setProperty('--window-inner-height', `${window.innerHeight}px`);
}

main();
