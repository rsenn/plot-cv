# fire

Interactive fire demo: `fire.html` + `fire.js`. Several users share one fire
over a WebSocket and draw or write into it. This file records how it works
today and the planned improvements.

## Idea

Non-verbal chatroom communication in a room, a bit like fireflies. People draw
and write things and the others see them. The fire is the medium: it should
react (wind, oxygen, logs) and what people write must stay long enough that
nobody misses a message by not looking at the right moment.

## Current state

### Files

- `fire.html`: page, CSS, fullscreen/landscape-lock script, close button.
- `fire.webmanifest`: fullscreen PWA manifest (landscape).
- `fire.js`: all logic (about 1000 lines, `main()` holds the loop).
- `static/fire.svg`, `static/fire{16,48,128,192,512}.png`, `static/fire.ico`: icons.
- `static/json/miscfixed6x13.js`: bitmap font used for typed characters.

### Fire algorithm (`Fire()` in `fire.js`)

- Grid 320x200, one `Uint8` buffer with 2 extra rows at the bottom.
- The 2 bottom rows are filled with random values (255 - random 0..127) each frame.
- Each cell becomes `(sum of 3 cells below + cell 2 rows below) * 15 >>> 6`
  (classic Doom fire, decay 15/64, x wraps with `Modulo`).
- Palette from `CreatePalette()` / `CreatePaletteHSL()`, rendered with `putImageData`.
- Loop: `fire(); redraw(); await animationFrame(1000/50)`.
- Nothing varies over time: no wind, no fuel, no per-user colour. That is why it is dull.

### Input

- Mouse/touch trails go into `drawList`, each point is written as one hot pixel
  (`DrawPixel`, size 2 also sets the 4 neighbours) and then moved into `seedlist`,
  which re-ignites it every frame until dequeued.
- Right button strokes go into `fixedList` and are redrawn every frame.
- Key press: `KeyHandler` stamps a glyph of `miscfixed6x13` with `PutArray2` at the
  fixed row `y=100` (xpos advances by 14). The glyph is written straight into the
  fire buffer, so the averaging smears it within a few frames: it makes "holes".
- Text "above the fire" (glow) is the same mechanism with hot values.

### Network

- `NewWS()` connects `WebSocketURL('/ws', { mirror: currentFile })` with protocol
  `lws-mirror-protocol` (ReconnectingWebSocket). It looks like a plain mirror
  (broadcast to everyone on the same `mirror` name): one global room.
- Client id `cid` = random 16 hex chars in `localStorage`.
- Messages (JSON, reassembled until `}` at the end):
  - `hello {cid}`: on open.
  - `blaze {cid, start, trail:[{x,y,time}]}`: sent when a stroke ends; receivers
    run `ReplayTrail` (Bresenham between points, queued in `drawList` with the
    original timing).
  - `event`: ignored.
  - `eval {cid, ...}`: runs received code in the page. SECURITY: remove or gate
    this before any public room.
  - `exception {cid, message, stack}`: sent on loop errors.
- Messages exist only while replayed: a user who is not looking misses them.

### Other notes

- WASM: see Done (AssemblyScript port of the fire step, `fire/assembly/index.ts`).
- `fire.html` rotates the canvas by 90deg in portrait via CSS; `PositionMatrix`
  maps touches back.
- Server: `fire-server.js` (qjs-lws), see Done below. The old `upload-server.js` is removed.

## Proposals

### A. Fire algorithm

1. Wind field: slow horizontal offset in the neighbour sampling from low-frequency
   sines/noise, so the flame leans and sways.
2. Oxygen gusts: local brightness boost with smooth falloff and some upward lift,
   triggered by click/tap, long press or swipe (swipe direction becomes wind).
   Remote gusts sent as small messages.
3. Fuel map: second buffer with fuel per cell; the bottom row seeds from it instead
   of pure noise. Strokes add fuel, so you draw a flame, not just a hot pixel.
4. Logs: rectangle in the fuel map with a burn-down counter. Glows at the surface,
   hotter in the middle, shrinks, leaves embers then ash. Draggable/placeable,
   synced as `{type:'log', id, x, y, burn}`.
5. Heat-dependent decay (depends on height and local value): hot core gives taller,
   narrower tongues.
6. Palette: optional blackbody palette, colour per fuel or per user (shows who wrote what).
7. Sparks: a few particles flying out of the fire with a fade/glow.
8. Performance: fixed timestep; check whether the WASM module can run the loop. Only
   matters if the resolution grows.

### B. Persistence of written/drawn content

Core fix: a message layer outside the fire buffer, rendered on top every frame,
instead of stamping glyphs into the fire.

1. Message objects `{id, cid, text, x, y, color, born, ttl}` drawn as glow above the
   fire (no holes). Fade slowly over 30..120 s, lifetime depending on length.
2. Fire-reactive text: each glyph pixel feeds a little heat into the buffer, so the
   text flickers and drifts with the flames but stays readable.
3. Strokes as messages with their own `ttl`: they keep burning where drawn instead of
   flashing once while the trail is replayed.
4. Room history: server keeps the last N messages/strokes per room and replays them
   to joiners.
5. Unread hint: small ember/marker at the edge, or pulsing dot, when something new
   appeared off-screen or while the tab was hidden.
6. Typing UX: place text where you tap (not fixed row `y=100`), line wrap, backspace,
   enter. On phones a real input element is needed (no key events without keyboard).

### C. Communication

1. Rooms: `?room=...` in the URL instead of the single global `mirror`; joining is
   sharing a link.
2. Presence: faint dot/cursor per connected user with colour and name, removed on
   disconnect (the "fireflies" idea in its simplest form).
3. Reactions as non-verbal signals: fixed set (gust, spark burst, log toss, ring).
4. Typed protocol: `hello`, `stroke`, `text`, `gust`, `log`, `presence`, with
   server-assigned id and timestamp; relative times in trails as `blaze` does.
5. Late-join sync: server sends a snapshot of persistent state (messages, logs,
   strokes), not only live events.
6. Rate and size limits for strokes and text, per second and per message.
7. Server side: needs either a small server module (history, snapshot, limits) or a
   client acting as state keeper.

## Suggested order

1. Message layer with persistence and fade (B1, B2, B3): fixes the biggest complaint.
2. Wind and gusts (A1, A2): makes the fire alive.
3. Logs with fuel (A3, A4).
4. Protocol cleanup, rooms, history (C1, C4, C5): needs the server.
5. Presence and reactions (C2, C3), then the rest.

Before anything public: remove or gate the `eval` message.

## Open work

- POSTPONED: typing on phones (hidden input, text where you tap, backspace/enter).
- Ideas not started: fuel map as 2D (needs a bigger wasm memory), sparks that follow
  the wind, a keyboard-free way to pick a colour.

Do not commit/restart/deploy without being asked. A restart of fire-server wipes the
room history. Deploy order for the presence/ack work: restart fire-server FIRST, then
deploy the site (a new client against the old server never gets acks and would show
every message as not delivered).

## Open questions

- Text from keyboard only, or also a touch keyboard on phones?
- Public room or private per link (affects `eval`, rate limits, moderation)?

## Done

- 2026-11-28: fullscreen PWA manifest, landscape lock on first touch, close button
  (`59c4650`).
- 2026-11-28: vector favicon, 192/512 px PNGs, manifest and head links (`a481b5d`).
- 2026-11-28: new fire algorithm in `fire-core.js` (wind wave per row, breathing
  decay, travelling fuel bumps and a wandering gust; proposals A1, partly A5) and
  long-lived embers (strokes 25 s, text 90 s, fading in the last 40%) applied after
  the propagation, so they stay crisp instead of making holes (B1 to B3). Typed
  glyphs are now sent as `{type:'text', key, x, y}` and shown to the others too.
  Not done yet: room history for late joiners (B4/C5), text placement/backspace (B6).
- 2026-11-28: `fire-server.js` replaces `upload-server.js`: a minimal room server on
  qjs-lws that speaks the `lws-mirror-protocol` subprotocol (the C mirror plugin is
  not built into qjs-lws). Room = path `/ws/<room>` (qjs-lws exposes only the path,
  not the query; the client uses `?room=` or the file name). Relays to the others
  (no echo), keeps the last 500 strokes/text of the last 90 s per room and replays
  them to joiners (B4/C5 done), drops everything but `hello`/`blaze`/`text` (so no
  `eval` reaches other pages), 64 KB limit. runit service `/var/service/fire-server`
  (run as roman, 127.0.0.1:8999, `log/` child with svlogd -t in `log/main`, no REPL).
  nginx: `/ws` proxies to it; `location = /fire.webmanifest` sets the MIME type
  (added to the live `sites-available/ssl` by hand, backup `ssl.bak-fire`; the repo
  copy of `nginx/ssl` differs from the live one in other places).
- 2026-11-28: close button acts on pointerup and shields the fire's touch handlers
  (it was unpressable: the window-level handlers swallowed the touch).
- 2026-11-28: oxygen gusts, logs and sparks in `fire-core.js` (A2, A4, A7). A tap
  (short, no movement) blows a puff that multiplies the heat around it and rises with
  the flame; a still press of 0.6 s or more puts a log (16x5 px) that glows for 60 s,
  shrinks, then smoulders as ash for 12 s. Sparks leave the flame tips on their own.
  `gust` and `log` messages are synced (the server keeps `log` in the room history,
  `gust` is only relayed).
  Not done: fuel map (A3), heat-dependent decay (A5), per-user colour (A6).
- 2026-11-28: AssemblyScript port of the fire step (`fire/assembly/index.ts`, build
  with `cd fire && npm install && npm run build`, output `static/wasm/fire.wasm`,
  5 KB, committed). The pixel buffer is a shared `WebAssembly.Memory`; module data
  starts at 64 KiB so it never touches the pixels, nothing allocates. `fire.js`
  uses it once loaded and falls back to the JS step (`fire-core.js`) if it fails.
  Output is identical to JS (1 cell off by 1 in 1500 frames: a rounding tie);
  0.27 ms vs 0.42 ms per frame in node, so only ~1.5x: the point is headroom for a
  bigger grid. Only the step is ported; logs, gusts, sparks, embers stay in JS (sparse).
  If `fire-core.js` `FireStep` changes, `index.ts` has to change with it.
- 2026-11-28: presence, acks and connection state. Server: `presence {n}` to the room
  on every join/leave, `ack {id}` to the sender only; neither is in ALLOW, so clients
  cannot forge them. Client: every blaze/text/log/gust carries an `id`
  (cid prefix + session + counter); a Set of seen ids drops repeats, so a reconnect
  or reload replays the room history without showing anything twice (own strokes and
  text come back after a reload, the old cid filters are gone). A corner indicator
  top-left (dot: green connected, amber connecting, red offline) shows "alone",
  "1 other", "N others" and "N not delivered" (no ack within 3 s, forgotten after 30 s).
- 2026-11-28: per-user colour. Hue 90..330 from an FNV hash of the cid
  (`OwnerOf`), never fire coloured. Heat stays colourless: embers carry an owner,
  `ApplyEmbers` fills an owner map, `Redraw` tints those cells (thin coloured
  strokes and text under the flame). Remote strokes/text use the sender's colour.
- 2026-11-28: fuel bed and heat-dependent decay (A3 as a 1D bed, A5). One byte per
  column behind the pixels (`FUEL_BASE` 160 = normal): drawing feeds the columns
  under the stroke, a burning log feeds the flame above it, the bed relaxes to
  normal within seconds. Decay: k += ((avg - 64) >> 4), capped at 257, so hot cores
  leap in thin tongues (mean flame height 32 -> 60 px in the sim) and cool edges die
  sooner. Pivot 64 chosen by eye (32 makes pillars, 128 lowers the whole fire).
  Mirrored in `fire/assembly/index.ts`; the node compare with a changing fuel bed
  is 0 cells different over 3000 frames. It needed explicit `floor(x + 0.5)`
  rounding on both sides: ties rounded differently and, with gain ~1 in hot cores,
  the difference no longer died out.
