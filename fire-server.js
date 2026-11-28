#!/usr/bin/env qjsm
/* the fire room server: a minimal stand-in for libwebsockets' lws-mirror-protocol on qjs-lws (whose C side does
   not build that plugin in). Same wire protocol: a WebSocket on /ws with the subprotocol `lws-mirror-protocol`, and
   `/ws/<room>` picks the room (a path instead of ?mirror=, see RoomName). Every message is relayed to everybody else in the room. Besides that it keeps
   the last strokes and text of a room for a while and replays them to whoever joins.

   usage: qjsm fire-server.js [-a ADDRESS] [-p PORT]      (default 127.0.0.1:8999, nginx proxies /ws to it) */
import { createServer, logLevel, LLL_ERR, LLL_WARN, LWSMPRO_NO_MOUNT, LWS_WRITE_TEXT, toString } from 'lws';

const arg = (flag, def) => {
  const i = scriptArgs.indexOf(flag);

  return i > 0 ? scriptArgs[i + 1] : def;
};

const address = arg('-a', '127.0.0.1');
const port = +arg('-p', 8999);

const MAX_SIZE = 64 * 1024;                   // bigger messages are dropped
const KEEP_MS = 90 * 1000;                    // history: as long as the longest-lived thing in the fire (text)
const KEEP_MAX = 500;                         // ... and at most this many messages per room
const RELAY = new Set(['blaze', 'text', 'log']);     // what is kept and replayed; `hello` and `gust` (gone in a second) are only relayed
const ALLOW = new Set([...RELAY, 'hello', 'gust']);   // anything else (`eval`, ...) is dropped: nobody runs code in other pages

const rooms = new Map();                      // name -> { clients: Set<wsi>, history: [{ t, text }] }

function Room(name) {
  let room = rooms.get(name);

  if(!room) rooms.set(name, (room = { clients: new Set(), history: [] }));

  return room;
}

/* qjs-lws only hands JS the path of the request, not its query string: the room is the path below /ws */
const RoomName = uri => {
  try {
    return decodeURIComponent(/^\/ws\/+([^?#]*)/.exec(uri ?? '')?.[1] ?? '').slice(0, 100);
  } catch(e) {
    return '';
  }
};

const log = (...a) => console.log(new Date().toISOString(), ...a);

logLevel(LLL_ERR | LLL_WARN);      // no per-callback chatter from libwebsockets in the log

createServer({
  port,
  iface: address,
  vhostName: 'fire',
  mounts: [{ mountpoint: '/ws', protocol: 'lws-mirror-protocol', originProtocol: LWSMPRO_NO_MOUNT }],
  protocols: [
    { name: 'http' },
    {
      name: 'lws-mirror-protocol',
      onEstablished(wsi) {
        const room = Room((wsi.room = RoomName(wsi.uri)));
        const now = Date.now();

        room.history = room.history.filter(h => now - h.t < KEEP_MS);
        for(const h of room.history) wsi.write(h.text, LWS_WRITE_TEXT);
        room.clients.add(wsi);

        log('+', wsi.peer?.host, `room='${wsi.room}'`, room.clients.size, 'in room');
      },
      onClosed(wsi) {
        const room = rooms.get(wsi.room);

        if(!room) return;

        room.clients.delete(wsi);
        if(!room.clients.size && !room.history.length) rooms.delete(wsi.room);

        log('-', `room='${wsi.room}'`, room.clients.size, 'in room');
      },
      onReceive(wsi, data) {
        const room = rooms.get(wsi.room);
        const text = typeof data == 'string' ? data : toString(data);
        let type;

        if(!room || text.length > MAX_SIZE) return;

        try {
          type = JSON.parse(text)?.type;
        } catch(e) {
          return;
        }

        if(!ALLOW.has(type)) return;

        if(RELAY.has(type)) {
          room.history.push({ t: Date.now(), text });
          if(room.history.length > KEEP_MAX) room.history.splice(0, room.history.length - KEEP_MAX);
        }

        for(const client of room.clients) if(client !== wsi) client.write(text, LWS_WRITE_TEXT);
      },
    },
  ],
});

log(`fire-server: ws://${address}:${port}/ws/<room>`);
