/* Cabinet lights for the garage display.

   Talks to the LED driver board (STM32, USB virtual COM port) with Web Serial, using the
   same frame format as Garage-Files/led_control_web.html. Opening a car brightens the
   shelf it sits on and dims everything else; closing it brings all the lights back.

   Frames are only sent when the lights change (during a fade), plus one repeat of the
   final frame a moment later in case the first copy was garbled on the way to the strips.

   Layout (see README.md):
     - 4 cabinets, each lit by 2 vertical strips: cabinet A|B = strips 1 and 2,
       C|D = 3 and 4, E|F = 5 and 6, G|H = 7 and 8 (left edge, right edge).
     - LED 0 is at the top of each strip. 120 LEDs split into 8 bands of 15, one per shelf.
     - Shelf "C5" = cabinet C|D (strips 3 and 4), 5th band from the top (LEDs 60-74).
*/
(() => {
  /* ---------------- Settings ---------------- */
  const NUM_STRIPS = 8;
  const LEDS_PER_STRIP = 120;
  const SHELVES = 8;
  const LEDS_PER_SHELF = LEDS_PER_STRIP / SHELVES; // 15

  const COLOUR = { r: 255, g: 77, b: 0 };  // garage orange, same as the intro animation
  const NORMAL_LEVEL = 0.6;   // every shelf, when no car is open
  const FOCUS_LEVEL = 1.0;    // the open car's shelf
  const DIM_LEVEL = 0.08;     // every other shelf, while a car is open

  const FADE_MS = 400;        // length of a fade
  const FRAME_MS = 40;        // time between frames during a fade (25 per second)
  const REPEAT_MS = 100;      // resend the final frame once, this long after a fade ends

  const USB_FILTER = { usbVendorId: 0x0483, usbProductId: 0x5740 }; // "STM32 Virtual ComPort"

  /* ---------------- Frame building (no browser APIs) ---------------- */
  const FRAME_BYTES = NUM_STRIPS * LEDS_PER_STRIP * 3;

  // "C5" -> { strips: [2, 3], band: 4 } (0-based), or null if it isn't a shelf
  function parseShelf(shelf) {
    const m = /^([A-H])([1-8])$/.exec(String(shelf || "").trim().toUpperCase());
    if (!m) return null;
    const cabinet = Math.floor((m[1].charCodeAt(0) - 65) / 2);
    return { strips: [cabinet * 2, cabinet * 2 + 1], band: +m[2] - 1 };
  }

  // Brightness of every (strip, shelf band) for a given focus: levels[strip][band]
  function levelsFor(shelf) {
    const focus = parseShelf(shelf);
    return Array.from({ length: NUM_STRIPS }, (_, s) =>
      Array.from({ length: SHELVES }, (_, b) => {
        if (!focus) return NORMAL_LEVEL;
        return focus.strips.includes(s) && focus.band === b ? FOCUS_LEVEL : DIM_LEVEL;
      }));
  }

  // levels -> payload: strip after strip, LED 0 (top) first, R,G,B per LED
  function buildPayload(levels) {
    const payload = new Uint8Array(FRAME_BYTES);
    for (let s = 0; s < NUM_STRIPS; s++) {
      for (let led = 0; led < LEDS_PER_STRIP; led++) {
        const level = levels[s][Math.floor(led / LEDS_PER_SHELF)];
        const o = (s * LEDS_PER_STRIP + led) * 3;
        payload[o] = Math.round(COLOUR.r * level);
        payload[o + 1] = Math.round(COLOUR.g * level);
        payload[o + 2] = Math.round(COLOUR.b * level);
      }
    }
    return payload;
  }

  // Header (9 bytes, little-endian) + payload, as expected by the firmware's usb_protocol.c
  function packFrame(payload, frameId) {
    let sum = 0;
    for (let i = 0; i < payload.length; i++) sum += payload[i];
    const frame = new Uint8Array(9 + payload.length);
    frame.set([0xAA, 0x55, 0x01, 0x01,
      payload.length & 0xFF, (payload.length >> 8) & 0xFF,
      frameId & 0xFF, (frameId >> 8) & 0xFF,
      sum & 0xFF], 0);
    frame.set(payload, 9);
    return frame;
  }

  const lerpLevels = (a, b, t) => a.map((row, s) => row.map((v, i) => v + (b[s][i] - v) * t));

  if (typeof module !== "undefined" && module.exports) {
    module.exports = { parseShelf, levelsFor, buildPayload, packFrame, FRAME_BYTES, LEDS_PER_SHELF };
  }
  if (typeof window === "undefined" || typeof document === "undefined") return;

  /* ---------------- Fades ---------------- */
  let shown = levelsFor(null);   // what the strips are showing (or will, once connected)
  let fadeTimer = null, repeatTimer = null;

  function fadeTo(target) {
    clearInterval(fadeTimer); clearTimeout(repeatTimer);
    const from = shown, start = performance.now();
    const step = () => {
      const t = Math.min(1, (performance.now() - start) / FADE_MS);
      const eased = t * t * (3 - 2 * t);
      shown = lerpLevels(from, target, eased);
      send(buildPayload(shown));
      if (t >= 1) {
        clearInterval(fadeTimer);
        shown = target;
        repeatTimer = setTimeout(() => send(buildPayload(shown)), REPEAT_MS);
      }
    };
    step();
    fadeTimer = setInterval(step, FRAME_MS);
  }

  // Send the current state right away, plus the usual repeat
  function refresh() {
    clearInterval(fadeTimer); clearTimeout(repeatTimer);
    send(buildPayload(shown));
    repeatTimer = setTimeout(() => send(buildPayload(shown)), REPEAT_MS);
  }

  /* ---------------- Serial ---------------- */
  let port = null, writer = null, frameId = 0;
  let writing = false, pending = null;   // only the newest unsent frame is kept

  function send(payload) {
    if (!writer) return;
    pending = payload;
    pump();
  }

  async function pump() {
    if (writing || !writer || !pending) return;
    writing = true;
    const payload = pending; pending = null;
    try {
      await writer.write(packFrame(payload, frameId));
      frameId = (frameId + 1) & 0xFFFF;
    } catch (err) {
      console.warn("Lights: write failed", err);
      await disconnect("Lights disconnected");
    }
    writing = false;
    if (pending) pump();
  }

  async function open(p) {
    try {
      await p.open({ baudRate: 115200 });
    } catch (err) {
      // Already open (e.g. a second tab) or unplugged
      console.warn("Lights: could not open port", err);
      setStatus("off", "Lights unavailable");
      return;
    }
    port = p;
    writer = p.writable.getWriter();
    setStatus("on", "Lights on");
    refresh();
  }

  async function disconnect(label) {
    const w = writer, p = port;
    writer = null; port = null; pending = null;
    try { if (w) { await w.abort().catch(() => {}); w.releaseLock(); } } catch (_) {}
    try { if (p) await p.close(); } catch (_) {}
    setStatus("off", label || "Connect lights");
  }

  const matches = (p) => {
    const i = p.getInfo();
    return i.usbVendorId === USB_FILTER.usbVendorId && i.usbProductId === USB_FILTER.usbProductId;
  };

  // Reopen a port this page was already allowed to use, without asking
  async function autoConnect() {
    if (port) return;
    const ports = await navigator.serial.getPorts();
    const p = ports.find(matches);
    if (p) await open(p);
  }

  /* ---------------- Button ---------------- */
  const btn = document.getElementById("lights-btn");
  const label = document.getElementById("lights-label");

  function setStatus(state, text) {
    if (!btn) return;
    btn.dataset.state = state;
    label.textContent = text;
    btn.title = state === "on" ? "Connected to the cabinet lights. Tap to resend." : "Connect to the cabinet lights";
  }

  if (!("serial" in navigator)) {
    setStatus("off", "Lights need Chrome");
    if (btn) btn.disabled = true;
  } else {
    btn && btn.addEventListener("click", async () => {
      if (port) { refresh(); return; }       // already on: resend, in case a strip glitched
      try {
        const p = await navigator.serial.requestPort({ filters: [USB_FILTER] });
        await open(p);
      } catch (_) { /* picker closed */ }
    });
    navigator.serial.addEventListener("connect", () => autoConnect());
    navigator.serial.addEventListener("disconnect", (e) => {
      if (e.target === port) disconnect("Lights disconnected");
    });
    autoConnect();
  }

  /* ---------------- Public ---------------- */
  window.Lights = {
    focusShelf(shelf) { fadeTo(levelsFor(parseShelf(shelf) ? shelf : null)); },
    clearFocus() { fadeTo(levelsFor(null)); },
    refresh,
  };
})();
