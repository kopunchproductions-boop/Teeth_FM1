// Headless checks of the emulator build: every page drawn, every preset played (no NaN, not silent, not pinned),
// and the time a second of audio takes to render here.
import fs from 'fs';
const dir = process.argv[2] || '/tmp/fmx_shots';
fs.mkdirSync(dir, { recursive: true });
const m = (await WebAssembly.instantiate(fs.readFileSync(new URL('./fmx.wasm', import.meta.url)), {})).instance.exports;
const cstr = p => { const b = new Uint8Array(m.memory.buffer, p); let s = ''; for (let i = 0; b[i]; i++) s += String.fromCharCode(b[i]); return s; };
let t0 = performance.now(); m.rv_boot(); console.log('boot', (performance.now() - t0).toFixed(0), 'ms');
const run = ms => { const n = m.rv_run(ms); return new Float32Array(m.memory.buffer, m.rv_audio(), n * 2).slice(); };
const dump = name => fs.writeFileSync(`${dir}/${name}.rgb565`, Buffer.from(new Uint16Array(m.memory.buffer, m.rv_fb(), 57600).slice().buffer));
run(100);
// every page, both rows
const seen = new Set(); let k = 0;
for (let i = 0; i < 80; i++) {
  const t = cstr(m.web_page_title());
  if (seen.has(t)) break; seen.add(t);
  run(40); dump(`p${String(k).padStart(2, '0')}a`); k++;
  m.rv_enc(0, 1); run(40);                    // SELECT: the page's next row
  if (cstr(m.web_page_title()) !== t) dump(`p${String(k - 1).padStart(2, '0')}b`);
  m.rv_enc(1, 1); run(40);                    // ALGO: the next page
}
console.log('pages (sub):', k);
// presets
const B = { OCTDN: 0, OCTUP: 1, FX: 2, SCL: 3, ENV: 4, LFO: 5, EDIT: 6, GLO: 7, HOME: 8, SAVE: 9, ARP: 10, SEQ: 11, PLAY: 12, REC: 13 };
const press = b => { m.rv_set_buttons(1 << b); run(20); m.rv_set_buttons(0); run(20); };
for (let p = 0; p < m.web_preset_factory(); p++) {
  m.web_preset_load(p); run(50);
  const name = cstr(m.web_preset_name(p));
  m.rv_set_keys((1 << 7) | (1 << 14) | (1 << 11));  // C4, G4, E4 (keys from F3)
  let dt = 0; const parts = [];
  for (let j = 0; j < 9; j++) { if (j === 8) m.rv_set_keys(0); t0 = performance.now(); const c = run(250); dt += performance.now() - t0; if (j < 8) parts.push(c); }
  const a = new Float32Array(parts.reduce((n, c) => n + c.length, 0)); { let o = 0; for (const c of parts) { a.set(c, o); o += c.length; } }
  let pk = 0, s = 0, nan = 0, dc = 0;
  for (const v of a) { if (!Number.isFinite(v)) nan++; pk = Math.max(pk, Math.abs(v)); s += v * v; dc += v; }
  console.log(name.padEnd(13), 'x realtime', (2250 / dt).toFixed(1).padStart(5), 'peak', pk.toFixed(2), 'rms', Math.sqrt(s / a.length).toFixed(3), 'dc', (dc / a.length).toFixed(3), nan ? 'NAN ' + nan : '');
  if (p === 0) { dump('preset_init'); }
}
// the test pattern on the acid preset
m.web_preset_load(1); run(50); press(B.PLAY); const pp = []; for (let j = 0; j < 16; j++) pp.push(run(250));
const a = new Float32Array(pp.length * pp[0].length); pp.forEach((c, j) => a.set(c, j * c.length));
press(B.PLAY);
let pk = 0; for (const v of a) pk = Math.max(pk, Math.abs(v));
console.log('PLAY pattern 4 s: peak', pk.toFixed(2));
const n = a.length / 2, b = Buffer.alloc(44 + n * 4);
b.write('RIFF', 0); b.writeUInt32LE(36 + n * 4, 4); b.write('WAVEfmt ', 8); b.writeUInt32LE(16, 16); b.writeUInt16LE(1, 20); b.writeUInt16LE(2, 22);
b.writeUInt32LE(44100, 24); b.writeUInt32LE(176400, 28); b.writeUInt16LE(4, 32); b.writeUInt16LE(16, 34); b.write('data', 36); b.writeUInt32LE(n * 4, 40);
for (let i = 0; i < n * 2; i++) b.writeInt16LE(Math.max(-32767, Math.min(32767, Math.round(a[i] * 32767))), 44 + i * 2);
fs.writeFileSync(`${dir}/acid_pattern.wav`, b);
// granular pages
m.web_preset_load(12); run(50); press(B.EDIT); run(40); dump('gran_osc'); press(B.SCL); run(40); dump('gran_filt');
press(B.LFO); run(40); dump('lfo1'); press(B.ARP); run(40); dump('matrix'); press(B.FX); run(40); dump('fx1');
// interactions: filter type through its list (the page follows), the engine switch, the matrix
m.web_preset_load(0); run(50); press(B.SCL); run(40);
for (let i = 0; i < 7; i++) { m.rv_enc(2, 1); run(40); }
dump('filter_scream'); m.rv_enc(0, 1); run(40); dump('filter_scream_b');   // SELECT: the lower row
press(B.GLO); run(40); m.rv_enc(5, 1); run(40); dump('engine_gran');       // VOICE page, KNOB 4: ENGINE -> GRAN
press(B.EDIT); run(40); dump('gran_first');
m.web_preset_load(13); run(40); press(B.ARP); run(40); m.rv_enc(2, 3); run(40); dump('matrix_lfo2');
press(B.LFO); run(40); press(B.LFO); run(40); press(B.LFO); run(40); press(B.LFO); run(40); dump('lfo2_sh');
console.log('interactions done');
