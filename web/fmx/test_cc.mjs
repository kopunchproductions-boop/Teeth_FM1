// The CC map: the starting map, learning (REC held + a knob, then a CC), forgetting, the CC MAP page, a reboot.
import fs from 'fs';
const dir = process.argv[2] || '/tmp/fmx_cc';
fs.mkdirSync(dir, { recursive: true });
const m = (await WebAssembly.instantiate(fs.readFileSync(new URL('./fmx.wasm', import.meta.url)), {})).instance.exports;
const cstr = p => { const b = new Uint8Array(m.memory.buffer, p); let s = ''; for (let i = 0; b[i]; i++) s += String.fromCharCode(b[i]); return s; };
const run = ms => { m.rv_run(ms); };
const dump = name => fs.writeFileSync(`${dir}/${name}.rgb565`, Buffer.from(new Uint16Array(m.memory.buffer, m.rv_fb(), 57600).slice().buffer));
const B = { SCL: 3, ENV: 4, LFO: 5, EDIT: 6, GLO: 7, HOME: 8, REC: 13 };
const press = b => { m.rv_set_buttons(1 << b); run(20); m.rv_set_buttons(0); run(20); };
const ok = (c, msg) => { console.log((c ? 'ok   ' : 'FAIL ') + msg); if (!c) process.exitCode = 1; };
const val = key => { const t = cstr(m.web_sound_text()); const l = t.split('\n').find(x => x.startsWith(key + '=')); return l ? l.slice(key.length + 1) : null; };
const f32 = hex => { const b = new DataView(new ArrayBuffer(4)); b.setUint32(0, parseInt(hex, 16)); return b.getFloat32(0); };
m.rv_boot(); run(100);
m.web_preset_load(0); run(40);

// the starting map: CC 74 cutoff, CC 73 attack
m.web_midi(0xB0, 74, 0); run(30); const c0 = f32(val('fcut'));
m.web_midi(0xB0, 74, 127); run(30); const c1 = f32(val('fcut'));
ok(Math.abs(c0 - 20) < 0.5 && Math.abs(c1 - 18000) < 50, `CC 74: cutoff ${c0.toFixed(0)} .. ${c1.toFixed(0)} Hz`);
m.web_midi(0xB0, 73, 64); run(30); ok(Math.abs(f32(val('a')) - 0.001 * Math.pow(10000, 64 / 127)) < 0.01, `CC 73 = 64: attack ${f32(val('a')).toFixed(3)} s`);

// learn: OSC 1 page, REC held, knob 4 (DETUNE) turned; then CC 30
press(B.HOME); run(30);
m.rv_set_buttons(1 << B.REC); run(20); m.rv_enc(5, 1); run(30); dump('learn_wait');
const det0 = f32(val('detune'));
m.rv_set_buttons(0); run(20);
ok(f32(val('detune')) === det0, 'turning with REC held does not move the control');
m.web_midi(0xB0, 30, 0); run(30); dump('learnt');
m.web_midi(0xB0, 30, 127); run(30); ok(Math.abs(f32(val('detune')) - 100) < 0.01, `CC 30 now drives DETUNE (${f32(val('detune')).toFixed(1)} ct)`);
m.web_midi(0xB0, 30, 0); run(30); ok(f32(val('detune')) === 0, 'and down to 0');

// a selector: knob 1 (WAVE) to CC 31: 0..127 over SAW PULSE TRI SINE
m.rv_set_buttons(1 << B.REC); run(20); m.rv_enc(2, 1); run(30); m.rv_set_buttons(0); run(20);
m.web_midi(0xB0, 31, 0); run(30);
m.web_midi(0xB0, 31, 127); run(30); ok(val('wf1') === '3', 'CC 31 = 127: WAVE SINE');
m.web_midi(0xB0, 31, 43); run(30); ok(val('wf1') === '1', 'CC 31 = 43: WAVE PULSE');

// one CC, one control: CC 30 learnt again onto UNISON takes it away from DETUNE
m.rv_set_buttons(1 << B.REC); run(20); m.rv_enc(4, 1); run(30); m.rv_set_buttons(0); run(20);
m.web_midi(0xB0, 30, 0); run(30); m.web_midi(0xB0, 30, 127); run(30);
ok(val('uni') === '5' && f32(val('detune')) === 0, 'CC 30 moved to UNISON, DETUNE left alone');

// forget: REC held + knob 3 (UNISON), let go, REC alone
m.rv_set_buttons(1 << B.REC); run(20); m.rv_enc(4, 1); run(30); m.rv_set_buttons(0); run(20);
press(B.REC); run(30);
m.web_midi(0xB0, 30, 0); run(30); ok(val('uni') === '5', 'REC alone while waiting: UNISON has no CC any more');

// the map page, the flash, a reboot
press(B.GLO); press(B.GLO); press(B.GLO); m.rv_enc(0, 1); run(40);
ok(cstr(m.web_page_title()) === 'CC MAP', 'GLOBAL 3, row 2: ' + cstr(m.web_page_title()));
dump('map_page');
for (let i = 0; i < 8; i++) run(250);
ok(m.rv_store_len(9) > 50, `map in the flash (${m.rv_store_len(9)} B)`);
m.rv_boot(); run(100); m.web_preset_load(0); run(40);
m.web_midi(0xB0, 31, 127); run(30); ok(val('wf1') === '3', 'after a reboot CC 31 still drives WAVE');
// the CC MAP page: the selected entry's CC below 0 takes it away
press(B.GLO); press(B.GLO); press(B.GLO); m.rv_enc(0, 1); run(40);
const before = cstr(m.web_page_title());
for (let i = 0; i < 20; i++) { m.rv_enc(2, 1); run(20); }         // the last entry (WAVE, CC 31)
m.rv_enc(3, -40); run(40); dump('map_removed');
m.web_midi(0xB0, 31, 0); run(30); ok(val('wf1') === '3', 'entry taken away on the CC MAP page: CC 31 does nothing');
