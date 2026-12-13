// SAVE, loading a saved sound back (and after a reboot), program change and the preset CC, the LFO points.
import fs from 'fs';
const dir = process.argv[2] || '/tmp/fmx_shots';
fs.mkdirSync(dir, { recursive: true });
const m = (await WebAssembly.instantiate(fs.readFileSync(new URL('./fmx.wasm', import.meta.url)), {})).instance.exports;
const cstr = p => { const b = new Uint8Array(m.memory.buffer, p); let s = ''; for (let i = 0; b[i]; i++) s += String.fromCharCode(b[i]); return s; };
const run = ms => { const n = m.rv_run(ms); return new Float32Array(m.memory.buffer, m.rv_audio(), n * 2).slice(); };
const dump = name => fs.writeFileSync(`${dir}/${name}.rgb565`, Buffer.from(new Uint16Array(m.memory.buffer, m.rv_fb(), 57600).slice().buffer));
const B = { FX: 2, SCL: 3, ENV: 4, LFO: 5, EDIT: 6, GLO: 7, HOME: 8, SAVE: 9, ARP: 10 };
const press = b => { m.rv_set_buttons(1 << b); run(20); m.rv_set_buttons(0); run(20); };
const turn = (e, d) => { m.rv_enc(e, d); run(30); };
const K1 = 2, K2 = 3, K3 = 4, K4 = 5;
const ok = (c, msg) => { console.log((c ? 'ok   ' : 'FAIL ') + msg); if (!c) process.exitCode = 1; };
const render = () => { m.rv_set_keys(1 << 7); const parts = []; for (let i = 0; i < 4; i++) parts.push(run(250)); m.rv_set_keys(0); run(400);
  const a = new Float32Array(parts.reduce((n, c) => n + c.length, 0)); let o = 0; for (const c of parts) { a.set(c, o); o += c.length; } return a; };
m.rv_boot(); run(100);
const nf = m.web_preset_factory();
ok(m.web_preset_count() === nf + 48, `list: ${nf} factory + 48 user`);

// 1. edit the SCREAMER: cutoff up; save it as U03 "MY SCREAM"
m.web_preset_load(7); run(50);
press(B.SCL); turn(K2, 20); run(50);
dump('edited');
const ref = cstr(m.web_sound_text());
press(B.SAVE); run(40); dump('save_open');
turn(K1, 2);                                // slot U01 -> U03
turn(K2, -20);                               // cursor to 1
const spell = 'MY SCREAM';
const CH = ' ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-.#+&';
for (let i = 0; i < 12; i++) {
  const want = CH.indexOf(i < spell.length ? spell[i] : ' ');
  turn(K3, -60); for (let j = 0; j < want; j++) turn(K3, 1);   // CHAR from SPACE up to the letter
  turn(K2, 1);
}
dump('save_named');
press(B.SAVE); run(40); dump('saved');
ok(cstr(m.web_preset_name(nf + 2)) === 'MY SCREAM', `U03 named "${cstr(m.web_preset_name(nf + 2))}"`);
ok(m.web_preset() === nf + 2, 'the saved sound is the current one');
ok(m.rv_store_len(2) > 1000, `slot of U03 holds ${m.rv_store_len(2)} bytes`);

// 2. another sound, then U03 back: the same audio
m.web_preset_load(0); run(50); m.web_preset_load(nf + 2); run(50);
let back = cstr(m.web_sound_text());
ok(back === ref && ref.length > 5000, `U03 loads back exactly as it was saved (${ref.split('\n').length} settings compared)`);
{ const a = render(); let pk = 0; for (const v of a) pk = Math.max(pk, Math.abs(v)); ok(pk > 0.01 && pk < 1, `and plays (peak ${pk.toFixed(2)})`); }

// 3. a reboot (the flash kept): still there, still the same
m.rv_boot(); run(100);
ok(cstr(m.web_preset_name(nf + 2)) === 'MY SCREAM', 'after a reboot U03 is still there');
m.web_preset_load(nf + 2); run(50); ok(cstr(m.web_sound_text()) === ref, 'and loads the same');

// 4. program change (omni): 4 -> UNISON LEAD; 17 -> U03
m.web_midi(0xC5, 4, 0); run(40); ok(m.web_preset() === 4, 'program change 4 on channel 6 (omni) -> ' + cstr(m.web_preset_name(m.web_preset())));
m.web_midi(0xC0, nf + 2, 0); run(40); ok(m.web_preset() === nf + 2, `program change ${nf + 2} -> U03`);
m.web_midi(0xC0, nf + 10, 0); run(40); ok(m.web_preset() === nf + 2, 'program change to an empty slot: nothing');

// 5. MIDI page: channel 10, preset CC 21
press(B.GLO); press(B.GLO); press(B.GLO); run(40);
ok(cstr(m.web_page_title()) === 'MIDI', 'GLOBAL 3: ' + cstr(m.web_page_title()));
turn(K1, 10); turn(K3, 21); run(40); dump('midi_page'); for (let i = 0; i < 8; i++) run(250);
m.web_midi(0xB0, 21, 6); run(40); ok(m.web_preset() === nf + 2, 'CC 21 on channel 1 (not ours): nothing');
m.web_midi(0xB9, 21, 6); run(40); ok(m.web_preset() === 6, 'CC 21 = 6 on channel 10 -> ' + cstr(m.web_preset_name(m.web_preset())));
m.web_midi(0xC9, 1, 0); run(40); ok(m.web_preset() === 1, 'program change 1 on channel 10 -> ' + cstr(m.web_preset_name(m.web_preset())));
ok(m.rv_prefs_len() === 4, 'MIDI settings kept apart (' + m.rv_prefs_len() + ' B)');
m.rv_boot(); run(100); m.web_midi(0xB0, 21, 3); run(40); ok(m.web_preset() !== 3, 'after a reboot channel 1 is still ignored'); m.web_midi(0xB9, 21, 3); run(40); ok(m.web_preset() === 3, 'and channel 10 CC 21 still picks the sound');

// 6. LFO points: LFO 1 SHAPE, move point 2, add points
m.web_preset_load(0); run(50);
press(B.HOME); press(B.LFO); press(B.LFO); run(40);
ok(cstr(m.web_page_title()) === 'LFO 1  SHAPE', cstr(m.web_page_title()));
turn(K1, 1); turn(K3, -30); turn(K4, 40); run(40); dump('lfo_shape');
m.rv_enc(1, 1); run(40); ok(cstr(m.web_page_title()) === 'LFO 1  POINTS', cstr(m.web_page_title()));
turn(K1, 3); turn(K2, 1); run(40); dump('lfo_points');
press(B.LFO); press(B.LFO); press(B.LFO); run(40);   // round to LFO 1
dump('lfo_wave_custom');
console.log('title after', cstr(m.web_page_title()));
