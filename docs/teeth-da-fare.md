# Teeth FM-1: note aperte

Segnalazioni da valutare (nessuna modifica fatta finora).

## 2026-12-15 (dopo test27)

1. **Filtro COMB sparito da entrambe le slot.** Da quando, non si sa.
   - Nel codice (fmx_ui.c, `N_FT`) COMB è ancora nell'elenco dei filtri del motore sottrattivo (FILTER 1 e 2).
   - Il motore granulare ha un elenco suo (`N_GFT`, 7 voci) senza ACID e senza COMB, per scelta
     (commento in proto.c: "no 303 and no comb").
   - Da chiarire: su quale motore e patch manca; e se manca anche col motore sottrattivo.
   - **Fatto in test28:** COMB aggiunto ai due filtri del granulare (NOTCH e 2 NOTCH restano). Costo misurato
     nell'emulatore a 230 MHz, filtro del granulare per campione: LP 24 688 cicli, COMB 693, NOTCH 1052,
     2 NOTCH 1640. Nessuna RAM in più (la linea del comb c'era già in ogni voce).
2. **Riverbero in autooscillazione.** Si innesca facilmente e diventa una drone machine: DAMP regola
   le frequenze del feedback. Sopra DAMP di circa 2,34 kHz l'oscillazione si ferma. Sotto questa soglia
   parte anche con DECAY al minimo.
   - È un effetto voluto: **va tenuto**. Ma va documentato, e forse reso controllabile (ad esempio un
     modo o un parametro a parte), senza togliere il comportamento attuale.

   - **Causa (verificata, proto.c `reverb_run`):** DAMP (passa-basso) e LOW CUT (passa-alto) sono dentro il loop,
     e il guadagno del loop viene alzato di `comp = 1 / (|LP(1 kHz)| * |HP(1 kHz)|)` perché DECAY valga a 1 kHz.
     Con DAMP basso il passa-basso a 1 kHz attenua molto, comp diventa grande (DAMP 500: x2,26), e sotto 1 kHz,
     dove il passa-basso lascia passare tutto, il guadagno del loop supera 1: il riverbero si autooscilla attorno
     alla zona dove LP e HP si incrociano (per questo DAMP sposta l'altezza e LOW CUT interagisce). L'oscillazione
     si ferma al fondo scala delle linee a 16 bit (`dl_q` satura): uscita wet circa 4 (x MIX), tosata.
   - Soglie misurate sul PC (riverbero vero, impulso, 24 s): DECAY 3,8 SIZE 1,2 LOW CUT 100: oscilla con DAMP
     sotto circa 2,0-2,2 kHz (sul dispositivo: 2,34). LOW CUT 400: sotto circa 1,0 kHz. DECAY 0,2 SIZE 1,0:
     mai. DECAY 0,2 SIZE 0,3: sotto circa 0,9 kHz (con DECAY al minimo decide SIZE: linee corte, perdita per giro
     piccola). Il delay ha DAMP e LOW CUT ma nessuna compensazione: per questo lì non succede.

## Ancora in sospeso dal piano CPU

- Voce divisa a pipeline fra i due core (servono le foto bench 2/6 di A e B, e il via libera
  a un blocco di latenza in più).
- Da decidere in A/B: oscillatori senza oversampling o filtro di riduzione più corto; saturazione
  SVF più economica.

## test29: POST FX (filtro dopo gli effetti)

- ROUTING (sottrattivo e granulare), quarta manopola POST FX: OFF / FILTER 1 / FILTER 2. Il filtro scelto esce dalle
  voci e gira una volta sola, stereo, dopo i due effetti (prima di EQ e clipper se vengono dopo).
- Segue la nota più recente (parafonico): le sue modulazioni, il suo accento; il cutoff in rampa sul blocco; il suo
  inviluppo riparte a ogni nuova nota. Senza note: le impostazioni della patch.
- Livello: il filtro lavora al livello delle voci (compensato il MASTER), perché la saturazione dei filtri dipende dal
  livello (senza compensazione lo stesso filtro suonava 3,6 dB più forte e diverso).
- Costo misurato (emulatore 230 MHz, una nota, LP 800 + 2 NOTCH, REVERB): core 1 da 50% a 81% con 2 NOTCH dopo gli
  effetti; il guard spegne gli effetti (FX OFF). Da misurare sul dispositivo con test29-misura-A/B. Con più note il costo
  relativo scende (una voce risparmia il filtro).
- Da fare: misura con 3-4 note (le note di setup partite insieme vengono tagliate dal guard: serve un altro metodo).
