# Teeth FM-1: note aperte

Segnalazioni da valutare (nessuna modifica fatta finora).

## 2026-12-15 (dopo test27)

1. **Filtro COMB sparito da entrambe le slot.** Da quando, non si sa.
   - Nel codice (fmx_ui.c, `N_FT`) COMB è ancora nell'elenco dei filtri del motore sottrattivo (FILTER 1 e 2).
   - Il motore granulare ha un elenco suo (`N_GFT`, 7 voci) senza ACID e senza COMB, per scelta
     (commento in proto.c: "no 303 and no comb").
   - Da chiarire: su quale motore e patch manca; e se manca anche col motore sottrattivo.
2. **Riverbero in autooscillazione.** Si innesca facilmente e diventa una drone machine: DAMP regola
   le frequenze del feedback. Sopra DAMP di circa 2,34 kHz l'oscillazione si ferma. Sotto questa soglia
   parte anche con DECAY al minimo.
   - È un effetto voluto: **va tenuto**. Ma va documentato, e forse reso controllabile (ad esempio un
     modo o un parametro a parte), senza togliere il comportamento attuale.

## Ancora in sospeso dal piano CPU

- Voce divisa a pipeline fra i due core (servono le foto bench 2/6 di A e B, e il via libera
  a un blocco di latenza in più).
- Da decidere in A/B: oscillatori senza oversampling o filtro di riduzione più corto; saturazione
  SVF più economica.
