# Il synth nell'emulatore (fork di Ravel)

Il firmware del synth gira sulla piattaforma simulata dell'FM-1 di Ravel (`host/host_core.c`), la stessa che Ravel usa per il suo emulatore nel browser. Il codice del synth è quello del firmware: cambia solo la piattaforma sotto.

## Cosa c'è

```
firmware/app/fmx/fmx_app.c     l'app: stessi punti d'ingresso di ravel_app.c (ravel_start, rv_render, ui_frame, ui_input_only)
firmware/app/fmx/fmx_synth.c   il motore in tempo reale: note, voci, AGE, nastro, catena effetti
firmware/app/fmx/proto.c       il prototipo PC, incluso così com'è (test e main restano, non usati)
firmware/app/fmx/fmx_ui.c      le pagine, i controlli, i preset, il pattern di prova
firmware/app/fmx/fmx_voice_sample.h   il campione di voce (32 kHz, 16 bit) per il granulare
firmware/app/gui/              l'interfaccia grafica (pannello, knob, ruggine)
web/fmx/                       emulatore: glue WebAssembly, pagina, libreria C minima, build
```

## Costruire

```
sh web/fmx/build.sh            # web/fmx/fmx.wasm (serve clang con target wasm32 e wasm-ld)
python3 web/fmx/bundle.py      # build/web/teeth-emulator.html, un file solo
node web/fmx/test.mjs out/     # controlli senza browser: pagine, preset, tempi
```

Non servono emscripten né wasi: `web/fmx/libc` contiene la memoria, le stringhe, `snprintf` e le funzioni matematiche (in float ricavate dal double, entro 1 ulp). L'uscita del build WebAssembly coincide con quella del prototipo compilato con gcc e glibc (−130 dB di differenza su suoni non caotici).

## Comandi

| Controllo | Funzione |
|---|---|
| ALGO | tutte le pagine in ordine |
| SELECT | le file della pagina: dalla fila in alto a quella in basso, poi alla seconda fila (e alla sua parte bassa) e ritorno; a ogni cambio di pagina si riparte dalla prima |
| KNOB 1–4 | i quattro controlli della pagina |
| PRESET | i suoni |
| EDIT | oscillatori (o grani, con il motore granulare) |
| SCL | filtri, routing, drive |
| ENV / LFO | inviluppi / LFO |
| ARP | matrice di modulazione |
| FX | effetti, catena, EQ, clipper |
| GLO | macro e AGE, voci e tempo, MIDI e mappa CC |
| HOME | prima pagina (sulla pagina SAVE: esce senza salvare) |
| SAVE | apre la pagina di salvataggio: SLOT (U01–U48), CURSOR e CHAR per il nome; SAVE di nuovo salva |
| PLAY | pattern di prova (16 step, accenti e slide) con il suono corrente |
| SEQ | tutto spento |
| OCT− / OCT+ | ottava |
| REC (tenuto) + un knob | CC learn: il controllo aspetta un CC (nell'emulatore anche Shift o R) |

Il pulsante di una sezione premuto di nuovo passa alla pagina successiva della sezione.

## Suoni salvati e MIDI

Un suono salvato è un testo, un parametro per riga (`nome=valore`, i float come i loro 32 bit in esadecimale), in uno dei 48 slot progetto dello storage di Ravel. I parametri si trovano per nome (`fmx_fields.h`, generato da `tools/fmx/gen_fields.py` a partire dalle struct di proto.c): se il synth guadagna o perde un parametro, i suoni vecchi si caricano lo stesso, e ciò che manca prende il valore di INIT. Dopo ogni modifica alle struct va rilanciato il generatore.

Numeri di programma: 0–14 i suoni di fabbrica, 15–62 U01–U48. Li richiamano il Program Change e, se impostato, un CC (il valore del CC è il numero del suono). In GLOBAL → MIDI: canale (OMNI o 1–16), Program Change on/off, il CC dei preset. Un programma uguale a quello in uso viene ignorato (le modifiche non si perdono quando il Digitakt rimanda lo stesso numero a ogni cambio di pattern).

Nell'emulatore i suoni restano nel browser; *Export sounds* e *Import* li portano in un file.

## Pagine su più file

Ogni pagina ha una fila di quattro controlli in alto e, al posto del disegno, può averne una in basso; alcune hanno anche una seconda fila che prende il posto di quella in alto (il titolo della sezione mostra 1/2 o 2/2). SELECT passa dalla fila in alto a quella in basso, poi alla seconda fila e alla sua parte bassa; `>` nel titolo indica su quale parte lavorano i knob. L'ordine è in `pages_arrange()` (fmx_ui.c): un titolo con `+` è la seconda fila della pagina prima, uno con `_` è la sua fila in basso.

Una fila in basso può essere solo disegnata: nessun knob o interruttore, i knob la cambiano e il disegno la mostra (il valore compare per un momento nell'intestazione). Sono così:

- FILTERS (e G FILTERS): in alto il tipo di FILTER 1, FILTER 2 e DRIVE; in basso ROUTING: POSITION della distorsione (prima o dopo entrambi i filtri; in serie anche fra i due), ROUTE (serie / parallelo) e ORDER (F1 > F2 o F2 > F1).
- EFFECTS: in alto FX 1, FX 2, EQ e CLIP; in basso CHAIN: POSITION (EQ e CLIP prima o dopo entrambi gli effetti, nei sei ordini possibili), ROUTE (serie / parallelo) e ORDER (FX1 > FX2 o FX2 > FX1).
- GRAIN: in basso SAMPLE, la forma d'onda del campione scelto con la posizione di lettura.

Le pagine dei filtri hanno TYPE, CUTOFF e RESO in alto e in basso i controlli del tipo scelto (ACCENT e HP per ACID, SLOPE, WIDTH, SPREAD, RATIO, LEVEL 2, RING, MODE, DAMP). ENV MOD, DRIVE e DECAY dei filtri non hanno più un controllo: i suoni salvati e i preset li tengono, INIT parte senza inviluppo sul filtro. La pagina DRIVE ha TYPE, DRIVE, MIX e CHAR in alto, 2X OS in basso; i bilanciamenti verso il filtro 2 sono in TO F2.

Una fila senza controlli (per esempio quella di FX 2 con TYPE su OFF) non viene offerta, e nemmeno quelle di un modulo spento. Una pagina che resta senza file sparisce dal giro di ALGO. Il conteggio nell'intestazione segue.

## 2 > 1 MOD

FM, AM e RM sono tre modi alternativi: MODE sceglie quale, AMOUNT ne regola la profondità (gli altri due restano a 0). Cambiando modo la profondità resta dove punta il knob. Un suono salvato prima con più modi insieme si carica tenendo quello del suo modo (o il primo che ha una profondità).

## Macro

GLOBAL, prima pagina: MACRO 1–4. Sono sorgenti della matrice (MACRO 1–4 in SOURCE), da 0 a 1, e fanno parte del suono (si salvano con lui). Il simbolo le mostra come pulsanti luminosi rettangolari: la luce gialla sale dal basso fino al valore della macro; sotto, dove va ciascuna. Si possono legare a un CC come ogni altro controllo.

## CC sui parametri

Qualsiasi controllo di una pagina può seguire un CC. Si tiene REC e si gira il suo knob: nell'intestazione compare LEARN e REC lampeggia. Il primo CC che arriva prende quel controllo. Se invece, mentre aspetta, si preme REC da solo, il controllo perde il suo CC. Un CC guida un solo controllo e un controllo ha un solo CC. Il valore copre tutto il campo del controllo: i selettori a scatti, i pulsanti accesi da 64 in su.

La mappa è del synth, non dei suoni. Sta nella flash (lo slot del banco A) come testo `CC=titolo pagina|variante|controllo`, quindi resta valida anche se le pagine cambiano ordine. GLOBAL → CC MAP la elenca e permette di cambiare il numero di un CC; sotto lo 0 la voce si cancella. Finché non la si tocca, vale una mappa di partenza: 74 cutoff, 71 risonanza (filtro 1); 73 attack, 75 decay, 70 sustain, 72 release (ENV 1); 17 drive, 18 AGE, 19 rate LFO 1, 20 FM, 21 glide, 7 master. Il CC dei preset, se impostato, ha la precedenza; 120 e 123 spengono sempre le note.

## LFO: i punti

LFO → pagine SHAPE e POINTS: POINT sceglie il punto (segnato sulla forma), X Y CURVE lo spostano, POINTS ne aggiunge (al centro del tratto più lungo, sulla curva) o toglie quello scelto (da 2 a 8), SMOOTH rende il tratto che parte dal punto una mezza cosinusoide. Ogni modifica rende la forma CUSTOM; CUSTOM è anche nella lista WAVE e riprende l'ultima forma.

## Cosa manca

- Cancellare un suono salvato (per ora si sovrascrive).
- Il build per l'FM-1: il codice è pronto per la stessa struttura, ma il motore del prototipo è in float e calcola molto (vedi sotto).

## Carico

Con tre note tenute, nel browser il suono più pesante (GRAIN DRONE, GLITCH PERC) chiede circa un terzo del tempo reale su un core da PC. Sull'FM-1 (360 MHz) questo non basta. Prima del firmware vero servono l'ottimizzazione dell'oversampling già in programma e altre riduzioni.

Sull'FM-1 le voci si dividono fra i due core secondo il carico misurato (il secondo ha anche gli effetti), e passano da un core all'altro mentre suonano quando uno resta indietro di più di una voce. Quando il processore non ce la fa, la guardia alleggerisce il suono un passo alla volta, con 40 ms fra un passo e l'altro, prima di togliere una nota: meno grani insieme (fino a 4 per voce, quelli in più sfumano in 6 ms), il 2X della distorsione spento (la latenza resta la stessa), gli oscillatori a 1X, una voce di unison in meno (fino a 2 con più note, fino a 1 con una nota sola). Quando c'è di nuovo spazio rimette tutto, in ordine inverso, un passo ogni quarto di secondo; dopo ogni sovraccarico aspetta più a lungo. Così anche una voce sola troppo pesante per un core (unison 5, oscillatori a 4X o 8X, due filtri, una distorsione a 2X: fino al 170% di un core nell'emulatore) scende sotto l'80% invece di tenere occupato il processore.
