# CYD 4.3" Lava Lamp

Simulazione di una lava lamp a schermo intero per la **Sunton ESP32-4827S043C**
("Cheap Yellow Display" da 4.3" con ESP32-S3), montata in verticale.

La cera sale dal fondo in colonne che si staccano in gocce, le gocce si accumulano
schiacciate in alto e, raffreddandosi, ridiscendono e rientrano nel deposito.
La dinamica è stata calibrata misurando il movimento della cera in un
[video di una Mathmos Astro](https://www.youtube.com/watch?v=Ea8gSAVLQW0).

## Caratteristiche

- Schermo intero 272×480 (verticale), sfondo nero, cera con bagliore stretto
- Gocce "metaball" calcolate a metà risoluzione e interpolate
- Colori a 8 bit per canale convertiti in RGB565 con **dithering Bayer temporale** (niente bande)
- Fase di **riscaldamento** all'accensione (~40 s)
- 5 palette colori
- Circa **45 fps**: disegno diviso sui due core dell'ESP32-S3, triplo buffer in PSRAM
- Nessuna libreria esterna: display tramite `esp_lcd` (ESP-IDF), touch GT911 letto via I2C

## Hardware

| Componente | Dettaglio |
|---|---|
| Scheda | Sunton ESP32-4827S043**C** (touch capacitivo) |
| MCU | ESP32-S3 N16R8 (16 MB flash, 8 MB PSRAM octal) |
| Display | 4.3" 480×272, interfaccia RGB parallela 16 bit |
| Touch | GT911 (I2C, indirizzo 0x5D o 0x14) |
| USB | CH340 |

La versione **R** (touch resistivo XPT2046) non è supportata dal codice del touch;
l'animazione funziona comunque.

### Pin

| Segnale | GPIO |
|---|---|
| DE / VSYNC / HSYNC / PCLK | 40 / 41 / 39 / 42 |
| R0–R4 | 45, 48, 47, 21, 14 |
| G0–G5 | 5, 6, 7, 15, 16, 4 |
| B0–B4 | 8, 3, 46, 9, 1 |
| Retroilluminazione | 2 |
| Touch SDA / SCL / RST | 19 / 20 / 38 |

## Compilazione e caricamento

Serve [PlatformIO](https://platformio.org/) con la piattaforma
[pioarduino](https://github.com/pioarduino/platform-espressif32) (Arduino core 3.x / ESP-IDF 5.x).

```sh
pio run -t upload
pio device monitor
```

La porta seriale è impostata su `COM5` in `platformio.ini`: modificala
(`upload_port`, `monitor_port`) secondo il tuo sistema.

## Uso

| Gesto | Azione |
|---|---|
| Tocco breve | Palette successiva |
| Pressione lunga (> 1,2 s) | Ruota l'immagine di 180° (se la lampada appare capovolta) |

Palette e orientamento vengono salvati in NVS e ripristinati all'accensione.
Sul monitor seriale (115200 baud) ogni 5 secondi vengono stampati fps, tempi e numero di gocce.

## Parametri

In `src/main.cpp`:

| Costante | Effetto |
|---|---|
| `SPEED` | Velocità globale (1.0 = come nel video, 0.5 = metà) |
| `WARMUP_MS` | Durata del riscaldamento iniziale |
| `PALS[]` | Colori della cera (bordo e nucleo) |
| `shade()` | Bagliore (intensità `0.35f`, larghezza `sstep(0.6f, ...)`) |
| `spawnPlume()` | Dimensioni delle colonne e altezza a cui si staccano |

## Come funziona

1. **Simulazione**: le gocce libere hanno temperatura, galleggiamento e attrito; le colonne
   nascono dal deposito sul fondo, salgono, e la testa si stacca diventando una goccia calda.
2. **Campo**: ogni goccia contribuisce con un nucleo polinomiale a supporto compatto
   `(1 - d²/R²)²` su una griglia 137×241; le colonne sono tubi verticali ondeggianti.
3. **Disegno**: la griglia viene interpolata a piena risoluzione, il valore del campo indicizza
   una tabella di colori (per fasce di 8 righe), poi si applica il dithering e si scrive in RGB565.
   Ogni core disegna metà schermo.

## Licenza

[MIT](LICENSE)
