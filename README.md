# STM32 Multi-LiDAR Library (VL53L1X)

Libreria in linguaggio C per la gestione di più sensori Time-of-Flight **VL53L1X** collegati su un unico bus I2C condiviso con microcontrollori **STM32**.

Il progetto è stato realizzato per il corso di *Laboratorio di Automazione* (Corso di Laurea in Ingegneria Informatica e dell'Automazione, Università Politecnica delle Marche, A.A. 2025-2026) e testato su scheda **STM32 NUCLEO-144 H755ZI-Q**.

## Panoramica

Tutti i sensori VL53L1X condividono di fabbrica lo stesso indirizzo I2C di default (`0x29`). Per utilizzarne più di uno sullo stesso bus fisico senza conflitti, la libreria sfrutta i pin `XSHUT` dei singoli sensori: all'avvio li disabilita tutti e li riaccende uno alla volta, assegnando a ciascuno un indirizzo I2C univoco a 7 bit (compreso tra `0x08` e `0x77`) prima di avviarne il ranging continuo.

La libreria funge da wrapper sopra l'STM32 HAL e il driver ufficiale ST per VL53L1X, esponendo due funzioni principali (`LiDAR_Boot` e `LiDAR_Cycle`) per semplificare l'integrazione nel codice applicativo.

## Struttura del repository

```text
.
├── Inc/    # File header della libreria (LiDAR.h) e dei driver VL53L1X
└── Src/    # File sorgente della libreria (LiDAR.c) e dei driver VL53L1X
```

## Requisiti hardware e collegamenti

I sensori condividono alimentazione, massa e linee I2C, mentre ciascun pin `XSHUT` deve essere collegato a un pin `GPIO_Output` dedicato sulla scheda.

| STM32 NUCLEO-H755ZI-Q | VL53L1X | Note |
| :--- | :--- | :--- |
| `3V3` | `VIN` | Bus condiviso |
| `GND` | `GND` | Bus condiviso |
| `D14` (`PB9`) | `SDA` | Bus I2C1 condiviso |
| `D15` (`PB8`) | `SCL` | Bus I2C1 condiviso |
| Pin `GPIO_Output` dedicato | `XSHUT` | Un pin indipendente per ogni sensore |

## Installazione e configurazione (STM32CubeIDE)

1. **Configurazione periferiche (`.ioc` / STM32CubeMX):**
   - Abilitare `I2C1` (pin `PB8` come `I2C1_SCL` e `PB9` come `I2C1_SDA`) impostando la modalità su **Fast Mode (400 kHz)**.
   - Configurare un pin `GPIO_Output` per ogni pin `XSHUT` collegato.
   - Salvare il file `.ioc` per generare il codice base.

2. **Importazione dei file della libreria:**
   - Copiare il contenuto della cartella `Inc/` nella directory `Core/Inc/` (o `CM7/Core/Inc/` per schede dual-core come la H755ZI-Q) del proprio progetto STM32CubeIDE.
   - Copiare il contenuto della cartella `Src/` nella directory `Core/Src/` (o `CM7/Core/Src/`).

3. **Inclusione nel progetto:**
   Includere l'header nel proprio `main.c`:
   ```c
   #include "LiDAR.h"
   ```

## Parametri di configurazione

I parametri operativi dei sensori sono definiti tramite macro in testa al file `Src/LiDAR.c`:

| Macro | Valore default | Valori ammessi | Descrizione |
| :--- | :--- | :--- | :--- |
| `LIDAR_DEFAULT_ADDR` | `0x29` | `0x29` | Indirizzo I2C 7-bit di fabbrica usato durante il boot |
| `LIDAR_TIMEOUT_MS` | `45` | Intero positivo (ms) | Tempo massimo di attesa in polling per la prontezza del dato |
| `LIDAR_TIMING_BUDGET` | `15` | `15, 20, 33, 50, 100, 200, 500` (ms) | Tempo di integrazione della singola misura |
| `LIDAR_INTER_MEASUREMENT` | `30` | Intero positivo (ms) | Intervallo tra due misure consecutive (deve essere `>= LIDAR_TIMING_BUDGET`) |
| `LIDAR_MODE` | `1` | `1` (SHORT), `2` (LONG) | `SHORT`: fino a ~1.3 m (maggiore immunità alla luce); `LONG`: fino a ~4 m |

## Utilizzo

L'utilizzo della libreria si articola in due fasi: l'inizializzazione iniziale tramite `LiDAR_Boot()` e l'acquisizione periodica (o on-demand) delle distanze tramite `LiDAR_Cycle()`.

### Esempio minimo (`main.c`)

```c
#include "main.h"
#include "LiDAR.h"
#include <stdio.h>

/* Definizione porte e pin XSHUT per 3 sensori */
GPIO_TypeDef* LIDAR_PORTS[3] = {GPIOA, GPIOC, GPIOC};
uint16_t      LIDAR_PINS[3]  = {GPIO_PIN_3, GPIO_PIN_0, GPIO_PIN_3};

/* Indirizzi I2C 7-bit univoci da assegnare ai sensori (range 0x08 - 0x77) */
uint8_t sensor_addr[3] = {0x30, 0x31, 0x32};

/* Buffer per le misurazioni in millimetri */
int16_t d[3] = {0};

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();

    /* 1. Inizializzazione sequenziale e assegnazione indirizzi */
    int16_t boot = LiDAR_Boot(3, LIDAR_PORTS, LIDAR_PINS, sensor_addr);
    while (boot != LIDAR_OK) {
        printf("Errore inizializzazione LiDAR: %d\r\n", boot);
        HAL_Delay(500);
        boot = LiDAR_Boot(3, LIDAR_PORTS, LIDAR_PINS, sensor_addr);
    }

    printf("Sensori inizializzati correttamente.\r\n");

    /* 2. Ciclo di lettura */
    while (1) {
        if (LiDAR_Cycle(3, d, sensor_addr) == LIDAR_OK) {
            printf("D1: %d mm | D2: %d mm | D3: %d mm\r\n", d[0], d[1], d[2]);
        }
        HAL_Delay(100);
    }
}
```

## Codici di errore

I codici di stato sono definiti nell'enum `LIDAR_STATUS` all'interno di `Inc/LiDAR.h`.

### Valori di ritorno delle funzioni

| Codice | Macro | Significato |
| :--- | :--- | :--- |
| `0` | `LIDAR_OK` | Operazione completata senza errori |
| `100` | `LIDAR_ERR_PARAM_BOOT` | Parametri non validi passati a `LiDAR_Boot` (`num <= 0` o puntatori `NULL`) |
| `200 + i` | `LIDAR_ERR_INIT + i` | Errore di inizializzazione o cambio indirizzo sul sensore `i` (1-based) |
| `300 + i` | `LIDAR_ERR_START + i` | Errore di configurazione o avvio ranging sul sensore `i` (1-based) |
| `400` | `LIDAR_ERR_INVALID_ADDR` | Uno o più indirizzi I2C fuori range (`0x08`–`0x77`) oppure duplicati |
| `500` | `LIDAR_ERR_PARAM_CYCLE` | Parametri non validi passati a `LiDAR_Cycle` (`num <= 0` o puntatori `NULL`) |

### Codici di errore nel buffer delle misure (`readingsBuffer`)

In caso di lettura valida, l'elemento del buffer contiene la distanza in millimetri (`>= 0`). In caso di anomalia sul singolo sensore, viene scritto uno dei seguenti valori negativi:

| Valore | Macro | Significato |
| :--- | :--- | :--- |
| `-1` | `LIDAR_ERR_TIMEOUT` | Timeout superato in attesa del dato dal sensore |
| `-2` | `LIDAR_ERR_GET_DISTANCE` | Errore nella chiamata `VL53L1X_GetDistance` |
| `-3` | `LIDAR_ERR_CLEAR_INTERRUPT` | Errore nella chiamata `VL53L1X_ClearInterrupt` |
| `-4` | `LIDAR_ERR_RANGE_STATUS` | Errore nella lettura dello stato di ranging (`VL53L1X_GetRangeStatus`) |
| `-5` | `LIDAR_ERR_INVALID_MEASURE` | Misurazione non valida o target fuori portata |

## Note e limitazioni note

- **Numero massimo di sensori:** l'indirizzamento I2C a 7 bit consente teoricamente fino a 127 dispositivi sullo stesso bus; nella pratica il limite è determinato dalla capacità parassita del bus (max 400 pF secondo specifica I2C), dalle resistenze di pull-up e dal numero di pin GPIO disponibili per `XSHUT`.
- **Perdita di alimentazione a runtime:** se un sensore viene disconnesso solo dalle linee SDA/SCL mantiene il proprio indirizzo e riprende a funzionare appena ricollegato. Se invece perde l'alimentazione, al riavvio torna all'indirizzo di default `0x29` e richiede una nuova chiamata a `LiDAR_Boot()`.

## Autori

- Nicola Giorgio De Cinque
- Costantino Di Pietrantonio
- Letizia Lucrezia Mulieri
- Lorenzo Rossetti

## License

The library code (`LiDAR.c`, `LiDAR.h`, `vl53l1_platform.*`) is released under the MIT License, see `LICENSE`.
`VL53L1X_api.c` and `VL53L1X_api.h` are part of the STMicroelectronics VL53L1X Ultra Lite Driver and are used under the BSD 3-Clause License, as stated in their headers.
