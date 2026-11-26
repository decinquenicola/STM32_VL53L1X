
/* Progetto LiDAR - Laboratorio di Automazione
 * Universita Politecnica delle Marche
 *
 * Inserire questo file in Core/Src/LiDAR.c
 * insieme ai file "VL53L1X_api.c" e "vl53l1_platform.c" */

#include "LiDAR.h"

// Parametri funzionali dei sensori VL53L1X

#define LIDAR_DEFAULT_ADDR 0x29
#define LIDAR_TIMEOUT_MS 45
#define LIDAR_TIMING_BUDGET 15
#define LIDAR_INTER_MEASUREMENT 30
#define LIDAR_MODE 1

int16_t init_and_set_address(uint16_t oldAddr, uint16_t newAddr);
int16_t LiDAR_Measure(uint16_t addr);

// Funzione per accendere 1 sensore con i parametri desiderati. Spiegazione dei parametri:
/************************************************************
 * DISTANCE MODE
 *
 * 1 = SHORT mode
 *     - Range tipico: fino a ~1.3 m
 *     - Maggiore immunità alla luce ambientale
 *     - Maggiore velocità
 *     - Consigliato per robotica indoor / sensori ravvicinati
 *
 * 2 = LONG mode
 *     - Range tipico: fino a ~4 m
 *     - Maggiore sensibilità
 *     - Più suscettibile a luce ambientale
 *     - Consigliato per massima distanza
 ************************************************************
 * TIMING BUDGET (ms)
 *
 * Tempo di integrazione della misura.
 * Valori ammessi: 15, 20, 33, 50, 100, 200, 500
 *
 * Più alto ->
 *   + Migliore precisione
 *   + Migliore stabilità
 *   - Frequenza di misura più bassa
 *
 * Più basso ->
 *   + Maggiore frequenza
 *   - Maggiore rumore
 ************************************************************
 * INTER-MEASUREMENT PERIOD (ms)
 *
 * Tempo tra due misure consecutive.
 *
 * VINCOLO FONDAMENTALE:
 *   InterMeasurement >= TimingBudget
 *
 * Frequenza approssimativa:
 *   f ≈ 1000 / InterMeasurement
 *
 ************************************************************/
VL53L1X_ERROR LiDAR_Start(uint16_t addr)
{
    VL53L1X_ERROR status = 0;

    // Ritorna un codice di errore se una delle impostazioni non va a buon fine

    status = VL53L1X_SensorInit(addr);
    if (status != 0) return status;

    status = VL53L1X_SetDistanceMode(addr, LIDAR_MODE);
    if (status != 0) return status;

    status = VL53L1X_SetTimingBudgetInMs(addr, LIDAR_TIMING_BUDGET);
    if (status != 0) return status;

    status = VL53L1X_SetInterMeasurementInMs(addr, LIDAR_INTER_MEASUREMENT);
    if (status != 0) return status;

    status = VL53L1X_StartRanging(addr);
    return status;
}

// Funzione per il controllo della correttezza degli indirizzi assegnati
static int check_addresses(int num, uint8_t* sensor_addr)
{
    for(int i = 0; i < num; i++)
    {
        // Controllo validità range I2C 7-bit
        if(sensor_addr[i] < 0x08 || sensor_addr[i] > 0x77)
            return 1;

        // Controllo duplicati
        for(int j = i + 1; j < num; j++)
        {
            if(sensor_addr[i] == sensor_addr[j])
                return 1;
        }
    }
    return LIDAR_OK;
}

// Funzione per inizializzare i sensori sui pin assegnati e con gli indirizzi passati alla funzione
int16_t LiDAR_Boot(int num, GPIO_TypeDef** LIDAR_PORTS, uint16_t* LIDAR_PINS, uint8_t* sensor_addr){
	if(num > 0 && LIDAR_PORTS != NULL && LIDAR_PINS != NULL && sensor_addr != NULL){

		// Controllo validità indirizzi
		if(check_addresses(num, sensor_addr) != 0)
		{
			return LIDAR_ERR_INVALID_ADDR;
		}

		// Sequenza spegnimento di tutti i pin XSHUT
		for(int i = 0; i < num; i++){
			HAL_GPIO_WritePin(LIDAR_PORTS[i], LIDAR_PINS[i], GPIO_PIN_RESET);
		}

		HAL_Delay(50);

		// Sequenza di accensione e indirizzamento di un sensore alla volta
		for(int i = 0; i < num; i++){
			HAL_GPIO_WritePin(LIDAR_PORTS[i], LIDAR_PINS[i], GPIO_PIN_SET);
			HAL_Delay(5);
		    uint16_t addr = sensor_addr[i] << 1;
			if(init_and_set_address((LIDAR_DEFAULT_ADDR << 1), addr) != 0){
				return LIDAR_ERR_INIT + 1 + i;
			}
			else
			{
				if (LiDAR_Start(addr) != 0)
				{
				    return LIDAR_ERR_START + 1 + i;
				}
			}
		}
		return LIDAR_OK;
	}
	else{
		return LIDAR_ERR_PARAM_BOOT;
	}
}

// Funzione per la scrittura delle misurazioni su array del buffer
int16_t LiDAR_Cycle(int num, int16_t* readingsBuffer, uint8_t* sensor_addr){
    if (num > 0 && readingsBuffer != NULL && sensor_addr != NULL){
		for(int i = 0; i < num; i++){
		    uint8_t ready = 0;
		    uint16_t addr = sensor_addr[i] << 1;
			uint32_t start = HAL_GetTick();
		    VL53L1X_ERROR status = 0;

		    // Controllo prontezza del sensore per la misurazione
			do {
			    status = VL53L1X_CheckForDataReady(addr, &ready);
			    if (status != 0) break;
			} while (!ready && (HAL_GetTick() - start < LIDAR_TIMEOUT_MS));

			// Restituzione errore se sensore non risponde
			if (!ready || status != 0)
			{
			    readingsBuffer[i] = LIDAR_ERR_TIMEOUT;
			    continue;
			}
			readingsBuffer[i] = LiDAR_Measure(addr);
		}
		return LIDAR_OK;
    }
    else{
    	return LIDAR_ERR_PARAM_CYCLE;
    }
}

// Funzione per effettuare una singola misurazione su 1 sensore utilizzando il suo indirizzo I2C
int16_t LiDAR_Measure(uint16_t addr){
    VL53L1X_ERROR status = 0;
    uint16_t distance = 0;
    uint8_t rangeStatus = 0;

    // Ritorna un codice di errore se una delle operazioni non va a buon fine
    status = VL53L1X_GetDistance(addr, &distance);
    if (status != 0)
    {
        return LIDAR_ERR_GET_DISTANCE;
    }
    status = VL53L1X_GetRangeStatus(addr, &rangeStatus);
    if (status != 0)
    {
        return LIDAR_ERR_RANGE_STATUS;
    }
    if (rangeStatus != 0)
    {
        return LIDAR_ERR_INVALID_MEASURE;
    }
    status = VL53L1X_ClearInterrupt(addr);
    if (status != 0)
    {
        return LIDAR_ERR_CLEAR_INTERRUPT;
    }
    return (int16_t)distance;
}

// Funzione per cambiare indirizzo I2C ad 1 sensore
int16_t init_and_set_address(uint16_t oldAddr, uint16_t newAddr)
{
    VL53L1X_ERROR status = 0;
    uint8_t booted = 0;
    uint32_t timeout = 100;

    // Avvio del sensore con controllo timeout
    do {
        HAL_Delay(2);
        status = VL53L1X_BootState(oldAddr, &booted);
    } while ((booted == 0) && (timeout-- > 0));
    if (booted == 0){
        return LIDAR_ERR_TIMEOUT; // Timeout
    }

    // Cambio dell'indirizzo se inizializzazione andata a buon fine
    status = VL53L1X_SensorInit(oldAddr);
    if (status != 0) return status;
    status = VL53L1X_SetI2CAddress(oldAddr, newAddr);
    return status;
}
