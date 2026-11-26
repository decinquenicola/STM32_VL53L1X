
/* Progetto LiDAR - Laboratorio di Automazione
 * Universita Politecnica delle Marche
 *
 * Inserire questo file in Core/Inc/LiDAR.h
 * insieme ai file "VL53L1X_api.h" e "vl53l1_platform.h" */

#ifndef INC_LIDAR_H_
#define INC_LIDAR_H_

#include "main.h"
#include "VL53L1X_api.h"

// Sheet codici di errore per debugging e risoluzione dei problemi:
typedef enum {

	// Fare riferimento alla documentazione per la spiegazione dettagliata dei singoli codici

    LIDAR_OK = 0,

	// Valori di ritorno funzione LiDAR_Boot
    LIDAR_ERR_PARAM_BOOT = 100,
	LIDAR_ERR_INIT = 200, // --> 20* dove * indica numero del sensore (1,2,3...)
    LIDAR_ERR_START = 300, // --> 30* dove * indica numero del sensore (1,2,3...)
	LIDAR_ERR_INVALID_ADDR = 400,

	// Valori di ritorno funzione LiDAR_Cycle
	LIDAR_ERR_PARAM_CYCLE = 500,

	// Valori di errore stampati nel buffer misurazioni
    LIDAR_ERR_TIMEOUT = -1,
    LIDAR_ERR_GET_DISTANCE = -2,
    LIDAR_ERR_CLEAR_INTERRUPT = -3,
    LIDAR_ERR_RANGE_STATUS = -4,
    LIDAR_ERR_INVALID_MEASURE = -5

} LIDAR_STATUS;


// INTERFACCIA COMPLETA (2 FUNZIONI):


// INIZIALIZZAZIONE SENSORI ED ASSEGNAZIONE INDIRIZZI I2C
/*
 * Parametri:
 * num = numero di sensori collegati, deve corrispondere alle dimensioni degli array LIDAR_PORTS e LIDAR_PINS
 * LIDAR_PORTS = array contenente le porte utilizzate per il collegamento dei pin "XSHUT"
 * LIDAR_PINS = array contenente i pin utilizzati per i medesimi
 * sensor_addr = array contenente gli indirizzi desiderati, corrispondono all'ordine dei pin!
 *
 * Valori di ritorno:
 * 0 se OK, codici di errore definiti in LIDAR_STATUS altrimenti
 */
int16_t LiDAR_Boot(int num, GPIO_TypeDef** LIDAR_PORTS, uint16_t* LIDAR_PINS, uint8_t* sensor_addr);


// INTERROGAZIONE SENSORI AGLI INDIRIZZI RICHIESTI E STAMPA MISURAZIONE
/*
 * Parametri:
 * num = numero di sensori collegati, deve corrispondere alle dimensioni dell'array readingsBuffer
 * readingsBuffer = array utilizzato come buffer per contenere le misurazioni effettuate
 * sensor_addr = array contenente gli indirizzi interrogati, la stampa avverà secondo il loro ordine!
 *
 * Valori di ritorno:
 * 0 se OK, codici di errore definiti in LIDAR_STATUS altrimenti
 */
int16_t LiDAR_Cycle(int num, int16_t* readingsBuffer, uint8_t* sensor_addr);

#endif
/* INC_LIDAR_H_ */
