/**
 * robkit_sensors.h - Lettura in polling dei sensori della STEVAL-ROBKIT1-1 (STM32H725IG)
 *   - LSM6DSV16BX (accelerometro + giroscopio) su I2C1 (PB6 SCL, PB7 SDA), chip select = PD1
 *   - LIS2MDL     (magnetometro)               su I2C1,                   chip select = PB4
 * I chip select vanno tenuti ALTI per abilitare l'I2C: li imposta robkit_sensors_start_initialization().
 *
 * Solo interi, nessuna attesa bloccante (niente HAL_Delay): l'inizializzazione
 * e' una macchina a stati che avanza a ogni chiamata di robkit_sensors_continue_initialization().
 */
#ifndef ROBKIT_SENSORS_H
#define ROBKIT_SENSORS_H

#include <stdint.h>
#include "stm32h7xx_hal.h"
#include "orientation_filter.h"

#define ROBKIT_SENSORS_I2C_TIMEOUT_MILLISECONDS        ((uint32_t)5)
/* Tempo massimo concesso a ogni fase dell'inizializzazione prima di dichiarare errore */
#define ROBKIT_SENSORS_INITIALIZATION_STEP_TIMEOUT_MICROSECONDS ((uint32_t)200000)

/*
 * Dagli assi dei chip agli assi del robot: X = avanti, Y = sinistra, Z = alto.
 * I due chip sono montati con orientamenti diversi, e il filtro funziona solo se
 * tutte le misure parlano degli stessi assi.
 *  - IMU: X punta verso il retro del robot e Y verso destra, quindi mezzo giro
 *    attorno alla verticale: X e Y cambiano segno.
 *  - Magnetometro: solo X cambia segno.
 * Valori ricavati da una registrazione sulla STEVAL-ROBKIT1 vera, ruotata in tutte
 * le direzioni. "Avanti" e' il lato che si alza quando l'X dell'IMU va in basso.
 * Per un'altra scheda si possono ridefinire le macro nelle opzioni del compilatore.
 */
#ifndef IMU_AXIS_REMAP
#define IMU_AXIS_REMAP(output, raw_x, raw_y, raw_z) \
    do { (output)->x = -(raw_x); (output)->y = -(raw_y); (output)->z = (raw_z); } while (0)
#endif
#ifndef MAGNETOMETER_AXIS_REMAP
#define MAGNETOMETER_AXIS_REMAP(output, raw_x, raw_y, raw_z) \
    do { (output)->x = -(raw_x); (output)->y = (raw_y); (output)->z = (raw_z); } while (0)
#endif

typedef enum {
    ROBKIT_SENSORS_OK = 0,
    ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS,
    ROBKIT_SENSORS_IMU_NOT_FOUND,
    ROBKIT_SENSORS_MAGNETOMETER_NOT_FOUND,
    ROBKIT_SENSORS_IMU_READ_ERROR,
    ROBKIT_SENSORS_MAGNETOMETER_READ_ERROR
} robkit_sensors_status_t;

/* Tutte le misure sono gia' negli assi del robot */
typedef struct {
    vector3_t acceleration_micro_g;                       /* 1 g = 1000000 */
    vector3_t angular_rate_microdegrees_per_second;       /* 1 grado/s = 1000000 */
    vector3_t magnetic_field_microgauss;                  /* 1 gauss = 1000000 */
} robkit_sensor_sample_t;

/**
 * Avvia l'inizializzazione: porta alti i chip select e prepara la macchina a stati.
 * Non comunica ancora con i sensori e ritorna subito.
 * i2c_handle: handle di I2C1 generato da CubeMX (&hi2c1).
 */
void robkit_sensors_start_initialization(I2C_HandleTypeDef *i2c_handle);

/**
 * Fa avanzare l'inizializzazione di un passo. Da chiamare periodicamente finche'
 * ritorna ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS.
 * elapsed_microseconds: tempo trascorso dalla chiamata precedente (serve per i timeout).
 * Ritorna ROBKIT_SENSORS_OK quando i sensori sono pronti, oppure un codice di errore.
 */
robkit_sensors_status_t robkit_sensors_continue_initialization(uint32_t elapsed_microseconds);

/** Legge in polling accelerometro, giroscopio e magnetometro (solo dopo ROBKIT_SENSORS_OK). */
robkit_sensors_status_t robkit_sensors_read(robkit_sensor_sample_t *sample);

#endif /* ROBKIT_SENSORS_H */
