/**
 * robkit_orientation.h - API in polling: sensori della ROBKIT1 + filtro di orientamento.
 * Solo interi, nessuna attesa bloccante (niente HAL_Delay).
 *
 * Uso:
 *   robkit_orientation_start(&hi2c1);             // una volta, ritorna subito
 *   ogni periodo (es. 10 ms):
 *     robkit_orientation_update();                // il tempo trascorso lo misura la libreria
 *     robkit_orientation_get_euler_angles(&angles);
 *
 * Le prime chiamate di update completano l'avvio dei sensori, le successive
 * stimano l'offset del giroscopio, poi gli angoli diventano validi.
 *
 * Nessuna protezione tra thread: chiama tutte le funzioni dallo stesso contesto
 * oppure proteggile tu.
 *
 * Nel firmware della ROBKIT i sensori sono inizializzati anche dal codice ST:
 * chiama robkit_orientation_start() DOPO ROBO_Appli_Init().
 */
#ifndef ROBKIT_ORIENTATION_H
#define ROBKIT_ORIENTATION_H

#include <stdint.h>
#include "stm32h7xx_hal.h"
#include "orientation_filter.h"
#include "robkit_sensors.h"

#ifndef ROBKIT_ORIENTATION_PROPORTIONAL_GAIN_THOUSANDTHS
#define ROBKIT_ORIENTATION_PROPORTIONAL_GAIN_THOUSANDTHS   ((uint32_t)1000)   /* 1.0 */
#endif
#ifndef ROBKIT_ORIENTATION_INTEGRAL_GAIN_THOUSANDTHS
#define ROBKIT_ORIENTATION_INTEGRAL_GAIN_THOUSANDTHS       ((uint32_t)0)
#endif
#ifndef ROBKIT_ORIENTATION_GYROSCOPE_BIAS_SAMPLE_COUNT
#define ROBKIT_ORIENTATION_GYROSCOPE_BIAS_SAMPLE_COUNT     ((uint32_t)200)    /* 2 s a 100 Hz */
#endif

typedef enum {
    ROBKIT_ORIENTATION_NOT_STARTED = 0,
    ROBKIT_ORIENTATION_SENSOR_STARTUP,            /* inizializzazione dei sensori in corso */
    ROBKIT_ORIENTATION_GYROSCOPE_CALIBRATION,     /* primi update: la scheda deve stare ferma */
    ROBKIT_ORIENTATION_RUNNING,                   /* angoli validi */
    ROBKIT_ORIENTATION_MAGNETOMETER_CALIBRATION,  /* raccolta in corso: ruotare la scheda (angoli comunque aggiornati) */
    ROBKIT_ORIENTATION_SENSOR_ERROR
} robkit_orientation_state_t;

/** Avvia la libreria. Ritorna subito: l'avvio dei sensori prosegue nelle chiamate di update. */
void robkit_orientation_start(I2C_HandleTypeDef *i2c_handle);

/**
 * Da chiamare a periodo regolare (consigliato 10 ms, cioe' 100 Hz).
 * Il tempo trascorso dalla chiamata precedente viene misurato internamente
 * con HAL_GetTick(): chiamate nello stesso millisecondo non fanno nulla.
 */
robkit_orientation_state_t robkit_orientation_update(void);

robkit_orientation_state_t robkit_orientation_get_state(void);
void     robkit_orientation_get_euler_angles(euler_angles_t *euler_angles);
void     robkit_orientation_get_quaternion(quaternion_q30_t *quaternion);
void     robkit_orientation_get_last_sensor_sample(robkit_sensor_sample_t *sample);  /* gyro senza offset, mag calibrato */
uint32_t robkit_orientation_get_read_error_count(void);
/** In stato ROBKIT_ORIENTATION_SENSOR_ERROR indica quale sensore non ha risposto. */
robkit_sensors_status_t robkit_orientation_get_sensor_status(void);

/* ---------- Calibrazione magnetometro ---------- */
void    robkit_orientation_start_magnetometer_calibration(void);
int32_t robkit_orientation_finish_magnetometer_calibration(void);   /* 0 = ok e applicata, -1 = dati insufficienti */
void    robkit_orientation_get_magnetometer_calibration(vector3_t *hard_iron_offset_microgauss, vector3_t *axis_scale_q16);
void    robkit_orientation_set_magnetometer_calibration(const vector3_t *hard_iron_offset_microgauss, const vector3_t *axis_scale_q16);

#endif /* ROBKIT_ORIENTATION_H */
