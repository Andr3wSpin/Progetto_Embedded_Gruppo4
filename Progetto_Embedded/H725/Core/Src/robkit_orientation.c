/**
 * robkit_orientation.c - Collega lettura sensori e filtro di orientamento, solo polling e solo interi
 *
 * CICLO DI VITA
 *   NOT_STARTED --start--> SENSOR_STARTUP --sensori pronti--> GYROSCOPE_CALIBRATION
 *                                 \--sensore assente--> SENSOR_ERROR
 *   GYROSCOPE_CALIBRATION --N campioni--> RUNNING
 *   RUNNING <--> MAGNETOMETER_CALIBRATION   (su richiesta dell'utente)
 *
 * Tutto avanza dentro robkit_orientation_update(), senza mai attendere:
 *  - il tempo trascorso dalla chiamata precedente lo misura la libreria stessa
 *    con il contatore di millisecondi dell'HAL, l'utente non deve passarlo;
 *  - durante SENSOR_STARTUP ogni chiamata fa un passo dell'avvio dei sensori;
 *  - poi ogni chiamata legge un campione e, a seconda dello stato, lo usa per
 *    stimare l'offset del giroscopio oppure lo passa al filtro di orientamento.
 */
#include "robkit_orientation.h"

/* Quando il robot accelera (parte, frena, urta) l'accelerometro misura gravita'
 * PIU' movimento e non indica piu' il "basso" in modo affidabile. Se il modulo
 * dell'accelerazione si allontana troppo da 1 g il campione viene ignorato. */
#define ACCELERATION_ACCEPTED_MINIMUM_MICRO_G   ((int64_t)850000)
#define ACCELERATION_ACCEPTED_MAXIMUM_MICRO_G   ((int64_t)1150000)

/* Durata della convergenza rapida, dopo l'avvio e dopo la calibrazione del magnetometro */
#define FAST_CONVERGENCE_MICROSECONDS           ((uint32_t)2000000)
#define Q16_ONE                                 ((int32_t)65536)

/* Passo di integrazione massimo accettato. Se l'update non viene chiamato per
 * piu' di cosi' (es. un task bloccato a lungo), integrare tutto quel tempo con
 * l'ultima velocita' angolare letta darebbe un salto: meglio limitare il passo
 * e lasciare che accelerometro e magnetometro correggano l'orientamento. */
#define MAXIMUM_TIME_STEP_MICROSECONDS          ((uint32_t)100000)

#define MICROSECONDS_PER_MILLISECOND            ((uint32_t)1000)

/* ---------------- Stato del modulo ---------------- */
static orientation_filter_t       orientation_filter;
static euler_angles_t             current_euler_angles;     /* ultimo risultato, pronto per i get */
static robkit_sensor_sample_t     last_sensor_sample;       /* ultimo campione gia' corretto */

/* Calibrazione in uso: all'avvio e' neutra (offset 0, scala 1.0) */
static magnetometer_calibration_t active_magnetometer_calibration = {
    .axis_scale_q16 = { Q16_ONE, Q16_ONE, Q16_ONE }
};
/* Calibrazione in raccolta: diventa attiva solo se il calcolo finale riesce */
static magnetometer_calibration_t magnetometer_calibration_in_progress;

static robkit_orientation_state_t current_state = ROBKIT_ORIENTATION_NOT_STARTED;
static robkit_sensors_status_t    sensor_status = ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;

/* Somme a 64 bit per la media dell'offset del giroscopio (evitano overflow) */
static int64_t                    gyroscope_bias_sum_x;
static int64_t                    gyroscope_bias_sum_y;
static int64_t                    gyroscope_bias_sum_z;
static vector3_t                  gyroscope_bias_microdegrees_per_second;
static uint32_t                   gyroscope_bias_sample_count;

static uint32_t                   fast_convergence_sample_count;
static uint32_t                   read_error_count;

/* Misura del tempo: istante dell'ultimo campione usato davvero */
static uint32_t                   previous_tick_milliseconds;

/* ======================================================================== */
/*                      Misura del tempo trascorso                          */
/* ======================================================================== */
/*
 * Si usa il contatore di millisecondi dell'HAL, che si limita a leggere una
 * variabile. Il contatore di cicli DWT sarebbe piu' fine, ma e' condiviso: in
 * questo firmware app_mems.c lo ferma all'avvio e lo azzera per le proprie misure.
 *
 * Il singolo passo puo' sbagliare di un millisecondo, ma l'errore non si
 * accumula: ogni passo comincia esattamente dove e' finito il precedente, quindi
 * la somma dei passi e' sempre il tempo realmente trascorso.
 *
 * Leggere il tempo e "consumarlo" sono due operazioni distinte: se la lettura
 * dei sensori fallisce il tempo non si consuma, e il campione successivo
 * coprira' anche l'intervallo saltato.
 */
static uint32_t milliseconds_since_last_step(void)
{
    /* La differenza e' giusta anche quando il contatore riparte da zero (ogni 49 giorni) */
    return HAL_GetTick() - previous_tick_milliseconds;
}

/* ======================================================================== */
/*                         Logica della libreria                            */
/* ======================================================================== */

void robkit_orientation_start(I2C_HandleTypeDef *i2c_handle)
{
    /* Avvia l'inizializzazione dei sensori: qui si impostano solo i pin,
     * il dialogo con i sensori avverra' nelle prossime chiamate di update */
    robkit_sensors_start_initialization(i2c_handle);
    sensor_status = ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;

    /* Da qui parte il cronometro interno: il primo update misurera' il tempo dallo start */
    previous_tick_milliseconds = HAL_GetTick();

    /* Azzera gli accumulatori per la futura stima dell'offset del giroscopio */
    gyroscope_bias_sum_x = 0;
    gyroscope_bias_sum_y = 0;
    gyroscope_bias_sum_z = 0;
    gyroscope_bias_microdegrees_per_second.x = 0;
    gyroscope_bias_microdegrees_per_second.y = 0;
    gyroscope_bias_microdegrees_per_second.z = 0;
    gyroscope_bias_sample_count = 0;
    read_error_count = 0;
    current_state = ROBKIT_ORIENTATION_SENSOR_STARTUP;
}

/**
 * Fase di avvio dei sensori: un passo della loro macchina a stati per ogni update.
 * Quando i sensori sono pronti si passa alla stima dell'offset del giroscopio;
 * se un sensore non risponde entro il tempo massimo si va in errore.
 */
static void continue_sensor_startup(uint32_t time_step_microseconds)
{
    sensor_status = robkit_sensors_continue_initialization(time_step_microseconds);
    if (sensor_status == ROBKIT_SENSORS_OK) {
        current_state = ROBKIT_ORIENTATION_GYROSCOPE_CALIBRATION;
    } else if (sensor_status != ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS) {
        current_state = ROBKIT_ORIENTATION_SENSOR_ERROR;
    }
}

/**
 * Fase di avvio: con la scheda ferma il giroscopio dovrebbe leggere zero.
 * Quello che legge invece e' il suo offset, che si stima facendo la media di
 * un certo numero di campioni. Raggiunto il numero previsto, si inizializza
 * il filtro e si passa allo stato RUNNING.
 */
static void accumulate_gyroscope_bias(const robkit_sensor_sample_t *sample, uint32_t time_step_microseconds)
{
    gyroscope_bias_sum_x += sample->angular_rate_microdegrees_per_second.x;
    gyroscope_bias_sum_y += sample->angular_rate_microdegrees_per_second.y;
    gyroscope_bias_sum_z += sample->angular_rate_microdegrees_per_second.z;
    gyroscope_bias_sample_count++;

    /* Non ancora abbastanza campioni: si aspetta il prossimo update */
    if (gyroscope_bias_sample_count < ROBKIT_ORIENTATION_GYROSCOPE_BIAS_SAMPLE_COUNT) {
        return;
    }

    /* Offset = media dei campioni raccolti */
    gyroscope_bias_microdegrees_per_second.x = (int32_t)(gyroscope_bias_sum_x / (int64_t)gyroscope_bias_sample_count);
    gyroscope_bias_microdegrees_per_second.y = (int32_t)(gyroscope_bias_sum_y / (int64_t)gyroscope_bias_sample_count);
    gyroscope_bias_microdegrees_per_second.z = (int32_t)(gyroscope_bias_sum_z / (int64_t)gyroscope_bias_sample_count);

    /* La convergenza rapida e' definita in tempo (2 s): la si converte in
     * numero di campioni usando il periodo con cui l'utente chiama l'update */
    fast_convergence_sample_count = FAST_CONVERGENCE_MICROSECONDS / time_step_microseconds;
    orientation_filter_init(&orientation_filter,
                            ROBKIT_ORIENTATION_PROPORTIONAL_GAIN_THOUSANDTHS,
                            ROBKIT_ORIENTATION_INTEGRAL_GAIN_THOUSANDTHS,
                            fast_convergence_sample_count);

    /* La scheda e' ferma: si puo' calcolare subito l'orientamento iniziale
     * dall'ultima lettura di accelerometro e magnetometro, invece di partire
     * da "in piano verso nord" e aspettare che il filtro converga */
    vector3_t calibrated_magnetic_field = sample->magnetic_field_microgauss;
    magnetometer_calibration_apply(&active_magnetometer_calibration, &calibrated_magnetic_field);
    (void)orientation_filter_set_from_acceleration_and_magnetic_field(&orientation_filter,
                                                                      &sample->acceleration_micro_g,
                                                                      &calibrated_magnetic_field);
    orientation_filter_get_euler_angles(&orientation_filter, &current_euler_angles);
    current_state = ROBKIT_ORIENTATION_RUNNING;
}

robkit_orientation_state_t robkit_orientation_update(void)
{
    robkit_sensor_sample_t sample;

    /* Niente da fare se la libreria non e' avviata o un sensore manca */
    if (current_state == ROBKIT_ORIENTATION_NOT_STARTED ||
        current_state == ROBKIT_ORIENTATION_SENSOR_ERROR) {
        return current_state;
    }

    /* Tempo trascorso dall'ultimo passo, misurato internamente */
    uint32_t elapsed_milliseconds = milliseconds_since_last_step();

    /* Due chiamate nello stesso millisecondo: non e' cambiato nulla (e un passo
     * nullo provocherebbe una divisione per zero). Il tempo non va perso: verra'
     * contato al prossimo giro. */
    if (elapsed_milliseconds == ((uint32_t)0)) {
        return current_state;
    }
    /* Il limite si applica ai millisecondi, cosi' la conversione non puo' traboccare */
    uint32_t time_step_microseconds = (elapsed_milliseconds >= (MAXIMUM_TIME_STEP_MICROSECONDS / MICROSECONDS_PER_MILLISECOND))
                                    ? MAXIMUM_TIME_STEP_MICROSECONDS
                                    : (elapsed_milliseconds * MICROSECONDS_PER_MILLISECOND);

    /* Sensori ancora in avvio: questo giro serve solo a farli avanzare */
    if (current_state == ROBKIT_ORIENTATION_SENSOR_STARTUP) {
        previous_tick_milliseconds += elapsed_milliseconds;
        continue_sensor_startup(time_step_microseconds);
        return current_state;
    }

    /* Lettura del campione. Un errore isolato sul bus non e' grave: si conta,
     * si salta questo giro e si riprova al prossimo. Il tempo non viene
     * consumato: il prossimo campione coprira' anche questo intervallo. */
    if (robkit_sensors_read(&sample) != ROBKIT_SENSORS_OK) {
        read_error_count++;
        return current_state;
    }
    previous_tick_milliseconds += elapsed_milliseconds;

    /* Fase di avvio: il campione serve solo a stimare l'offset del giroscopio */
    if (current_state == ROBKIT_ORIENTATION_GYROSCOPE_CALIBRATION) {
        accumulate_gyroscope_bias(&sample, time_step_microseconds);
        return current_state;
    }

    /* Correzione del giroscopio: si toglie l'offset stimato all'avvio */
    sample.angular_rate_microdegrees_per_second.x -= gyroscope_bias_microdegrees_per_second.x;
    sample.angular_rate_microdegrees_per_second.y -= gyroscope_bias_microdegrees_per_second.y;
    sample.angular_rate_microdegrees_per_second.z -= gyroscope_bias_microdegrees_per_second.z;

    /* Se e' in corso una calibrazione del magnetometro, il campione GREZZO
     * (prima di qualsiasi correzione) va registrato per il calcolo min/max */
    if (current_state == ROBKIT_ORIENTATION_MAGNETOMETER_CALIBRATION) {
        magnetometer_calibration_add_sample(&magnetometer_calibration_in_progress,
                                            &sample.magnetic_field_microgauss);
    }

    /* Correzione del magnetometro con la calibrazione attiva */
    magnetometer_calibration_apply(&active_magnetometer_calibration, &sample.magnetic_field_microgauss);

    /* Copia per robkit_orientation_get_last_sensor_sample(): utile per il
     * debug e per il test di allineamento degli assi */
    last_sensor_sample = sample;

    /* Verifica dell'accelerazione: se la scheda sta accelerando, si passa al
     * filtro un vettore nullo e il filtro usera' solo il giroscopio.
     * Il confronto e' fatto sui quadrati per evitare la radice quadrata. */
    vector3_t acceleration_for_filter = sample.acceleration_micro_g;
    int64_t squared_magnitude = (int64_t)acceleration_for_filter.x * acceleration_for_filter.x
                              + (int64_t)acceleration_for_filter.y * acceleration_for_filter.y
                              + (int64_t)acceleration_for_filter.z * acceleration_for_filter.z;
    if (squared_magnitude < ACCELERATION_ACCEPTED_MINIMUM_MICRO_G * ACCELERATION_ACCEPTED_MINIMUM_MICRO_G ||
        squared_magnitude > ACCELERATION_ACCEPTED_MAXIMUM_MICRO_G * ACCELERATION_ACCEPTED_MAXIMUM_MICRO_G) {
        acceleration_for_filter.x = 0;
        acceleration_for_filter.y = 0;
        acceleration_for_filter.z = 0;
    }

    /* Passo del filtro e conversione in angoli, pronti per chi li chiede */
    orientation_filter_update(&orientation_filter,
                              &sample.angular_rate_microdegrees_per_second,
                              &acceleration_for_filter,
                              &sample.magnetic_field_microgauss,
                              time_step_microseconds);
    orientation_filter_get_euler_angles(&orientation_filter, &current_euler_angles);
    return current_state;
}

/* ---------------- Lettura dei risultati ---------------- */
/* Le funzioni get copiano l'ultimo risultato calcolato da robkit_orientation_update():
 * non leggono i sensori e non fanno calcoli. */

robkit_orientation_state_t robkit_orientation_get_state(void)
{
    return current_state;
}

void robkit_orientation_get_euler_angles(euler_angles_t *euler_angles)
{
    *euler_angles = current_euler_angles;
}

void robkit_orientation_get_quaternion(quaternion_q30_t *quaternion)
{
    *quaternion = orientation_filter.orientation;
}

void robkit_orientation_get_last_sensor_sample(robkit_sensor_sample_t *sample)
{
    *sample = last_sensor_sample;
}

uint32_t robkit_orientation_get_read_error_count(void)
{
    return read_error_count;
}

robkit_sensors_status_t robkit_orientation_get_sensor_status(void)
{
    return sensor_status;
}

/* ---------------- Calibrazione del magnetometro ---------------- */

void robkit_orientation_start_magnetometer_calibration(void)
{
    /* Ha senso solo a filtro avviato: durante la stima dell'offset del
     * giroscopio la scheda deve restare ferma, non essere ruotata */
    if (current_state != ROBKIT_ORIENTATION_RUNNING) {
        return;
    }
    /* Si azzera la raccolta; da ora ogni update aggiunge un campione */
    magnetometer_calibration_reset(&magnetometer_calibration_in_progress);
    current_state = ROBKIT_ORIENTATION_MAGNETOMETER_CALIBRATION;
}

int32_t robkit_orientation_finish_magnetometer_calibration(void)
{
    if (current_state != ROBKIT_ORIENTATION_MAGNETOMETER_CALIBRATION) {
        return -1;
    }
    /* In ogni caso si torna al funzionamento normale */
    current_state = ROBKIT_ORIENTATION_RUNNING;

    /* Se i dati non bastano si tiene la calibrazione precedente */
    if (magnetometer_calibration_compute(&magnetometer_calibration_in_progress) != 0) {
        return -1;
    }
    active_magnetometer_calibration = magnetometer_calibration_in_progress;

    /* Con la nuova calibrazione il nord "si sposta": si riattiva la
     * convergenza rapida perche' lo yaw si riallinei in pochi secondi */
    orientation_filter.startup_samples_remaining = fast_convergence_sample_count;
    return 0;
}

void robkit_orientation_get_magnetometer_calibration(vector3_t *hard_iron_offset_microgauss, vector3_t *axis_scale_q16)
{
    /* Da salvare in flash, per non dover ricalibrare a ogni accensione */
    *hard_iron_offset_microgauss = active_magnetometer_calibration.hard_iron_offset;
    *axis_scale_q16 = active_magnetometer_calibration.axis_scale_q16;
}

void robkit_orientation_set_magnetometer_calibration(const vector3_t *hard_iron_offset_microgauss, const vector3_t *axis_scale_q16)
{
    /* Ricarica una calibrazione salvata in precedenza */
    active_magnetometer_calibration.hard_iron_offset = *hard_iron_offset_microgauss;
    active_magnetometer_calibration.axis_scale_q16 = *axis_scale_q16;
}
