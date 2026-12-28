/**
 * orientation_filter.h - Fusione giroscopio + accelerometro + magnetometro
 *                        (filtro complementare di Mahony su quaternioni)
 *
 * Solo aritmetica intera (virgola fissa), niente float, niente math.h, niente HAL.
 * Si puo' testare anche su PC.
 *
 * Formato Q30: un valore reale v e' memorizzato come v * 2^30 (1.0 = 1073741824).
 *
 * Convenzioni:
 *  - Accelerometro, giroscopio e magnetometro DEVONO essere nello stesso
 *    sistema di assi (destrorso). Con la scheda in piano e ferma,
 *    l'accelerazione misurata e' diretta verso +Z.
 *  - Velocita' angolare in microgradi al secondo, con l'offset del giroscopio gia' sottratto.
 *  - Accelerazione e campo magnetico in qualsiasi unita' intera (vengono normalizzati).
 *  - Sistema di riferimento terrestre: X = nord magnetico, Y = ovest, Z = alto.
 */
#ifndef ORIENTATION_FILTER_H
#define ORIENTATION_FILTER_H

#include <stdint.h>

#define ORIENTATION_FILTER_Q30_ONE  ((int32_t)1073741824)   /* 1.0 in formato Q30 */

typedef struct {
    int32_t x;
    int32_t y;
    int32_t z;
} vector3_t;

typedef struct {
    int32_t w;   /* Q30 */
    int32_t x;   /* Q30 */
    int32_t y;   /* Q30 */
    int32_t z;   /* Q30 */
} quaternion_q30_t;

typedef struct {
    int32_t roll_millidegrees;      /* rotazione attorno a X  (-180000..180000), positivo = lato destro in basso */
    int32_t pitch_millidegrees;     /* rotazione attorno a Y  (-90000..90000), positivo = davanti in basso */
    int32_t yaw_millidegrees;       /* rotazione attorno a Z  (-180000..180000), antiorario visto dall'alto */
    int32_t heading_millidegrees;   /* direzione bussola del davanti 0..359999 (0 = nord magnetico, 90000 = est) */
} euler_angles_t;

typedef struct {
    quaternion_q30_t orientation;                      /* orientamento scheda -> terra */
    int64_t  integral_error_x_rad_per_second_q30;      /* correzione lenta dell'offset gyro */
    int64_t  integral_error_y_rad_per_second_q30;
    int64_t  integral_error_z_rad_per_second_q30;
    uint32_t proportional_gain_thousandths;            /* 1000 = guadagno 1.0 */
    uint32_t integral_gain_thousandths;
    uint32_t startup_proportional_gain_thousandths;    /* guadagno alto per convergere in fretta */
    uint32_t startup_samples_remaining;
} orientation_filter_t;

/**
 * proportional_gain_thousandths: tipico 500 - 2000 (cioe' 0.5 - 2.0).
 *   Piu' alto = si fida di piu' di accelerometro e magnetometro.
 * integral_gain_thousandths: 0 per disattivare, tipico 0 - 50.
 * startup_sample_count: numero di campioni iniziali con guadagno alto.
 */
void orientation_filter_init(orientation_filter_t *filter,
                             uint32_t proportional_gain_thousandths,
                             uint32_t integral_gain_thousandths,
                             uint32_t startup_sample_count);

/**
 * Imposta subito l'orientamento da una lettura di accelerometro e magnetometro
 * (scheda ferma). Evita la lenta convergenza da orientamenti lontani.
 * Ritorna 0 se ok, -1 se uno dei vettori e' nullo o i due sono paralleli.
 */
int32_t orientation_filter_set_from_acceleration_and_magnetic_field(orientation_filter_t *filter,
                                                                    const vector3_t *acceleration,
                                                                    const vector3_t *magnetic_field);

/**
 * Aggiornamento a 9 assi.
 * magnetic_field = (0,0,0): usa solo giroscopio + accelerometro.
 * acceleration   = (0,0,0): integra solo il giroscopio per questo campione.
 */
void orientation_filter_update(orientation_filter_t *filter,
                               const vector3_t *angular_rate_microdegrees_per_second,
                               const vector3_t *acceleration,
                               const vector3_t *magnetic_field,
                               uint32_t time_step_microseconds);

void orientation_filter_get_euler_angles(const orientation_filter_t *filter,
                                         euler_angles_t *euler_angles);

/* ---------- Calibrazione magnetometro (min/max: hard iron + scala per asse) ---------- */

typedef struct {
    vector3_t minimum;
    vector3_t maximum;
    vector3_t hard_iron_offset;        /* da sottrarre alla misura, stessa unita' della misura */
    vector3_t axis_scale_q16;          /* da moltiplicare dopo la sottrazione, 65536 = 1.0 */
    uint32_t  sample_count;
} magnetometer_calibration_t;

/** Azzera la raccolta e imposta una calibrazione neutra (offset 0, scala 1.0). */
void magnetometer_calibration_reset(magnetometer_calibration_t *calibration);

/** Da chiamare per ogni campione mentre si ruota la scheda in tutte le direzioni. */
void magnetometer_calibration_add_sample(magnetometer_calibration_t *calibration,
                                         const vector3_t *magnetic_field);

/** Calcola offset e scala dai campioni raccolti. 0 = ok, -1 = dati insufficienti. */
int32_t magnetometer_calibration_compute(magnetometer_calibration_t *calibration);

/** magnetic_field = (magnetic_field - hard_iron_offset) * axis_scale */
void magnetometer_calibration_apply(const magnetometer_calibration_t *calibration,
                                    vector3_t *magnetic_field);

#endif /* ORIENTATION_FILTER_H */
