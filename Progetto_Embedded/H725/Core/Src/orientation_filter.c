/**
 * orientation_filter.c - Filtro di Mahony a 9 assi in virgola fissa (solo interi)
 *
 * IDEA GENERALE
 * Il giroscopio misura quanto velocemente la scheda ruota: integrandolo nel tempo
 * si ottiene l'orientamento, preciso nel breve periodo ma soggetto a deriva lenta.
 * Accelerometro e magnetometro invece indicano direttamente "dov'e' il basso" e
 * "dov'e' il nord": non derivano, ma sono rumorosi e disturbati dai movimenti.
 * Il filtro di Mahony unisce i due mondi: integra il giroscopio e, a ogni passo,
 * aggiunge una piccola correzione proporzionale a quanto l'orientamento stimato
 * e' in disaccordo con gravita' e campo magnetico misurati.
 *
 * VIRGOLA FISSA
 * Tutti i numeri reali sono interi scalati. Il formato principale e' Q30:
 * il valore reale v e' memorizzato come v * 2^30, quindi 1.0 = 1073741824.
 * Q30 in un int32_t copre circa -2.0 .. +2.0, abbastanza per quaternioni e
 * versori (lunghezza 1). Le moltiplicazioni si fanno a 64 bit e poi si
 * riscala con uno shift di 30 posizioni.
 *
 * Nota: gli shift a destra di valori negativi sono aritmetici con GCC/Clang/ARMCC
 * (comportamento usato da tutti i compilatori per Cortex-M).
 */
#include "orientation_filter.h"

#define Q30_SHIFT                              30
#define Q30_ONE                                ((int64_t)1 << Q30_SHIFT)
#define Q30_HALF                               ((int64_t)1 << (Q30_SHIFT - 1))
#define Q16_SHIFT                              16
#define Q16_ONE                                ((int32_t)1 << Q16_SHIFT)

/* Il giroscopio arriva in microgradi al secondo, il filtro lavora in radianti
 * al secondo Q30. Il fattore di conversione e' 2^30 * pi / 180 / 10^6 = 18,74...:
 * per non perdere i decimali lo teniamo a sua volta in Q16 (moltiplicato per 65536). */
#define MICRODEGREES_TO_RADIANS_Q30_FACTOR_Q16 ((int64_t)1228166)

#define MICROSECONDS_PER_SECOND                ((int64_t)1000000)
#define GAIN_THOUSANDTHS_PER_UNIT              ((int64_t)1000)
#define STARTUP_PROPORTIONAL_GAIN_THOUSANDTHS  ((uint32_t)10000)

#define MICRODEGREES_PER_MILLIDEGREE           ((int32_t)1000)
#define MILLIDEGREES_FULL_TURN                 ((int32_t)360000)
#define MICRODEGREES_QUARTER_TURN              ((int32_t)90000000)

/* Prima di normalizzare un vettore lo portiamo in [2^27, 2^28): cosi' i quadrati
 * stanno sotto 2^56 e la somma di quattro quadrati non sfora mai un int64_t,
 * pur conservando 27 bit di precisione. */
#define NORMALIZE_UPPER_LIMIT                  ((int64_t)1 << 28)
#define NORMALIZE_LOWER_LIMIT                  ((int64_t)1 << 27)

/* Tabella del CORDIC: l'angolo atan(2^-i) per ogni passo, in microgradi.
 * Il primo e' 45 gradi, poi ogni valore e' circa la meta' del precedente.
 * Dopo 27 passi l'angolo residuo e' sotto il microgrado. */
static const int32_t cordic_arctangent_table_microdegrees[] = {
    45000000, 26565051, 14036243, 7125016, 3576334, 1789911, 895174, 447614,
    223811, 111906, 55953, 27976, 13988, 6994, 3497, 1749,
    874, 437, 219, 109, 55, 27, 14, 7, 3, 2, 1
};
#define CORDIC_ITERATION_COUNT \
    ((uint32_t)(sizeof(cordic_arctangent_table_microdegrees) / sizeof(cordic_arctangent_table_microdegrees[0])))

/* ======================================================================== */
/*                    Matematica intera di supporto                         */
/* ======================================================================== */

/**
 * Radice quadrata intera (metodo "cifra per cifra" in base 4).
 * Si parte dalla potenza di 4 piu' alta che sta nel valore e si scende:
 * a ogni passo si decide se il bit corrente fa parte del risultato.
 * Niente divisioni, niente moltiplicazioni: solo somme, confronti e shift.
 */
static uint64_t integer_square_root(uint64_t value)
{
    uint64_t result = 0;
    uint64_t bit = (uint64_t)1 << 62;

    /* Cerca la potenza di 4 piu' alta non superiore al valore */
    while (bit > value) {
        bit >>= 2;
    }
    /* Costruisce il risultato un bit alla volta, dal piu' significativo */
    while (bit != 0U) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return result;
}

static int64_t absolute_value(int64_t value)
{
    return (value < 0) ? -value : value;
}

/* Prodotto di due numeri Q30: il risultato grezzo e' Q60, lo shift lo riporta in Q30 */
static int64_t multiply_q30(int64_t first, int64_t second)
{
    return (first * second) >> Q30_SHIFT;
}

/**
 * atan2(y, x) con l'algoritmo CORDIC. Ritorna microgradi in -180000000..180000000.
 *
 * Il CORDIC ruota il vettore (x, y) a piccoli passi verso l'asse X, sempre
 * nella direzione che riduce y. Ogni passo ruota di un angolo noto atan(2^-i),
 * che si realizza con soli shift e somme. Sommando gli angoli usati si ottiene
 * l'angolo iniziale del vettore.
 */
static int32_t arctangent2_microdegrees(int64_t y, int64_t x)
{
    int32_t angle = 0;

    /* Vettore nullo: angolo non definito, per convenzione 0 */
    if (x == 0 && y == 0) {
        return 0;
    }
    /* Il CORDIC allunga il vettore di circa 1,65 volte: riduciamo la scala
     * per lasciare margine ed evitare overflow */
    while (absolute_value(x) >= ((int64_t)1 << 40) || absolute_value(y) >= ((int64_t)1 << 40)) {
        x >>= 1;
        y >>= 1;
    }
    /* Al contrario, un vettore troppo corto perderebbe precisione negli shift:
     * lo allunghiamo (l'angolo non cambia scalando entrambe le componenti) */
    while (absolute_value(x) < ((int64_t)1 << 30) && absolute_value(y) < ((int64_t)1 << 30)) {
        x <<= 1;
        y <<= 1;
    }
    /* Il CORDIC converge solo per angoli tra -90 e +90 gradi. Se il vettore
     * punta "all'indietro" (x < 0) lo ruotiamo prima di 90 gradi esatti,
     * scambiando le componenti, e teniamo conto della rotazione nell'angolo. */
    if (x < 0) {
        int64_t previous_x = x;
        if (y >= 0) {
            /* Secondo quadrante: ruota di -90 gradi */
            x = y;
            y = -previous_x;
            angle = MICRODEGREES_QUARTER_TURN;
        } else {
            /* Terzo quadrante: ruota di +90 gradi */
            x = -y;
            y = previous_x;
            angle = -MICRODEGREES_QUARTER_TURN;
        }
    }
    /* Passi del CORDIC: se y e' positivo ruotiamo in senso orario, altrimenti
     * antiorario. Moltiplicare per 2^-i equivale a uno shift a destra di i. */
    for (uint32_t iteration = 0; iteration < CORDIC_ITERATION_COUNT; iteration++) {
        int64_t previous_x = x;
        if (y > 0) {
            x += y >> iteration;
            y -= previous_x >> iteration;
            angle += cordic_arctangent_table_microdegrees[iteration];
        } else {
            x -= y >> iteration;
            y += previous_x >> iteration;
            angle -= cordic_arctangent_table_microdegrees[iteration];
        }
    }
    return angle;
}

/* Divisione per 1000 con arrotondamento al piu' vicino (anche per i negativi) */
static int32_t microdegrees_to_millidegrees(int32_t microdegrees)
{
    int32_t rounding = (microdegrees >= 0) ? (MICRODEGREES_PER_MILLIDEGREE / 2) : -(MICRODEGREES_PER_MILLIDEGREE / 2);
    return (microdegrees + rounding) / MICRODEGREES_PER_MILLIDEGREE;
}

/**
 * Normalizza un vettore intero qualsiasi a lunghezza 1.0 in Q30.
 * Serve perche' al filtro interessa solo la DIREZIONE di gravita' e campo
 * magnetico, non la loro intensita' (che dipende da unita' e sensore).
 * Ritorna 0 se ok, -1 se il vettore e' nullo.
 */
static int32_t vector_normalize_to_q30(const vector3_t *input, vector3_t *output)
{
    int64_t x = input->x;
    int64_t y = input->y;
    int64_t z = input->z;

    /* Trova la componente piu' grande in valore assoluto */
    int64_t largest = absolute_value(x);
    if (absolute_value(y) > largest) largest = absolute_value(y);
    if (absolute_value(z) > largest) largest = absolute_value(z);
    if (largest == 0) {
        return -1;
    }
    /* Porta il vettore in una scala fissa [2^27, 2^28): la direzione non cambia,
     * e cosi' sappiamo in anticipo che i calcoli successivi non vanno in overflow */
    while (largest >= NORMALIZE_UPPER_LIMIT) {
        x >>= 1; y >>= 1; z >>= 1; largest >>= 1;
    }
    while (largest < NORMALIZE_LOWER_LIMIT) {
        x <<= 1; y <<= 1; z <<= 1; largest <<= 1;
    }

    /* Lunghezza = radice della somma dei quadrati */
    int64_t length = (int64_t)integer_square_root((uint64_t)(x * x + y * y + z * z));
    if (length == 0) {
        return -1;
    }
    /* Ogni componente divisa per la lunghezza; lo shift di 30 prima della
     * divisione fa uscire il risultato direttamente in Q30 */
    output->x = (int32_t)((x << Q30_SHIFT) / length);
    output->y = (int32_t)((y << Q30_SHIFT) / length);
    output->z = (int32_t)((z << Q30_SHIFT) / length);
    return 0;
}

/**
 * Prodotto vettoriale di due vettori Q30, risultato Q30.
 * Il risultato e' perpendicolare a entrambi e la sua lunghezza e' proporzionale
 * al seno dell'angolo tra i due: per questo il filtro lo usa come "errore"
 * (zero se i vettori sono allineati, asse di rotazione per allinearli altrimenti).
 */
static vector3_t vector_cross_product_q30(const vector3_t *first, const vector3_t *second)
{
    vector3_t result;
    result.x = (int32_t)(((int64_t)first->y * second->z - (int64_t)first->z * second->y) >> Q30_SHIFT);
    result.y = (int32_t)(((int64_t)first->z * second->x - (int64_t)first->x * second->z) >> Q30_SHIFT);
    result.z = (int32_t)(((int64_t)first->x * second->y - (int64_t)first->y * second->x) >> Q30_SHIFT);
    return result;
}

/**
 * Riporta il quaternione a lunghezza 1.0 (Q30).
 * Un quaternione che rappresenta una rotazione deve avere lunghezza 1: gli
 * arrotondamenti di ogni integrazione lo allungano o accorciano di poco,
 * quindi lo si rinormalizza a ogni passo.
 */
static void quaternion_normalize_q30(int64_t w, int64_t x, int64_t y, int64_t z, quaternion_q30_t *output)
{
    /* Stessa tecnica dei vettori: componente massima, poi scala fissa */
    int64_t largest = absolute_value(w);
    if (absolute_value(x) > largest) largest = absolute_value(x);
    if (absolute_value(y) > largest) largest = absolute_value(y);
    if (absolute_value(z) > largest) largest = absolute_value(z);

    /* Caso degenere (non dovrebbe mai succedere): si riparte dalla rotazione nulla */
    if (largest == 0) {
        output->w = ORIENTATION_FILTER_Q30_ONE;
        output->x = output->y = output->z = 0;
        return;
    }
    while (largest >= NORMALIZE_UPPER_LIMIT) {
        w >>= 1; x >>= 1; y >>= 1; z >>= 1; largest >>= 1;
    }
    while (largest < NORMALIZE_LOWER_LIMIT) {
        w <<= 1; x <<= 1; y <<= 1; z <<= 1; largest <<= 1;
    }
    int64_t length = (int64_t)integer_square_root((uint64_t)(w * w + x * x + y * y + z * z));
    output->w = (int32_t)((w << Q30_SHIFT) / length);
    output->x = (int32_t)((x << Q30_SHIFT) / length);
    output->y = (int32_t)((y << Q30_SHIFT) / length);
    output->z = (int32_t)((z << Q30_SHIFT) / length);
}

/**
 * Radice quadrata di un valore Q30 non negativo, risultato Q30.
 * sqrt(v * 2^30) = sqrt(v) * 2^15: per riavere Q30 si moltiplica prima
 * l'argomento per altri 2^30, cosi' sqrt(v * 2^60) = sqrt(v) * 2^30.
 */
static int64_t square_root_q30(int64_t value_q30)
{
    if (value_q30 <= 0) {
        return 0;
    }
    return (int64_t)integer_square_root((uint64_t)value_q30 << Q30_SHIFT);
}

/* ======================================================================== */
/*                               Filtro                                     */
/* ======================================================================== */

void orientation_filter_init(orientation_filter_t *filter,
                             uint32_t proportional_gain_thousandths,
                             uint32_t integral_gain_thousandths,
                             uint32_t startup_sample_count)
{
    /* Quaternione (1, 0, 0, 0) = nessuna rotazione: scheda in piano, X verso nord */
    filter->orientation.w = ORIENTATION_FILTER_Q30_ONE;
    filter->orientation.x = 0;
    filter->orientation.y = 0;
    filter->orientation.z = 0;

    /* Nessuna correzione integrale accumulata */
    filter->integral_error_x_rad_per_second_q30 = 0;
    filter->integral_error_y_rad_per_second_q30 = 0;
    filter->integral_error_z_rad_per_second_q30 = 0;

    filter->proportional_gain_thousandths = proportional_gain_thousandths;
    filter->integral_gain_thousandths = integral_gain_thousandths;

    /* Nei primi campioni si usa un guadagno molto alto: il filtro "crede"
     * quasi solo ad accelerometro e magnetometro e si allinea in fretta */
    filter->startup_proportional_gain_thousandths = STARTUP_PROPORTIONAL_GAIN_THOUSANDTHS;
    filter->startup_samples_remaining = startup_sample_count;
}

int32_t orientation_filter_set_from_acceleration_and_magnetic_field(orientation_filter_t *filter,
                                                                    const vector3_t *acceleration,
                                                                    const vector3_t *magnetic_field)
{
    /*
     * Con la scheda ferma, due misure bastano a ricavare l'orientamento:
     *  - l'accelerometro indica la direzione "alto" (reazione alla gravita');
     *  - il prodotto vettoriale alto x campo magnetico da' la direzione "ovest",
     *    perpendicolare sia alla verticale sia al nord;
     *  - ovest x alto completa la terna con la direzione "nord".
     * Questi tre versori, espressi negli assi della scheda, formano la matrice
     * di rotazione, che poi si converte in quaternione.
     */
    vector3_t earth_up;
    vector3_t field_direction;
    vector3_t earth_west;

    if (vector_normalize_to_q30(acceleration, &earth_up) != 0 ||
        vector_normalize_to_q30(magnetic_field, &field_direction) != 0) {
        return -1;
    }
    vector3_t up_cross_field = vector_cross_product_q30(&earth_up, &field_direction);

    /* Se gravita' e campo fossero paralleli (ai poli magnetici) il prodotto
     * sarebbe nullo e il nord non sarebbe definito */
    if (vector_normalize_to_q30(&up_cross_field, &earth_west) != 0) {
        return -1;
    }
    vector3_t earth_north = vector_cross_product_q30(&earth_west, &earth_up);

    /* Matrice di rotazione scheda -> terra (Q30): le righe sono nord, ovest, alto */
    int64_t r00 = earth_north.x, r01 = earth_north.y, r02 = earth_north.z;
    int64_t r10 = earth_west.x,  r11 = earth_west.y,  r12 = earth_west.z;
    int64_t r20 = earth_up.x,    r21 = earth_up.y,    r22 = earth_up.z;

    /*
     * Conversione matrice -> quaternione. La formula diretta divide per la
     * componente w, che puo' essere vicina a zero. Per restare numericamente
     * stabili si sceglie, tra w, x, y, z, quella sicuramente piu' grande
     * (lo si capisce dalla traccia e dalla diagonale) e si ricavano le altre
     * dividendo per lei.
     */
    int64_t w, x, y, z, scale;
    int64_t trace = r00 + r11 + r22;
    if (trace > 0) {
        /* w e' la componente dominante */
        scale = 2 * square_root_q30(trace + Q30_ONE);
        w = scale / 4;
        x = ((r21 - r12) << Q30_SHIFT) / scale;
        y = ((r02 - r20) << Q30_SHIFT) / scale;
        z = ((r10 - r01) << Q30_SHIFT) / scale;
    } else if (r00 > r11 && r00 > r22) {
        /* x e' la componente dominante */
        scale = 2 * square_root_q30(Q30_ONE + r00 - r11 - r22);
        w = ((r21 - r12) << Q30_SHIFT) / scale;
        x = scale / 4;
        y = ((r01 + r10) << Q30_SHIFT) / scale;
        z = ((r02 + r20) << Q30_SHIFT) / scale;
    } else if (r11 > r22) {
        /* y e' la componente dominante */
        scale = 2 * square_root_q30(Q30_ONE + r11 - r00 - r22);
        w = ((r02 - r20) << Q30_SHIFT) / scale;
        x = ((r01 + r10) << Q30_SHIFT) / scale;
        y = scale / 4;
        z = ((r12 + r21) << Q30_SHIFT) / scale;
    } else {
        /* z e' la componente dominante */
        scale = 2 * square_root_q30(Q30_ONE + r22 - r00 - r11);
        w = ((r10 - r01) << Q30_SHIFT) / scale;
        x = ((r02 + r20) << Q30_SHIFT) / scale;
        y = ((r12 + r21) << Q30_SHIFT) / scale;
        z = scale / 4;
    }
    /* q e -q rappresentano la stessa rotazione: per convenzione teniamo w >= 0 */
    if (w < 0) {
        w = -w; x = -x; y = -y; z = -z;
    }
    quaternion_normalize_q30(w, x, y, z, &filter->orientation);

    /* Si riparte da zero anche con la correzione integrale */
    filter->integral_error_x_rad_per_second_q30 = 0;
    filter->integral_error_y_rad_per_second_q30 = 0;
    filter->integral_error_z_rad_per_second_q30 = 0;
    return 0;
}

void orientation_filter_update(orientation_filter_t *filter,
                               const vector3_t *angular_rate_microdegrees_per_second,
                               const vector3_t *acceleration,
                               const vector3_t *magnetic_field,
                               uint32_t time_step_microseconds)
{
    /* Orientamento al passo precedente, in variabili a 64 bit per i prodotti */
    const int64_t qw = filter->orientation.w;
    const int64_t qx = filter->orientation.x;
    const int64_t qy = filter->orientation.y;
    const int64_t qz = filter->orientation.z;

    /* PASSO 1 - Velocita' angolare misurata, convertita in rad/s Q30.
     * Il risultato della moltiplicazione e' in Q16 rispetto al fattore,
     * quindi lo shift di 16 lo riporta in Q30. */
    int64_t rate_x = ((int64_t)angular_rate_microdegrees_per_second->x * MICRODEGREES_TO_RADIANS_Q30_FACTOR_Q16) >> Q16_SHIFT;
    int64_t rate_y = ((int64_t)angular_rate_microdegrees_per_second->y * MICRODEGREES_TO_RADIANS_Q30_FACTOR_Q16) >> Q16_SHIFT;
    int64_t rate_z = ((int64_t)angular_rate_microdegrees_per_second->z * MICRODEGREES_TO_RADIANS_Q30_FACTOR_Q16) >> Q16_SHIFT;

    /* Guadagno da usare in questo passo: alto durante la fase di avvio */
    uint32_t proportional_gain_thousandths = filter->proportional_gain_thousandths;
    if (filter->startup_samples_remaining > 0U) {
        proportional_gain_thousandths = filter->startup_proportional_gain_thousandths;
        filter->startup_samples_remaining--;
    }

    /* PASSO 2 - Correzione con accelerometro (e magnetometro).
     * Se l'accelerazione e' nulla (scartata dal chiamante perche' la scheda
     * sta accelerando) si salta tutta la correzione e si integra solo il gyro. */
    vector3_t measured_gravity;
    if (vector_normalize_to_q30(acceleration, &measured_gravity) == 0) {
        /* Prodotti tra le componenti del quaternione, usati piu' volte sotto
         * per costruire la matrice di rotazione (tutti in Q30) */
        int64_t ww = multiply_q30(qw, qw), wx = multiply_q30(qw, qx), wy = multiply_q30(qw, qy), wz = multiply_q30(qw, qz);
        int64_t xx = multiply_q30(qx, qx), xy = multiply_q30(qx, qy), xz = multiply_q30(qx, qz);
        int64_t yy = multiply_q30(qy, qy), yz = multiply_q30(qy, qz), zz = multiply_q30(qz, qz);

        /* Dove DOVREBBE puntare la gravita' secondo l'orientamento attuale:
         * e' la terza riga della matrice di rotazione, cioe' l'asse "alto"
         * terrestre visto dalla scheda. Calcolata come meta' vettore, come nella
         * formulazione originale di Mahony (il fattore 2 e' assorbito nei guadagni). */
        vector3_t estimated_gravity;
        estimated_gravity.x = (int32_t)(xz - wy);
        estimated_gravity.y = (int32_t)(wx + yz);
        estimated_gravity.z = (int32_t)(ww - Q30_HALF + zz);

        /* Errore di inclinazione: prodotto vettoriale tra gravita' misurata e
         * attesa. E' nullo se coincidono; altrimenti indica l'asse attorno a cui
         * ruotare la stima per allinearle. */
        vector3_t error = vector_cross_product_q30(&measured_gravity, &estimated_gravity);
        int64_t error_x = error.x;
        int64_t error_y = error.y;
        int64_t error_z = error.z;

        /* Il magnetometro corregge la rotazione attorno alla verticale (yaw),
         * che la gravita' da sola non puo' osservare */
        vector3_t measured_field;
        if (vector_normalize_to_q30(magnetic_field, &measured_field) == 0) {
            int64_t field_x = measured_field.x;
            int64_t field_y = measured_field.y;
            int64_t field_z = measured_field.z;

            /* Ruota il campo misurato nel sistema terrestre usando l'orientamento
             * attuale (matrice scheda -> terra applicata al vettore) */
            int64_t earth_field_x = 2 * (multiply_q30(field_x, Q30_HALF - yy - zz)
                                       + multiply_q30(field_y, xy - wz)
                                       + multiply_q30(field_z, xz + wy));
            int64_t earth_field_y = 2 * (multiply_q30(field_x, xy + wz)
                                       + multiply_q30(field_y, Q30_HALF - xx - zz)
                                       + multiply_q30(field_z, yz - wx));

            /* Il campo terrestre di riferimento punta per definizione verso il
             * nord (asse X) con una certa inclinazione verso il basso: non ha
             * componente Y. Si costruisce quindi un riferimento con la stessa
             * componente orizzontale complessiva, tutta su X, e la stessa verticale.
             * Cosi' l'inclinazione magnetica locale non va conosciuta a priori. */
            int64_t earth_field_horizontal = (int64_t)integer_square_root(
                (uint64_t)(earth_field_x * earth_field_x + earth_field_y * earth_field_y));
            int64_t earth_field_vertical = 2 * (multiply_q30(field_x, xz - wy)
                                              + multiply_q30(field_y, yz + wx)
                                              + multiply_q30(field_z, Q30_HALF - xx - yy));

            /* Riporta quel riferimento negli assi della scheda (matrice trasposta):
             * e' dove il campo DOVREBBE puntare se l'orientamento fosse giusto */
            vector3_t estimated_field;
            estimated_field.x = (int32_t)(multiply_q30(earth_field_horizontal, Q30_HALF - yy - zz)
                                        + multiply_q30(earth_field_vertical, xz - wy));
            estimated_field.y = (int32_t)(multiply_q30(earth_field_horizontal, xy - wz)
                                        + multiply_q30(earth_field_vertical, wx + yz));
            estimated_field.z = (int32_t)(multiply_q30(earth_field_horizontal, wy + xz)
                                        + multiply_q30(earth_field_vertical, Q30_HALF - xx - yy));

            /* Errore di direzione: stesso principio della gravita', si somma al precedente */
            vector3_t magnetic_error = vector_cross_product_q30(&measured_field, &estimated_field);

            /* Di questo errore si tiene solo la parte attorno alla verticale: il
             * magnetometro deve correggere lo yaw e nient'altro. Un campo disturbato
             * (motori, batteria, ferro vicino) puo' cosi' sporcare la direzione, ma
             * non inclinare roll e pitch, che restano affidati alla gravita'.
             * La proiezione e' (errore . alto) * alto; estimated_gravity e' lunga
             * mezza unita', quindi ciascuno dei due fattori va raddoppiato. */
            int64_t error_around_vertical = 2 * (multiply_q30(magnetic_error.x, estimated_gravity.x)
                                               + multiply_q30(magnetic_error.y, estimated_gravity.y)
                                               + multiply_q30(magnetic_error.z, estimated_gravity.z));
            error_x += 2 * multiply_q30(error_around_vertical, estimated_gravity.x);
            error_y += 2 * multiply_q30(error_around_vertical, estimated_gravity.y);
            error_z += 2 * multiply_q30(error_around_vertical, estimated_gravity.z);
        }

        /* Parte integrale (facoltativa): accumula l'errore nel tempo. Se il
         * giroscopio ha un piccolo offset residuo, l'errore resta sempre dello
         * stesso segno e l'integrale cresce fino a compensarlo. */
        if (filter->integral_gain_thousandths > 0U) {
            /* integrale += 2 * Ki * errore * dt   (Ki in millesimi, dt in microsecondi) */
            int64_t integral_scale = 2 * (int64_t)filter->integral_gain_thousandths * (int64_t)time_step_microseconds;
            int64_t integral_divisor = GAIN_THOUSANDTHS_PER_UNIT * MICROSECONDS_PER_SECOND;
            filter->integral_error_x_rad_per_second_q30 += error_x * integral_scale / integral_divisor;
            filter->integral_error_y_rad_per_second_q30 += error_y * integral_scale / integral_divisor;
            filter->integral_error_z_rad_per_second_q30 += error_z * integral_scale / integral_divisor;
            rate_x += filter->integral_error_x_rad_per_second_q30;
            rate_y += filter->integral_error_y_rad_per_second_q30;
            rate_z += filter->integral_error_z_rad_per_second_q30;
        } else {
            /* Integrale disattivato: si azzera per non lasciare residui */
            filter->integral_error_x_rad_per_second_q30 = 0;
            filter->integral_error_y_rad_per_second_q30 = 0;
            filter->integral_error_z_rad_per_second_q30 = 0;
        }

        /* Parte proporzionale: la correzione vera e propria. L'errore viene
         * trasformato in una velocita' angolare aggiuntiva (2 * Kp * errore)
         * che spinge la stima verso le misure. */
        int64_t proportional_scale = 2 * (int64_t)proportional_gain_thousandths;
        rate_x += error_x * proportional_scale / GAIN_THOUSANDTHS_PER_UNIT;
        rate_y += error_y * proportional_scale / GAIN_THOUSANDTHS_PER_UNIT;
        rate_z += error_z * proportional_scale / GAIN_THOUSANDTHS_PER_UNIT;
    }

    /* PASSO 3 - Integrazione della velocita' angolare (gia' corretta).
     * La derivata del quaternione e' 0.5 * q * (0, velocita'): moltiplicata per
     * dt da' l'incremento di questo passo. Prima si calcolano i "mezzi angoli"
     * ruotati in questo intervallo: velocita' * dt / 2, in Q30. */
    int64_t half_step_divisor = 2 * MICROSECONDS_PER_SECOND;
    int64_t half_angle_x = rate_x * (int64_t)time_step_microseconds / half_step_divisor;
    int64_t half_angle_y = rate_y * (int64_t)time_step_microseconds / half_step_divisor;
    int64_t half_angle_z = rate_z * (int64_t)time_step_microseconds / half_step_divisor;

    /* Prodotto tra quaternioni q * (0, mezzi angoli), sommato a q */
    int64_t updated_w = qw + ((-qx * half_angle_x - qy * half_angle_y - qz * half_angle_z) >> Q30_SHIFT);
    int64_t updated_x = qx + (( qw * half_angle_x + qy * half_angle_z - qz * half_angle_y) >> Q30_SHIFT);
    int64_t updated_y = qy + (( qw * half_angle_y - qx * half_angle_z + qz * half_angle_x) >> Q30_SHIFT);
    int64_t updated_z = qz + (( qw * half_angle_z + qx * half_angle_y - qy * half_angle_x) >> Q30_SHIFT);

    /* PASSO 4 - L'integrazione allunga di poco il quaternione: si rinormalizza */
    quaternion_normalize_q30(updated_w, updated_x, updated_y, updated_z, &filter->orientation);
}

void orientation_filter_get_euler_angles(const orientation_filter_t *filter,
                                         euler_angles_t *euler_angles)
{
    const int64_t qw = filter->orientation.w;
    const int64_t qx = filter->orientation.x;
    const int64_t qy = filter->orientation.y;
    const int64_t qz = filter->orientation.z;

    /*
     * Conversione quaternione -> angoli di Eulero (sequenza yaw, pitch, roll).
     * Le formule classiche sono:
     *   roll  = atan2(2(wx + yz), 1 - 2(x^2 + y^2))
     *   pitch = asin (-2(xz - wy))
     *   yaw   = atan2(2(xy + wz), 1 - 2(y^2 + z^2))
     * Negli atan2 il fattore 2 comune a numeratore e denominatore si semplifica,
     * per questo qui compaiono le versioni "a meta'" (0.5 - ...).
     */

    /* Seno del pitch, limitato a [-1, 1] per sicurezza contro gli arrotondamenti */
    int64_t sine_of_pitch = -2 * (multiply_q30(qx, qz) - multiply_q30(qw, qy));
    if (sine_of_pitch > Q30_ONE)  sine_of_pitch = Q30_ONE;
    if (sine_of_pitch < -Q30_ONE) sine_of_pitch = -Q30_ONE;

    /* asin non e' disponibile: asin(s) = atan2(s, sqrt(1 - s^2)), e il coseno
     * si ricava con la radice intera (1 in Q30 al quadrato = 2^60) */
    int64_t cosine_of_pitch = (int64_t)integer_square_root(
        (uint64_t)(Q30_ONE * Q30_ONE - sine_of_pitch * sine_of_pitch));

    int32_t roll_microdegrees = arctangent2_microdegrees(
        multiply_q30(qw, qx) + multiply_q30(qy, qz),
        Q30_HALF - multiply_q30(qx, qx) - multiply_q30(qy, qy));
    int32_t pitch_microdegrees = arctangent2_microdegrees(sine_of_pitch, cosine_of_pitch);
    int32_t yaw_microdegrees = arctangent2_microdegrees(
        multiply_q30(qx, qy) + multiply_q30(qw, qz),
        Q30_HALF - multiply_q30(qy, qy) - multiply_q30(qz, qz));

    /* Il CORDIC lavora in microgradi; all'esterno esponiamo millesimi di grado */
    euler_angles->roll_millidegrees  = microdegrees_to_millidegrees(roll_microdegrees);
    euler_angles->pitch_millidegrees = microdegrees_to_millidegrees(pitch_microdegrees);
    euler_angles->yaw_millidegrees   = microdegrees_to_millidegrees(yaw_microdegrees);

    /* Direzione bussola. Nel nostro riferimento terrestre Y punta a ovest, quindi
     * uno yaw positivo (rotazione antioraria) significa girare verso ovest.
     * La bussola invece cresce in senso orario (nord 0, est 90): heading = -yaw,
     * riportato nell'intervallo 0..359999. */
    int32_t heading = -euler_angles->yaw_millidegrees;
    if (heading < 0)                        heading += MILLIDEGREES_FULL_TURN;
    if (heading >= MILLIDEGREES_FULL_TURN)  heading -= MILLIDEGREES_FULL_TURN;
    euler_angles->heading_millidegrees = heading;
}

/* ======================================================================== */
/*                       Calibrazione magnetometro                          */
/* ======================================================================== */
/*
 * Un magnetometro ideale, ruotato in tutte le direzioni, disegna una sfera
 * centrata nell'origine. In pratica:
 *  - le parti in ferro e i magneti vicini (motori!) spostano il centro
 *    della sfera: e' l'errore "hard iron", si corregge sottraendo un offset;
 *  - materiali ferromagnetici e differenze tra gli assi la schiacciano in un
 *    ellissoide: e' l'errore "soft iron", qui corretto in modo semplificato
 *    con una scala diversa per ogni asse.
 * Il metodo min/max registra gli estremi raggiunti su ogni asse: il centro e'
 * a meta' tra minimo e massimo, il raggio e' meta' della differenza.
 */

void magnetometer_calibration_reset(magnetometer_calibration_t *calibration)
{
    /* Minimi al valore piu' alto possibile e massimi al piu' basso: il primo
     * campione li sovrascrivera' entrambi */
    calibration->minimum.x = calibration->minimum.y = calibration->minimum.z = INT32_MAX;
    calibration->maximum.x = calibration->maximum.y = calibration->maximum.z = INT32_MIN;

    /* Calibrazione neutra: nessun offset, scala 1.0 */
    calibration->hard_iron_offset.x = calibration->hard_iron_offset.y = calibration->hard_iron_offset.z = 0;
    calibration->axis_scale_q16.x = calibration->axis_scale_q16.y = calibration->axis_scale_q16.z = Q16_ONE;
    calibration->sample_count = 0;
}

void magnetometer_calibration_add_sample(magnetometer_calibration_t *calibration,
                                         const vector3_t *magnetic_field)
{
    /* Aggiorna gli estremi raggiunti su ogni asse */
    if (magnetic_field->x < calibration->minimum.x) calibration->minimum.x = magnetic_field->x;
    if (magnetic_field->y < calibration->minimum.y) calibration->minimum.y = magnetic_field->y;
    if (magnetic_field->z < calibration->minimum.z) calibration->minimum.z = magnetic_field->z;
    if (magnetic_field->x > calibration->maximum.x) calibration->maximum.x = magnetic_field->x;
    if (magnetic_field->y > calibration->maximum.y) calibration->maximum.y = magnetic_field->y;
    if (magnetic_field->z > calibration->maximum.z) calibration->maximum.z = magnetic_field->z;
    calibration->sample_count++;
}

int32_t magnetometer_calibration_compute(magnetometer_calibration_t *calibration)
{
    const uint32_t minimum_sample_count = ((uint32_t)100);

    /* Troppi pochi campioni: la scheda non puo' essere stata ruotata abbastanza */
    if (calibration->sample_count < minimum_sample_count) {
        return -1;
    }

    /* Raggio su ogni asse = meta' dell'escursione (a 64 bit per non sforare) */
    int64_t radius_x = ((int64_t)calibration->maximum.x - calibration->minimum.x) / 2;
    int64_t radius_y = ((int64_t)calibration->maximum.y - calibration->minimum.y) / 2;
    int64_t radius_z = ((int64_t)calibration->maximum.z - calibration->minimum.z) / 2;
    if (radius_x <= 0 || radius_y <= 0 || radius_z <= 0) {
        return -1;   /* almeno un asse non e' stato ruotato */
    }
    int64_t average_radius = (radius_x + radius_y + radius_z) / 3;

    /* Hard iron: il centro della sfera, a meta' tra minimo e massimo */
    calibration->hard_iron_offset.x = (int32_t)(((int64_t)calibration->maximum.x + calibration->minimum.x) / 2);
    calibration->hard_iron_offset.y = (int32_t)(((int64_t)calibration->maximum.y + calibration->minimum.y) / 2);
    calibration->hard_iron_offset.z = (int32_t)(((int64_t)calibration->maximum.z + calibration->minimum.z) / 2);

    /* Soft iron semplificato: ogni asse viene riscalato in modo che il suo
     * raggio diventi uguale al raggio medio (ellissoide -> sfera) */
    calibration->axis_scale_q16.x = (int32_t)((average_radius << Q16_SHIFT) / radius_x);
    calibration->axis_scale_q16.y = (int32_t)((average_radius << Q16_SHIFT) / radius_y);
    calibration->axis_scale_q16.z = (int32_t)((average_radius << Q16_SHIFT) / radius_z);
    return 0;
}

void magnetometer_calibration_apply(const magnetometer_calibration_t *calibration,
                                    vector3_t *magnetic_field)
{
    /* Prima si toglie l'offset (centra la sfera), poi si applica la scala Q16
     * (moltiplicazione a 64 bit e shift di 16 per tornare all'unita' originale) */
    magnetic_field->x = (int32_t)((((int64_t)magnetic_field->x - calibration->hard_iron_offset.x)
                                  * calibration->axis_scale_q16.x) >> Q16_SHIFT);
    magnetic_field->y = (int32_t)((((int64_t)magnetic_field->y - calibration->hard_iron_offset.y)
                                  * calibration->axis_scale_q16.y) >> Q16_SHIFT);
    magnetic_field->z = (int32_t)((((int64_t)magnetic_field->z - calibration->hard_iron_offset.z)
                                  * calibration->axis_scale_q16.z) >> Q16_SHIFT);
}
