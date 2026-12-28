/**
 * ultrasonic_sensors.c - Tre HC-SR04 in polling, misura dell'eco in hardware
 *
 * COME FUNZIONA UN HC-SR04
 *  1. Si porta alto il pin TRIGGER per almeno 10 microsecondi.
 *  2. Il sensore emette un breve treno di ultrasuoni a 40 kHz.
 *  3. Il pin ECHO va alto e resta alto finche' l'eco non torna indietro
 *     Se non trova nessun ostacolo lo tiene alto per un tempo fisso, che
 *     dipende dal modulo: circa 38 ms secondo il datasheet, 57 ms misurati
 *     sui sensori di questo progetto.
 *  4. La durata dell'impulso ECHO e' il tempo di andata e ritorno del suono:
 *       distanza = durata * velocita' del suono / 2
 *
 * PERCHE' I TIMER IN MODALITA' "PWM INPUT"
 * Per misurare l'impulso con precisione al microsecondo servirebbe guardare
 * il pin nell'istante esatto dei due fronti, cosa impossibile in polling.
 * La modalita' PWM input fa tutto in hardware:
 *  - fronte di salita sul canale 1 -> il contatore riparte da zero (modo slave "reset");
 *  - fronte di discesa -> il valore del contatore viene copiato nel registro
 *    di cattura del canale 2 (CCR2) e si alza il flag CC2.
 * Il contatore conta a 1 MHz, quindi CCR2 e' direttamente la durata in
 * microsecondi. Il valore resta li' finche' non lo leggiamo: possiamo
 * controllarlo con comodo a ogni chiamata di update.
 *
 * PERCHE' UN SENSORE ALLA VOLTA
 * Gli ultrasuoni di un sensore possono rimbalzare e arrivare a un altro, che
 * li scambierebbe per il proprio eco. Per evitarlo si misura un solo sensore
 * alla volta e si aspetta che gli echi si spengano prima del successivo
 * (ULTRASONIC_MINIMUM_TRIGGER_INTERVAL_MICROSECONDS).
 *
 * UN SOLO TIMER PER TRE SENSORI: L'INGRESSO IN XOR
 * I timer STM32 possono combinare i pin CH1, CH2 e CH3 in XOR su un unico
 * ingresso interno TI1 (bit TI1S del registro CR2, pensato in origine per i
 * sensori di Hall dei motori brushless). Visto che si misura un sensore alla
 * volta, gli altri due hanno l'ECHO basso: l'XOR di "impulso, 0, 0" e'
 * l'impulso stesso. Il timer vede quindi sempre e solo l'ECHO del sensore
 * attivo, e la modalita' PWM input funziona come se ci fosse un solo pin.
 * Condizione necessaria: a riposo ogni pin ECHO deve essere BASSO, anche se il
 * sensore e' scollegato: per questo si consiglia un pull-down ESTERNO su ogni ECHO
 * (quello interno non va usato con 5 V in ingresso).
 *
 * LETTURA SU RICHIESTA
 * La libreria non misura in continuazione: l'utente chiede una lettura con
 * ultrasonic_sensors_request_reading() e le chiamate di update misurano i tre
 * sensori uno dopo l'altro, poi si fermano. Per una lettura continua basta
 * chiederne una nuova appena la precedente e' finita.
 *
 * TEMPO
 * Intervalli tra trigger e timeout richiedono di sapere quanto tempo passa tra
 * un update e l'altro. Lo misura la libreria stessa con il contatore di cicli
 * del core (DWT): l'utente deve solo chiamare update, senza parametri.
 *
 * CICLO DI UNA LETTURA (macchina a stati, un passo per update)
 *   IDLE --richiesta di lettura--> WAITING_INTERVAL, si parte dal sensore 0
 *   WAITING_INTERVAL --intervallo trascorso ed ECHO basso--> TRIGGER_HIGH (pin alto, catture azzerate)
 *   TRIGGER_HIGH --update successivo--> WAITING_ECHO (pin basso)
 *   WAITING_ECHO --impulso completo o timeout--> risultato salvato, poi:
 *       se c'e' un altro sensore -> WAITING_INTERVAL con il sensore successivo
 *       se era l'ultimo          -> IDLE, lettura completata
 */
#include "ultrasonic_sensors.h"

#define TIMER_TICK_FREQUENCY_HERTZ            ((uint32_t)1000000)   /* 1 tick = 1 microsecondo */
#define TIMER_MAXIMUM_PERIOD                  ((uint32_t)0xFFFF)    /* va bene anche per i timer a 16 bit */
#define MICROSECONDS_PER_SECOND               ((uint64_t)1000000)
#define MICROSECONDS_PER_SECOND_32_BIT        ((uint32_t)1000000)

/* Velocita' del suono nell'aria a circa 20 gradi: 343 m/s = 343000 mm/s.
 * Tra 0 e 30 gradi varia di circa il 5%: per questo uso e' trascurabile. */
#define SPEED_OF_SOUND_MILLIMETERS_PER_SECOND ((uint64_t)343000)

typedef enum {
    PHASE_IDLE = 0,               /* nessuna lettura richiesta: i sensori sono fermi */
    PHASE_WAITING_INTERVAL,       /* attesa che si spengano gli echi della misura precedente */
    PHASE_TRIGGER_HIGH,           /* trigger alto, verra' abbassato al prossimo update */
    PHASE_WAITING_ECHO            /* attesa che il timer abbia catturato l'impulso completo */
} measurement_phase_t;

/* ---------------- Stato del modulo ---------------- */
static TIM_HandleTypeDef         *echo_timer;
static ultrasonic_trigger_pin_t   trigger_pins[ULTRASONIC_SENSOR_COUNT];
static ultrasonic_measurement_t   sensor_measurements[ULTRASONIC_SENSOR_COUNT];
static uint8_t                    active_sensor_index;
static measurement_phase_t        current_phase;
static uint32_t                   time_since_last_trigger_microseconds;
static uint8_t                    echo_line_still_high;   /* 1 = un impulso e' cominciato e non risulta ancora finito */
static uint8_t                    library_started;

/* Misura del tempo: ultimo valore letto del contatore di cicli e cicli
 * avanzati dalla conversione precedente (meno di un microsecondo) */
static uint32_t                   previous_cycle_count;
static uint32_t                   leftover_cycles;

/* ======================================================================== */
/*                      Misura del tempo trascorso                          */
/* ======================================================================== */
/*
 * Il DWT (Data Watchpoint and Trace) e' un blocco di debug presente nel core
 * Cortex-M4. Contiene CYCCNT, un contatore a 32 bit che avanza di uno a ogni
 * ciclo di clock della CPU. La differenza tra due letture da' i cicli
 * trascorsi; dividendo per i cicli in un microsecondo si ottiene il tempo.
 *
 * Limiti da conoscere:
 *  - a 170 MHz il contatore fa un giro completo ogni ~25 s: tra due update
 *    deve passare meno di cosi' (in pratica sempre, se l'update e' periodico);
 *  - il contatore si ferma quando la CPU dorme (WFI, modi a basso consumo):
 *    in quel caso il tempo misurato sarebbe inferiore al reale.
 */

static void start_elapsed_time_measurement(void)
{
    /* Abilita il blocco di trace (necessario per far funzionare il DWT) */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    /* Avvia il contatore. Non lo azzeriamo: altri strumenti (debugger, trace)
     * potrebbero usarlo, e a noi interessano solo le differenze */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    previous_cycle_count = DWT->CYCCNT;
    leftover_cycles = (uint32_t)0;
}

/** Microsecondi trascorsi dalla chiamata precedente (o dallo start). */
static uint32_t measure_elapsed_microseconds(void)
{
    uint32_t current_cycle_count = DWT->CYCCNT;

    /* La sottrazione tra interi senza segno da' il risultato giusto anche se
     * nel frattempo il contatore e' ripartito da zero */
    uint32_t elapsed_cycles = (current_cycle_count - previous_cycle_count) + leftover_cycles;
    previous_cycle_count = current_cycle_count;

    /* SystemCoreClock e' la frequenza della CPU, aggiornata da CubeMX/HAL.
     * Si presume un multiplo di 1 MHz (es. 170 MHz), come in tutte le configurazioni usuali. */
    uint32_t cycles_per_microsecond = SystemCoreClock / MICROSECONDS_PER_SECOND_32_BIT;

    /* I cicli che non arrivano a un microsecondo intero si sommano alla misura successiva */
    leftover_cycles = elapsed_cycles % cycles_per_microsecond;
    return elapsed_cycles / cycles_per_microsecond;
}

/* ======================================================================== */
/*                         Configurazione dei timer                         */
/* ======================================================================== */

/**
 * Configura il timer in modalita' PWM input sul segnale TI1, che grazie
 * all'XOR e' l'ECHO del sensore attivo:
 *  - canale 1: cattura il fronte di SALITA dell'ECHO (ingresso diretto TI1);
 *  - canale 2: cattura il fronte di DISCESA dello stesso pin (ingresso indiretto,
 *    cioe' collegato internamente a TI1 invece che al proprio pin);
 *  - modo slave "reset" comandato dal fronte di salita: il contatore riparte da
 *    zero all'inizio di ogni impulso, quindi la cattura del canale 2 e' gia' la durata.
 * Infine il prescaler porta il conteggio a 1 MHz.
 */
static HAL_StatusTypeDef configure_echo_timer(TIM_HandleTypeDef *timer)
{
    TIM_IC_InitTypeDef     channel_configuration = {0};
    TIM_SlaveConfigTypeDef slave_configuration = {0};

    /* Combina i pin CH1, CH2 e CH3 in XOR sull'ingresso TI1 */
    timer->Instance->CR2 |= TIM_CR2_TI1S;

    /* Canale 1: fronte di salita, da TI1 (cioe' dall'XOR dei tre pin) */
    channel_configuration.ICPolarity  = TIM_INPUTCHANNELPOLARITY_RISING;
    channel_configuration.ICSelection = TIM_ICSELECTION_DIRECTTI;
    channel_configuration.ICPrescaler = TIM_ICPSC_DIV1;
    channel_configuration.ICFilter    = ((uint32_t)0);
    if (HAL_TIM_IC_ConfigChannel(timer, &channel_configuration, TIM_CHANNEL_1) != HAL_OK) {
        return HAL_ERROR;
    }

    /* Canale 2: fronte di discesa, sempre da TI1 (ingresso "indiretto":
     * il canale 2 non guarda il proprio pin, che qui serve all'XOR) */
    channel_configuration.ICPolarity  = TIM_INPUTCHANNELPOLARITY_FALLING;
    channel_configuration.ICSelection = TIM_ICSELECTION_INDIRECTTI;
    if (HAL_TIM_IC_ConfigChannel(timer, &channel_configuration, TIM_CHANNEL_2) != HAL_OK) {
        return HAL_ERROR;
    }

    /* Il fronte di salita del canale 1 azzera il contatore */
    slave_configuration.SlaveMode        = TIM_SLAVEMODE_RESET;
    slave_configuration.InputTrigger     = TIM_TS_TI1FP1;
    slave_configuration.TriggerPolarity  = TIM_TRIGGERPOLARITY_RISING;
    slave_configuration.TriggerPrescaler = TIM_TRIGGERPRESCALER_DIV1;
    slave_configuration.TriggerFilter    = ((uint32_t)0);
    if (HAL_TIM_SlaveConfigSynchro(timer, &slave_configuration) != HAL_OK) {
        return HAL_ERROR;
    }

    /* Conteggio a 1 MHz: il prescaler divide per (valore + 1).
     * Il nuovo prescaler viene caricato solo a un evento di update, che
     * generiamo a mano; quell'evento alza il flag di update, che si azzera subito. */
    __HAL_TIM_SET_PRESCALER(timer, (ULTRASONIC_TIMER_INPUT_CLOCK_HERTZ / TIMER_TICK_FREQUENCY_HERTZ) - ((uint32_t)1));
    __HAL_TIM_SET_AUTORELOAD(timer, TIMER_MAXIMUM_PERIOD);
    timer->Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(timer, TIM_FLAG_UPDATE);

    /* Avvio delle due catture (senza interrupt) */
    if (HAL_TIM_IC_Start(timer, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_IC_Start(timer, TIM_CHANNEL_2) != HAL_OK) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

/* ======================================================================== */
/*                          Supporto alla misura                            */
/* ======================================================================== */

/* Dimentica qualsiasi cattura precedente, cosi' i flag che troveremo alzati
 * apparterranno di sicuro alla misura appena avviata */
static void clear_echo_captures(void)
{
    __HAL_TIM_CLEAR_FLAG(echo_timer, TIM_FLAG_CC1 | TIM_FLAG_CC2 | TIM_FLAG_CC1OF | TIM_FLAG_CC2OF);
}

/* L'impulso e' completo quando il timer ha visto sia il fronte di salita
 * (CC1) sia quello di discesa (CC2) DOPO l'azzeramento dei flag. Controllare
 * anche CC1 evita di usare un impulso iniziato prima del nostro trigger. */
static uint8_t echo_pulse_is_complete(void)
{
    return (__HAL_TIM_GET_FLAG(echo_timer, TIM_FLAG_CC1) != 0U &&
            __HAL_TIM_GET_FLAG(echo_timer, TIM_FLAG_CC2) != 0U) ? ((uint8_t)1) : ((uint8_t)0);
}

/* distanza = durata * velocita' / 2 (il suono fa andata e ritorno).
 * Calcolo a 64 bit: 65535 us * 343000 mm/s supera il massimo di un intero a 32 bit. */
static uint32_t echo_duration_to_millimeters(uint32_t echo_duration_microseconds)
{
    uint64_t round_trip_millimeters_times_million =
        (uint64_t)echo_duration_microseconds * SPEED_OF_SOUND_MILLIMETERS_PER_SECOND;
    return (uint32_t)(round_trip_millimeters_times_million / (((uint64_t)2) * MICROSECONDS_PER_SECOND));
}

/* Salva il risultato del sensore attivo e incrementa il suo contatore di misure */
static void store_measurement(ultrasonic_measurement_status_t status,
                              uint32_t distance_millimeters,
                              uint32_t echo_duration_microseconds)
{
    ultrasonic_measurement_t *measurement = &sensor_measurements[active_sensor_index];
    measurement->status = status;
    measurement->distance_millimeters = distance_millimeters;
    measurement->echo_duration_microseconds = echo_duration_microseconds;
    measurement->measurement_count++;
}

/* Passa al sensore successivo; dopo l'ultimo la lettura e' completa e ci si ferma */
static void advance_to_next_sensor(void)
{
    active_sensor_index++;
    if (active_sensor_index >= ULTRASONIC_SENSOR_COUNT) {
        active_sensor_index = ((uint8_t)0);
        current_phase = PHASE_IDLE;
        return;
    }
    current_phase = PHASE_WAITING_INTERVAL;
}

/* L'ECHO dell'ultimo sensore misurato e' tornato basso? Serve saperlo prima di
 * un nuovo trigger: con l'XOR una linea rimasta alta capovolgerebbe il segnale
 * del sensore successivo. Il fronte di discesa alza il flag CC2. */
static uint8_t echo_line_is_low(void)
{
    if (echo_line_still_high != 0U && __HAL_TIM_GET_FLAG(echo_timer, TIM_FLAG_CC2) != 0U) {
        echo_line_still_high = ((uint8_t)0);
    }
    return (echo_line_still_high == 0U) ? ((uint8_t)1) : ((uint8_t)0);
}

/* Fase finale: se e' passato troppo tempo registra l'assenza di eco, se
 * l'impulso e' completo calcola la distanza, altrimenti non fa nulla e riprova
 * al prossimo update */
static void check_echo(void)
{
    /* Il tempo massimo si controlla per primo: oltre i 65,5 ms il contatore a 16 bit
     * del timer riparte da zero, e un impulso cosi' lungo darebbe una durata piccola,
     * cioe' una distanza falsa ma credibile. Meglio scartarlo. */
    if (time_since_last_trigger_microseconds >= ULTRASONIC_ECHO_TIMEOUT_MICROSECONDS) {
        /* Impulso cominciato (CC1) ma non finito (CC2): la linea e' ancora alta */
        echo_line_still_high = (__HAL_TIM_GET_FLAG(echo_timer, TIM_FLAG_CC1) != 0U &&
                                __HAL_TIM_GET_FLAG(echo_timer, TIM_FLAG_CC2) == 0U) ? ((uint8_t)1) : ((uint8_t)0);
        store_measurement(ULTRASONIC_MEASUREMENT_NO_ECHO, ((uint32_t)0), ((uint32_t)0));
        advance_to_next_sensor();
        return;
    }

    if (echo_pulse_is_complete() != 0U) {
        /* Contatore a 1 MHz azzerato sul fronte di salita: CCR2 = durata in microsecondi.
         * Leggere CCR2 azzera anche il suo flag. */
        uint32_t echo_duration_microseconds = __HAL_TIM_GET_COMPARE(echo_timer, TIM_CHANNEL_2);
        uint32_t distance_millimeters = echo_duration_to_millimeters(echo_duration_microseconds);

        /* Fuori portata: troppo vicino, oltre i 3 m, oppure impulso "lungo" senza ostacolo */
        if (distance_millimeters < ULTRASONIC_MINIMUM_DISTANCE_MILLIMETERS ||
            distance_millimeters > ULTRASONIC_MAXIMUM_DISTANCE_MILLIMETERS) {
            store_measurement(ULTRASONIC_MEASUREMENT_OUT_OF_RANGE, ((uint32_t)0), echo_duration_microseconds);
        } else {
            store_measurement(ULTRASONIC_MEASUREMENT_VALID, distance_millimeters, echo_duration_microseconds);
        }
        advance_to_next_sensor();
    }
}

/* ======================================================================== */
/*                              API pubblica                                */
/* ======================================================================== */

HAL_StatusTypeDef ultrasonic_sensors_start(TIM_HandleTypeDef *timer,
                                           const ultrasonic_trigger_pin_t triggers[ULTRASONIC_SENSOR_COUNT])
{
    HAL_StatusTypeDef result;

    echo_timer = timer;

    for (uint8_t sensor_index = ((uint8_t)0); sensor_index < ULTRASONIC_SENSOR_COUNT; sensor_index++) {
        trigger_pins[sensor_index] = triggers[sensor_index];

        /* Trigger a riposo (basso) */
        HAL_GPIO_WritePin(triggers[sensor_index].port, triggers[sensor_index].pin, GPIO_PIN_RESET);

        /* Nessuna misura ancora disponibile */
        sensor_measurements[sensor_index].status = ULTRASONIC_MEASUREMENT_NOT_AVAILABLE;
        sensor_measurements[sensor_index].distance_millimeters = ((uint32_t)0);
        sensor_measurements[sensor_index].echo_duration_microseconds = ((uint32_t)0);
        sensor_measurements[sensor_index].measurement_count = ((uint32_t)0);
    }

    /* Un solo timer per tutti i sensori */
    result = configure_echo_timer(echo_timer);

    /* In attesa di una richiesta di lettura. Il tempo dall'ultimo trigger viene
     * posto al minimo richiesto, cosi' la prima lettura parte subito */
    active_sensor_index = ((uint8_t)0);
    current_phase = PHASE_IDLE;
    time_since_last_trigger_microseconds = ULTRASONIC_MINIMUM_TRIGGER_INTERVAL_MICROSECONDS;
    echo_line_still_high = ((uint8_t)0);

    /* Da qui parte il cronometro interno */
    start_elapsed_time_measurement();
    library_started = (result == HAL_OK) ? ((uint8_t)1) : ((uint8_t)0);
    return result;
}

HAL_StatusTypeDef ultrasonic_sensors_request_reading(void)
{
    if (library_started == 0U) {
        return HAL_ERROR;
    }
    /* Una lettura alla volta: se e' gia' in corso la richiesta viene rifiutata */
    if (current_phase != PHASE_IDLE) {
        return HAL_BUSY;
    }
    /* Si riparte dal sensore 0. Il primo trigger partira' appena e' passato
     * l'intervallo minimo dall'ultimo trigger della lettura precedente */
    active_sensor_index = ((uint8_t)0);
    current_phase = PHASE_WAITING_INTERVAL;
    return HAL_OK;
}

ultrasonic_reading_state_t ultrasonic_sensors_get_reading_state(void)
{
    return (current_phase == PHASE_IDLE) ? ULTRASONIC_READING_IDLE : ULTRASONIC_READING_IN_PROGRESS;
}

ultrasonic_reading_state_t ultrasonic_sensors_update(void)
{
    if (library_started == 0U) {
        return ULTRASONIC_READING_IDLE;
    }

    /* Tempo trascorso dall'update precedente, misurato internamente */
    uint32_t elapsed_microseconds = measure_elapsed_microseconds();

    /* Cronometro dall'ultimo trigger, con saturazione per non tornare a zero
     * se l'update non viene chiamato per molto tempo */
    if (time_since_last_trigger_microseconds > UINT32_MAX - elapsed_microseconds) {
        time_since_last_trigger_microseconds = UINT32_MAX;
    } else {
        time_since_last_trigger_microseconds += elapsed_microseconds;
    }

    const ultrasonic_trigger_pin_t *trigger = &trigger_pins[active_sensor_index];

    switch (current_phase) {
    case PHASE_IDLE:
        /* Nessuna lettura richiesta: si continua solo a contare il tempo,
         * cosi' la prossima richiesta sa quanto e' passato dall'ultimo trigger */
        break;

    case PHASE_WAITING_INTERVAL:
        /* Gli echi della misura precedente si sono spenti? Allora si avvia la
         * prossima: catture azzerate PRIMA di alzare il trigger, cosi' il timer
         * e' pronto anche se il sensore risponde subito */
        if (time_since_last_trigger_microseconds < ULTRASONIC_MINIMUM_TRIGGER_INTERVAL_MICROSECONDS) {
            break;
        }
        if (echo_line_is_low() != 0U) {
            clear_echo_captures();
            HAL_GPIO_WritePin(trigger->port, trigger->pin, GPIO_PIN_SET);
            current_phase = PHASE_TRIGGER_HIGH;
        } else if (time_since_last_trigger_microseconds >= ULTRASONIC_ECHO_RELEASE_TIMEOUT_MICROSECONDS) {
            /* Una linea ECHO e' bloccata alta (guasto): nessuna misura sarebbe
             * affidabile, quindi si segnala NO_ECHO invece di restare fermi */
            store_measurement(ULTRASONIC_MEASUREMENT_NO_ECHO, ((uint32_t)0), ((uint32_t)0));
            advance_to_next_sensor();
        }
        break;

    case PHASE_TRIGGER_HIGH:
        /* Il trigger e' rimasto alto per un intero intervallo tra due update,
         * ben piu' dei 10 microsecondi richiesti: lo si abbassa senza alcuna attesa.
         * Il sensore parte adesso, sul fronte di discesa: da qui si conta il tempo. */
        HAL_GPIO_WritePin(trigger->port, trigger->pin, GPIO_PIN_RESET);
        time_since_last_trigger_microseconds = ((uint32_t)0);
        current_phase = PHASE_WAITING_ECHO;
        break;

    case PHASE_WAITING_ECHO:
    default:
        check_echo();
        break;
    }
    return ultrasonic_sensors_get_reading_state();
}

void ultrasonic_sensors_get_measurement(uint8_t sensor_index, ultrasonic_measurement_t *measurement)
{
    /* Indice non valido: si restituisce "nessuna misura" invece di leggere fuori dall'array */
    if (sensor_index >= ULTRASONIC_SENSOR_COUNT) {
        measurement->status = ULTRASONIC_MEASUREMENT_NOT_AVAILABLE;
        measurement->distance_millimeters = ((uint32_t)0);
        measurement->echo_duration_microseconds = ((uint32_t)0);
        measurement->measurement_count = ((uint32_t)0);
        return;
    }
    *measurement = sensor_measurements[sensor_index];
}
