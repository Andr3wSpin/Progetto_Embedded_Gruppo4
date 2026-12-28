/**
 * ultrasonic_sensors.h - Tre sensori a ultrasuoni HC-SR04 su NUCLEO-G474RE
 *
 * Solo polling: niente interrupt, niente DMA, niente RTOS, niente HAL_Delay.
 * Solo aritmetica intera, solo tipi di <stdint.h>.
 *
 * Collegamenti:
 *  - ogni sensore ha un pin GPIO di uscita per il TRIGGER;
 *  - i tre pin ECHO vanno sui canali 1, 2 e 3 di UN SOLO timer
 *    (sensore 0 -> CH1, sensore 1 -> CH2, sensore 2 -> CH3).
 *    Il timer li combina in XOR e misura in hardware la durata dell'impulso
 *    del sensore attivo; la libreria legge il risultato quando vuole.
 *
 * ---------------------------------------------------------------------------
 * CONFIGURAZIONE DI RIFERIMENTO (progetto CubeMX G474.ioc, NUCLEO-G474RE)
 * ---------------------------------------------------------------------------
 *
 *   Sensore | TRIGGER (GPIO_Output) | ECHO (diretto, pin 5 V tolerant)
 *   --------+-----------------------+---------------------------------
 *      0    | PB5  (D4)             | PA8  (D7)  TIM1_CH1
 *      1    | PB10 (D6)             | PA9  (D8)  TIM1_CH2
 *      2    | PC7  (D9)             | PA10 (D2)  TIM1_CH3
 *
 *   Alimentazione dei sensori: 5 V e GND della Nucleo.
 *   Su ogni ECHO: resistenza ESTERNA da 47 kOhm verso GND (pull-down), perche'
 *   con l'XOR un ECHO flottante (sensore scollegato) falserebbe tutte le misure.
 *   Il pull-down interno NON va usato: con 5 V in ingresso pull-up e pull-down
 *   interni devono restare disattivati.
 *
 * Impostazioni CubeMX:
 *  - Timers > TIM1 > Mode:
 *      Combined Channels = "XOR ON / Hall Sensor Mode"
 *      (assegna CH1, CH2, CH3; di default li mette su PC0, PC1, PC2:
 *       vanno spostati su PA8, PA9, PA10 cliccando il pin e scegliendo
 *       TIM1_CH1 / TIM1_CH2 / TIM1_CH3)
 *      Tutti gli altri campi: Disable.
 *  - Timers > TIM1 > Configuration:
 *      Parameter Settings: lasciare i default (prescaler, periodo, canali e
 *        modo slave vengono riscritti da ultrasonic_sensors_start()).
 *      NVIC Settings: nessun interrupt abilitato.
 *      DMA Settings: nessuno.
 *      GPIO Settings: PA8, PA9, PA10 con "No pull-up and no pull-down".
 *  - Pinout: PB5, PB10, PC7 = GPIO_Output, livello iniziale Low,
 *      push-pull, nessun pull-up/pull-down, velocita' Low.
 *  - Clock Configuration: SYSCLK 170 MHz, APB2 /1 -> "APB2 timer clocks"
 *      = 170 MHz (TIM1 e' su APB2). Deve coincidere con
 *      ULTRASONIC_TIMER_INPUT_CLOCK_HERTZ.
 *
 * Codice generato e codice utente:
 *  - CubeMX genera MX_TIM1_Init() con HAL_TIMEx_HallSensor_Init(): va bene
 *    cosi', ultrasonic_sensors_start() riconfigura il timer per la misura
 *    (XOR mantenuto, PWM input su TI1, modo slave reset, conteggio a 1 MHz).
 *  - CubeMX inserisce anche HAL_PWREx_DisableUCPDDeadBattery() in
 *    HAL_MspInit(): deve restare, perche' PA9/PA10 sono anche pin "dead
 *    battery" dell'USB-C e, se la funzione fosse attiva, alzandosi
 *    inserirebbero pull-down da 5,1 kOhm su PB4 e PB6.
 *
 *   static const ultrasonic_trigger_pin_t triggers[ULTRASONIC_SENSOR_COUNT] = {
 *       { GPIOB, GPIO_PIN_5  },   // sensore 0, ECHO su PA8  (TIM1_CH1)
 *       { GPIOB, GPIO_PIN_10 },   // sensore 1, ECHO su PA9  (TIM1_CH2)
 *       { GPIOC, GPIO_PIN_7  },   // sensore 2, ECHO su PA10 (TIM1_CH3)
 *   };
 * ---------------------------------------------------------------------------
 *
 * Uso:
 *   ultrasonic_sensors_start(&htim1, triggers);         // una volta, ritorna subito
 *   ultrasonic_sensors_request_reading();               // misura i 3 sensori, uno dopo l'altro
 *   ogni 1-5 ms:
 *     if (ultrasonic_sensors_update() == ULTRASONIC_READING_IDLE) {
 *         // lettura finita: i 3 risultati sono pronti
 *         ultrasonic_sensors_get_measurement(0, &measurement);
 *     }
 *
 * Nessuna protezione tra thread: chiama tutte le funzioni dallo stesso contesto
 * oppure proteggile tu.
 */
#ifndef ULTRASONIC_SENSORS_H
#define ULTRASONIC_SENSORS_H

#include <stdint.h>
#include "stm32g4xx_hal.h"

/* Al massimo 3: l'XOR del timer combina solo i canali 1, 2 e 3 */
#define ULTRASONIC_SENSOR_COUNT                            ((uint8_t)3)

/* Frequenza di clock in ingresso ai timer (con la configurazione tipica della
 * G474RE a 170 MHz e APB senza divisore). Se il tuo clock e' diverso cambiala. */
#ifndef ULTRASONIC_TIMER_INPUT_CLOCK_HERTZ
#define ULTRASONIC_TIMER_INPUT_CLOCK_HERTZ                 ((uint32_t)170000000)
#endif

/* Tempo minimo tra due trigger consecutivi (anche di sensori diversi):
 * lascia spegnere gli echi della misura precedente. Il datasheet HC-SR04 consiglia 60 ms. */
#ifndef ULTRASONIC_MINIMUM_TRIGGER_INTERVAL_MICROSECONDS
#define ULTRASONIC_MINIMUM_TRIGGER_INTERVAL_MICROSECONDS   ((uint32_t)60000)
#endif

/* Oltre questo tempo dal trigger senza un impulso di eco completo: nessuna risposta.
 * Deve superare l'impulso "nessun ostacolo" del modulo (57 ms misurati) e restare
 * sotto i 65,5 ms, dove il contatore a 16 bit del timer ripartirebbe da zero. */
#ifndef ULTRASONIC_ECHO_TIMEOUT_MICROSECONDS
#define ULTRASONIC_ECHO_TIMEOUT_MICROSECONDS               ((uint32_t)65000)
#endif

/* Se un ECHO resta alto oltre questo tempo si considera bloccato: i sensori danno
 * NO_ECHO finche' non torna basso, perche' con l'XOR falserebbe tutte le misure */
#ifndef ULTRASONIC_ECHO_RELEASE_TIMEOUT_MICROSECONDS
#define ULTRASONIC_ECHO_RELEASE_TIMEOUT_MICROSECONDS       ((uint32_t)250000)
#endif

/* Portata utile: sotto i 2 cm l'HC-SR04 non e' affidabile, oltre i 3 m la misura viene scartata */
#define ULTRASONIC_MINIMUM_DISTANCE_MILLIMETERS            ((uint32_t)20)
#define ULTRASONIC_MAXIMUM_DISTANCE_MILLIMETERS            ((uint32_t)3000)

typedef enum {
    ULTRASONIC_MEASUREMENT_NOT_AVAILABLE = 0,   /* nessuna misura ancora completata */
    ULTRASONIC_MEASUREMENT_VALID,               /* distanza valida */
    ULTRASONIC_MEASUREMENT_OUT_OF_RANGE,        /* il sensore funziona ma non c'e' nulla in portata (nessun ostacolo, oppure sotto i 2 cm) */
    ULTRASONIC_MEASUREMENT_NO_ECHO              /* nessuna misura affidabile: sensore scollegato o guasto. NON significa via libera */
} ultrasonic_measurement_status_t;

typedef struct {
    ultrasonic_measurement_status_t status;
    uint32_t distance_millimeters;           /* significativo solo se status = VALID */
    uint32_t echo_duration_microseconds;     /* durata grezza dell'impulso, utile per debug */
    uint32_t measurement_count;              /* cresce a ogni nuova misura: serve a riconoscere i dati freschi */
} ultrasonic_measurement_t;

typedef enum {
    ULTRASONIC_READING_IDLE = 0,      /* nessuna lettura in corso: i risultati sono stabili */
    ULTRASONIC_READING_IN_PROGRESS    /* i sensori vengono misurati uno dopo l'altro */
} ultrasonic_reading_state_t;

/* Pin TRIGGER di un sensore */
typedef struct {
    GPIO_TypeDef *port;   /* es. GPIOA */
    uint16_t      pin;    /* es. GPIO_PIN_8 */
} ultrasonic_trigger_pin_t;

/**
 * Configura il timer (XOR dei canali 1-3 + PWM input), lo avvia e porta bassi i trigger.
 * Ritorna subito. HAL_OK se il timer e' stato configurato.
 * timer: il timer con i tre ECHO su CH1, CH2, CH3 (es. &htim1).
 * triggers: i pin TRIGGER, nello stesso ordine dei canali.
 */
HAL_StatusTypeDef ultrasonic_sensors_start(TIM_HandleTypeDef *timer,
                                           const ultrasonic_trigger_pin_t triggers[ULTRASONIC_SENSOR_COUNT]);

/**
 * Chiede una lettura: i sensori verranno misurati uno dopo l'altro, a partire
 * dal sensore 0, dalle prossime chiamate di update. Ritorna subito.
 * HAL_OK se accettata, HAL_BUSY se una lettura e' gia' in corso,
 * HAL_ERROR se la libreria non e' stata avviata.
 * Durata tipica di una lettura: circa 130-190 ms (60 ms tra un trigger e l'altro).
 */
HAL_StatusTypeDef ultrasonic_sensors_request_reading(void);

/** Stato della lettura, senza far avanzare nulla. */
ultrasonic_reading_state_t ultrasonic_sensors_get_reading_state(void);

/**
 * Fa avanzare la lettura in corso. Da chiamare ogni 1-5 ms: non attende mai.
 * Con chiamate piu' rade "nessun ostacolo" puo' diventare NO_ECHO, mai una distanza falsa.
 * Il tempo trascorso dalla chiamata precedente viene misurato internamente
 * con il contatore di cicli del core (DWT).
 * Ritorna lo stato della lettura: quando torna IDLE i risultati sono pronti.
 */
ultrasonic_reading_state_t ultrasonic_sensors_update(void);

/** Copia l'ultima misura del sensore indicato (0 .. ULTRASONIC_SENSOR_COUNT-1). */
void ultrasonic_sensors_get_measurement(uint8_t sensor_index, ultrasonic_measurement_t *measurement);

#endif /* ULTRASONIC_SENSORS_H */
