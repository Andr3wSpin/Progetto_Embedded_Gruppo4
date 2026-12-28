/**
 * sd_logger.h - Log in sola scrittura su microSD per STEVAL-ROBKIT1 (STM32H725)
 *
 * Si scrive quello che si vuole, quando si vuole: testo o byte qualsiasi, di
 * lunghezza qualsiasi. I dati finiscono in un file normale (LOG00001.TXT,
 * LOG00002.TXT...) che si apre da qualunque PC. A ogni avvio nasce un file nuovo:
 * i file gia' presenti sulla scheda non vengono mai modificati ne' cancellati.
 *
 * Solo polling: niente interrupt, niente DMA, niente RTOS, niente HAL_Delay.
 * Solo aritmetica intera, solo tipi di <stdint.h>. Nessuna libreria esterna
 * (niente FatFs): il formato FAT32 e' gestito qui dentro.
 *
 * ---------------------------------------------------------------------------
 * CONFIGURAZIONE DI RIFERIMENTO (progetto CubeMX H725.ioc)
 * ---------------------------------------------------------------------------
 *
 *   Modulo SD | Connettore CN1 (40 pin) | STM32H725
 *   ----------+-------------------------+------------------------------
 *   MOSI      | pin 19                  | PJ10  SPI5_MOSI
 *   MISO      | pin 21                  | PJ11  SPI5_MISO
 *   SCK       | pin 23                  | PK0   SPI5_SCK
 *   CS        | pin 24                  | PD10  GPIO_Output
 *   GND       | pin 25 (o 6, 9, 14...)  | GND
 *   VCC       | pin 2 (5 V)             | moduli con regolatore a bordo
 *             | pin 1 (3,3 V)           | moduli SENZA regolatore: mai 5 V!
 *
 *   In CubeMX non c'e' nulla da cambiare: SPI5 e PD10 sono gia' configurati cosi'
 *   nel progetto. sd_logger_start() riscrive da sola i parametri dello SPI
 *   (8 bit, modo 0, velocita') e sceglie il quarzo HSE come clock di SPI4/SPI5.
 *   SPI5 deve restare a uso esclusivo del logger.
 *
 *   Scheda: microSD formattata FAT32 (di fabbrica quelle da 4 a 32 GB). Quelle da
 *   64 GB in su nascono exFAT e vanno riformattate in FAT32.
 * ---------------------------------------------------------------------------
 *
 * Uso:
 *   sd_logger_start(&hspi5, PD10_SHRD_SPI5_CS_GPIO_Port, PD10_SHRD_SPI5_CS_Pin);  // una volta
 *   ogni 1-5 ms:
 *     sd_logger_update();
 *   quando serve:
 *     sd_logger_write_text("avvio\r\n");
 *     sd_logger_write(&struttura, sizeof(struttura));
 *
 * Un task puo' scrivere mentre un altro chiama update. Se invece scrivono piu'
 * task, le chiamate di scrittura vanno protette tra loro (es. con un mutex).
 */
#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

/* Memoria di transito tra chi scrive e la scheda. Deve essere una potenza di 2.
 * La scheda ogni tanto si ferma fino a 250 ms: 8192 byte coprono quella pausa
 * fino a circa 20 kB/s di log. */
#ifndef SD_LOGGER_BUFFER_SIZE_BYTES
#define SD_LOGGER_BUFFER_SIZE_BYTES             ((uint32_t)8192)
#endif

/* Ogni quanto si mette al sicuro sulla scheda anche un blocco incompleto. Se
 * manca la corrente si perde al massimo il log di circa questo intervallo. */
#ifndef SD_LOGGER_SAVE_INTERVAL_MICROSECONDS
#define SD_LOGGER_SAVE_INTERVAL_MICROSECONDS    ((uint32_t)1000000)
#endif

/* Dopo un errore si riprova da capo, da soli, passato questo tempo */
#ifndef SD_LOGGER_RETRY_INTERVAL_MICROSECONDS
#define SD_LOGGER_RETRY_INTERVAL_MICROSECONDS   ((uint32_t)1000000)
#endif

/* Oltre questa lunghezza si passa a un file nuovo. FAT32 non supera i 4 GB. */
#ifndef SD_LOGGER_MAXIMUM_FILE_SIZE_BYTES
#define SD_LOGGER_MAXIMUM_FILE_SIZE_BYTES       ((uint32_t)0xFFFF0000)
#endif

/* Estensione dei file: esattamente tre caratteri maiuscoli (es. "CSV", "BIN") */
#ifndef SD_LOGGER_FILE_EXTENSION
#define SD_LOGGER_FILE_EXTENSION                "TXT"
#endif

typedef enum {
    SD_LOGGER_NOT_STARTED = 0,
    SD_LOGGER_STARTING,           /* avvio della scheda e creazione del file: si puo' gia' scrivere */
    SD_LOGGER_READY,              /* file aperto, tutto funziona */
    SD_LOGGER_STOPPED,            /* fermato su richiesta: la scheda si puo' togliere */
    SD_LOGGER_ERROR               /* vedi last_error: si riprovera' da soli */
} sd_logger_state_t;

typedef enum {
    SD_LOGGER_ERROR_NONE = 0,
    SD_LOGGER_ERROR_NO_CARD,             /* scheda assente o cablaggio */
    SD_LOGGER_ERROR_CARD_NOT_SUPPORTED,  /* la scheda risponde ma non si avvia */
    SD_LOGGER_ERROR_READ,
    SD_LOGGER_ERROR_WRITE,
    SD_LOGGER_ERROR_SPI,                 /* SPI non configurabile o bloccato */
    SD_LOGGER_ERROR_NOT_FAT32,           /* scheda da formattare in FAT32 */
    SD_LOGGER_ERROR_FILE_SYSTEM,         /* FAT32 danneggiata: controllarla con un PC */
    SD_LOGGER_ERROR_ROOT_DIRECTORY_FULL, /* troppi file nella cartella principale */
    SD_LOGGER_ERROR_CARD_FULL            /* spazio finito */
} sd_logger_error_t;

typedef struct {
    sd_logger_state_t state;
    sd_logger_error_t last_error;        /* resta memorizzato anche dopo il ripristino */
    uint32_t file_number;                /* 12 = LOG00012 */
    uint32_t saved_bytes;                /* byte del file corrente al sicuro sulla scheda */
    uint32_t waiting_bytes;              /* byte ancora nella memoria di transito */
    uint32_t rejected_writes;            /* scritture rifiutate per mancanza di posto */
} sd_logger_status_t;

/**
 * Avvia il logger. Ritorna subito: l'avvio della scheda procede con gli update.
 * HAL_ERROR se i parametri non sono validi.
 */
HAL_StatusTypeDef sd_logger_start(SPI_HandleTypeDef *spi, GPIO_TypeDef *chip_select_port, uint16_t chip_select_pin);

/**
 * Fa avanzare il lavoro. Da chiamare ogni 1-5 ms, non attende mai: una chiamata
 * dura al massimo circa 0,2 ms (0,7 durante l'avvio della scheda). Chiamandola
 * ogni 1 ms si scrivono almeno 20 kB/s, ogni 5 ms circa 10 kB/s.
 */
sd_logger_state_t sd_logger_update(void);

/**
 * Accoda length byte qualsiasi. Ritorna subito, i dati vengono copiati.
 * O entrano tutti o nessuno: un messaggio non viene mai spezzato.
 * HAL_OK se accettati; HAL_BUSY se ora non c'e' posto; HAL_ERROR se il logger
 * non e' attivo o se sono piu' della memoria di transito.
 */
HAL_StatusTypeDef sd_logger_write(const void *data, uint32_t length);

/** Accoda una stringa terminata da zero (lo zero non viene scritto). */
HAL_StatusTypeDef sd_logger_write_text(const char *text);

/** Chiede di mettere al sicuro subito tutto quello che e' stato scritto finora. */
void sd_logger_request_save(void);

/** Salva tutto e si ferma (stato STOPPED). Per ripartire, con un file nuovo: sd_logger_start(). */
void sd_logger_request_stop(void);

/** Copia lo stato attuale. */
void sd_logger_get_status(sd_logger_status_t *status);

#endif /* SD_LOGGER_H */
