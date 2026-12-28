/**
 * sd_card_spi.h - Accesso a una scheda SD/SDHC in SPI, a blocchi da 512 byte
 *
 * E' lo strato inferiore del logger: l'utente non lo usa direttamente, passa
 * da sd_logger.h. Qui si parla solo di blocchi numerati, non di file.
 *
 * Solo polling: ogni chiamata a sd_card_update() fa un piccolo passo e ritorna.
 * Una sola operazione alla volta: la si avvia con sd_card_begin_...(), poi si
 * chiama sd_card_update() finche' lo stato non e' piu' SD_CARD_BUSY.
 */
#ifndef SD_CARD_SPI_H
#define SD_CARD_SPI_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

#define SD_CARD_BLOCK_SIZE_BYTES                ((uint32_t)512)

/* Byte trasferiti al massimo in una chiamata di update: decide quanto dura al
 * peggio una chiamata. 128 byte a 6,25 MHz sono circa 0,17 ms. */
#ifndef SD_CARD_BYTES_PER_UPDATE
#define SD_CARD_BYTES_PER_UPDATE                ((uint32_t)128)
#endif

/* Clock SPI massimo dopo l'inizializzazione. La scheda arriverebbe a 25 MHz, ma
 * i cavetti volanti e il traslatore di livello del modulo consigliano prudenza. */
#ifndef SD_CARD_MAXIMUM_CLOCK_HERTZ
#define SD_CARD_MAXIMUM_CLOCK_HERTZ             ((uint32_t)6250000)
#endif

typedef enum {
    SD_CARD_IDLE = 0,             /* pronta per una nuova operazione, l'ultima e' riuscita */
    SD_CARD_BUSY,                 /* operazione in corso: continuare a chiamare update */
    SD_CARD_ERROR_NO_CARD,        /* nessuna risposta: scheda assente o cablaggio */
    SD_CARD_ERROR_NOT_SUPPORTED,  /* la scheda risponde ma non completa l'avvio */
    SD_CARD_ERROR_READ,           /* lettura rifiutata o scaduta */
    SD_CARD_ERROR_WRITE,          /* scrittura rifiutata o scaduta */
    SD_CARD_ERROR_SPI             /* la periferica SPI non risponde o non e' configurabile */
} sd_card_status_t;

/** Avvia l'inizializzazione della scheda. Riconfigura lo SPI (SPI4 o SPI5). */
void sd_card_begin_initialization(SPI_HandleTypeDef *spi, GPIO_TypeDef *chip_select_port, uint16_t chip_select_pin);

/** Avvia la lettura di un blocco. Il buffer (512 byte) deve restare valido fino alla fine. */
void sd_card_begin_read(uint32_t block_number, uint8_t *block_data);

/** Avvia la scrittura di un blocco. Il buffer (512 byte) non va modificato fino alla fine. */
void sd_card_begin_write(uint32_t block_number, const uint8_t *block_data);

/** Fa un passo dell'operazione in corso. elapsed_microseconds: tempo dalla chiamata precedente. */
sd_card_status_t sd_card_update(uint32_t elapsed_microseconds);

#endif /* SD_CARD_SPI_H */
