/**
 * sd_card_spi.c - Protocollo SPI delle schede SD, a piccoli passi e senza attese
 *
 * COME SI PARLA A UNA SCHEDA SD IN SPI
 *  - Un comando e' lungo 6 byte: numero, argomento a 32 bit, CRC. La scheda
 *    risponde entro 8 byte con un codice R1: 0x00 = tutto bene, 0x01 = tutto
 *    bene ma ancora in avvio, bit 7 alto = nessuna risposta.
 *  - In SPI si riceve solo mentre si trasmette: per "ascoltare" si spedisce 0xFF.
 *  - Lettura: comando, attesa di un byte 0xFE, 512 byte di dati, 2 di CRC.
 *  - Scrittura: comando, byte 0xFE, 512 byte, 2 di CRC, risposta della scheda.
 *    Poi la scheda tiene la linea a 0x00 mentre scrive nella flash: di solito
 *    pochi millisecondi, ogni tanto fino a 250. E' il motivo per cui il logger
 *    ha un buffer.
 *
 * AVVIO DELLA SCHEDA
 *   clock lento (sotto 400 kHz) -> 80 colpi di clock con CS alto
 *   -> CMD0 (reset, passa in SPI) -> CMD8 (scheda v2 o vecchia?)
 *   -> CMD55 + ACMD41 ripetuti finche' la scheda e' pronta (fino a 1 s)
 *   -> CMD58 (SDHC o SDSC?) -> CMD16 solo per SDSC -> clock veloce
 *
 * Le attese non sono cicli: ogni update guarda un po' di byte e ritorna.
 */
#include "sd_card_spi.h"

/* ---------------- Comandi ---------------- */
#define COMMAND_GO_IDLE_STATE               ((uint8_t)0)
#define COMMAND_SEND_INTERFACE_CONDITION    ((uint8_t)8)
#define COMMAND_SET_BLOCK_LENGTH            ((uint8_t)16)
#define COMMAND_READ_SINGLE_BLOCK           ((uint8_t)17)
#define COMMAND_WRITE_SINGLE_BLOCK          ((uint8_t)24)
#define APPLICATION_COMMAND_START           ((uint8_t)41)
#define COMMAND_APPLICATION_PREFIX          ((uint8_t)55)
#define COMMAND_READ_OPERATING_CONDITIONS   ((uint8_t)58)

/* ---------------- Byte del protocollo ---------------- */
#define IDLE_BYTE                           ((uint8_t)0xFF)
#define START_OF_DATA_TOKEN                 ((uint8_t)0xFE)
#define RESPONSE_READY                      ((uint8_t)0x00)
#define RESPONSE_IN_IDLE_STATE              ((uint8_t)0x01)
#define RESPONSE_ILLEGAL_COMMAND_BIT        ((uint8_t)0x04)
#define RESPONSE_NONE                       ((uint8_t)0xFF)
#define DATA_RESPONSE_MASK                  ((uint8_t)0x1F)
#define DATA_RESPONSE_ACCEPTED              ((uint8_t)0x05)
#define INTERFACE_CONDITION_ARGUMENT        ((uint32_t)0x000001AA)  /* 2,7-3,6 V, byte di controllo 0xAA */
#define HIGH_CAPACITY_SUPPORT_ARGUMENT      ((uint32_t)0x40000000)
#define HIGH_CAPACITY_BIT                   ((uint8_t)0x40)

#define COMMAND_FRAME_LENGTH                ((uint32_t)6)
#define MAXIMUM_RESPONSE_DELAY_BYTES        ((uint32_t)9)
#define LONG_RESPONSE_EXTRA_BYTES           ((uint32_t)4)   /* R3 e R7: 4 byte dopo R1 */
#define POLLING_BYTES_PER_UPDATE            ((uint32_t)8)

/* ---------------- Tempi massimi (le specifiche danno 1 s, 100 ms e 250 ms) ---------------- */
#define POWER_UP_WAIT_MICROSECONDS          ((uint32_t)2000)
#define RESET_TIMEOUT_MICROSECONDS          ((uint32_t)500000)
#define START_TIMEOUT_MICROSECONDS          ((uint32_t)1500000)
#define READ_TIMEOUT_MICROSECONDS           ((uint32_t)300000)
#define WRITE_TIMEOUT_MICROSECONDS          ((uint32_t)600000)
#define SPI_TIMEOUT_MILLISECONDS            ((uint32_t)10)

#define INITIALIZATION_CLOCK_HERTZ          ((uint32_t)400000)

typedef enum {
    STEP_NONE = 0,
    STEP_POWER_UP,             /* attesa della tensione, poi 80 colpi di clock */
    STEP_RESET,                /* CMD0 finche' la scheda risponde */
    STEP_CHECK_VERSION,        /* CMD8 */
    STEP_START,                /* CMD55 + ACMD41 finche' la scheda e' pronta */
    STEP_READ_CAPACITY,        /* CMD58: indirizzi a blocchi (SDHC) o a byte (SDSC)? */
    STEP_SET_BLOCK_LENGTH,     /* CMD16, solo SDSC */
    STEP_SEND_COMMAND,         /* attesa che la scheda sia libera, poi CMD17 o CMD24 */
    STEP_READ_WAIT_TOKEN,
    STEP_READ_DATA,
    STEP_WRITE_DATA,
    STEP_WRITE_RESPONSE,
    STEP_WRITE_WAIT_READY
} sd_card_step_t;

/* ---------------- Stato del modulo ---------------- */
static SPI_HandleTypeDef *card_spi;
static GPIO_TypeDef      *card_select_port;
static uint16_t           card_select_pin;

static sd_card_step_t     current_step = STEP_NONE;
static sd_card_status_t   current_status = SD_CARD_ERROR_NO_CARD;
static uint32_t           time_in_step_microseconds;   /* da quando si aspetta la stessa cosa */
static uint8_t            card_is_version_2;
static uint8_t            card_uses_block_addresses;   /* 1 = SDHC/SDXC, 0 = SDSC */

static uint8_t            operation_is_write;
static uint32_t           operation_block_number;
static uint8_t           *read_destination;
static const uint8_t     *write_source;
static uint32_t           transferred_bytes;

/* Tamponi del trasferimento: in SPI ogni byte ricevuto ne richiede uno spedito, e viceversa */
static uint8_t            idle_bytes[SD_CARD_BYTES_PER_UPDATE];
static uint8_t            ignored_bytes[SD_CARD_BYTES_PER_UPDATE];

/* ======================================================================== */
/*                              Strato SPI                                  */
/* ======================================================================== */

/**
 * Riconfigura lo SPI: 8 bit, modo 0, e il clock piu' veloce che non superi il
 * massimo richiesto. Il divisore puo' essere solo una potenza di 2 da 2 a 256.
 */
static HAL_StatusTypeDef configure_spi(uint32_t maximum_clock_hertz)
{
    /* I divisori nell'ordine: 2, 4, 8 ... 256 */
    static const uint32_t prescalers[8] = {
        SPI_BAUDRATEPRESCALER_2,  SPI_BAUDRATEPRESCALER_4,  SPI_BAUDRATEPRESCALER_8,   SPI_BAUDRATEPRESCALER_16,
        SPI_BAUDRATEPRESCALER_32, SPI_BAUDRATEPRESCALER_64, SPI_BAUDRATEPRESCALER_128, SPI_BAUDRATEPRESCALER_256
    };
    uint32_t prescaler_index = ((uint32_t)0);
    uint32_t clock_hertz = HSE_VALUE / ((uint32_t)2);

    while (clock_hertz > maximum_clock_hertz) {
        clock_hertz /= ((uint32_t)2);
        prescaler_index++;
        if (prescaler_index >= ((uint32_t)8)) {
            return HAL_ERROR;
        }
    }

    card_spi->Init.Mode              = SPI_MODE_MASTER;
    card_spi->Init.Direction         = SPI_DIRECTION_2LINES;
    card_spi->Init.DataSize          = SPI_DATASIZE_8BIT;
    card_spi->Init.CLKPolarity       = SPI_POLARITY_LOW;
    card_spi->Init.CLKPhase          = SPI_PHASE_1EDGE;
    card_spi->Init.NSS               = SPI_NSS_SOFT;
    card_spi->Init.FirstBit          = SPI_FIRSTBIT_MSB;
    card_spi->Init.TIMode            = SPI_TIMODE_DISABLE;
    card_spi->Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    card_spi->Init.NSSPMode          = SPI_NSS_PULSE_DISABLE;
    card_spi->Init.FifoThreshold     = SPI_FIFO_THRESHOLD_01DATA;
    card_spi->Init.BaudRatePrescaler = prescalers[prescaler_index];
    /* Tra un trasferimento e l'altro l'HAL spegne lo SPI: senza questa opzione
     * i pin resterebbero flottanti e la scheda potrebbe vedere clock falsi */
    card_spi->Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
    return HAL_SPI_Init(card_spi);
}

/**
 * Il clock di ingresso di SPI4 e SPI5 passa al quarzo HSE (25 MHz). Quello di
 * default, 137,5 MHz, anche diviso per 256 resta sopra i 400 kHz ammessi in avvio.
 */
static HAL_StatusTypeDef select_spi_input_clock(void)
{
    RCC_PeriphCLKInitTypeDef clock_configuration = {0};
    clock_configuration.PeriphClockSelection = RCC_PERIPHCLK_SPI45;
    clock_configuration.Spi45ClockSelection  = RCC_SPI45CLKSOURCE_HSE;
    return HAL_RCCEx_PeriphCLKConfig(&clock_configuration);
}

static void exchange_bytes(const uint8_t *transmitted, uint8_t *received, uint32_t length)
{
    if (HAL_SPI_TransmitReceive(card_spi, transmitted, received, (uint16_t)length, SPI_TIMEOUT_MILLISECONDS) != HAL_OK) {
        current_status = SD_CARD_ERROR_SPI;
    }
}

static uint8_t receive_byte(void)
{
    uint8_t received = IDLE_BYTE;
    exchange_bytes(idle_bytes, &received, ((uint32_t)1));
    return received;
}

static void select_card(void)
{
    HAL_GPIO_WritePin(card_select_port, card_select_pin, GPIO_PIN_RESET);
}

/* Un byte dopo aver alzato CS: la scheda libera la linea MISO solo al clock successivo */
static void deselect_card(void)
{
    HAL_GPIO_WritePin(card_select_port, card_select_pin, GPIO_PIN_SET);
    (void)receive_byte();
}

/* ======================================================================== */
/*                                Comandi                                   */
/* ======================================================================== */

/** Spedisce un comando e ritorna R1 (RESPONSE_NONE se la scheda tace). CS deve essere basso. */
static uint8_t send_command(uint8_t command, uint32_t argument)
{
    uint8_t frame[COMMAND_FRAME_LENGTH];
    uint8_t ignored[COMMAND_FRAME_LENGTH];
    uint8_t response = RESPONSE_NONE;

    frame[0] = (uint8_t)(((uint8_t)0x40) | command);
    frame[1] = (uint8_t)(argument >> 24);
    frame[2] = (uint8_t)(argument >> 16);
    frame[3] = (uint8_t)(argument >> 8);
    frame[4] = (uint8_t)argument;
    /* In SPI il CRC e' controllato solo per CMD0 e CMD8: bastano i due valori fissi */
    frame[5] = (command == COMMAND_GO_IDLE_STATE) ? ((uint8_t)0x95) :
               (command == COMMAND_SEND_INTERFACE_CONDITION) ? ((uint8_t)0x87) : ((uint8_t)0x01);
    exchange_bytes(frame, ignored, COMMAND_FRAME_LENGTH);

    for (uint32_t attempt = ((uint32_t)0); attempt < MAXIMUM_RESPONSE_DELAY_BYTES; attempt++) {
        response = receive_byte();
        if ((response & ((uint8_t)0x80)) == ((uint8_t)0)) {
            break;
        }
    }
    return response;
}

/** Comando completo dell'avvio: seleziona la scheda, spedisce, legge l'eventuale coda, rilascia. */
static uint8_t run_startup_command(uint8_t command, uint32_t argument, uint8_t *extra_bytes)
{
    uint8_t response;
    select_card();
    (void)receive_byte();
    response = send_command(command, argument);
    if (extra_bytes != (uint8_t *)0 && response != RESPONSE_NONE) {
        exchange_bytes(idle_bytes, extra_bytes, LONG_RESPONSE_EXTRA_BYTES);
    }
    deselect_card();
    return response;
}

/* ======================================================================== */
/*                          Macchina a stati                                */
/* ======================================================================== */

static void go_to_step(sd_card_step_t next_step)
{
    current_step = next_step;
    time_in_step_microseconds = ((uint32_t)0);
}

/* Chiude l'operazione. Un errore SPI gia' segnalato ha la precedenza. */
static void finish_operation(sd_card_status_t final_status)
{
    deselect_card();
    current_step = STEP_NONE;
    if (current_status == SD_CARD_BUSY) {
        current_status = final_status;
    }
}

/* Ascolta qualche byte. Ritorna 1 se e' arrivato quello atteso; in ogni caso l'ultimo letto e' in *last_byte */
static uint8_t poll_for_byte(uint8_t expected, uint8_t *last_byte)
{
    for (uint32_t attempt = ((uint32_t)0); attempt < POLLING_BYTES_PER_UPDATE; attempt++) {
        *last_byte = receive_byte();
        if (*last_byte == expected) {
            return ((uint8_t)1);
        }
    }
    return ((uint8_t)0);
}

static uint32_t next_chunk_length(void)
{
    uint32_t remaining = SD_CARD_BLOCK_SIZE_BYTES - transferred_bytes;
    return (remaining < SD_CARD_BYTES_PER_UPDATE) ? remaining : SD_CARD_BYTES_PER_UPDATE;
}

static void step_power_up(void)
{
    if (time_in_step_microseconds < POWER_UP_WAIT_MICROSECONDS) {
        return;
    }
    /* Almeno 74 colpi di clock con CS alto: 10 byte */
    exchange_bytes(idle_bytes, ignored_bytes, ((uint32_t)10));
    go_to_step(STEP_RESET);
}

static void step_reset(void)
{
    if (run_startup_command(COMMAND_GO_IDLE_STATE, ((uint32_t)0), (uint8_t *)0) == RESPONSE_IN_IDLE_STATE) {
        go_to_step(STEP_CHECK_VERSION);
    } else if (time_in_step_microseconds >= RESET_TIMEOUT_MICROSECONDS) {
        finish_operation(SD_CARD_ERROR_NO_CARD);
    }
}

static void step_check_version(void)
{
    uint8_t extra[LONG_RESPONSE_EXTRA_BYTES] = {0};
    uint8_t response = run_startup_command(COMMAND_SEND_INTERFACE_CONDITION, INTERFACE_CONDITION_ARGUMENT, extra);

    if ((response & RESPONSE_ILLEGAL_COMMAND_BIT) != ((uint8_t)0)) {
        card_is_version_2 = ((uint8_t)0);     /* le schede vecchie non conoscono CMD8 (o tacciono) */
    } else if ((extra[2] & ((uint8_t)0x0F)) == ((uint8_t)0x01) && extra[3] == ((uint8_t)0xAA)) {
        card_is_version_2 = ((uint8_t)1);
    } else {
        finish_operation(SD_CARD_ERROR_NOT_SUPPORTED);
        return;
    }
    go_to_step(STEP_START);
}

static void step_start(void)
{
    uint32_t argument = (card_is_version_2 != ((uint8_t)0)) ? HIGH_CAPACITY_SUPPORT_ARGUMENT : ((uint32_t)0);

    (void)run_startup_command(COMMAND_APPLICATION_PREFIX, ((uint32_t)0), (uint8_t *)0);
    if (run_startup_command(APPLICATION_COMMAND_START, argument, (uint8_t *)0) == RESPONSE_READY) {
        go_to_step((card_is_version_2 != ((uint8_t)0)) ? STEP_READ_CAPACITY : STEP_SET_BLOCK_LENGTH);
    } else if (time_in_step_microseconds >= START_TIMEOUT_MICROSECONDS) {
        finish_operation(SD_CARD_ERROR_NOT_SUPPORTED);
    }
}

/* Avvio riuscito: da qui in poi si va al clock pieno */
static void finish_initialization(void)
{
    if (configure_spi(SD_CARD_MAXIMUM_CLOCK_HERTZ) != HAL_OK) {
        current_status = SD_CARD_ERROR_SPI;
    }
    finish_operation(SD_CARD_IDLE);
}

static void step_read_capacity(void)
{
    uint8_t extra[LONG_RESPONSE_EXTRA_BYTES] = {0};

    if (run_startup_command(COMMAND_READ_OPERATING_CONDITIONS, ((uint32_t)0), extra) != RESPONSE_READY) {
        finish_operation(SD_CARD_ERROR_NOT_SUPPORTED);
        return;
    }
    if ((extra[0] & HIGH_CAPACITY_BIT) != ((uint8_t)0)) {
        card_uses_block_addresses = ((uint8_t)1);
        finish_initialization();
    } else {
        go_to_step(STEP_SET_BLOCK_LENGTH);
    }
}

static void step_set_block_length(void)
{
    if (run_startup_command(COMMAND_SET_BLOCK_LENGTH, SD_CARD_BLOCK_SIZE_BYTES, (uint8_t *)0) != RESPONSE_READY) {
        finish_operation(SD_CARD_ERROR_NOT_SUPPORTED);
        return;
    }
    finish_initialization();
}

static void step_send_command(void)
{
    uint8_t  last_byte;
    uint8_t  command = (operation_is_write != ((uint8_t)0)) ? COMMAND_WRITE_SINGLE_BLOCK : COMMAND_READ_SINGLE_BLOCK;
    uint32_t address = (card_uses_block_addresses != ((uint8_t)0)) ? operation_block_number
                                                                   : (operation_block_number * SD_CARD_BLOCK_SIZE_BYTES);
    sd_card_status_t failure = (operation_is_write != ((uint8_t)0)) ? SD_CARD_ERROR_WRITE : SD_CARD_ERROR_READ;

    /* La scheda accetta comandi solo quando la linea e' a 0xFF */
    select_card();
    if (poll_for_byte(IDLE_BYTE, &last_byte) == ((uint8_t)0)) {
        if (time_in_step_microseconds >= WRITE_TIMEOUT_MICROSECONDS) {
            finish_operation(failure);
        }
        return;
    }
    if (send_command(command, address) != RESPONSE_READY) {
        finish_operation(failure);
        return;
    }
    transferred_bytes = ((uint32_t)0);
    if (operation_is_write != ((uint8_t)0)) {
        /* Un byte di pausa, poi il byte che annuncia i dati */
        uint8_t data_start[2] = { IDLE_BYTE, START_OF_DATA_TOKEN };
        exchange_bytes(data_start, ignored_bytes, ((uint32_t)2));
        go_to_step(STEP_WRITE_DATA);
    } else {
        go_to_step(STEP_READ_WAIT_TOKEN);
    }
}

static void step_read_wait_token(void)
{
    uint8_t last_byte;
    if (poll_for_byte(START_OF_DATA_TOKEN, &last_byte) != ((uint8_t)0)) {
        go_to_step(STEP_READ_DATA);
    } else if (time_in_step_microseconds >= READ_TIMEOUT_MICROSECONDS) {
        finish_operation(SD_CARD_ERROR_READ);
    }
}

static void step_read_data(void)
{
    uint32_t length = next_chunk_length();
    exchange_bytes(idle_bytes, &read_destination[transferred_bytes], length);
    transferred_bytes += length;
    if (transferred_bytes >= SD_CARD_BLOCK_SIZE_BYTES) {
        exchange_bytes(idle_bytes, ignored_bytes, ((uint32_t)2));     /* CRC, non usato */
        finish_operation(SD_CARD_IDLE);
    }
}

static void step_write_data(void)
{
    uint32_t length = next_chunk_length();
    exchange_bytes(&write_source[transferred_bytes], ignored_bytes, length);
    transferred_bytes += length;
    if (transferred_bytes >= SD_CARD_BLOCK_SIZE_BYTES) {
        exchange_bytes(idle_bytes, ignored_bytes, ((uint32_t)2));     /* CRC, non controllato in SPI */
        go_to_step(STEP_WRITE_RESPONSE);
    }
}

static void step_write_response(void)
{
    /* La risposta arriva subito dopo il CRC. Se e' un rifiuto i dati non sono stati scritti. */
    if ((receive_byte() & DATA_RESPONSE_MASK) != DATA_RESPONSE_ACCEPTED) {
        finish_operation(SD_CARD_ERROR_WRITE);
        return;
    }
    go_to_step(STEP_WRITE_WAIT_READY);
}

static void step_write_wait_ready(void)
{
    uint8_t last_byte;
    if (poll_for_byte(IDLE_BYTE, &last_byte) != ((uint8_t)0)) {
        finish_operation(SD_CARD_IDLE);
    } else if (time_in_step_microseconds >= WRITE_TIMEOUT_MICROSECONDS) {
        finish_operation(SD_CARD_ERROR_WRITE);
    }
}

/* ======================================================================== */
/*                               Interfaccia                                */
/* ======================================================================== */

void sd_card_begin_initialization(SPI_HandleTypeDef *spi, GPIO_TypeDef *chip_select_port, uint16_t chip_select_pin)
{
    card_spi = spi;
    card_select_port = chip_select_port;
    card_select_pin = chip_select_pin;
    card_is_version_2 = ((uint8_t)0);
    card_uses_block_addresses = ((uint8_t)0);

    for (uint32_t index = ((uint32_t)0); index < SD_CARD_BYTES_PER_UPDATE; index++) {
        idle_bytes[index] = IDLE_BYTE;
    }

    HAL_GPIO_WritePin(card_select_port, card_select_pin, GPIO_PIN_SET);
    current_status = SD_CARD_BUSY;
    go_to_step(STEP_POWER_UP);
    if (select_spi_input_clock() != HAL_OK || configure_spi(INITIALIZATION_CLOCK_HERTZ) != HAL_OK) {
        current_status = SD_CARD_ERROR_SPI;
        current_step = STEP_NONE;
    }
}

void sd_card_begin_read(uint32_t block_number, uint8_t *block_data)
{
    operation_is_write = ((uint8_t)0);
    operation_block_number = block_number;
    read_destination = block_data;
    current_status = SD_CARD_BUSY;
    go_to_step(STEP_SEND_COMMAND);
}

void sd_card_begin_write(uint32_t block_number, const uint8_t *block_data)
{
    operation_is_write = ((uint8_t)1);
    operation_block_number = block_number;
    write_source = block_data;
    current_status = SD_CARD_BUSY;
    go_to_step(STEP_SEND_COMMAND);
}

sd_card_status_t sd_card_update(uint32_t elapsed_microseconds)
{
    if (current_status != SD_CARD_BUSY) {
        return current_status;
    }
    /* Cronometro del passo, con saturazione */
    time_in_step_microseconds = (time_in_step_microseconds > UINT32_MAX - elapsed_microseconds)
                              ? UINT32_MAX : (time_in_step_microseconds + elapsed_microseconds);

    switch (current_step) {
    case STEP_POWER_UP:          step_power_up();          break;
    case STEP_RESET:             step_reset();             break;
    case STEP_CHECK_VERSION:     step_check_version();     break;
    case STEP_START:             step_start();             break;
    case STEP_READ_CAPACITY:     step_read_capacity();     break;
    case STEP_SET_BLOCK_LENGTH:  step_set_block_length();  break;
    case STEP_SEND_COMMAND:      step_send_command();      break;
    case STEP_READ_WAIT_TOKEN:   step_read_wait_token();   break;
    case STEP_READ_DATA:         step_read_data();         break;
    case STEP_WRITE_DATA:        step_write_data();        break;
    case STEP_WRITE_RESPONSE:    step_write_response();    break;
    case STEP_WRITE_WAIT_READY:  step_write_wait_ready();  break;
    case STEP_NONE:
    default:                                               break;
    }

    /* Un errore dello SPI interrompe qualsiasi passo */
    if (current_status != SD_CARD_BUSY && current_status != SD_CARD_IDLE) {
        current_step = STEP_NONE;
        HAL_GPIO_WritePin(card_select_port, card_select_pin, GPIO_PIN_SET);
    }
    return current_status;
}
