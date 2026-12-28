/**
 * sd_logger.c - Log in sola scrittura su FAT32, a piccoli passi e senza attese
 *
 * IL PERCORSO DI UN MESSAGGIO
 *   sd_logger_write() -> memoria di transito -> blocco da 512 byte -> scheda
 * Chi scrive fa solo una copia in RAM e riparte. Il resto lo fa update, un
 * pezzetto per volta: la scheda accetta solo blocchi interi da 512 byte, quindi i
 * messaggi si accumulano finche' il blocco e' pieno. Se passa troppo tempo il
 * blocco si scrive anche incompleto, e si riscrivera' quando sara' pieno.
 *
 * COM'E' FATTA UNA FAT32, IN BREVE
 *  - Il settore di avvio dice dove si trova tutto il resto.
 *  - Lo spazio e' diviso in cluster (gruppi di blocchi, tipicamente 32 kB).
 *  - La tabella FAT ha una voce a 32 bit per cluster: 0 = libero, altrimenti il
 *    numero del cluster successivo dello stesso file, o "fine del file".
 *    Di solito esiste in due copie, da tenere uguali.
 *  - Una cartella e' un elenco di voci da 32 byte: nome, primo cluster, lunghezza.
 *
 * SCRIVERE SENZA FARE DANNI SE MANCA LA CORRENTE
 * Prima i dati, poi la voce della cartella con la nuova lunghezza. In qualunque
 * istante si stacchi la scheda, il file dichiara solo dati gia' scritti davvero.
 * Al peggio resta qualche cluster assegnato in piu', o le due copie della FAT
 * diverse nell'ultima voce: innocuo, lo sistema il controllo del disco del PC.
 *
 * MACCHINA A STATI
 *   avvio:   CARD_START -> READ_FIRST_BLOCK -> READ_VOLUME -> READ_SPACE_HINT
 *            -> SCAN_ROOT (blocco per blocco) -> CREATE_FILE -> IDLE
 *   lavoro:  IDLE -> WRITE_DATA -> IDLE            un blocco di log
 *            IDLE -> FIND_CLUSTER -> ... -> IDLE   serve altro spazio
 *            IDLE -> READ_FILE_ENTRY -> WRITE_FILE_ENTRY -> IDLE   salvataggio
 * Ogni passo avvia una lettura o una scrittura; quando la scheda ha finito si
 * esegue la funzione complete_...() di quel passo, che decide il successivo.
 */
#include "sd_logger.h"
#include "sd_card_spi.h"

#define BLOCK_SIZE                          SD_CARD_BLOCK_SIZE_BYTES
#define MICROSECONDS_PER_MILLISECOND        ((uint32_t)1000)
#define MAXIMUM_TIME_STEP_MILLISECONDS      ((uint32_t)1000000)

/* ---------------- FAT32 ---------------- */
#define FAT_ENTRIES_PER_BLOCK               ((uint32_t)128)
#define FAT_ENTRY_MASK                      ((uint32_t)0x0FFFFFFF)   /* i 4 bit alti sono riservati */
#define FAT_END_OF_FILE                     ((uint32_t)0x0FFFFFFF)
#define FAT_FIRST_END_OF_FILE_VALUE         ((uint32_t)0x0FFFFFF8)
#define FIRST_VALID_CLUSTER                 ((uint32_t)2)
#define DIRECTORY_ENTRY_SIZE                ((uint32_t)32)
#define DIRECTORY_ENTRY_FREE                ((uint8_t)0xE5)
#define DIRECTORY_ENTRY_END                 ((uint8_t)0x00)
#define DIRECTORY_ATTRIBUTE_ARCHIVE         ((uint8_t)0x20)
#define DIRECTORY_ATTRIBUTE_VOLUME_LABEL    ((uint8_t)0x08)          /* presente anche nelle voci dei nomi lunghi */
#define DIRECTORY_DATE_1980_01_01           ((uint16_t)0x0021)       /* la libreria non conosce la data */
#define PARTITION_TYPE_EMPTY                ((uint8_t)0x00)
#define PARTITION_TYPE_FAT32_CHS            ((uint8_t)0x0B)
#define PARTITION_TYPE_FAT32_LBA            ((uint8_t)0x0C)
#define SPACE_UNKNOWN                       ((uint32_t)0xFFFFFFFF)
#define MAXIMUM_FILE_NUMBER                 ((uint32_t)99999)

typedef enum {
    STEP_CARD_START = 0,
    STEP_READ_FIRST_BLOCK,
    STEP_READ_VOLUME,
    STEP_READ_SPACE_HINT,
    STEP_SCAN_ROOT,
    STEP_FOLLOW_ROOT,          /* la cartella principale continua in un altro cluster */
    STEP_READ_NEW_ENTRY,
    STEP_CREATE_FILE,
    STEP_IDLE,
    STEP_WRITE_DATA,
    STEP_FIND_CLUSTER,
    STEP_WRITE_CLUSTER,        /* il cluster trovato diventa "ultimo del file", in ogni copia della FAT */
    STEP_READ_LINK,
    STEP_WRITE_LINK,           /* il cluster precedente punta a quello nuovo, in ogni copia della FAT */
    STEP_READ_SPACE_INFORMATION,
    STEP_WRITE_SPACE_INFORMATION,
    STEP_READ_FILE_ENTRY,
    STEP_WRITE_FILE_ENTRY
} sd_logger_step_t;

/* Dove si trova tutto sulla scheda, ricavato dal settore di avvio */
typedef struct {
    uint32_t first_block;                  /* inizio del volume */
    uint32_t space_information_block;      /* 0 = assente */
    uint32_t first_fat_block;
    uint32_t blocks_per_fat;
    uint32_t number_of_fats;
    uint32_t first_data_block;             /* inizio del cluster 2 */
    uint32_t blocks_per_cluster;
    uint32_t root_directory_cluster;
    uint32_t end_cluster;                  /* primo numero di cluster NON valido */
} volume_layout_t;

/* ---------------- Stato del modulo ---------------- */
static SPI_HandleTypeDef  *logger_spi;
static GPIO_TypeDef       *logger_chip_select_port;
static uint16_t            logger_chip_select_pin;
static volatile sd_logger_state_t current_state = SD_LOGGER_NOT_STARTED;
static sd_logger_error_t   last_error;
static sd_logger_step_t    current_step;
static volume_layout_t     volume;
static uint32_t            time_since_error_microseconds;

/* Memoria di transito circolare. Chi scrive tocca solo written_total, update
 * tocca solo consumed_total: cosi' i due possono stare in task diversi. I due
 * contatori crescono sempre e ripartono da zero insieme, la differenza e' il
 * numero di byte in attesa. */
static uint8_t             transit_buffer[SD_LOGGER_BUFFER_SIZE_BYTES];
static volatile uint32_t   written_total;
static volatile uint32_t   consumed_total;
static volatile uint32_t   rejected_writes;
static volatile uint8_t    save_requested;
static volatile uint8_t    stop_requested;

/* Blocco di log in preparazione e blocco di servizio (FAT, cartella). Allineati
 * a 4 byte perche' l'HAL puo' accedervi a parole intere. */
static uint8_t             data_block[SD_CARD_BLOCK_SIZE_BYTES] __attribute__((aligned(4)));
static uint8_t             service_block[SD_CARD_BLOCK_SIZE_BYTES] __attribute__((aligned(4)));

/* File corrente */
static uint32_t            file_number;
static uint32_t            file_first_cluster;             /* 0 = file ancora vuoto */
static uint32_t            file_last_cluster;
static uint8_t             last_cluster_has_room;          /* 0 = prima di scrivere serve un cluster nuovo */
static uint32_t            file_complete_blocks_bytes;     /* byte nei blocchi pieni gia' scritti */
static uint32_t            data_block_length;              /* byte utili in data_block */
static uint32_t            data_block_written_length;      /* quanti di questi sono gia' sulla scheda */
static uint32_t            file_declared_size;             /* lunghezza scritta nella cartella */
static uint32_t            file_entry_block;
static uint32_t            file_entry_offset;
static uint32_t            time_since_save_microseconds;

/* Ricerche e copie in corso */
static uint32_t            root_cluster_in_scan;
static uint32_t            root_block_in_cluster;
static uint32_t            free_entry_block;               /* 0 = nessuna voce libera trovata */
static uint32_t            free_entry_offset;
static uint32_t            search_cluster;                 /* da dove cercare il prossimo cluster libero */
static uint32_t            searched_clusters;
static uint32_t            new_cluster;
static uint32_t            fat_copy_index;
static uint8_t             link_is_pending;
static uint8_t             space_information_is_updated;

/* Misura del tempo */
static uint32_t            previous_tick_milliseconds;

/* ======================================================================== */
/*                      Misura del tempo trascorso                          */
/* ======================================================================== */
/*
 * Qui si usa il contatore di millisecondi dell'HAL, che si limita a leggere una
 * variabile. Il contatore di cicli DWT, piu' preciso, in questo progetto non e'
 * affidabile: app_mems.c lo azzera e lo ferma per le proprie misure.
 */
static uint32_t measure_elapsed_microseconds(void)
{
    uint32_t current_tick_milliseconds = HAL_GetTick();
    /* La differenza e' giusta anche quando il contatore riparte da zero (ogni 49 giorni) */
    uint32_t elapsed_milliseconds = current_tick_milliseconds - previous_tick_milliseconds;

    previous_tick_milliseconds = current_tick_milliseconds;
    if (elapsed_milliseconds > MAXIMUM_TIME_STEP_MILLISECONDS) {
        elapsed_milliseconds = MAXIMUM_TIME_STEP_MILLISECONDS;     /* evita il traboccamento della conversione */
    }
    return elapsed_milliseconds * MICROSECONDS_PER_MILLISECOND;
}

static uint32_t add_with_saturation(uint32_t value, uint32_t increment)
{
    return (value > UINT32_MAX - increment) ? UINT32_MAX : (value + increment);
}

/* ======================================================================== */
/*                  Numeri nei blocchi (little endian)                      */
/* ======================================================================== */

static uint32_t read_uint16(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8);
}

static uint32_t read_uint32(const uint8_t *bytes)
{
    return read_uint16(bytes) | (read_uint16(&bytes[2]) << 16);
}

static void write_uint16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

static void write_uint32(uint8_t *bytes, uint32_t value)
{
    write_uint16(bytes, (uint16_t)value);
    write_uint16(&bytes[2], (uint16_t)(value >> 16));
}

/* ======================================================================== */
/*                         Posizioni sulla scheda                           */
/* ======================================================================== */

static uint32_t first_block_of_cluster(uint32_t cluster)
{
    return volume.first_data_block + ((cluster - FIRST_VALID_CLUSTER) * volume.blocks_per_cluster);
}

static uint32_t fat_block_of_cluster(uint32_t cluster)
{
    return volume.first_fat_block + (cluster / FAT_ENTRIES_PER_BLOCK);
}

static uint32_t fat_offset_of_cluster(uint32_t cluster)
{
    return (cluster % FAT_ENTRIES_PER_BLOCK) * ((uint32_t)4);
}

static uint8_t cluster_is_valid(uint32_t cluster)
{
    return (cluster >= FIRST_VALID_CLUSTER && cluster < volume.end_cluster) ? ((uint8_t)1) : ((uint8_t)0);
}

static uint32_t read_fat_entry(uint32_t cluster)
{
    return read_uint32(&service_block[fat_offset_of_cluster(cluster)]) & FAT_ENTRY_MASK;
}

/* I 4 bit alti di ogni voce vanno lasciati come sono */
static void write_fat_entry(uint32_t cluster, uint32_t value)
{
    uint8_t *entry = &service_block[fat_offset_of_cluster(cluster)];
    write_uint32(entry, (read_uint32(entry) & ~FAT_ENTRY_MASK) | (value & FAT_ENTRY_MASK));
}

/* ======================================================================== */
/*                          Passi ed errori                                 */
/* ======================================================================== */

static void read_service_block(uint32_t block_number, sd_logger_step_t step)
{
    current_step = step;
    sd_card_begin_read(block_number, service_block);
}

static void write_service_block(uint32_t block_number, sd_logger_step_t step)
{
    current_step = step;
    sd_card_begin_write(block_number, service_block);
}

static void enter_error(sd_logger_error_t error)
{
    last_error = error;
    current_state = SD_LOGGER_ERROR;
    time_since_error_microseconds = ((uint32_t)0);
}

static sd_logger_error_t error_from_card(sd_card_status_t card_status)
{
    switch (card_status) {
    case SD_CARD_ERROR_NO_CARD:       return SD_LOGGER_ERROR_NO_CARD;
    case SD_CARD_ERROR_NOT_SUPPORTED: return SD_LOGGER_ERROR_CARD_NOT_SUPPORTED;
    case SD_CARD_ERROR_READ:          return SD_LOGGER_ERROR_READ;
    case SD_CARD_ERROR_WRITE:         return SD_LOGGER_ERROR_WRITE;
    default:                          return SD_LOGGER_ERROR_SPI;
    }
}

/* Riparte dall'accensione della scheda. I messaggi in attesa restano in memoria. */
static void begin_card_start(void)
{
    current_state = SD_LOGGER_STARTING;
    current_step = STEP_CARD_START;
    file_first_cluster = ((uint32_t)0);
    file_last_cluster = ((uint32_t)0);
    last_cluster_has_room = ((uint8_t)0);
    file_complete_blocks_bytes = ((uint32_t)0);
    file_declared_size = ((uint32_t)0);
    /* Cio' che era nel blocco in preparazione passa nel file nuovo: potrebbe
     * comparire anche in fondo al vecchio, ma cosi' non va perso */
    data_block_written_length = ((uint32_t)0);
    space_information_is_updated = ((uint8_t)0);
    sd_card_begin_initialization(logger_spi, logger_chip_select_port, logger_chip_select_pin);
}

/* ======================================================================== */
/*                       Avvio: lettura del volume                          */
/* ======================================================================== */

/** Il blocco letto e' il settore di avvio di una FAT32? */
static uint8_t is_fat32_boot_block(void)
{
    static const uint8_t signature[5] = { (uint8_t)'F', (uint8_t)'A', (uint8_t)'T', (uint8_t)'3', (uint8_t)'2' };
    if (service_block[510] != ((uint8_t)0x55) || service_block[511] != ((uint8_t)0xAA)) {
        return ((uint8_t)0);
    }
    for (uint32_t index = ((uint32_t)0); index < ((uint32_t)5); index++) {
        if (service_block[((uint32_t)82) + index] != signature[index]) {
            return ((uint8_t)0);
        }
    }
    return ((uint8_t)1);
}

static void begin_root_scan(void)
{
    file_number = ((uint32_t)0);
    free_entry_block = ((uint32_t)0);
    root_cluster_in_scan = volume.root_directory_cluster;
    root_block_in_cluster = ((uint32_t)0);
    searched_clusters = ((uint32_t)0);
    read_service_block(first_block_of_cluster(root_cluster_in_scan), STEP_SCAN_ROOT);
}

/** Legge dal settore di avvio dove si trova ogni cosa, controllando che i numeri abbiano senso. */
static void parse_volume(uint32_t boot_block)
{
    uint32_t bytes_per_block   = read_uint16(&service_block[11]);
    uint32_t reserved_blocks   = read_uint16(&service_block[14]);
    uint32_t total_blocks      = read_uint32(&service_block[32]);
    uint32_t information_block = read_uint16(&service_block[48]);
    uint32_t blocks_before_data;
    uint32_t cluster_count;

    volume.first_block            = boot_block;
    volume.blocks_per_cluster     = (uint32_t)service_block[13];
    volume.number_of_fats         = (uint32_t)service_block[16];
    volume.blocks_per_fat         = read_uint32(&service_block[36]);
    volume.root_directory_cluster = read_uint32(&service_block[44]) & FAT_ENTRY_MASK;

    /* I campi 17 e 22 (dimensioni di cartella e FAT in stile FAT16) in una FAT32 sono sempre zero */
    if (bytes_per_block != BLOCK_SIZE || reserved_blocks == ((uint32_t)0) ||
        read_uint16(&service_block[17]) != ((uint32_t)0) || read_uint16(&service_block[22]) != ((uint32_t)0) ||
        volume.blocks_per_cluster == ((uint32_t)0) ||
        (volume.blocks_per_cluster & (volume.blocks_per_cluster - ((uint32_t)1))) != ((uint32_t)0) ||
        volume.number_of_fats == ((uint32_t)0) || volume.number_of_fats > ((uint32_t)2) ||
        volume.blocks_per_fat == ((uint32_t)0) || volume.blocks_per_fat > ((uint32_t)0x00200000)) {
        enter_error(SD_LOGGER_ERROR_FILE_SYSTEM);
        return;
    }
    blocks_before_data = reserved_blocks + (volume.number_of_fats * volume.blocks_per_fat);
    if (total_blocks <= blocks_before_data) {
        enter_error(SD_LOGGER_ERROR_FILE_SYSTEM);
        return;
    }
    cluster_count = (total_blocks - blocks_before_data) / volume.blocks_per_cluster;
    volume.first_fat_block  = boot_block + reserved_blocks;
    volume.first_data_block = boot_block + blocks_before_data;
    volume.end_cluster      = cluster_count + FIRST_VALID_CLUSTER;
    volume.space_information_block = (information_block != ((uint32_t)0) && information_block < reserved_blocks)
                                   ? (boot_block + information_block) : ((uint32_t)0);

    /* La FAT deve essere abbastanza lunga da descrivere tutti i cluster */
    if (cluster_count == ((uint32_t)0) ||
        volume.end_cluster > (volume.blocks_per_fat * FAT_ENTRIES_PER_BLOCK) ||
        cluster_is_valid(volume.root_directory_cluster) == ((uint8_t)0)) {
        enter_error(SD_LOGGER_ERROR_FILE_SYSTEM);
        return;
    }

    search_cluster = FIRST_VALID_CLUSTER;
    if (volume.space_information_block != ((uint32_t)0)) {
        read_service_block(volume.space_information_block, STEP_READ_SPACE_HINT);
    } else {
        begin_root_scan();
    }
}

static void complete_read_first_block(void)
{
    /* Alcune schede non hanno partizioni: la FAT32 comincia direttamente dal blocco 0 */
    if (is_fat32_boot_block() != ((uint8_t)0)) {
        parse_volume(((uint32_t)0));
        return;
    }
    /* Altrimenti il blocco 0 contiene la tabella delle partizioni: 4 voci da 16 byte.
     * Si preferisce una partizione dichiarata FAT32; se non c'e' si prova la prima
     * presente, perche' riformattando una scheda il tipo dichiarato a volte resta
     * quello vecchio. A decidere e' comunque il contenuto, in complete_read_volume(). */
    if (service_block[510] == ((uint8_t)0x55) && service_block[511] == ((uint8_t)0xAA)) {
        uint32_t selected_block = ((uint32_t)0);
        for (uint32_t index = ((uint32_t)0); index < ((uint32_t)4); index++) {
            const uint8_t *partition = &service_block[((uint32_t)446) + (index * ((uint32_t)16))];
            uint32_t partition_first_block = read_uint32(&partition[8]);
            if (partition[4] == PARTITION_TYPE_FAT32_CHS || partition[4] == PARTITION_TYPE_FAT32_LBA) {
                selected_block = partition_first_block;
                break;
            }
            if (partition[4] != PARTITION_TYPE_EMPTY && selected_block == ((uint32_t)0)) {
                selected_block = partition_first_block;
            }
        }
        if (selected_block != ((uint32_t)0)) {
            volume.first_block = selected_block;
            read_service_block(volume.first_block, STEP_READ_VOLUME);
            return;
        }
    }
    enter_error(SD_LOGGER_ERROR_NOT_FAT32);
}

static void complete_read_volume(void)
{
    if (is_fat32_boot_block() == ((uint8_t)0)) {
        enter_error(SD_LOGGER_ERROR_NOT_FAT32);
        return;
    }
    parse_volume(volume.first_block);
}

/** Il blocco informazioni suggerisce da dove cercare spazio libero: evita di
 *  rileggere ogni volta la parte piena della FAT. E' solo un suggerimento. */
static uint8_t is_space_information_block(void)
{
    return (read_uint32(&service_block[0]) == ((uint32_t)0x41615252) &&
            read_uint32(&service_block[484]) == ((uint32_t)0x61417272)) ? ((uint8_t)1) : ((uint8_t)0);
}

static void complete_read_space_hint(void)
{
    if (is_space_information_block() != ((uint8_t)0)) {
        uint32_t suggested_cluster = read_uint32(&service_block[492]);
        if (cluster_is_valid(suggested_cluster) != ((uint8_t)0)) {
            search_cluster = suggested_cluster;
        }
    } else {
        volume.space_information_block = ((uint32_t)0);
    }
    begin_root_scan();
}

/* ======================================================================== */
/*                       Avvio: creazione del file                          */
/* ======================================================================== */

/** Se la voce e' un nostro log (LOGnnnnn, qualunque estensione) ritorna il numero, altrimenti 0. */
static uint32_t log_number_of_entry(const uint8_t *entry)
{
    uint32_t number = ((uint32_t)0);
    if (entry[0] != (uint8_t)'L' || entry[1] != (uint8_t)'O' || entry[2] != (uint8_t)'G' ||
        (entry[11] & DIRECTORY_ATTRIBUTE_VOLUME_LABEL) != ((uint8_t)0)) {
        return ((uint32_t)0);
    }
    for (uint32_t index = ((uint32_t)3); index < ((uint32_t)8); index++) {
        if (entry[index] < (uint8_t)'0' || entry[index] > (uint8_t)'9') {
            return ((uint32_t)0);
        }
        number = (number * ((uint32_t)10)) + (uint32_t)(entry[index] - (uint8_t)'0');
    }
    return number;
}

static void begin_create_file(void)
{
    file_number++;
    if (free_entry_block == ((uint32_t)0) || file_number > MAXIMUM_FILE_NUMBER) {
        enter_error(SD_LOGGER_ERROR_ROOT_DIRECTORY_FULL);
        return;
    }
    file_entry_block = free_entry_block;
    file_entry_offset = free_entry_offset;
    read_service_block(file_entry_block, STEP_READ_NEW_ENTRY);
}

/** Cerca nella cartella principale il log col numero piu' alto e una voce libera. */
static void complete_scan_root(void)
{
    for (uint32_t offset = ((uint32_t)0); offset < BLOCK_SIZE; offset += DIRECTORY_ENTRY_SIZE) {
        const uint8_t *entry = &service_block[offset];
        uint32_t number;

        if ((entry[0] == DIRECTORY_ENTRY_FREE || entry[0] == DIRECTORY_ENTRY_END) && free_entry_block == ((uint32_t)0)) {
            free_entry_block = first_block_of_cluster(root_cluster_in_scan) + root_block_in_cluster;
            free_entry_offset = offset;
        }
        if (entry[0] == DIRECTORY_ENTRY_END) {
            begin_create_file();          /* da qui in poi la cartella e' vuota */
            return;
        }
        number = log_number_of_entry(entry);
        if (number > file_number) {
            file_number = number;
        }
    }

    root_block_in_cluster++;
    if (root_block_in_cluster < volume.blocks_per_cluster) {
        read_service_block(first_block_of_cluster(root_cluster_in_scan) + root_block_in_cluster, STEP_SCAN_ROOT);
    } else {
        read_service_block(fat_block_of_cluster(root_cluster_in_scan), STEP_FOLLOW_ROOT);
    }
}

static void complete_follow_root(void)
{
    uint32_t next_cluster = read_fat_entry(root_cluster_in_scan);

    searched_clusters++;
    if (next_cluster >= FAT_FIRST_END_OF_FILE_VALUE) {
        begin_create_file();
        return;
    }
    /* Numero impossibile, o cartella che gira in tondo: la FAT e' danneggiata */
    if (cluster_is_valid(next_cluster) == ((uint8_t)0) || searched_clusters >= volume.end_cluster) {
        enter_error(SD_LOGGER_ERROR_FILE_SYSTEM);
        return;
    }
    root_cluster_in_scan = next_cluster;
    root_block_in_cluster = ((uint32_t)0);
    read_service_block(first_block_of_cluster(root_cluster_in_scan), STEP_SCAN_ROOT);
}

/** Prepara la voce del file nuovo: nome LOGnnnnn, lunghezza 0, nessun cluster. */
static void complete_read_new_entry(void)
{
    static const char extension[] = SD_LOGGER_FILE_EXTENSION;
    uint8_t *entry = &service_block[file_entry_offset];
    uint32_t next_offset = file_entry_offset + DIRECTORY_ENTRY_SIZE;
    uint32_t remaining_number = file_number;

    /* Se si usa la voce che segnava la fine, la fine si sposta alla successiva */
    if (entry[0] == DIRECTORY_ENTRY_END && next_offset < BLOCK_SIZE) {
        service_block[next_offset] = DIRECTORY_ENTRY_END;
    }
    for (uint32_t index = ((uint32_t)0); index < DIRECTORY_ENTRY_SIZE; index++) {
        entry[index] = ((uint8_t)0);
    }
    entry[0] = (uint8_t)'L';
    entry[1] = (uint8_t)'O';
    entry[2] = (uint8_t)'G';
    for (uint32_t index = ((uint32_t)8); index > ((uint32_t)3); index--) {
        entry[index - ((uint32_t)1)] = (uint8_t)((uint32_t)'0' + (remaining_number % ((uint32_t)10)));
        remaining_number /= ((uint32_t)10);
    }
    entry[8]  = (uint8_t)extension[0];
    entry[9]  = (uint8_t)extension[1];
    entry[10] = (uint8_t)extension[2];
    entry[11] = DIRECTORY_ATTRIBUTE_ARCHIVE;
    write_uint16(&entry[16], DIRECTORY_DATE_1980_01_01);   /* creazione */
    write_uint16(&entry[18], DIRECTORY_DATE_1980_01_01);   /* ultimo accesso */
    write_uint16(&entry[24], DIRECTORY_DATE_1980_01_01);   /* ultima modifica */
    write_service_block(file_entry_block, STEP_CREATE_FILE);
}

static void complete_create_file(void)
{
    current_step = STEP_IDLE;
    current_state = SD_LOGGER_READY;
    time_since_save_microseconds = ((uint32_t)0);
}

/* ======================================================================== */
/*                       Spazio: un cluster in piu'                         */
/* ======================================================================== */

static void begin_find_cluster(void)
{
    searched_clusters = ((uint32_t)0);
    read_service_block(fat_block_of_cluster(search_cluster), STEP_FIND_CLUSTER);
}

/** Cerca una voce libera nel blocco di FAT letto; se non c'e' passa al blocco dopo. */
static void complete_find_cluster(void)
{
    uint32_t fat_block = fat_block_of_cluster(search_cluster);

    while (fat_block_of_cluster(search_cluster) == fat_block) {
        if (read_fat_entry(search_cluster) == ((uint32_t)0)) {
            new_cluster = search_cluster;
            write_fat_entry(new_cluster, FAT_END_OF_FILE);
            /* Se il cluster precedente sta nello stesso blocco si collega subito,
             * risparmiando una lettura e due scritture */
            link_is_pending = (file_last_cluster != ((uint32_t)0)) ? ((uint8_t)1) : ((uint8_t)0);
            if (link_is_pending != ((uint8_t)0) && fat_block_of_cluster(file_last_cluster) == fat_block) {
                write_fat_entry(file_last_cluster, new_cluster);
                link_is_pending = ((uint8_t)0);
            }
            fat_copy_index = ((uint32_t)0);
            write_service_block(fat_block, STEP_WRITE_CLUSTER);
            return;
        }
        search_cluster++;
        searched_clusters++;
        if (searched_clusters >= volume.end_cluster) {
            enter_error(SD_LOGGER_ERROR_CARD_FULL);        /* giro completo senza trovare nulla */
            return;
        }
        if (search_cluster >= volume.end_cluster) {
            search_cluster = FIRST_VALID_CLUSTER;          /* arrivati in fondo si ricomincia dall'inizio */
            break;
        }
    }
    read_service_block(fat_block_of_cluster(search_cluster), STEP_FIND_CLUSTER);
}

/** Il cluster nuovo e' in tutte le copie della FAT e collegato: ora appartiene al file. */
static void adopt_new_cluster(void)
{
    if (file_first_cluster == ((uint32_t)0)) {
        file_first_cluster = new_cluster;
    }
    file_last_cluster = new_cluster;
    last_cluster_has_room = ((uint8_t)1);
    current_step = STEP_IDLE;

    /* Una volta per avvio: lo spazio libero dichiarato non e' piu' esatto, lo si
     * segna "sconosciuto" (il PC lo ricalcola) e si suggerisce dove cercare */
    if (space_information_is_updated == ((uint8_t)0) && volume.space_information_block != ((uint32_t)0)) {
        read_service_block(volume.space_information_block, STEP_READ_SPACE_INFORMATION);
    }
}

static void complete_write_cluster(void)
{
    fat_copy_index++;
    if (fat_copy_index < volume.number_of_fats) {
        write_service_block(fat_block_of_cluster(new_cluster) + (fat_copy_index * volume.blocks_per_fat), STEP_WRITE_CLUSTER);
    } else if (link_is_pending != ((uint8_t)0)) {
        read_service_block(fat_block_of_cluster(file_last_cluster), STEP_READ_LINK);
    } else {
        adopt_new_cluster();
    }
}

static void complete_read_link(void)
{
    write_fat_entry(file_last_cluster, new_cluster);
    fat_copy_index = ((uint32_t)0);
    write_service_block(fat_block_of_cluster(file_last_cluster), STEP_WRITE_LINK);
}

static void complete_write_link(void)
{
    fat_copy_index++;
    if (fat_copy_index < volume.number_of_fats) {
        write_service_block(fat_block_of_cluster(file_last_cluster) + (fat_copy_index * volume.blocks_per_fat), STEP_WRITE_LINK);
    } else {
        adopt_new_cluster();
    }
}

static void complete_read_space_information(void)
{
    write_uint32(&service_block[488], SPACE_UNKNOWN);
    write_uint32(&service_block[492], new_cluster);
    space_information_is_updated = ((uint8_t)1);
    write_service_block(volume.space_information_block, STEP_WRITE_SPACE_INFORMATION);
}

/* ======================================================================== */
/*                      Scrittura del log e salvataggio                     */
/* ======================================================================== */

/** Sposta dalla memoria di transito al blocco quanti piu' byte possibile. */
static void fill_data_block(void)
{
    uint32_t waiting = written_total - consumed_total;
    uint32_t position = consumed_total;

    __DMB();     /* prima si legge il contatore, poi i dati a cui si riferisce */
    while (waiting > ((uint32_t)0) && data_block_length < BLOCK_SIZE) {
        data_block[data_block_length] = transit_buffer[position & (SD_LOGGER_BUFFER_SIZE_BYTES - ((uint32_t)1))];
        data_block_length++;
        position++;
        waiting--;
    }
    __DMB();     /* lo spazio si libera solo a copia finita */
    consumed_total = position;
}

/** Scrive data_block nella sua posizione nel file, procurando prima lo spazio se serve. */
static void begin_write_data(void)
{
    uint32_t cluster_size_bytes = volume.blocks_per_cluster * BLOCK_SIZE;
    uint32_t position_in_cluster = file_complete_blocks_bytes % cluster_size_bytes;

    if (last_cluster_has_room == ((uint8_t)0)) {
        begin_find_cluster();
        return;
    }
    /* La parte non usata di un blocco incompleto si riempie di zeri */
    for (uint32_t index = data_block_length; index < BLOCK_SIZE; index++) {
        data_block[index] = ((uint8_t)0);
    }
    current_step = STEP_WRITE_DATA;
    sd_card_begin_write(first_block_of_cluster(file_last_cluster) + (position_in_cluster / BLOCK_SIZE), data_block);
}

static void complete_write_data(void)
{
    data_block_written_length = data_block_length;
    if (data_block_length >= BLOCK_SIZE) {
        file_complete_blocks_bytes += BLOCK_SIZE;
        data_block_length = ((uint32_t)0);
        data_block_written_length = ((uint32_t)0);
        /* Cluster esaurito: il prossimo blocco ne chiedera' uno nuovo */
        if ((file_complete_blocks_bytes % (volume.blocks_per_cluster * BLOCK_SIZE)) == ((uint32_t)0)) {
            last_cluster_has_room = ((uint8_t)0);
        }
    }
    current_step = STEP_IDLE;
}

static uint32_t bytes_on_card(void)
{
    return file_complete_blocks_bytes + data_block_written_length;
}

/** Aggiorna nella cartella la lunghezza del file e il suo primo cluster. */
static void complete_read_file_entry(void)
{
    uint8_t *entry = &service_block[file_entry_offset];

    /* La voce deve essere ancora la nostra: se la scheda e' stata sostituita non si tocca nulla */
    if (log_number_of_entry(entry) != file_number) {
        enter_error(SD_LOGGER_ERROR_FILE_SYSTEM);
        return;
    }
    write_uint16(&entry[20], (uint16_t)(file_first_cluster >> 16));
    write_uint16(&entry[26], (uint16_t)file_first_cluster);
    write_uint32(&entry[28], bytes_on_card());
    write_service_block(file_entry_block, STEP_WRITE_FILE_ENTRY);
}

static void complete_write_file_entry(void)
{
    file_declared_size = bytes_on_card();
    time_since_save_microseconds = ((uint32_t)0);
    current_step = STEP_IDLE;
}

/** Nulla in corso: si decide la prossima cosa da fare. */
static void choose_next_work(void)
{
    uint8_t save_now;

    fill_data_block();

    /* File troppo lungo: si chiude in ordine e si riparte con uno nuovo */
    if (file_complete_blocks_bytes >= SD_LOGGER_MAXIMUM_FILE_SIZE_BYTES && data_block_written_length == ((uint32_t)0)) {
        if (file_declared_size != bytes_on_card()) {
            read_service_block(file_entry_block, STEP_READ_FILE_ENTRY);
        } else {
            begin_card_start();
        }
        return;
    }

    /* Un blocco pieno si scrive subito, a meno che non sia ora di salvare la lunghezza */
    save_now = (time_since_save_microseconds >= SD_LOGGER_SAVE_INTERVAL_MICROSECONDS ||
                save_requested != ((uint8_t)0) || stop_requested != ((uint8_t)0)) ? ((uint8_t)1) : ((uint8_t)0);

    if (data_block_length >= BLOCK_SIZE) {
        if (time_since_save_microseconds >= SD_LOGGER_SAVE_INTERVAL_MICROSECONDS && file_declared_size != bytes_on_card()) {
            read_service_block(file_entry_block, STEP_READ_FILE_ENTRY);
        } else {
            begin_write_data();
        }
        return;
    }
    if (save_now == ((uint8_t)0)) {
        return;
    }
    if (data_block_length > data_block_written_length) {
        begin_write_data();                                         /* prima i dati... */
    } else if (file_declared_size != bytes_on_card()) {
        read_service_block(file_entry_block, STEP_READ_FILE_ENTRY); /* ...poi la lunghezza */
    } else if (written_total == consumed_total) {
        /* Tutto al sicuro, e nel frattempo nessuno ha scritto altro */
        save_requested = ((uint8_t)0);
        time_since_save_microseconds = ((uint32_t)0);
        if (stop_requested != ((uint8_t)0)) {
            current_state = SD_LOGGER_STOPPED;
        }
    }
}

/* ======================================================================== */
/*                               Interfaccia                                */
/* ======================================================================== */

HAL_StatusTypeDef sd_logger_start(SPI_HandleTypeDef *spi, GPIO_TypeDef *chip_select_port, uint16_t chip_select_pin)
{
    if (spi == (SPI_HandleTypeDef *)0 || chip_select_port == (GPIO_TypeDef *)0) {
        return HAL_ERROR;
    }
    logger_spi = spi;
    logger_chip_select_port = chip_select_port;
    logger_chip_select_pin = chip_select_pin;

    written_total = ((uint32_t)0);
    consumed_total = ((uint32_t)0);
    rejected_writes = ((uint32_t)0);
    save_requested = ((uint8_t)0);
    stop_requested = ((uint8_t)0);
    last_error = SD_LOGGER_ERROR_NONE;
    file_number = ((uint32_t)0);
    data_block_length = ((uint32_t)0);

    previous_tick_milliseconds = HAL_GetTick();
    begin_card_start();
    return HAL_OK;
}

sd_logger_state_t sd_logger_update(void)
{
    uint32_t elapsed_microseconds;
    sd_card_status_t card_status;

    if (current_state == SD_LOGGER_NOT_STARTED || current_state == SD_LOGGER_STOPPED) {
        return current_state;
    }
    elapsed_microseconds = measure_elapsed_microseconds();

    if (current_state == SD_LOGGER_ERROR) {
        time_since_error_microseconds = add_with_saturation(time_since_error_microseconds, elapsed_microseconds);
        if (stop_requested != ((uint8_t)0)) {
            current_state = SD_LOGGER_STOPPED;
        } else if (time_since_error_microseconds >= SD_LOGGER_RETRY_INTERVAL_MICROSECONDS) {
            begin_card_start();
        }
        return current_state;
    }
    time_since_save_microseconds = add_with_saturation(time_since_save_microseconds, elapsed_microseconds);

    if (current_step == STEP_IDLE) {
        choose_next_work();
        return current_state;
    }

    /* Un'operazione e' in corso: la si fa avanzare di un passo */
    card_status = sd_card_update(elapsed_microseconds);
    if (card_status == SD_CARD_BUSY) {
        return current_state;
    }
    if (card_status != SD_CARD_IDLE) {
        enter_error(error_from_card(card_status));
        return current_state;
    }

    /* Operazione riuscita: il passo che l'aveva chiesta decide il successivo */
    switch (current_step) {
    case STEP_CARD_START:              read_service_block(((uint32_t)0), STEP_READ_FIRST_BLOCK); break;
    case STEP_READ_FIRST_BLOCK:        complete_read_first_block();       break;
    case STEP_READ_VOLUME:             complete_read_volume();            break;
    case STEP_READ_SPACE_HINT:         complete_read_space_hint();        break;
    case STEP_SCAN_ROOT:               complete_scan_root();              break;
    case STEP_FOLLOW_ROOT:             complete_follow_root();            break;
    case STEP_READ_NEW_ENTRY:          complete_read_new_entry();         break;
    case STEP_CREATE_FILE:             complete_create_file();            break;
    case STEP_WRITE_DATA:              complete_write_data();             break;
    case STEP_FIND_CLUSTER:            complete_find_cluster();           break;
    case STEP_WRITE_CLUSTER:           complete_write_cluster();          break;
    case STEP_READ_LINK:               complete_read_link();              break;
    case STEP_WRITE_LINK:              complete_write_link();             break;
    case STEP_READ_SPACE_INFORMATION:  complete_read_space_information(); break;
    case STEP_WRITE_SPACE_INFORMATION: current_step = STEP_IDLE;          break;
    case STEP_READ_FILE_ENTRY:         complete_read_file_entry();        break;
    case STEP_WRITE_FILE_ENTRY:        complete_write_file_entry();       break;
    case STEP_IDLE:
    default:                                                              break;
    }
    return current_state;
}

HAL_StatusTypeDef sd_logger_write(const void *data, uint32_t length)
{
    const uint8_t *source = (const uint8_t *)data;
    uint32_t position = written_total;
    uint32_t free_bytes = SD_LOGGER_BUFFER_SIZE_BYTES - (position - consumed_total);

    if (current_state == SD_LOGGER_NOT_STARTED || current_state == SD_LOGGER_STOPPED ||
        stop_requested != ((uint8_t)0) || length > SD_LOGGER_BUFFER_SIZE_BYTES ||
        (source == (const uint8_t *)0 && length > ((uint32_t)0))) {
        return HAL_ERROR;
    }
    if (length > free_bytes) {
        rejected_writes++;
        return HAL_BUSY;
    }
    __DMB();
    for (uint32_t index = ((uint32_t)0); index < length; index++) {
        transit_buffer[(position + index) & (SD_LOGGER_BUFFER_SIZE_BYTES - ((uint32_t)1))] = source[index];
    }
    __DMB();     /* i dati devono essere in memoria prima di dichiararli disponibili */
    written_total = position + length;
    return HAL_OK;
}

HAL_StatusTypeDef sd_logger_write_text(const char *text)
{
    uint32_t length = ((uint32_t)0);
    if (text == (const char *)0) {
        return HAL_ERROR;
    }
    while (text[length] != '\0') {
        length++;
    }
    return sd_logger_write(text, length);
}

void sd_logger_request_save(void)
{
    save_requested = ((uint8_t)1);
}

void sd_logger_request_stop(void)
{
    stop_requested = ((uint8_t)1);
}

void sd_logger_get_status(sd_logger_status_t *status)
{
    status->state = current_state;
    status->last_error = last_error;
    status->file_number = file_number;
    status->saved_bytes = file_declared_size;
    status->waiting_bytes = (written_total - consumed_total) + (data_block_length - data_block_written_length);
    status->rejected_writes = rejected_writes;
}

/* La memoria di transito deve essere una potenza di 2, e l'estensione di 3 caratteri */
_Static_assert((SD_LOGGER_BUFFER_SIZE_BYTES & (SD_LOGGER_BUFFER_SIZE_BYTES - ((uint32_t)1))) == ((uint32_t)0),
               "SD_LOGGER_BUFFER_SIZE_BYTES deve essere una potenza di 2");
_Static_assert(sizeof(SD_LOGGER_FILE_EXTENSION) == 4U, "SD_LOGGER_FILE_EXTENSION deve avere 3 caratteri");
