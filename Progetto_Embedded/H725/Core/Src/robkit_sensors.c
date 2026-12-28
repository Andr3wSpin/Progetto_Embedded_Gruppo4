/**
 * robkit_sensors.c - LSM6DSV16BX + LIS2MDL su I2C1 della STEVAL-ROBKIT1-1, in polling, solo interi
 *
 * COME FUNZIONA
 * I due sensori condividono il bus I2C1. Ogni sensore espone una serie di
 * registri da 8 bit: alcuni si scrivono per configurarlo (frequenza, fondo
 * scala...), altri si leggono per ottenere le misure. La HAL offre
 * HAL_I2C_Mem_Read/Write, che indirizzano direttamente un registro e
 * aspettano (in polling) la fine del trasferimento.
 *
 * Le misure arrivano come interi a 16 bit con segno, in "LSB" (unita' grezze
 * del sensore). Moltiplicandole per la sensibilita' indicata nel datasheet si
 * ottengono unita' fisiche: qui scegliamo microunita' (micro-g, microgradi/s,
 * microgauss) cosi' da restare in aritmetica intera senza perdere risoluzione.
 *
 * INIZIALIZZAZIONE SENZA ATTESE
 * Dopo l'accensione e dopo un reset i sensori hanno bisogno di qualche
 * millisecondo. Invece di aspettare tempi fissi, la macchina a stati chiede
 * direttamente ai sensori se sono pronti:
 *   1. l'IMU risponde al WHO_AM_I?            -> la si resetta
 *   2. il bit di reset si e' azzerato da solo? -> la si configura
 *   3. il magnetometro risponde al WHO_AM_I?   -> lo si configura
 *   4. entrambi hanno un primo dato pronto?   -> inizializzazione finita
 * Ogni chiamata esegue al massimo un passo e ritorna subito. Il tempo passato
 * dal chiamante serve solo per accorgersi di un sensore che non risponde mai.
 */
#include "robkit_sensors.h"

/* ---------------- Chip select (alti = modalita' I2C) ---------------- */
/* Entrambi i sensori supportano anche l'SPI: se il pin CS e' basso si mettono
 * in modalita' SPI e smettono di rispondere sull'I2C. Sulla ROBKIT1 questi pin
 * sono collegati all'MCU, quindi tocca a noi tenerli alti. */
#define IMU_CHIP_SELECT_PORT            GPIOD
#define IMU_CHIP_SELECT_PIN             GPIO_PIN_1
#define MAGNETOMETER_CHIP_SELECT_PORT   GPIOB
#define MAGNETOMETER_CHIP_SELECT_PIN    GPIO_PIN_4

/* ---------------- LSM6DSV16BX (accelerometro + giroscopio) ---------------- */
/* L'indirizzo dipende dal livello del pin SA0; la HAL vuole l'indirizzo a 7 bit
 * spostato a sinistra di una posizione (il bit 0 e' quello di lettura/scrittura) */
#define IMU_I2C_ADDRESS_SA0_LOW         ((uint16_t)(((uint16_t)0x6A) << 1))
#define IMU_I2C_ADDRESS_SA0_HIGH        ((uint16_t)(((uint16_t)0x6B) << 1))
#define IMU_EXPECTED_IDENTIFIER         ((uint8_t)0x71)   /* valore fisso del registro WHO_AM_I */

#define IMU_REGISTER_WHO_AM_I           ((uint8_t)0x0F)
#define IMU_REGISTER_CTRL1              ((uint8_t)0x10)   /* frequenza accelerometro, modo */
#define IMU_REGISTER_CTRL2              ((uint8_t)0x11)   /* frequenza giroscopio, modo */
#define IMU_REGISTER_CTRL3              ((uint8_t)0x12)   /* BDU, auto-incremento, reset software */
#define IMU_REGISTER_CTRL6              ((uint8_t)0x15)   /* fondo scala giroscopio */
#define IMU_REGISTER_CTRL8              ((uint8_t)0x17)   /* fondo scala accelerometro */
#define IMU_REGISTER_STATUS             ((uint8_t)0x1E)   /* bit di "dato pronto" */
/* I registri di uscita sono consecutivi: 0x22 GX, 0x24 GY, 0x26 GZ, 0x28 AZ, 0x2A AY, 0x2C AX.
 * Attenzione: su questo modello l'accelerometro e' in ordine inverso (Z, Y, X). */
#define IMU_REGISTER_OUTPUT_FIRST       ((uint8_t)0x22)
#define IMU_OUTPUT_BYTE_COUNT           ((uint16_t)12)

/* Bit 0 di CTRL3: avvia il reset software; il sensore lo riporta a zero da solo a reset finito */
#define IMU_CTRL3_SOFTWARE_RESET                       ((uint8_t)0x01)
/* BDU (block data update): i due byte di una misura vengono aggiornati insieme,
 * quindi non si legge mai meta' di un campione vecchio e meta' di uno nuovo.
 * IF_INC: l'indirizzo del registro avanza da solo durante una lettura multipla. */
#define IMU_CTRL3_BLOCK_DATA_UPDATE_AND_AUTO_INCREMENT ((uint8_t)0x44)
#define IMU_OUTPUT_RATE_120_HZ_HIGH_PERFORMANCE        ((uint8_t)0x06)
#define IMU_GYROSCOPE_FULL_SCALE_500_DPS               ((uint8_t)0x02)
#define IMU_ACCELEROMETER_FULL_SCALE_4_G               ((uint8_t)0x01)
/* STATUS: bit 0 = accelerometro pronto, bit 1 = giroscopio pronto */
#define IMU_STATUS_ACCELEROMETER_AND_GYROSCOPE_READY   ((uint8_t)0x03)

/* Sensibilita' dal datasheet, convertite in microunita' per LSB */
#define IMU_GYROSCOPE_MICRODEGREES_PER_SECOND_PER_LSB  ((int32_t)17500)   /* 17,5 mdps/LSB a 500 dps */
#define IMU_ACCELEROMETER_MICRO_G_PER_LSB              ((int32_t)122)     /* 0,122 mg/LSB a 4 g */

/* ---------------- LIS2MDL (magnetometro) ---------------- */
#define MAGNETOMETER_I2C_ADDRESS           ((uint16_t)(((uint16_t)0x1E) << 1))
#define MAGNETOMETER_EXPECTED_IDENTIFIER   ((uint8_t)0x40)

#define MAGNETOMETER_REGISTER_WHO_AM_I     ((uint8_t)0x4F)
#define MAGNETOMETER_REGISTER_CONFIG_A     ((uint8_t)0x60)
#define MAGNETOMETER_REGISTER_CONFIG_B     ((uint8_t)0x61)
#define MAGNETOMETER_REGISTER_CONFIG_C     ((uint8_t)0x62)
#define MAGNETOMETER_REGISTER_STATUS       ((uint8_t)0x67)   /* bit di "dato pronto" */
#define MAGNETOMETER_REGISTER_OUTPUT_FIRST ((uint8_t)0x68)   /* X, Y, Z little-endian */
#define MAGNETOMETER_OUTPUT_BYTE_COUNT     ((uint16_t)6)

/* Compensazione in temperatura attiva, 100 misure al secondo, misura continua */
#define MAGNETOMETER_CONFIG_A_TEMPERATURE_COMPENSATED_100_HZ_CONTINUOUS ((uint8_t)0x8C)
/* Il sensore elimina da solo il proprio offset interno a ogni misura */
#define MAGNETOMETER_CONFIG_B_OFFSET_CANCELLATION                       ((uint8_t)0x02)
#define MAGNETOMETER_CONFIG_C_BLOCK_DATA_UPDATE                         ((uint8_t)0x10)
/* STATUS: bit 3 = nuova misura disponibile su tutti e tre gli assi */
#define MAGNETOMETER_STATUS_ALL_AXES_READY                              ((uint8_t)0x08)
#define MAGNETOMETER_MICROGAUSS_PER_LSB                                 ((int32_t)1500)  /* 1,5 mG/LSB */

/* ---------------- Macchina a stati dell'inizializzazione ---------------- */
typedef enum {
    INITIALIZATION_NOT_STARTED = 0,
    INITIALIZATION_WAIT_IMU_IDENTIFIER,        /* l'IMU si sta accendendo */
    INITIALIZATION_WAIT_IMU_RESET,             /* l'IMU sta eseguendo il reset software */
    INITIALIZATION_WAIT_MAGNETOMETER_IDENTIFIER,
    INITIALIZATION_WAIT_FIRST_SAMPLES,         /* sensori configurati, primo dato in arrivo */
    INITIALIZATION_COMPLETED,
    INITIALIZATION_FAILED
} initialization_step_t;

/* Stato del modulo */
static I2C_HandleTypeDef       *robkit_i2c_handle;
static uint16_t                 imu_i2c_address;
static initialization_step_t    initialization_step = INITIALIZATION_NOT_STARTED;
static uint32_t                 time_in_current_step_microseconds;
static robkit_sensors_status_t  initialization_result = ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;

/* Legge byte_count registri consecutivi a partire da first_register (attende solo la fine del trasferimento I2C) */
static HAL_StatusTypeDef read_registers(uint16_t device_address, uint8_t first_register,
                                        uint8_t *destination, uint16_t byte_count)
{
    return HAL_I2C_Mem_Read(robkit_i2c_handle, device_address, first_register,
                            I2C_MEMADD_SIZE_8BIT, destination, byte_count,
                            ROBKIT_SENSORS_I2C_TIMEOUT_MILLISECONDS);
}

/* Scrive un singolo registro */
static HAL_StatusTypeDef write_register(uint16_t device_address, uint8_t register_address, uint8_t value)
{
    return HAL_I2C_Mem_Write(robkit_i2c_handle, device_address, register_address,
                             I2C_MEMADD_SIZE_8BIT, &value, ((uint16_t)1),
                             ROBKIT_SENSORS_I2C_TIMEOUT_MILLISECONDS);
}

/* I sensori trasmettono prima il byte basso e poi quello alto (little-endian).
 * Si ricompone il valore a 16 bit senza segno, lo si reinterpreta con segno
 * (complemento a due) e lo si allarga a 32 bit per le moltiplicazioni. */
static int32_t combine_little_endian_bytes(const uint8_t *bytes)
{
    uint16_t raw_value = (uint16_t)((uint16_t)bytes[0] | (uint16_t)((uint16_t)bytes[1] << 8));
    return (int32_t)(int16_t)raw_value;
}

/** HAL_OK se il dispositivo risponde e l'identificativo corrisponde.
 *  E' il modo standard per capire se all'indirizzo c'e' davvero il chip atteso. */
static HAL_StatusTypeDef check_device_identifier(uint16_t device_address, uint8_t identifier_register,
                                                 uint8_t expected_identifier)
{
    uint8_t identifier = ((uint8_t)0);
    if (read_registers(device_address, identifier_register, &identifier, ((uint16_t)1)) != HAL_OK) {
        return HAL_ERROR;
    }
    return (identifier == expected_identifier) ? HAL_OK : HAL_ERROR;
}

/** HAL_OK se il registro di stato e' leggibile e tutti i bit di ready_mask sono a 1. */
static HAL_StatusTypeDef check_status_bits(uint16_t device_address, uint8_t status_register, uint8_t ready_mask)
{
    uint8_t status = ((uint8_t)0);
    if (read_registers(device_address, status_register, &status, ((uint16_t)1)) != HAL_OK) {
        return HAL_ERROR;
    }
    return ((status & ready_mask) == ready_mask) ? HAL_OK : HAL_ERROR;
}

/* Configura PD1 e PB4 come uscite e le porta alte, abilitando l'I2C su entrambi i sensori */
static void set_chip_select_pins_high(void)
{
    GPIO_InitTypeDef pin_configuration = {0};

    /* Le porte GPIO vanno alimentate prima di poterle usare */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* Si imposta il livello alto PRIMA di configurare il pin come uscita,
     * cosi' il pin non passa mai, nemmeno per un istante, dal livello basso */
    HAL_GPIO_WritePin(IMU_CHIP_SELECT_PORT, IMU_CHIP_SELECT_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MAGNETOMETER_CHIP_SELECT_PORT, MAGNETOMETER_CHIP_SELECT_PIN, GPIO_PIN_SET);

    pin_configuration.Mode  = GPIO_MODE_OUTPUT_PP;
    pin_configuration.Pull  = GPIO_NOPULL;
    pin_configuration.Speed = GPIO_SPEED_FREQ_LOW;

    pin_configuration.Pin = IMU_CHIP_SELECT_PIN;
    HAL_GPIO_Init(IMU_CHIP_SELECT_PORT, &pin_configuration);

    pin_configuration.Pin = MAGNETOMETER_CHIP_SELECT_PIN;
    HAL_GPIO_Init(MAGNETOMETER_CHIP_SELECT_PORT, &pin_configuration);
}

/* Passa alla fase successiva e azzera il suo cronometro */
static void go_to_step(initialization_step_t next_step)
{
    initialization_step = next_step;
    time_in_current_step_microseconds = 0;
}

/* Chiude l'inizializzazione con un errore */
static robkit_sensors_status_t fail_initialization(robkit_sensors_status_t error)
{
    initialization_step = INITIALIZATION_FAILED;
    initialization_result = error;
    return error;
}

/* ---- Fase 1: cerca l'IMU e avvia il suo reset software ---- */
static robkit_sensors_status_t step_wait_imu_identifier(void)
{
    /* Lo schema non indica il livello del pin SA0: si provano entrambi gli
     * indirizzi e si tiene quello a cui risponde il chip giusto. Se nessuno
     * risponde, probabilmente il sensore si sta ancora accendendo: si riprova
     * alla prossima chiamata. */
    if (check_device_identifier(IMU_I2C_ADDRESS_SA0_HIGH, IMU_REGISTER_WHO_AM_I, IMU_EXPECTED_IDENTIFIER) == HAL_OK) {
        imu_i2c_address = IMU_I2C_ADDRESS_SA0_HIGH;
    } else if (check_device_identifier(IMU_I2C_ADDRESS_SA0_LOW, IMU_REGISTER_WHO_AM_I, IMU_EXPECTED_IDENTIFIER) == HAL_OK) {
        imu_i2c_address = IMU_I2C_ADDRESS_SA0_LOW;
    } else {
        return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
    }

    /* Reset software: riporta tutti i registri ai valori di fabbrica, cosi'
     * la configurazione non dipende da cosa e' successo prima (es. un reset
     * dell'MCU con il sensore rimasto acceso). Non si aspetta qui: la fine
     * del reset si controlla nella fase successiva. */
    if (write_register(imu_i2c_address, IMU_REGISTER_CTRL3, IMU_CTRL3_SOFTWARE_RESET) == HAL_OK) {
        go_to_step(INITIALIZATION_WAIT_IMU_RESET);
    }
    return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
}

/* ---- Fase 2: attende la fine del reset dell'IMU e la configura ---- */
static robkit_sensors_status_t step_wait_imu_reset(void)
{
    uint8_t control_register_3 = ((uint8_t)0);

    /* Durante il reset il sensore puo' non rispondere, oppure rispondere con
     * il bit di reset ancora a 1: in entrambi i casi si riprova dopo */
    if (read_registers(imu_i2c_address, IMU_REGISTER_CTRL3, &control_register_3, ((uint16_t)1)) != HAL_OK ||
        (control_register_3 & IMU_CTRL3_SOFTWARE_RESET) != 0U) {
        return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
    }

    /* Configurazione: prima modalita' di lettura e fondi scala, per ultime le
     * frequenze di uscita, che accendono effettivamente accelerometro e giroscopio */
    if (write_register(imu_i2c_address, IMU_REGISTER_CTRL3, IMU_CTRL3_BLOCK_DATA_UPDATE_AND_AUTO_INCREMENT) != HAL_OK ||
        write_register(imu_i2c_address, IMU_REGISTER_CTRL6, IMU_GYROSCOPE_FULL_SCALE_500_DPS) != HAL_OK ||
        write_register(imu_i2c_address, IMU_REGISTER_CTRL8, IMU_ACCELEROMETER_FULL_SCALE_4_G) != HAL_OK ||
        write_register(imu_i2c_address, IMU_REGISTER_CTRL1, IMU_OUTPUT_RATE_120_HZ_HIGH_PERFORMANCE) != HAL_OK ||
        write_register(imu_i2c_address, IMU_REGISTER_CTRL2, IMU_OUTPUT_RATE_120_HZ_HIGH_PERFORMANCE) != HAL_OK) {
        /* Scrittura fallita: si resta in questa fase e si ripete tutto al prossimo giro */
        return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
    }
    go_to_step(INITIALIZATION_WAIT_MAGNETOMETER_IDENTIFIER);
    return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
}

/* ---- Fase 3: cerca il magnetometro e lo configura ---- */
static robkit_sensors_status_t step_wait_magnetometer_identifier(void)
{
    /* Il magnetometro ha un solo indirizzo possibile: basta verificare che risponda */
    if (check_device_identifier(MAGNETOMETER_I2C_ADDRESS, MAGNETOMETER_REGISTER_WHO_AM_I,
                                MAGNETOMETER_EXPECTED_IDENTIFIER) != HAL_OK) {
        return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
    }

    /* Niente reset software qui: si scrivono per intero tutti e tre i registri
     * di configurazione, quindi nessuna impostazione precedente sopravvive.
     * CONFIG_A per ultimo, perche' e' quello che avvia la misura continua. */
    if (write_register(MAGNETOMETER_I2C_ADDRESS, MAGNETOMETER_REGISTER_CONFIG_B,
                       MAGNETOMETER_CONFIG_B_OFFSET_CANCELLATION) != HAL_OK ||
        write_register(MAGNETOMETER_I2C_ADDRESS, MAGNETOMETER_REGISTER_CONFIG_C,
                       MAGNETOMETER_CONFIG_C_BLOCK_DATA_UPDATE) != HAL_OK ||
        write_register(MAGNETOMETER_I2C_ADDRESS, MAGNETOMETER_REGISTER_CONFIG_A,
                       MAGNETOMETER_CONFIG_A_TEMPERATURE_COMPENSATED_100_HZ_CONTINUOUS) != HAL_OK) {
        return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
    }
    go_to_step(INITIALIZATION_WAIT_FIRST_SAMPLES);
    return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
}

/* ---- Fase 4: attende il primo dato valido da entrambi i sensori ---- */
static robkit_sensors_status_t step_wait_first_samples(void)
{
    /* Cosi' il primo campione letto dall'utente e' gia' una misura vera,
     * e non i registri di uscita ancora a zero */
    if (check_status_bits(imu_i2c_address, IMU_REGISTER_STATUS,
                          IMU_STATUS_ACCELEROMETER_AND_GYROSCOPE_READY) != HAL_OK ||
        check_status_bits(MAGNETOMETER_I2C_ADDRESS, MAGNETOMETER_REGISTER_STATUS,
                          MAGNETOMETER_STATUS_ALL_AXES_READY) != HAL_OK) {
        return ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
    }
    initialization_step = INITIALIZATION_COMPLETED;
    initialization_result = ROBKIT_SENSORS_OK;
    return ROBKIT_SENSORS_OK;
}

void robkit_sensors_start_initialization(I2C_HandleTypeDef *i2c_handle)
{
    robkit_i2c_handle = i2c_handle;

    /* Abilita subito l'I2C sui sensori; il loro tempo di accensione verra'
     * gestito dalla fase 1, riprovando finche' non rispondono */
    set_chip_select_pins_high();

    initialization_result = ROBKIT_SENSORS_INITIALIZATION_IN_PROGRESS;
    go_to_step(INITIALIZATION_WAIT_IMU_IDENTIFIER);
}

robkit_sensors_status_t robkit_sensors_continue_initialization(uint32_t elapsed_microseconds)
{
    /* Inizializzazione gia' conclusa (bene o male): si ripete l'esito */
    if (initialization_step == INITIALIZATION_COMPLETED ||
        initialization_step == INITIALIZATION_FAILED ||
        initialization_step == INITIALIZATION_NOT_STARTED) {
        return initialization_result;
    }

    /* Cronometro della fase corrente: se un sensore non risponde entro il
     * tempo massimo, si smette di aspettare e si segnala quale manca */
    time_in_current_step_microseconds += elapsed_microseconds;
    if (time_in_current_step_microseconds > ROBKIT_SENSORS_INITIALIZATION_STEP_TIMEOUT_MICROSECONDS) {
        if (initialization_step == INITIALIZATION_WAIT_MAGNETOMETER_IDENTIFIER) {
            return fail_initialization(ROBKIT_SENSORS_MAGNETOMETER_NOT_FOUND);
        }
        return fail_initialization(ROBKIT_SENSORS_IMU_NOT_FOUND);
    }

    /* Esegue il passo della fase in cui ci troviamo */
    switch (initialization_step) {
    case INITIALIZATION_WAIT_IMU_IDENTIFIER:
        return step_wait_imu_identifier();
    case INITIALIZATION_WAIT_IMU_RESET:
        return step_wait_imu_reset();
    case INITIALIZATION_WAIT_MAGNETOMETER_IDENTIFIER:
        return step_wait_magnetometer_identifier();
    case INITIALIZATION_WAIT_FIRST_SAMPLES:
        return step_wait_first_samples();
    case INITIALIZATION_NOT_STARTED:
    case INITIALIZATION_COMPLETED:
    case INITIALIZATION_FAILED:
    default:
        return initialization_result;
    }
}

robkit_sensors_status_t robkit_sensors_read(robkit_sensor_sample_t *sample)
{
    uint8_t imu_bytes[IMU_OUTPUT_BYTE_COUNT];
    uint8_t magnetometer_bytes[MAGNETOMETER_OUTPUT_BYTE_COUNT];

    /* IMU: grazie all'auto-incremento basta una sola transazione da 12 byte
     * per avere giroscopio e accelerometro dello stesso istante */
    if (read_registers(imu_i2c_address, IMU_REGISTER_OUTPUT_FIRST, imu_bytes, IMU_OUTPUT_BYTE_COUNT) != HAL_OK) {
        return ROBKIT_SENSORS_IMU_READ_ERROR;
    }

    /* Byte 0..5: giroscopio X, Y, Z (2 byte ciascuno), convertito in microgradi/s */
    int32_t raw_rate_x = combine_little_endian_bytes(&imu_bytes[0]) * IMU_GYROSCOPE_MICRODEGREES_PER_SECOND_PER_LSB;
    int32_t raw_rate_y = combine_little_endian_bytes(&imu_bytes[2]) * IMU_GYROSCOPE_MICRODEGREES_PER_SECOND_PER_LSB;
    int32_t raw_rate_z = combine_little_endian_bytes(&imu_bytes[4]) * IMU_GYROSCOPE_MICRODEGREES_PER_SECOND_PER_LSB;

    /* Byte 6..11: accelerometro in ordine Z, Y, X, convertito in micro-g */
    int32_t raw_acceleration_z = combine_little_endian_bytes(&imu_bytes[6])  * IMU_ACCELEROMETER_MICRO_G_PER_LSB;
    int32_t raw_acceleration_y = combine_little_endian_bytes(&imu_bytes[8])  * IMU_ACCELEROMETER_MICRO_G_PER_LSB;
    int32_t raw_acceleration_x = combine_little_endian_bytes(&imu_bytes[10]) * IMU_ACCELEROMETER_MICRO_G_PER_LSB;

    /* Dagli assi del chip a quelli del robot (vedi robkit_sensors.h) */
    IMU_AXIS_REMAP(&sample->angular_rate_microdegrees_per_second, raw_rate_x, raw_rate_y, raw_rate_z);
    IMU_AXIS_REMAP(&sample->acceleration_micro_g, raw_acceleration_x, raw_acceleration_y, raw_acceleration_z);

    /* Magnetometro: 6 byte, X, Y, Z */
    if (read_registers(MAGNETOMETER_I2C_ADDRESS, MAGNETOMETER_REGISTER_OUTPUT_FIRST,
                       magnetometer_bytes, MAGNETOMETER_OUTPUT_BYTE_COUNT) != HAL_OK) {
        return ROBKIT_SENSORS_MAGNETOMETER_READ_ERROR;
    }
    int32_t raw_field_x = combine_little_endian_bytes(&magnetometer_bytes[0]) * MAGNETOMETER_MICROGAUSS_PER_LSB;
    int32_t raw_field_y = combine_little_endian_bytes(&magnetometer_bytes[2]) * MAGNETOMETER_MICROGAUSS_PER_LSB;
    int32_t raw_field_z = combine_little_endian_bytes(&magnetometer_bytes[4]) * MAGNETOMETER_MICROGAUSS_PER_LSB;

    /* Il magnetometro e' montato diversamente dall'IMU: la sua macro porta anche
     * il campo magnetico negli assi del robot (vedi robkit_sensors.h) */
    MAGNETOMETER_AXIS_REMAP(&sample->magnetic_field_microgauss, raw_field_x, raw_field_y, raw_field_z);

    return ROBKIT_SENSORS_OK;
}
