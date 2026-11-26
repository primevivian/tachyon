/*
 * ============================================================
 * TACHYON - SD CARD .TXT FILE TEST
 *
 * Creates a text file SDTEST00.TXT (next free number up to
 * SDTEST99.TXT) in the root folder of the card, reads it back
 * and checks it. Afterwards put the card in a PC and open the
 * file: it should be a normal text file.
 *
 * Board: Arduino Uno (ATmega328P, 16 MHz), flashed as plain C.
 * Output: Arduino Serial Monitor, 115200 baud. Runs on reset,
 * no button needed.
 *
 * Wiring (generic SD module with 3.3 V regulator + level shifter)
 *   SD VCC -> 5 V, GND -> GND
 *   SD MOSI -> D11   MISO -> D12   SCK -> D13   CS -> D8
 *   D7: 1 Hz blinking LED (project requirement)
 *   D9 / D10 (motor drivers) are held at motor OFF.
 *
 * Card: FAT16 or FAT32 (any card up to 32 GB formatted by a PC
 * or camera). exFAT (64 GB+ cards) is not supported: use a
 * 32 GB or smaller card formatted FAT32.
 *
 * No library: the FAT code is the minimum needed to add one
 * file to the root folder. It writes the data first, then the
 * FAT, then the directory entry, so a failure half way only
 * leaves some unused space behind, never a broken file system.
 *
 * Sequence
 *   1. Card: reset, initialise, type
 *   2. File system: find the FAT16 / FAT32 partition
 *   3. Write: free name, free directory slot, data, FAT, entry
 *   4. Read back: find it by name, size, contents, cluster chain
 * ============================================================
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <stdint.h>
#include <string.h>


/* ============================================================
 * SETTINGS
 * ============================================================ */

/* Same as test_motors.c: 1 = pin HIGH turns the motor OFF. */
#define MOTOR_PWM_INVERTED  1

/* Lines of text in the test file (~56 bytes each). 200 lines
 * = ~11 KB, enough to span several sectors and clusters. */
#define TEST_LINES          200

/* Date / time stamped on the file (there is no clock). */
#define FILE_YEAR           2026
#define FILE_MONTH          11
#define FILE_DAY            26

#define FAT_DATE  ((uint16_t)(((FILE_YEAR - 1980) << 9) | (FILE_MONTH << 5) | FILE_DAY))
#define FAT_TIME  ((uint16_t)(12 << 11))    /* 12:00:00 */


/* ============================================================
 * 1 MS TICK + 1 HZ LED (Timer2 CTC, toggles D7 every 500 ms)
 * ============================================================ */

static volatile uint32_t ms_ticks = 0;

static void timer2_init(void)
{
    DDRD |= (1 << PD7);

    TCCR2A = (1 << WGM21);
    OCR2A = 249;
    TCCR2B = (1 << CS22);
    TIMSK2 = (1 << OCIE2A);
}

ISR(TIMER2_COMPA_vect)
{
    static uint16_t count = 0;

    ms_ticks++;

    if (++count >= 500)
    {
        PIND = (1 << PD7);
        count = 0;
    }
}

static uint32_t millis(void)
{
    uint32_t t;
    uint8_t sreg = SREG;

    cli();
    t = ms_ticks;
    SREG = sreg;

    return t;
}

static void delay_ms(uint32_t ms)
{
    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < ms)
    {
        /* wait */
    }
}


/* ============================================================
 * SERIAL OUTPUT
 * ============================================================ */

static void uart_init(void)
{
    /* 16 MHz / (8 * (16 + 1)) = 117647 baud (+2.1%) */
    UCSR0A = (1 << U2X0);
    UBRR0 = 16;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void uart_putc(char c)
{
    while (!(UCSR0A & (1 << UDRE0)))
    {
        /* wait */
    }

    UDR0 = c;
}

static void print_P(PGM_P s)
{
    char c;

    while ((c = (char)pgm_read_byte(s++)) != '\0')
    {
        uart_putc(c);
    }
}

static void print_str(const char *s)
{
    while (*s)
    {
        uart_putc(*s++);
    }
}

static void print_u32(uint32_t v)
{
    char buf[10];
    uint8_t i = 0;

    do
    {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    } while (v);

    while (i)
    {
        uart_putc(buf[--i]);
    }
}

static void print_hex8(uint8_t v)
{
    static const char digits[] = "0123456789ABCDEF";

    uart_putc(digits[v >> 4]);
    uart_putc(digits[v & 0x0F]);
}

static void print_header(PGM_P title)
{
    print_P(PSTR("\r\n==============================\r\n "));
    print_P(title);
    print_P(PSTR("\r\n==============================\r\n"));
}

static uint8_t tests_passed = 0;
static uint8_t tests_failed = 0;

static uint8_t check(PGM_P name, uint8_t pass)
{
    print_P(pass ? PSTR("[PASS] ") : PSTR("[FAIL] "));
    print_P(name);
    print_P(PSTR("\r\n"));

    if (pass)
    {
        tests_passed++;
    }
    else
    {
        tests_failed++;
    }

    return pass;
}


/* ============================================================
 * PINS + SPI
 * ============================================================ */

static void pins_init(void)
{
    /* Motor drivers OFF first (D9, D10). D10 is also the SPI SS
     * pin: as an output it can never knock SPI out of master. */
#if MOTOR_PWM_INVERTED
    PORTB |= (1 << PB1) | (1 << PB2);
#else
    PORTB &= ~((1 << PB1) | (1 << PB2));
#endif
    DDRB |= (1 << PB1) | (1 << PB2);

    /* CS (D8) idle high, then MOSI, SCK, CS outputs */
    PORTB |= (1 << PB0);
    DDRB |= (1 << PB0) | (1 << PB3) | (1 << PB5);

    /* MISO input with pull-up: reads 0xFF with no card */
    DDRB &= ~(1 << PB4);
    PORTB |= (1 << PB4);
}

/* 125 kHz for init (cards need <= 400 kHz until ready) */
static void spi_slow(void)
{
    SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR1) | (1 << SPR0);
    SPSR = 0;
}

/* 4 MHz after init */
static void spi_fast(void)
{
    SPCR = (1 << SPE) | (1 << MSTR);
    SPSR = 0;
}

static uint8_t spi(uint8_t out)
{
    SPDR = out;

    while (!(SPSR & (1 << SPIF)))
    {
        /* wait */
    }

    return SPDR;
}


/* ============================================================
 * SD CARD (SPI mode, 512-byte sectors)
 * ============================================================ */

#define CMD0    0       /* GO_IDLE_STATE     */
#define CMD8    8       /* SEND_IF_COND      */
#define CMD16   16      /* SET_BLOCKLEN      */
#define CMD17   17      /* READ_SINGLE_BLOCK */
#define CMD24   24      /* WRITE_BLOCK       */
#define CMD55   55      /* APP_CMD           */
#define CMD58   58      /* READ_OCR          */
#define ACMD41  41      /* SD_SEND_OP_COND   */

#define TOKEN_START_BLOCK   0xFE

static uint8_t sd_block_addr = 0;   /* SDHC/SDXC: sector addresses */

static void sd_select(void)
{
    PORTB &= ~(1 << PB0);
}

static void sd_deselect(void)
{
    PORTB |= (1 << PB0);

    /* Extra clock so the card releases MISO */
    spi(0xFF);
}

static uint8_t sd_wait_ready(uint16_t timeout_ms)
{
    uint32_t start = millis();

    while (spi(0xFF) != 0xFF)
    {
        if ((uint32_t)(millis() - start) > timeout_ms)
        {
            return 0;
        }
    }

    return 1;
}

/* Returns R1, leaves CS low */
static uint8_t sd_command(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    uint8_t r = 0xFF;
    uint8_t i;

    sd_deselect();
    sd_select();

    if (cmd != CMD0)
    {
        sd_wait_ready(500);
    }

    spi((uint8_t)(0x40 | cmd));
    spi((uint8_t)(arg >> 24));
    spi((uint8_t)(arg >> 16));
    spi((uint8_t)(arg >> 8));
    spi((uint8_t)arg);
    spi(crc);

    /* R1 arrives within 8 bytes; its top bit is 0 */
    for (i = 0; i < 10; i++)
    {
        r = spi(0xFF);

        if (!(r & 0x80))
        {
            break;
        }
    }

    return r;
}

static uint8_t sd_app_command(uint8_t cmd, uint32_t arg)
{
    sd_command(CMD55, 0, 0x01);

    return sd_command(cmd, arg, 0x01);
}

static uint8_t sd_wait_token(void)
{
    uint32_t start = millis();
    uint8_t t;

    do
    {
        t = spi(0xFF);

        if (t != 0xFF)
        {
            return t;
        }
    } while ((uint32_t)(millis() - start) < 300);

    return 0xFF;
}

static uint8_t sd_init(void)
{
    uint8_t r = 0xFF;
    uint8_t ocr[4];
    uint8_t v2 = 0;
    uint8_t i;
    uint32_t start;

    spi_slow();

    /* At least 74 clocks with CS high to enter SPI mode */
    PORTB |= (1 << PB0);

    for (i = 0; i < 10; i++)
    {
        spi(0xFF);
    }

    /* CMD0: reset into idle state (R1 = 0x01) */
    for (i = 0; i < 10 && r != 0x01; i++)
    {
        r = sd_command(CMD0, 0, 0x95);
    }

    print_P(PSTR("  CMD0 -> 0x"));
    print_hex8(r);
    print_P(PSTR("\r\n"));

    if (!check(PSTR("card responds to reset (CMD0)"), r == 0x01))
    {
        sd_deselect();
        print_P(r == 0xFF
            ? PSTR("  -> no answer: card inserted? MISO -> D12, CS -> D8, 5 V + GND\r\n")
            : PSTR("  -> odd answer: check MOSI -> D11 and SCK -> D13\r\n"));
        return 0;
    }

    /* CMD8: only SD v2+ cards understand it */
    if (sd_command(CMD8, 0x1AA, 0x87) == 0x01)
    {
        for (i = 0; i < 4; i++)
        {
            ocr[i] = spi(0xFF);
        }

        if (ocr[2] != 0x01 || ocr[3] != 0xAA)
        {
            sd_deselect();
            check(PSTR("card accepts 3.3 V (CMD8 echo)"), 0);
            return 0;
        }

        v2 = 1;
    }

    /* ACMD41: start initialisation, repeat until ready */
    start = millis();

    do
    {
        r = sd_app_command(ACMD41, v2 ? 0x40000000UL : 0);
    } while (r != 0x00 && (uint32_t)(millis() - start) < 1500);

    if (!check(PSTR("card initialises (ACMD41)"), r == 0x00))
    {
        sd_deselect();
        return 0;
    }

    /* CMD58: OCR bit 30 (CCS) = high capacity, sector addressing */
    if (v2 && sd_command(CMD58, 0, 0x01) == 0x00)
    {
        for (i = 0; i < 4; i++)
        {
            ocr[i] = spi(0xFF);
        }

        sd_block_addr = (ocr[0] & 0x40) ? 1 : 0;
    }

    if (!sd_block_addr)
    {
        sd_command(CMD16, 512, 0x01);
    }

    sd_deselect();
    spi_fast();

    print_P(PSTR("  type: "));
    print_P(sd_block_addr ? PSTR("SDHC/SDXC\r\n")
                          : (v2 ? PSTR("SDSC v2\r\n") : PSTR("SDSC v1\r\n")));

    return 1;
}

static uint8_t sd_read(uint32_t lba, uint8_t *buf)
{
    uint16_t i;

    if (sd_command(CMD17, sd_block_addr ? lba : lba * 512UL, 0x01) != 0x00 ||
        sd_wait_token() != TOKEN_START_BLOCK)
    {
        sd_deselect();
        return 0;
    }

    for (i = 0; i < 512; i++)
    {
        buf[i] = spi(0xFF);
    }

    /* CRC, ignored */
    spi(0xFF);
    spi(0xFF);

    sd_deselect();

    return 1;
}

static uint8_t sd_write(uint32_t lba, const uint8_t *buf)
{
    uint16_t i;
    uint8_t response;

    if (sd_command(CMD24, sd_block_addr ? lba : lba * 512UL, 0x01) != 0x00)
    {
        sd_deselect();
        return 0;
    }

    spi(0xFF);
    spi(TOKEN_START_BLOCK);

    for (i = 0; i < 512; i++)
    {
        spi(buf[i]);
    }

    /* Dummy CRC */
    spi(0xFF);
    spi(0xFF);

    /* Data response xxx00101 = accepted, then wait while busy */
    response = spi(0xFF) & 0x1F;

    if (response != 0x05 || !sd_wait_ready(1000))
    {
        sd_deselect();
        return 0;
    }

    sd_deselect();

    return 1;
}


/* ============================================================
 * FAT16 / FAT32 (root folder only, 8.3 names)
 * ============================================================ */

static uint8_t buf[512];        /* data / directory sector */
static uint8_t fatbuf[512];     /* cached FAT sector       */

static uint8_t fat32;
static uint8_t spc;             /* sectors per cluster     */
static uint8_t n_fats;
static uint16_t root_secs;      /* FAT16 root region size  */
static uint32_t fat_lba, fat_size, root_lba, data_lba;
static uint32_t root_clus, fsinfo_lba, n_clusters;

#define FAT_ERR     0xFFFFFFFFUL

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)le16(p) | ((uint32_t)le16(p + 2) << 16);
}

static void st16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void st32(uint8_t *p, uint32_t v)
{
    st16(p, (uint16_t)v);
    st16(p + 2, (uint16_t)(v >> 16));
}

static uint32_t clus_lba(uint32_t c)
{
    return data_lba + (c - 2) * spc;
}

static uint8_t is_eoc(uint32_t v)
{
    return v >= (fat32 ? 0x0FFFFFF8UL : 0xFFF8UL) && v != FAT_ERR;
}

/* --- FAT sector cache: written to every FAT copy on flush --- */

static uint32_t fat_cached = FAT_ERR;
static uint8_t fat_dirty = 0;

static uint8_t fat_flush(void)
{
    uint8_t i;

    if (!fat_dirty)
    {
        return 1;
    }

    for (i = 0; i < n_fats; i++)
    {
        if (!sd_write(fat_lba + (uint32_t)i * fat_size + fat_cached, fatbuf))
        {
            return 0;
        }
    }

    fat_dirty = 0;

    return 1;
}

static uint8_t fat_load(uint32_t sec)
{
    if (sec == fat_cached)
    {
        return 1;
    }

    if (!fat_flush())
    {
        return 0;
    }

    if (!sd_read(fat_lba + sec, fatbuf))
    {
        fat_cached = FAT_ERR;
        return 0;
    }

    fat_cached = sec;

    return 1;
}

/* Next cluster in the chain, or FAT_ERR on a read error. */
static uint32_t fat_get(uint32_t c)
{
    uint32_t off = c * (fat32 ? 4UL : 2UL);

    if (!fat_load(off / 512))
    {
        return FAT_ERR;
    }

    off %= 512;

    return fat32 ? le32(fatbuf + off) & 0x0FFFFFFFUL : le16(fatbuf + off);
}

static uint8_t fat_set(uint32_t c, uint32_t v)
{
    uint32_t off = c * (fat32 ? 4UL : 2UL);

    if (!fat_load(off / 512))
    {
        return 0;
    }

    off %= 512;

    if (fat32)
    {
        /* Top 4 bits are reserved: keep them */
        st32(fatbuf + off, (le32(fatbuf + off) & 0xF0000000UL) | (v & 0x0FFFFFFFUL));
    }
    else
    {
        st16(fatbuf + off, (uint16_t)v);
    }

    fat_dirty = 1;

    return 1;
}

/* Finds a free cluster, marks it end-of-chain and links it after
 * `prev` (0 = first cluster of a file). Returns 0 if full/error. */
static uint32_t fat_alloc(uint32_t prev)
{
    static uint32_t hint = 2;
    uint32_t c, v;

    for (c = hint; c < n_clusters + 2; c++)
    {
        v = fat_get(c);

        if (v == FAT_ERR)
        {
            return 0;
        }

        if (v == 0)
        {
            if (!fat_set(c, fat32 ? 0x0FFFFFFFUL : 0xFFFFUL) ||
                (prev && !fat_set(prev, c)))
            {
                return 0;
            }

            hint = c + 1;

            return c;
        }
    }

    return 0;
}

static uint8_t looks_like_vbr(const uint8_t *s)
{
    return (s[0] == 0xEB || s[0] == 0xE9) &&
           le16(s + 11) == 512 && s[13] != 0 &&
           (s[16] == 1 || s[16] == 2);
}

static uint8_t fat_mount(void)
{
    uint32_t part = 0, total, rsvd;
    uint8_t type;

    if (!check(PSTR("sector 0 readable"), sd_read(0, buf)))
    {
        return 0;
    }

    if (!check(PSTR("card is formatted (55 AA signature)"),
               buf[510] == 0x55 && buf[511] == 0xAA))
    {
        print_P(PSTR("  -> format the card FAT32 on a PC\r\n"));
        return 0;
    }

    /* Sector 0 is either a partition table (MBR) or, on cards
     * formatted without one, the FAT boot sector itself */
    if (!looks_like_vbr(buf) && memcmp_P(buf + 3, PSTR("EXFAT   "), 8) != 0)
    {
        type = buf[0x1C2];

        print_P(PSTR("  partition 1 type 0x"));
        print_hex8(type);
        print_P(PSTR("\r\n"));

        if (type != 0x04 && type != 0x06 && type != 0x0E &&
            type != 0x0B && type != 0x0C)
        {
            check(PSTR("FAT16 / FAT32 partition"), 0);
            print_P(type == 0x07
                ? PSTR("  -> exFAT or NTFS: reformat as FAT32 (card <= 32 GB)\r\n")
                : PSTR("  -> unknown partition: reformat as FAT32\r\n"));
            return 0;
        }

        part = le32(buf + 0x1C6);

        if (!sd_read(part, buf))
        {
            check(PSTR("partition boot sector readable"), 0);
            return 0;
        }
    }

    if (memcmp_P(buf + 3, PSTR("EXFAT   "), 8) == 0)
    {
        check(PSTR("FAT16 / FAT32 file system"), 0);
        print_P(PSTR("  -> exFAT: reformat as FAT32 (card <= 32 GB)\r\n"));
        return 0;
    }

    if (!check(PSTR("FAT boot sector valid"), looks_like_vbr(buf)))
    {
        return 0;
    }

    spc      = buf[13];
    rsvd     = le16(buf + 14);
    n_fats   = buf[16];
    root_secs = (uint16_t)(((uint32_t)le16(buf + 17) * 32 + 511) / 512);
    fat_size = le16(buf + 22) ? le16(buf + 22) : le32(buf + 36);
    total    = le16(buf + 19) ? le16(buf + 19) : le32(buf + 32);

    fat_lba  = part + rsvd;
    root_lba = fat_lba + (uint32_t)n_fats * fat_size;
    data_lba = root_lba + root_secs;
    n_clusters = (total - (rsvd + (uint32_t)n_fats * fat_size + root_secs)) / spc;

    if (n_clusters < 4085)
    {
        check(PSTR("FAT16 / FAT32 file system"), 0);
        print_P(PSTR("  -> FAT12 (tiny card): reformat as FAT32\r\n"));
        return 0;
    }

    fat32 = (n_clusters >= 65525);

    if (fat32)
    {
        root_clus  = le32(buf + 44);
        fsinfo_lba = part + le16(buf + 48);
    }

    check(PSTR("FAT16 / FAT32 file system"), 1);

    print_P(fat32 ? PSTR("  FAT32, ") : PSTR("  FAT16, "));
    print_u32(total / 2048);
    print_P(PSTR(" MB, "));
    print_u32((uint32_t)spc * 512);
    print_P(PSTR(" byte clusters\r\n"));

    return 1;
}

/* LBA of the n-th sector of the root folder, 0 past its end,
 * FAT_ERR on a read error. */
static uint32_t dir_lba(uint16_t n)
{
    uint32_t c;
    uint16_t k;

    if (!fat32)
    {
        return (n < root_secs) ? root_lba + n : 0;
    }

    c = root_clus;

    for (k = n / spc; k; k--)
    {
        c = fat_get(c);

        if (c == FAT_ERR)
        {
            return FAT_ERR;
        }

        if (c < 2 || is_eoc(c))
        {
            return 0;
        }
    }

    return clus_lba(c) + n % spc;
}

/* --- Root folder scan --- */

static uint8_t used[13];        /* SDTEST00..99 taken (bitmap) */
static uint8_t slot_found;      /* free directory entry found  */
static uint32_t slot_lba;
static uint8_t slot_idx;
static uint8_t found;           /* `find` name found           */
static uint32_t found_clus, found_size;

static void note_slot(uint32_t lba, uint8_t i)
{
    if (!slot_found)
    {
        slot_found = 1;
        slot_lba = lba;
        slot_idx = i;
    }
}

/* Walks the root folder: notes which SDTESTnn.TXT exist, the
 * first free entry and (if `find` is set, an 11-char 8.3 name)
 * that file's first cluster and size. 0 = read error. */
static uint8_t scan_root(const char *find)
{
    uint32_t lba;
    uint16_t n;
    uint8_t i;

    memset(used, 0, sizeof(used));
    slot_found = 0;
    found = 0;

    for (n = 0; ; n++)
    {
        lba = dir_lba(n);

        if (lba == FAT_ERR || (lba && !sd_read(lba, buf)))
        {
            return 0;
        }

        if (lba == 0)
        {
            return 1;   /* end of the folder, no end marker */
        }

        for (i = 0; i < 16; i++)
        {
            const uint8_t *e = buf + (uint16_t)i * 32;

            if (e[0] == 0x00)
            {
                note_slot(lba, i);
                return 1;   /* end marker: nothing after this */
            }

            if (e[0] == 0xE5)
            {
                note_slot(lba, i);
                continue;   /* deleted */
            }

            /* Long-name part or volume label */
            if (e[11] == 0x0F || (e[11] & 0x08))
            {
                continue;
            }

            if (find && memcmp(e, find, 11) == 0)
            {
                found = 1;
                found_clus = ((uint32_t)le16(e + 20) << 16) | le16(e + 26);
                found_size = le32(e + 28);
            }

            if (memcmp_P(e, PSTR("SDTEST"), 6) == 0 &&
                memcmp_P(e + 8, PSTR("TXT"), 3) == 0 &&
                e[6] >= '0' && e[6] <= '9' && e[7] >= '0' && e[7] <= '9')
            {
                uint8_t num = (uint8_t)((e[6] - '0') * 10 + (e[7] - '0'));

                used[num >> 3] |= (uint8_t)(1 << (num & 7));
            }
        }
    }
}

static uint8_t dir_add(const char *raw, uint32_t first, uint32_t size)
{
    uint8_t *e;

    if (!sd_read(slot_lba, buf))
    {
        return 0;
    }

    e = buf + (uint16_t)slot_idx * 32;

    memset(e, 0, 32);
    memcpy(e, raw, 11);
    e[11] = 0x20;                       /* archive */
    st16(e + 14, FAT_TIME);             /* created  */
    st16(e + 16, FAT_DATE);
    st16(e + 18, FAT_DATE);             /* accessed */
    st16(e + 20, (uint16_t)(first >> 16));
    st16(e + 22, FAT_TIME);             /* modified */
    st16(e + 24, FAT_DATE);
    st16(e + 26, (uint16_t)first);
    st32(e + 28, size);

    return sd_write(slot_lba, buf);
}

/* FAT32 keeps a "free clusters" count. Mark it unknown so the
 * PC recounts instead of trusting an old value. */
static void fsinfo_invalidate(void)
{
    if (!fat32 || !sd_read(fsinfo_lba, buf))
    {
        return;
    }

    if (le32(buf) == 0x41615252UL && le32(buf + 484) == 0x61417272UL)
    {
        st32(buf + 488, 0xFFFFFFFFUL);
        st32(buf + 492, 0xFFFFFFFFUL);
        sd_write(fsinfo_lba, buf);
    }
}


/* ============================================================
 * FILE STREAM
 *
 * The same text generator either writes the file (allocating
 * clusters as it goes) or compares against what is on the card
 * (following the cluster chain), so nothing has to be stored.
 * ============================================================ */

static uint8_t s_verify, s_fail, s_sec;
static uint16_t s_pos;
static uint32_t s_first, s_clus, s_lba, s_size, s_errors;

static void s_begin(uint8_t verify, uint32_t first)
{
    s_verify = verify;
    s_first = first;
    s_clus = 0;
    s_sec = spc;    /* forces a new cluster on the first byte */
    s_pos = 0;
    s_size = 0;
    s_errors = 0;
    s_fail = 0;
}

static uint8_t s_next_sector(void)
{
    if (s_sec >= spc)
    {
        uint32_t c;

        if (s_verify)
        {
            c = s_clus ? fat_get(s_clus) : s_first;

            /* catches end-of-chain, errors and garbage */
            if (c < 2 || c >= n_clusters + 2)
            {
                return 0;
            }
        }
        else
        {
            c = fat_alloc(s_clus);

            if (!c)
            {
                return 0;
            }

            if (!s_clus)
            {
                s_first = c;
            }
        }

        s_clus = c;
        s_sec = 0;
    }

    s_lba = clus_lba(s_clus) + s_sec;

    return s_verify ? sd_read(s_lba, buf) : 1;
}

static void s_putc(char c)
{
    if (s_fail)
    {
        return;
    }

    if (s_pos == 0 && !s_next_sector())
    {
        s_fail = 1;
        return;
    }

    if (s_verify)
    {
        if (buf[s_pos] != (uint8_t)c)
        {
            s_errors++;
        }
    }
    else
    {
        buf[s_pos] = (uint8_t)c;
    }

    s_size++;

    if (++s_pos == 512)
    {
        if (!s_verify && !sd_write(s_lba, buf))
        {
            s_fail = 1;
        }

        s_pos = 0;
        s_sec++;
    }
}

static uint8_t s_end(void)
{
    if (s_fail)
    {
        return 0;
    }

    if (s_verify)
    {
        return 1;
    }

    /* Last partial sector, zero padded */
    if (s_pos)
    {
        while (s_pos < 512)
        {
            buf[s_pos++] = 0;
        }

        if (!sd_write(s_lba, buf))
        {
            return 0;
        }
    }

    return fat_flush();
}

static void s_str_P(PGM_P s)
{
    char c;

    while ((c = (char)pgm_read_byte(s++)) != '\0')
    {
        s_putc(c);
    }
}

static void s_num4(uint16_t v)
{
    s_putc((char)('0' + (v / 1000) % 10));
    s_putc((char)('0' + (v / 100) % 10));
    s_putc((char)('0' + (v / 10) % 10));
    s_putc((char)('0' + v % 10));
}

/* The file contents. Windows line endings so Notepad is happy. */
static void gen_file(const char *name)
{
    uint16_t i;

    s_str_P(PSTR("TACHYON SD card test\r\nFile: "));

    while (*name)
    {
        s_putc(*name++);
    }

    s_str_P(PSTR("\r\nIf you can read this on a PC, writing .txt files works.\r\n\r\n"));

    for (i = 1; i <= TEST_LINES; i++)
    {
        s_str_P(PSTR("line "));
        s_num4(i);
        s_str_P(PSTR(" / "));
        s_num4(TEST_LINES);
        s_str_P(PSTR("  0123456789 ABCDEFGHIJKLMNOPQRSTUVWXYZ\r\n"));
    }

    s_str_P(PSTR("END\r\n"));
}


/* ============================================================
 * TEST
 * ============================================================ */

static void test_file(void)
{
    char raw[12] = "SDTEST00TXT";
    char name[13] = "SDTEST00.TXT";
    uint32_t t, first, size;
    uint8_t num, ok;

    print_header(PSTR("3. WRITE A .TXT FILE"));

    if (!check(PSTR("root folder readable"), scan_root(0)))
    {
        return;
    }

    for (num = 0; num < 100 && (used[num >> 3] & (1 << (num & 7))); num++)
    {
        /* first unused number */
    }

    if (!check(PSTR("free file name (SDTEST00..99.TXT)"), num < 100))
    {
        print_P(PSTR("  -> delete the old SDTEST files on a PC\r\n"));
        return;
    }

    if (!check(PSTR("free entry in the root folder"), slot_found))
    {
        print_P(PSTR("  -> root folder full: delete some files on a PC\r\n"));
        return;
    }

    raw[6] = name[6] = (char)('0' + num / 10);
    raw[7] = name[7] = (char)('0' + num % 10);

    print_P(PSTR("  creating "));
    print_str(name);
    print_P(PSTR("\r\n"));

    t = millis();
    s_begin(0, 0);
    gen_file(name);
    ok = s_end();
    t = millis() - t;

    if (!check(PSTR("file data + FAT written"), ok))
    {
        print_P(PSTR("  -> card full, write protected or write error\r\n"));
        return;
    }

    first = s_first;
    size = s_size;

    fsinfo_invalidate();

    if (!check(PSTR("directory entry written"), dir_add(raw, first, size)))
    {
        return;
    }

    print_P(PSTR("  "));
    print_u32(size);
    print_P(PSTR(" bytes in "));
    print_u32(t);
    print_P(PSTR(" ms = "));
    print_u32(t ? size / t : 0);
    print_P(PSTR(" KB/s\r\n"));

    /* --- 4. Read back, like a PC would: by name, from the card --- */
    print_header(PSTR("4. READ IT BACK"));

    fat_cached = FAT_ERR;   /* forget the cache: read the real FAT */

    if (!check(PSTR("file found by name"), scan_root(raw) && found))
    {
        return;
    }

    print_P(PSTR("  size on card "));
    print_u32(found_size);
    print_P(PSTR(" bytes\r\n"));

    check(PSTR("size and start cluster match"),
          found_size == size && found_clus == first);

    s_begin(1, found_clus);
    gen_file(name);
    ok = s_end();

    print_P(PSTR("  bytes that differ: "));
    print_u32(s_errors);
    print_P(PSTR("\r\n"));

    check(PSTR("contents match"), ok && s_errors == 0);
    check(PSTR("cluster chain ends exactly at the end of the file"),
          ok && is_eoc(fat_get(s_clus)));

    print_P(PSTR("\r\nNow put the card in a PC and open "));
    print_str(name);
    print_P(PSTR(".\r\nReset the board to write the next file.\r\n"));
}


/* ============================================================
 * MAIN
 * ============================================================ */

int main(void)
{
    pins_init();        /* first: motors OFF */
    timer2_init();
    uart_init();

    sei();

    delay_ms(200);      /* card power-up */

    print_header(PSTR("TACHYON SD CARD TEST"));
    print_header(PSTR("1. CARD"));

    if (sd_init())
    {
        print_header(PSTR("2. FILE SYSTEM"));

        if (fat_mount())
        {
            test_file();
        }
    }

    print_P(PSTR("\r\nRESULT: "));
    print_u32(tests_passed);
    print_P(PSTR(" passed, "));
    print_u32(tests_failed);
    print_P(PSTR(" failed\r\n"));

    while (1)
    {
        /* done; the 1 Hz LED keeps blinking */
    }

    return 0;
}
