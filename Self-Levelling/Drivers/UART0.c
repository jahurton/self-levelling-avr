/*
 * UART0.c  -  serial link to the PC dashboard (USART0). See UART0.h for the
 * frame formats.
 */

#include "config.h"
#include "UART0.h"

#include <avr/io.h>
#include <avr/interrupt.h>

/* ------------------------------------------------------------ buffers */

// RX and TX use a ring buffer to queue data without blocking
#define RX_BUF_SIZE  64U                    
#define RX_BUF_MASK  (RX_BUF_SIZE - 1U)
#define TX_BUF_SIZE  32U                    
#define TX_BUF_MASK  (TX_BUF_SIZE - 1U)

// Byte positions inside received frame
enum {
    OFS_KP         = 1,
    OFS_KI         = 3,
    OFS_KD         = 5,
    OFS_INT_LIMIT  = 7,
    OFS_OP_MODE    = 9,
    OFS_SERVO_A    = 11,
    OFS_SERVO_B    = 13,
    OFS_MANUAL_EN  = 15
};

static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint8_t rx_head = 0U;   /* written by the RX interrupt   */
static volatile uint8_t rx_tail = 0U;   /* written by the main loop      */

static volatile uint8_t tx_buf[TX_BUF_SIZE];
static volatile uint8_t tx_head = 0U;   /* written by the main loop      */
static volatile uint8_t tx_tail = 0U;   /* written by the TX interrupt   */

/* ---------------------------------------------------------- interrupts */

/* Receive ISR: fires only when a byte has finished arriving in
 * UDR0 (zero CPU load when idle). The status flags are read BEFORE the data
 * register: FE0 = framing error, DOR0 = data overrun, UPE0 = parity error. A
 * byte received with an error is discarded instead of being stored. Reading
 * UDR0 returns the byte and clears the interrupt flag. If the ring buffer is
 * full the byte is dropped. Note that in power-down sleep the UART cannot
 * receive: dashboard bytes sent while the CPU is asleep are lost. */
 */
ISR(USART0_RX_vect) {
    uint8_t status = UCSR0A;
    uint8_t byte = UDR0;

    if (status & ((1 << FE0) | (1 << DOR0) | (1 << UPE0))) {
        return;
    }

    uint8_t next_head = (uint8_t)((rx_head + 1U) & RX_BUF_MASK);
    if (next_head != rx_tail) {
        rx_buf[rx_head] = byte;
        rx_head = next_head;
    }
}

/* Transmit ISR: fires whenever the transmit data register (UDR0)
 * is empty and the interrupt is enabled (UDRIE0). It moves the next byte from
 * the ring buffer into UDR0, where the hardware shifts it out. When the
 * buffer is empty the interrupt is switched off again, otherwise it would
 * fire continuously. Writing TXC0 = 1 clears the "transmit complete" flag so
 * UART_flush() can tell when the last byte has really been sent. */
ISR(USART0_UDRE_vect) {
    if (tx_head == tx_tail) {
        UCSR0B &= ~(1 << UDRIE0);
        return;
    }
    UCSR0A = (1 << U2X0) | (1 << TXC0);     /* keep double-speed, clear TXC0 */
    UDR0 = tx_buf[tx_tail];
    tx_tail = (uint8_t)((tx_tail + 1U) & TX_BUF_MASK);
    if (tx_head == tx_tail) {
        UCSR0B &= ~(1 << UDRIE0);
    }
}

/* -------------------------------------------------------- ring buffers */

/* Takes one byte out of the receive ring buffer. Returns 1 and
 * stores the byte if there was one, 0 if the buffer is empty. */
static uint8_t rx_pop(uint8_t *out_byte) {
    if (rx_head == rx_tail) {
        return 0U;
    }
    *out_byte = rx_buf[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1U) & RX_BUF_MASK);
    return 1U;
}

/* Puts one byte into the transmit ring buffer. The transmit
 * interrupt is enabled separately, after the whole frame is queued. */
static void tx_push(uint8_t b) {
    tx_buf[tx_head] = b;
    tx_head = (uint8_t)((tx_head + 1U) & TX_BUF_MASK);
}

/* Queue a 16-bit value as two bytes, low byte first. */
static void push_u16_le(uint16_t u) {
    tx_push((uint8_t)(u & 0xFFU));
    tx_push((uint8_t)((u >> 8) & 0xFFU));
}

static void push_i16_le(int16_t v) {
    push_u16_le((uint16_t)v);
}

/* Rebuilds a 16-bit value from two received bytes, low byte first. */
static uint16_t read_u16_le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* ------------------------------------------------------------- public */

/* EXPLANATION: Initialises USART0. UBRR0 (baud-rate register) divides the CPU
 * clock to produce the bit rate; U2X0 = 1 selects "double speed" mode (divide
 * by 8 instead of 16), which allows a finer choice of rates. UCSR0C: UCSZ01 |
 * UCSZ00 = 8 data bits; the parity and stop-bit fields are left at 0 = no
 * parity, 1 stop bit (8N1). UCSR0B: TXEN0 and RXEN0 switch the transmitter and
 * receiver on, RXCIE0 enables the receive-complete interrupt (the transmit
 * interrupt UDRIE0 is only enabled while there is something to send). */
void UART_init(uint32_t baud) {
    /* Baud-rate divisor, ROUNDED to the nearest integer (adding half of the
     * divisor before dividing). For 57600 baud at 16 MHz this gives UBRR = 34,
     * an actual rate of 57143 baud (-0.8 %) */
    uint16_t ubrr = (uint16_t)(((F_CPU + (4UL * baud)) / (8UL * baud)) - 1UL);

    UCSR0A = (1 << U2X0);
    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)(ubrr & 0xFFU);

    /* 8 data bits, no parity, 1 stop bit (8N1) */
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);

    /* Enable TX, RX, and RX Complete Interrupt */
    UCSR0B = (1 << TXEN0) | (1 << RXEN0) | (1 << RXCIE0);
}

/* EXPLANATION: Queues the 15-byte telemetry frame and returns at once; the
 * transmit interrupt sends the bytes in the background, so the 2.6 ms that the
 * frame needs on the wire (150 bits at 57600 baud) no longer blocks the main
 * loop. The free space is checked first so a frame is either queued
 * completely or dropped completely, never cut in half. */
void UART_send_telemetry(const telemetry_t *t) {
    /* number of free slots; tx_tail can only move forward while we compute
     * this, so the real free space is never smaller than calculated */
    uint8_t free_slots = (uint8_t)((tx_tail - tx_head - 1U) & TX_BUF_MASK);
    if (free_slots < TX_FRAME_LEN) {
        return;
    }

    tx_push(TX_FRAME_SOF);
    push_i16_le(t->roll_cdeg);
    push_i16_le(t->pitch_cdeg);
    push_i16_le(t->yaw_cdeg);
    push_u16_le(t->servo_a_us);
    push_u16_le(t->servo_b_us);
    tx_push(t->state);
    push_u16_le(t->op_mode);
    tx_push(TX_FRAME_EOF);

    UCSR0B |= (1 << UDRIE0);        /* start the background transmission */
}

/* Waits until the transmit queue is empty AND the last byte has
 * left the shift register (TXC0 flag). Both waits have a timeout so a
 * broken UART can never hang the program: one byte takes 174 us at 57600
 * baud and the whole queue about 2.6 ms; the limit is roughly 15 ms. */
void UART_flush(void) {
    uint16_t guard = 60000U;
    while ((tx_head != tx_tail) && (--guard != 0U)) {
        /* wait for the interrupt to drain the queue */
    }
    guard = 60000U;
    while (!(UCSR0A & (1 << TXC0)) && (--guard != 0U)) {
        /* wait for the last byte to finish shifting out */
    }
}

/* EXPLANATION: Frame parser, written as a small state machine. pkt_idx counts
 * how many bytes of the current frame have been collected. Bytes are ignored
 * until the start marker 0x05 appears; then 17 bytes (start marker + 15 payload
 * bytes + end marker) are collected, the end marker 0xFA is checked, and the
 * fields are decoded. static pkt[] / pkt_idx keep their values between calls,
 * so a frame can arrive over several calls. */

uint8_t UART_poll_command(uart_cmd_t *out_cmd) {
    static uint8_t pkt[RX_FRAME_LEN];
    static uint8_t pkt_idx = 0U;
    uint8_t b;

    while (rx_pop(&b)) {
        /* Wait for start-of-frame */
        if (pkt_idx == 0U) {
            if (b == RX_FRAME_SOF) {
                pkt[pkt_idx++] = b;
            }
            continue;
        }

        pkt[pkt_idx++] = b;

        if (pkt_idx < RX_FRAME_LEN) {
            continue;
        }

        /* Complete packet received: validate the end-of-frame marker. */
        if (pkt[RX_FRAME_LEN - 1U] != RX_FRAME_EOF) {
            /* Re-synchronise: the frame is bad, but a genuine start marker
             * may be hiding inside it (a lost byte shifts everything). Search
             * for the next start marker, keep the bytes from there on as the
             * beginning of a new frame, and carry on. Payload bytes can
             * legitimately equal the start marker, so a wrong guess is
             * possible, but it is caught by the end-marker test at the end of
             * the next 17 bytes. */
            uint8_t j = 1U;
            while ((j < RX_FRAME_LEN) && (pkt[j] != RX_FRAME_SOF)) {
                j++;
            }
            if (j < RX_FRAME_LEN) {
                uint8_t n = (uint8_t)(RX_FRAME_LEN - j);
                for (uint8_t k = 0U; k < n; k++) {
                    pkt[k] = pkt[j + k];
                }
                pkt_idx = n;
            } else {
                pkt_idx = 0U;
            }
            continue;
        }

        pkt_idx = 0U;

        /* Decode little-endian uint16 values */
        out_cmd->kp        = read_u16_le(&pkt[OFS_KP]);
        out_cmd->ki        = read_u16_le(&pkt[OFS_KI]);
        out_cmd->kd        = read_u16_le(&pkt[OFS_KD]);
        out_cmd->int_limit = read_u16_le(&pkt[OFS_INT_LIMIT]);
        out_cmd->op_mode   = read_u16_le(&pkt[OFS_OP_MODE]);
        out_cmd->servo_a   = read_u16_le(&pkt[OFS_SERVO_A]);
        out_cmd->servo_b   = read_u16_le(&pkt[OFS_SERVO_B]);
        out_cmd->manual_en = pkt[OFS_MANUAL_EN];
        return 1U;
    }
    return 0U;
}
