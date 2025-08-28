  /*
    |o  | 3.3V from blue LED regulator
    |4  |
    |3  | to scooter blue wire (PB1 or BLUE_WIRE_PIN in code)
GND |   | TX to scooter green wire (PB0 or TX_PIN)

*/
// TIMSK – Timer/Counter Interrupt Mask Register
// – OCIE1A OCIE1B OCIE0A OCIE0B TOIE1 TOIE0
// TCCR0A – Timer/Counter Control Register A
// COM0A1 COM0A0 COM0B1 COM0B0 – – WGM01 WGM00
// TCCR0B – Timer/Counter Control Register B
// FOC0A FOC0B – – WGM02 CS02 CS01 CS00

//
/*  Software ("bit-bang") UART Transmitter (8 data bits, 1 stop bit, no parity)
    for Attiny24A/44A/84A using the internal 8MHz oscillator as clock source

    UART stuff taken from https://github.com/MarcelMG/AVR8_BitBang_UART_TX/blob/master/main.c
    and adapted to work on a attiny85

    NOTE: since the internal 8MHz oscillator is not very accurate, the value for OCR0A can be tuned
    to achieve the desired baud rate (nominal value is 103)
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#include <stdint.h>

// change these to use another pin
#define TX_PORT PORTB
#define TX_PIN  PB0
#define TX_DDR  DDRB
#define TX_DDR_PIN DDB0
#define BLUE_WIRE_PIN PB1
#define BUTTON_PIN_1 3
#define BUTTON_PIN_2 4

#define CCITT16_POLY 0x1021

uint16_t ccitt_crc16_single(uint16_t uint16_t crc, uint8_t data)
{
    if (crc & 0x8000)
	crc = (crc << 1) ^ CCITT16_POLY;
    else
	crc = crc << 1;

    return crc;
}

void button_init() {
  pinMode(BUTTON_PIN_1, INPUT); // this shouldn't be necessary
  digitalWrite(BUTTON_PIN_1, HIGH); // turn on pull-up resistor
  pinMode(BUTTON_PIN_2, INPUT); // this shouldn't be necessary
  digitalWrite(BUTTON_PIN_2, HIGH); // turn on pull-up resistor
}

bool buttons_not_pressed() {
  return (digitalRead(BUTTON_PIN_1) && digitalRead(BUTTON_PIN_2));
}

void blue_wire_init() {
    pinMode(BLUE_WIRE_PIN, OUTPUT);
}

volatile uint16_t tx_shift_reg = 0;

void UART_tx(char character)
{
   uint16_t local_tx_shift_reg = tx_shift_reg;
   //if sending the previous character is not yet finished, return
   //transmission is finished when tx_shift_reg == 0
   if(local_tx_shift_reg){return;}
   //fill the TX shift register witch the character to be sent and the start & stop bits (start bit (1<<0) is already 0)
   local_tx_shift_reg = (character<<1) | (1<<9); //stop bit (1<<9)
   tx_shift_reg = local_tx_shift_reg;
   //start timer0 with a prescaler of 8
   TCCR0B = (1<<CS01);
}

void UART_tx_with_crc(uint8_t ch, uint16_t *crc)
{
	*crc = ccitt_crc16_single(*crc, ch);
	UART_tx(ch);
}

void songz_send(uint8_t wr_mode, uint8_t cmd_id, uint16_t payload_size, const uint8_t *payload)
{
    uint16_t crc = 0;
    int i;

    /* Header */
    UART_tx_with_crc('F');

    /* wr_mode; read/write indicator? */
    UART_tx_with_crc(wr_mode);

    /* command */
    UART_tx_with_crc(cmd_id);

    /* payload size in big-endian */
    UART_tx_with_crc((payload_size >> 8) & 0xff);
    UART_tx_with_crc(payload_size & 0xff);

    /* payload */
    for (i=0;i<payload_size;i++)
	UART_tx_witch_crc(payload[i]);

    /* CRC */
    UART_tx((crc >> 8) & 0xff);
    UART_tx(crc & 0xff);
}

#define MODE_READ   0x11
#define MODE_WRITE  0x16

#define CMD_HEARTBEAT           0x01
#define CMD_ECU_START           0x11
#define CMD_LED                 0x12
#define CMD_MIN_PERCENT         0x90
#define CMD_LIMIT_CURRENT       0x91
#define CMD_LOST_INTERVAL       0xf1
#define CMD_LOST_INTERVAL_NOSPD 0xf3
#define CMD_LOCK                0x61

void UART_tx_arr(const unsigned char* string, int len) {
    for (int i = 0; i < len; i++) {
        UART_tx(string[i]);
        //wait until transmission is finished
        while(tx_shift_reg);
    }
}

void UART_init(){
   //set TX pin as output
   TX_DDR |= (1<<TX_DDR_PIN);
   TX_PORT |= (1<<TX_PIN);
   //set timer0 to CTC mode
   TCCR0A = (1<<WGM01);
   //enable output compare 0 A interrupt
   TIMSK |= (1<<OCIE0A);
   //set compare value to 103 to achieve a 9600 baud rate (i.e. 104µs)
   //together with the 8MHz/8=1MHz timer0 clock
   /*NOTE: since the internal 8MHz oscillator is not very accurate, this value can be tuned
     to achieve the desired baud rate, so if it doesn't work with the nominal value (103), try
     increasing or decreasing the value by 1 or 2 */
   OCR0A = 103;
   //enable interrupts
   sei();
}

//timer0 compare A match interrupt
ISR(TIM0_COMPA_vect )
{
   uint16_t local_tx_shift_reg = tx_shift_reg;
   //output LSB of the TX shift register at the TX pin
   if( local_tx_shift_reg & 0x01 )
   {
      TX_PORT |= (1<<TX_PIN);
   }
   else
   {
      TX_PORT &=~ (1<<TX_PIN);
   }
   //shift the TX shift register one bit to the right
   local_tx_shift_reg >>= 1;
   tx_shift_reg = local_tx_shift_reg;

   //if the stop bit has been sent, the shift register will be 0
   //and the transmission is completed, so we can stop & reset timer0
   if(!local_tx_shift_reg)
   {
      TCCR0B = 0;
      TCNT0 = 0;
   }
}

#define LOCKED 0xf0
#define UNLOCKED 0xf1

void set_lock(int state)
{
    uint8_t payload = state;

    songz_send(MODE_WRITE, CMD_LOCK, 1, &payload);
}

void led_status() {
    UART_tx_arr((const byte[]){0x46, 0x43, 0x11, 0x12, 0x0, 0x0, 0x58, 0x5b}, 8);
}

void o0x60() {
    UART_tx_arr((const byte[]){0x46, 0x43, 0x11, 0x71, 0x0, 0x0, 0x9a, 0x60}, 8);
}

void heartbeat() {
    uint8_t payload[] = { 'L', 'I', 'M', 'E', 'B', 'I', 'K', 'E' };
    songz_send(MODE_READ, CMD_HEARTBEAT, 8, payload);
}
void set_min_percent() {
    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0x90, 0x0, 0x4, 0x1, 0xf, 0x21, 0x0, 0xb4, 0x91}, 12);
}
void set_led_off() {
    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0x12, 0x0, 0x1, 0xf0, 0x3b, 0x7}, 9);
}
void set_limit_current() {
    //UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0x91, 0x0, 0x2, 0x0, 0x96, 0xe5, 0xd4}, 10);
    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0x91, 0x0, 0x2, 0xf0, 0x00, 0x15, 0x6a}, 10);
}
void unlock() {
    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0x61, 0x0, 0x1, 0xf1, 0xf2, 0x8f}, 9);
}
void o0xec() {
    UART_tx_arr((const byte[]){0x46, 0x58, 0xc, 0xe0, 0x0, 0x2, 0x0, 0x2, 0x71, 0xec}, 10);
}
void ecu_start() {
//    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0x11, 0x0, 0x2, 0x1, 0xf, 0xe6, 0xa5}, 10);
    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0x11, 0x0, 0x2, 0x2, 0x1e, 0xb1, 0xe6}, 10);
}
void set_led_on() {
    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0x12, 0x0, 0x1, 0xf1, 0x2b, 0x26}, 9);
}
void lost_interval(){
    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0xf1, 0x0, 0x2, 0xe, 0x10, 0x2e, 0x49}, 10);
}
void lost_interval_nospd() {
    UART_tx_arr((const byte[]){0x46, 0x43, 0x16, 0xf3, 0x0, 0x2, 0x9, 0x60, 0x8d, 0xca}, 10);
}

void OFF_SEQUENCE() {
  // OFF SEQUENCE
  _delay_ms(149);
  digitalWrite(BLUE_WIRE_PIN, HIGH);
  //PORTB |= (1 << BLUE_WIRE_PIN);    //replaces digitalWrite(PB1, HIGH);
  set_lock(LOCKED);
  _delay_ms(29);
  o0xec();
  _delay_ms(61);
  set_lock(LOCKED);
  _delay_ms(621);
  set_lock(LOCKED);
  _delay_ms(127);
  set_led_off();
  _delay_ms(614);
  set_led_off();
  _delay_ms(130);
  o0x60();
  _delay_ms(608);
  o0x60();
  _delay_ms(137);
  led_status();
  _delay_ms(608);
  led_status();
  _delay_ms(681);
  heartbeat();
  _delay_ms(600);
  o0x60();
  _delay_ms(609);
  o0x60();
  _delay_ms(131);
  led_status();
  _delay_ms(608);
  led_status();
  _delay_ms(672);
  heartbeat();
  _delay_ms(700);
  heartbeat();
  _delay_ms(701);
  heartbeat();
  _delay_ms(699);
  heartbeat();
  _delay_ms(700);
  heartbeat();
  _delay_ms(702);
  heartbeat();
  _delay_ms(697);
}

void OFF() {
  OFF_SEQUENCE();
  digitalWrite(BLUE_WIRE_PIN, LOW);
  PORTB &= ~(1 << BLUE_WIRE_PIN);		//replaces digitalWrite(PB1, LOW);
  while (buttons_not_pressed()) { // KEEP ALIVE SIGNAL
    _delay_ms(700);
  }
  ON();
}

void ON() {
  // ON SEQUENCE
  digitalWrite(BLUE_WIRE_PIN, HIGH);
  //PORTB |= (1 << BLUE_WIRE_PIN);		//replaces digitalWrite(PB1, HIGH);
  _delay_ms(1151);
  digitalWrite(BLUE_WIRE_PIN, LOW);
  //PORTB &= ~(1 << BLUE_WIRE_PIN);		//replaces digitalWrite(PB1, LOW);
  _delay_ms(513);
  digitalWrite(BLUE_WIRE_PIN, HIGH);
  //PORTB |= (1 << BLUE_WIRE_PIN);		//replaces digitalWrite(PB1, HIGH);
  _delay_ms(202);
  heartbeat();
  _delay_ms(152);
  ecu_start();
  _delay_ms(27);
  set_min_percent();
  _delay_ms(612);
  set_min_percent();
  _delay_ms(128);
  set_limit_current();
  _delay_ms(610);
  set_limit_current();
  _delay_ms(119);
  set_lock(UNLOCKED);
  _delay_ms(97);
  set_lock(UNLOCKED);
  _delay_ms(122);
  set_led_on();
  _delay_ms(87);
  set_led_on();
  _delay_ms(122);
  lost_interval();
  _delay_ms(610);
  lost_interval();
  _delay_ms(119);
  lost_interval_nospd();
  _delay_ms(609);
  lost_interval_nospd();
  _delay_ms(666);
  o0x60();
  _delay_ms(29);
  led_status();
  _delay_ms(607);
  led_status();
  _delay_ms(671);
  heartbeat();
  _delay_ms(697);
  heartbeat();
  while (buttons_not_pressed()) { // KEEP ALIVE SIGNAL
    _delay_ms(700);
    UART_tx_arr((const byte[]){0x46, 0x43, 0x11, 0x1, 0x0, 0x8, 0x4c, 0x49, 0x4d, 0x45, 0x42, 0x49, 0x4b, 0x45, 0xbe, 0x8a}, 16);
  }
  OFF();
}

void setup() {
  button_init();
  blue_wire_init();
  UART_init();
}

void loop() {
  OFF_SEQUENCE();
  while (1) {
    ON();
  }
}
