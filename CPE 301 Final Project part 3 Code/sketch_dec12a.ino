//Kevin Berg
//CPE 301 Final Project

#include <Arduino.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include <string.h>

// Configuration
static const uint8_t POWER_BTN_PIN = 2; // PE4 / INT4
static const char PASSCODE[5] = "1234"; // Unlock passkey
static const uint16_t POT_UNLOCK_MIN = 450;
static const uint16_t POT_UNLOCK_MAX = 550;
static const uint8_t MAX_BAD_ATTEMPTS = 3;
static const unsigned long ONE_MIN_MS = 60000UL;
static const unsigned long DEBOUNCE_MS = 250UL;
static const unsigned long RESET_HOLD_MS = 1500UL;
static const unsigned long POT_STUCK_MS = 30000UL;
static const unsigned long LOG_INTERVAL_MS = 2000UL;
static const uint16_t SERVO_PERIOD_TICKS = 40000;
static const uint16_t SERVO_LOCK_TICKS = 2000;
static const uint16_t SERVO_UNLOCK_TICKS = 4000;

enum SystemState : uint8_t {
  STATE_OFF = 0,
  STATE_IDLE,
  STATE_ACTIVE,
  STATE_ERROR
};

// State and timing variables
volatile bool powerIsrTriggered = false;
unsigned long lastPowerToggleMs = 0;
SystemState currentState = STATE_OFF;
bool lockUnlocked = false;
bool unlockedByKeypad = false;
char codeBuffer[5] = {'\0'};
uint8_t codeLen = 0;
uint8_t badAttempts = 0;
char authBanner[11] = "450..550";
uint16_t potReading = 0;
uint16_t potReference = 0;
unsigned long lastPotMoveMs = 0;
unsigned long errorStartMs = 0;
bool oneMinElapsed = false;
bool resetHolding = false;
unsigned long resetHoldStartMs = 0;
unsigned long lastStatusLogMs = 0;
unsigned long lastLcdUpdateMs = 0;

static const char KEYPAD_MAP[4][4] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

// UART0 logging
static void uart0Init(uint32_t baud) {
  uint16_t ubrr = (uint16_t)((F_CPU / (16UL * baud)) - 1UL);
  UBRR0H = (uint8_t)(ubrr >> 8);
  UBRR0L = (uint8_t)(ubrr & 0xFF);
  UCSR0A = 0;
  UCSR0B = (1 << TXEN0) | (1 << RXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void uart0PutChar(char c) {
  while(!(UCSR0A & (1 << UDRE0))){
  }
  UDR0 = (uint8_t)c;
}

static void uart0Print(const char *str) {
  while(*str){
    if(*str == '\n'){
      uart0PutChar('\r');
    }
    uart0PutChar(*str++);
  }
}

static void uart0PrintUlong(unsigned long val) {
  char digits[12];
  uint8_t idx = 0;
  if(val == 0){
    uart0PutChar('0');
    return;
  }
  while(val > 0 && idx < sizeof(digits)){
    digits[idx++] = (char)('0' + (val % 10UL));
    val /= 10UL;
  }
  while(idx > 0){
    uart0PutChar(digits[--idx]);
  }
}

static void logTimestamped(const char *category, const char *message, bool hasNum, uint16_t num) {
  uart0PutChar('[');
  uart0PrintUlong(millis());
  uart0Print(" ms] [");
  uart0Print(category);
  uart0Print("] ");
  uart0Print(message);
  if(hasNum){
    uart0PrintUlong((unsigned long)num);
  }
  uart0PutChar('\n');
}

// GPIO and Timer1 actuator
static void portsInit(void) {
  DDRA |= (1 << PA0) | (1 << PA1) | (1 << PA2) | (1 << PA3); // LEDs on pins 22..25
  PORTA &= ~((1 << PA0) | (1 << PA1) | (1 << PA2) | (1 << PA3));
  DDRA |= (1 << PA4) | (1 << PA5); // LCD RS on pin 26, E on pin 27
  PORTA &= ~((1 << PA4) | (1 << PA5));
  DDRD |= (1 << PD7); // LCD D4 on pin 38
  DDRG |= (1 << PG2) | (1 << PG1) | (1 << PG0); // LCD D5..D7 on pins 39..41
  PORTD &= ~(1 << PD7);
  PORTG &= ~((1 << PG2) | (1 << PG1) | (1 << PG0));
  DDRE &= ~(1 << PE4); // Power button on pin 2
  PORTE |= (1 << PE4);
  DDRC |= (1 << PC7) | (1 << PC6) | (1 << PC5) | (1 << PC4); // Keypad rows on pins 30..33
  PORTC |= (1 << PC7) | (1 << PC6) | (1 << PC5) | (1 << PC4);
  DDRC &= ~((1 << PC3) | (1 << PC2) | (1 << PC1) | (1 << PC0)); // Keypad cols on pins 34..37
  PORTC |= (1 << PC3) | (1 << PC2) | (1 << PC1) | (1 << PC0);
}

static void updateStateLeds(SystemState st) {
  PORTA &= ~((1 << PA0) | (1 << PA1) | (1 << PA2) | (1 << PA3));
  if(st == STATE_OFF){
    PORTA |= (1 << PA0);
  }else if(st == STATE_IDLE){
    PORTA |= (1 << PA1);
  }else if(st == STATE_ACTIVE){
    PORTA |= (1 << PA2);
  }else if(st == STATE_ERROR){
    PORTA |= (1 << PA3);
  }
}

static void servoTimerInit(void) {
  DDRB |= (1 << PB5); // Servo PWM on pin 11 (OC1A)
  TCCR1A = (1 << COM1A1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
  ICR1 = SERVO_PERIOD_TICKS;
  OCR1A = SERVO_LOCK_TICKS;
}

static void setLockPosition(bool unlock) {
  if(unlock){
    OCR1A = SERVO_UNLOCK_TICKS;
    if(!lockUnlocked){
      lockUnlocked = true;
      logTimestamped("ACTUATOR", "Lock retracted (UNLOCKED)", false, 0);
    }
  }else{
    OCR1A = SERVO_LOCK_TICKS;
    if(lockUnlocked){
      lockUnlocked = false;
      logTimestamped("ACTUATOR", "Lock extended (LOCKED)", false, 0);
    }
  }
}

// ADC0 potentiometer
static void adcInit(void) {
  ADMUX = (1 << REFS0);
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
  ADCSRB = 0;
}

static uint16_t readPotAdc(void) {
  ADMUX = (uint8_t)((ADMUX & 0xE0) | 0x00); // Potentiometer on A0 (ADC0 / PF0)
  ADCSRA |= (1 << ADSC);
  while(ADCSRA & (1 << ADSC)){
  }
  return ADC;
}

// 4-bit LCD driver
static void waitMicros(uint16_t us) {
  uint32_t t0 = micros();
  while((uint32_t)(micros() - t0) < us){
  }
}

static void lcdStrobeEnable(void) {
  PORTA &= ~(1 << PA5); // LCD E -> pin 27
  waitMicros(5);
  PORTA |= (1 << PA5);
  waitMicros(5);
  PORTA &= ~(1 << PA5);
  waitMicros(100);
}

static void lcdSendHalfByte(uint8_t nibble) {
  if(nibble & 0x01) PORTD |= (1 << PD7); else PORTD &= ~(1 << PD7); // D4 -> pin 38
  if(nibble & 0x02) PORTG |= (1 << PG2); else PORTG &= ~(1 << PG2); // D5 -> pin 39
  if(nibble & 0x04) PORTG |= (1 << PG1); else PORTG &= ~(1 << PG1); // D6 -> pin 40
  if(nibble & 0x08) PORTG |= (1 << PG0); else PORTG &= ~(1 << PG0); // D7 -> pin 41
  lcdStrobeEnable();
}

static void lcdWriteByte(uint8_t byteVal, bool dataMode) {
  if(dataMode){
    PORTA |= (1 << PA4); // RS -> pin 26
  }else{
    PORTA &= ~(1 << PA4);
  }
  lcdSendHalfByte((uint8_t)(byteVal >> 4));
  lcdSendHalfByte((uint8_t)(byteVal & 0x0F));
  if(!dataMode && (byteVal == 0x01 || byteVal == 0x02)){
    waitMicros(2000);
  }
}

static void lcdInit(void) {
  PORTA &= ~((1 << PA4) | (1 << PA5));
  waitMicros(40000);
  lcdSendHalfByte(0x03);
  waitMicros(4500);
  lcdSendHalfByte(0x03);
  waitMicros(150);
  lcdSendHalfByte(0x03);
  waitMicros(150);
  lcdSendHalfByte(0x02);
  waitMicros(200);
  lcdWriteByte(0x28, false);
  lcdWriteByte(0x0C, false);
  lcdWriteByte(0x01, false);
  lcdWriteByte(0x06, false);
}

static void lcdMoveCursor(uint8_t col, uint8_t row) {
  uint8_t addr = (row == 0) ? col : (uint8_t)(0x40 + col);
  lcdWriteByte((uint8_t)(0x80 | addr), false);
}

static void lcdWriteFixed16(const char *s) {
  uint8_t i = 0;
  while(i < 16 && s[i] != '\0'){
    lcdWriteByte((uint8_t)s[i], true);
    i++;
  }
  while(i < 16){
    lcdWriteByte(' ', true);
    i++;
  }
}

static void format4Digits(char *dst, uint16_t val) {
  if(val > 9999) val = 9999;
  dst[0] = (char)('0' + ((val / 1000) % 10));
  dst[1] = (char)('0' + ((val / 100) % 10));
  dst[2] = (char)('0' + ((val / 10) % 10));
  dst[3] = (char)('0' + (val % 10));
  dst[4] = '\0';
}

static void refreshLcd(void) {
  char line0[17] = {0};
  char line1[17] = {0};
  if(currentState == STATE_OFF){
    strcpy(line0, "SYSTEM OFF");
    strcpy(line1, "Press ON [W....]");
  }else if(currentState == STATE_ERROR){
    unsigned long elapsed = millis() - errorStartMs;
    unsigned long remSec = (elapsed < ONE_MIN_MS) ? ((ONE_MIN_MS - elapsed) / 1000UL) : 0UL;
    strcpy(line0, "ERROR LOCK ");
    line0[11] = (char)('0' + ((remSec / 10) % 10));
    line0[12] = (char)('0' + (remSec % 10));
    line0[13] = 's';
    line0[14] = '\0';
    strcpy(line1, "Hold # [....R]");
  }else{
    char codeShow[5] = {'_', '_', '_', '_', '\0'};
    for(uint8_t i = 0; i < codeLen && i < 4; i++){
      codeShow[i] = codeBuffer[i];
    }
    char potStr[5];
    format4Digits(potStr, potReading);
    strcpy(line0, codeShow);
    strcat(line0, " P:");
    strcat(line0, potStr);
    char stFlags[7] = {'[', '.', '.', '.', '.', ']', '\0'};
    if(currentState == STATE_OFF) stFlags[1] = 'W';
    if(currentState == STATE_IDLE) stFlags[2] = 'Y';
    if(currentState == STATE_ACTIVE) stFlags[3] = 'G';
    if(currentState == STATE_ERROR) stFlags[4] = 'R';
    uint8_t len = (uint8_t)strlen(authBanner);
    if(len > 9) len = 9;
    memcpy(line1, authBanner, len);
    line1[len] = ' ';
    strcpy(&line1[len + 1], stFlags);
  }
  lcdMoveCursor(0, 0);
  lcdWriteFixed16(line0);
  lcdMoveCursor(0, 1);
  lcdWriteFixed16(line1);
}

// Keypad matrix scan
static char readKeypadMatrix(void) {
  for(uint8_t r = 0; r < 4; r++){
    PORTC |= (1 << PC7) | (1 << PC6) | (1 << PC5) | (1 << PC4);
    PORTC &= ~(1 << (7 - r));
    waitMicros(10);
    uint8_t colPins = (uint8_t)(PINC & 0x0F);
    for(uint8_t c = 0; c < 4; c++){
      if(!(colPins & (1 << (3 - c)))){
        PORTC |= (1 << PC7) | (1 << PC6) | (1 << PC5) | (1 << PC4);
        return KEYPAD_MAP[r][c];
      }
    }
  }
  PORTC |= (1 << PC7) | (1 << PC6) | (1 << PC5) | (1 << PC4);
  return '\0';
}

// State machine and reset
static void setSystemState(SystemState nextSt, const char *reason) {
  currentState = nextSt;
  updateStateLeds(currentState);
  const char *stName = "OFF";
  if(currentState == STATE_IDLE) stName = "IDLE";
  else if(currentState == STATE_ACTIVE) stName = "ACTIVE";
  else if(currentState == STATE_ERROR) stName = "ERROR";
  logTimestamped("STATE", stName, false, 0);
  logTimestamped("REASON", reason, false, 0);
  if(currentState == STATE_OFF){
    unlockedByKeypad = false;
    setLockPosition(false);
    codeLen = 0;
    codeBuffer[0] = '\0';
    oneMinElapsed = false;
    strcpy(authBanner, "OFF");
  }else if(currentState == STATE_IDLE){
    unlockedByKeypad = false;
    setLockPosition(false);
    codeLen = 0;
    codeBuffer[0] = '\0';
    strcpy(authBanner, "450..550");
  }else if(currentState == STATE_ACTIVE){
    setLockPosition(true);
    strcpy(authBanner, "UNLOCKED");
  }else if(currentState == STATE_ERROR){
    unlockedByKeypad = false;
    setLockPosition(false);
    errorStartMs = millis();
    oneMinElapsed = false;
    resetHolding = false;
    strcpy(authBanner, "ERR LOCK");
  }
  refreshLcd();
}

static void performFullReset(void) {
  badAttempts = 0;
  codeLen = 0;
  codeBuffer[0] = '\0';
  unlockedByKeypad = false;
  oneMinElapsed = false;
  resetHolding = false;
  logTimestamped("RESET", "Resetting attempts/timers and cycling lock", false, 0);
  setLockPosition(true);
  unsigned long tCycle = millis();
  while((uint32_t)(millis() - tCycle) < 500UL){
  }
  setLockPosition(false);
  potReading = readPotAdc();
  potReference = potReading;
  lastPotMoveMs = millis();
  setSystemState(STATE_IDLE, "Keypad reset complete");
}

// ISR
void powerButtonISR(void) {
  powerIsrTriggered = true;
}

// Setup and main loop
void setup() {
  cli();
  portsInit();
  adcInit();
  servoTimerInit();
  uart0Init(9600);
  sei();
  lcdInit();
  attachInterrupt(digitalPinToInterrupt(POWER_BTN_PIN), powerButtonISR, FALLING);
  setSystemState(STATE_OFF, "Power-up default");
  logTimestamped("INIT", "CPE 301 Safe Lock ready", false, 0);
}

void loop() {
  unsigned long now = millis();
  if(powerIsrTriggered){
    powerIsrTriggered = false;
    if((uint32_t)(now - lastPowerToggleMs) >= DEBOUNCE_MS){
      lastPowerToggleMs = now;
      if(currentState == STATE_OFF){
        potReading = readPotAdc();
        potReference = potReading;
        lastPotMoveMs = now;
        badAttempts = 0;
        setSystemState(STATE_IDLE, "Power button toggled ON");
      }else{
        setSystemState(STATE_OFF, "Power button toggled OFF");
      }
    }
  }

  if(currentState == STATE_OFF){
    if((uint32_t)(now - lastLcdUpdateMs) >= 250UL){
      lastLcdUpdateMs = now;
      refreshLcd();
    }
    return;
  }

  if(currentState == STATE_ERROR){
    if((uint32_t)(now - errorStartMs) >= ONE_MIN_MS){
      if(!oneMinElapsed){
        oneMinElapsed = true;
        logTimestamped("TIMER", "1-minute error timer completed", false, 0);
      }
      performFullReset();
      return;
    }
    char heldKey = readKeypadMatrix();
    if(heldKey == '#'){
      if(!resetHolding){
        resetHolding = true;
        resetHoldStartMs = now;
      }else if((uint32_t)(now - resetHoldStartMs) >= RESET_HOLD_MS){
        performFullReset();
        return;
      }
    }else{
      resetHolding = false;
    }
    if((uint32_t)(now - lastLcdUpdateMs) >= 200UL){
      lastLcdUpdateMs = now;
      refreshLcd();
    }
    return;
  }

  uint16_t rawAdc = readPotAdc();
  if(rawAdc == 0 || rawAdc >= 1023){
    potReading = rawAdc;
    logTimestamped("FAULT", "ADC out of bounds: ", true, rawAdc);
    setSystemState(STATE_ERROR, "Disconnected or rail ADC fault");
    return;
  }
  if(rawAdc != potReading){
    potReading = rawAdc;
    logTimestamped("POT", "Dial reading: ", true, potReading);
  }
  uint16_t delta = (rawAdc > potReference) ? (rawAdc - potReference) : (potReference - rawAdc);
  if(delta > 3){
    potReference = rawAdc;
    lastPotMoveMs = now;
  }else if((uint32_t)(now - lastPotMoveMs) >= POT_STUCK_MS){
    logTimestamped("FAULT", "Potentiometer stuck at: ", true, potReading);
    setSystemState(STATE_ERROR, "No sensor variation");
    return;
  }
  bool inDialRange = (potReading >= POT_UNLOCK_MIN && potReading <= POT_UNLOCK_MAX);
  if(inDialRange && currentState == STATE_IDLE){
    logTimestamped("DIAL", "Potentiometer in unlock range", false, 0);
    setSystemState(STATE_ACTIVE, "Dial unlocked");
  }else if(!inDialRange && currentState == STATE_ACTIVE && !unlockedByKeypad && codeLen == 0){
    setSystemState(STATE_IDLE, "Dial exited unlock range");
  }

  static char prevKey = '\0';
  static unsigned long prevKeyMs = 0;
  char key = readKeypadMatrix();
  if(key != '\0' && (key != prevKey || (uint32_t)(now - prevKeyMs) >= 220UL)){
    prevKey = key;
    prevKeyMs = now;
    logTimestamped("KEY", "Pressed key: ", false, 0);
    uart0PutChar(key);
    uart0PutChar('\n');
    if(key == '*'){
      codeLen = 0;
      codeBuffer[0] = '\0';
      unlockedByKeypad = false;
      strcpy(authBanner, "CLEARED");
      if(currentState == STATE_ACTIVE && !inDialRange){
        setSystemState(STATE_IDLE, "Passkey cleared");
      }else{
        refreshLcd();
      }
    }else if(key >= '0' && key <= '9' && codeLen < 4){
      codeBuffer[codeLen++] = key;
      codeBuffer[codeLen] = '\0';
      strcpy(authBanner, "ENTERING");
      if(codeLen == 4){
        if(strcmp(codeBuffer, PASSCODE) == 0){
          badAttempts = 0;
          codeLen = 0;
          codeBuffer[0] = '\0';
          unlockedByKeypad = true;
          strcpy(authBanner, "CORRECT");
          logTimestamped("AUTH", "Passkey CORRECT", false, 0);
          setSystemState(STATE_ACTIVE, "Valid passkey");
        }else{
          badAttempts++;
          codeLen = 0;
          codeBuffer[0] = '\0';
          strcpy(authBanner, "INCORRECT");
          logTimestamped("AUTH", "Passkey INCORRECT; bad count: ", true, badAttempts);
          refreshLcd();
          if(badAttempts >= MAX_BAD_ATTEMPTS){
            setSystemState(STATE_ERROR, "Max incorrect passkey attempts");
          }
        }
      }else{
        refreshLcd();
      }
    }
  }else if(key == '\0'){
    prevKey = '\0';
  }

  if((uint32_t)(now - lastStatusLogMs) >= LOG_INTERVAL_MS){
    lastStatusLogMs = now;
    logTimestamped("HEARTBEAT", "Potentiometer ADC: ", true, potReading);
  }
  if((uint32_t)(now - lastLcdUpdateMs) >= 150UL){
    lastLcdUpdateMs = now;
    refreshLcd();
  }
}