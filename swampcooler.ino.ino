//Shannon Belton
// CPE 301
// final project
//swamp cooler 
/*


  LEDs:     22-25
  Fan:      26
  ON:       3
  OFF:      19
  RESET:    18
  DHT11:    40
  Water:    A1
  LCD:      44-49
  RTC:      SDA 20, SCL 21
*/

// Libraries
#include <Arduino.h>
#include <Wire.h>
#include <RTClib.h>
#include <DHT.h>
#include <LiquidCrystal.h>
#include <avr/sleep.h>

// Settings
#define TEMP_ON_F 70
#define TEMP_OFF_F 70

#define WATER_ERROR_LEVEL 39
#define WATER_WARN_LEVEL 99
#define WATER_MAX_VALID 1015
#define WATER_ADC_CHANNEL 1

#define BAD_TICKS_LIMIT 2
#define DHT_READ_MS 2500UL
#define DHT_TIMEOUT_MS 15000UL
#define LCD_UPDATE_MS 60000UL

#define DEBOUNCE_PRELOAD 59286
#define TICK_PRELOAD 34286

#define ADC_FREE_RUNNING 0
#define POWER_DOWN_WHEN_OFF 1

// Register addresses
volatile unsigned char* const port_a = (unsigned char*) 0x22;
volatile unsigned char* const ddr_a = (unsigned char*) 0x21;

volatile unsigned char* const pin_d = (unsigned char*) 0x29;
volatile unsigned char* const ddr_d = (unsigned char*) 0x2A;
volatile unsigned char* const port_d = (unsigned char*) 0x2B;

volatile unsigned char* const pin_e = (unsigned char*) 0x2C;
volatile unsigned char* const ddr_e = (unsigned char*) 0x2D;
volatile unsigned char* const port_e = (unsigned char*) 0x2E;

volatile unsigned char* const eimsk = (unsigned char*) 0x3D;
volatile unsigned char* const eifr = (unsigned char*) 0x3C;
volatile unsigned char* const eicra = (unsigned char*) 0x69;
volatile unsigned char* const eicrb = (unsigned char*) 0x6A;

volatile uint16_t* const tcnt_1 = (uint16_t*) 0x84;
volatile unsigned char* const tccr1_a = (unsigned char*) 0x80;
volatile unsigned char* const tccr1_b = (unsigned char*) 0x81;
volatile unsigned char* const timsk_1 = (unsigned char*) 0x6F;
volatile unsigned char* const tifr1 = (unsigned char*) 0x36;

volatile uint16_t* const tcnt_3 = (uint16_t*) 0x94;
volatile unsigned char* const tccr3_a = (unsigned char*) 0x90;
volatile unsigned char* const tccr3_b = (unsigned char*) 0x91;
volatile unsigned char* const timsk_3 = (unsigned char*) 0x71;

volatile uint16_t* const adcValue = (uint16_t*) 0x78;
volatile unsigned char* const admux = (unsigned char*) 0x7C;
volatile unsigned char* const adcsr_a = (unsigned char*) 0x7A;
volatile unsigned char* const adcsr_b = (unsigned char*) 0x7B;

volatile unsigned char* const ucsr0a = (unsigned char*) 0xC0;
volatile unsigned char* const ucsr0b = (unsigned char*) 0xC1;
volatile unsigned char* const ucsr0c = (unsigned char*) 0xC2;
volatile uint16_t* const ubrr0 = (uint16_t*) 0xC4;
volatile unsigned char* const udr0 = (unsigned char*) 0xC6;


// Constants and objects
#define FAN_BIT 4

#define BTN_NONE 0
#define BTN_ON (1 << 0)
#define BTN_OFF (1 << 1)
#define BTN_RESET (1 << 2)

enum Led { LED_OFF = 0, LED_IDLE = 1, LED_ACTIVE = 2, LED_ERROR = 3 };
enum State { StateOff, StateIdle, StateActive, StateError };
enum ErrorCause { CauseNone, CauseWater, CauseSensor };

RTC_DS1307 rtc;
LiquidCrystal lcd(44, 45, 46, 47, 48, 49);
DHT dht(40, DHT11);


// Shared data
State state = StateOff;
ErrorCause errorCause = CauseNone;

volatile uint8_t pendingButtons = BTN_NONE;
volatile uint8_t buttonEvents = BTN_NONE;
volatile bool tick = false;
volatile uint16_t waterLevel = 0;
volatile bool waterValid = false;

float tempF = 0;
float humidity = 0;
bool haveTemp = false;

unsigned long lastDhtGood = 0;
unsigned long lastDhtRead = 0;

float shownTemp = 0;
float shownHumid = 0;
bool shownHaveTemp = false;
uint16_t shownWater = 0;
unsigned long lastDisplayMs = 0;

uint8_t waterLowTicks = 0;
uint8_t adcBadTicks = 0;
uint8_t tickCount = 0;
uint8_t shutdownToggles = 0;

bool fanOn = false;
bool uartSent = false;

char shown[2][17];


// Function declarations
void handleButton(uint8_t button);
void startUp();
void resetSystem();
void readTemperature();
uint16_t readWater();
bool waterIsSufficient();
void onTick();
void changeState(State next);
void captureSnapshot(bool logIt);
void applyOutputs();
void refreshDisplay();
void drawRow(uint8_t row, const char* text);
void setFan(bool on);
void useLED(uint8_t led);
void ledsOff();
const __FlashStringHelper* stateName(State s);
void logTime();
void logMsg(const __FlashStringHelper* msg);
void buttonSetup();
void tickTimerSetup();
void adcInit(uint8_t channel);
void adcDisable();
void sleepUntilEvent();
void uartInit();
void uChar(char c);
void uStr(const char* s);
void uFlash(const __FlashStringHelper* f);
void uNum(uint32_t v);
void uNum2(uint8_t v);
void uFloat1(float v);
void uNL();
void uartFlush();


// Button debounce
static inline void startDebounce(uint8_t button)
{
    pendingButtons |= button;

    *tccr1_b = 0;
    *tcnt_1 = DEBOUNCE_PRELOAD;
    *tifr1 = (1 << 0);
    *tccr1_b = (1 << 2);
}

static inline bool buttonStillDown(uint8_t button)
{
    switch (button)
    {
        case BTN_ON:
            return !(*pin_e & (1 << 5));

        case BTN_OFF:
            return !(*pin_d & (1 << 2));

        case BTN_RESET:
            return !(*pin_d & (1 << 3));
    }

    return false;
}


// Interrupt handlers
ISR(INT5_vect)
{
    *eicrb = (1 << 3);
    *eifr = (1 << 5);

    startDebounce(BTN_ON);
}

ISR(INT2_vect)
{
    startDebounce(BTN_OFF);
}

ISR(INT3_vect)
{
    startDebounce(BTN_RESET);
}

ISR(TIMER1_OVF_vect)
{
    *tccr1_b &= 0b11111000;

    uint8_t buttons = pendingButtons;
    pendingButtons = BTN_NONE;

    if ((buttons & BTN_ON) && buttonStillDown(BTN_ON))
        buttonEvents |= BTN_ON;

    if ((buttons & BTN_OFF) && buttonStillDown(BTN_OFF))
        buttonEvents |= BTN_OFF;

    if ((buttons & BTN_RESET) && buttonStillDown(BTN_RESET))
        buttonEvents |= BTN_RESET;
}

ISR(TIMER3_OVF_vect)
{
    *tcnt_3 = TICK_PRELOAD;
    tick = true;
}

ISR(ADC_vect)
{
    uint16_t v = *adcValue;

    if (waterValid)
        waterLevel = (uint16_t)((waterLevel * 3UL + v + 2) / 4);
    else
        waterLevel = v;

    waterValid = true;

#if ADC_FREE_RUNNING
    *adcsr_a |= (1 << 6);
#endif
}


// Setup
void setup()
{
    uartInit();

    Wire.begin();
    rtc.begin();

    if (!rtc.isrunning())
    {
        rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }

    lcd.begin(16, 2);
    dht.begin();

    *ddr_a |= 0b00011111;
    *port_a &= ~(1 << FAN_BIT);

    buttonSetup();
    tickTimerSetup();

    state = StateOff;
    useLED(LED_OFF);
    refreshDisplay();

    logMsg(F("Power-up -> OFF"));
}


// Main loop
void loop()
{
    // Process button events
    cli();
    uint8_t events = buttonEvents;
    buttonEvents = BTN_NONE;
    sei();

    if (events & BTN_ON)
        handleButton(BTN_ON);

    if (events & BTN_OFF)
        handleButton(BTN_OFF);

    if (events & BTN_RESET)
        handleButton(BTN_RESET);


    // Read temperature and humidity
    if (state == StateIdle || state == StateActive)
        readTemperature();


    // Update display and log once per minute
    if (state != StateOff &&
        (millis() - lastDisplayMs) >= LCD_UPDATE_MS)
    {
        captureSnapshot(true);
    }


    // Process the timer tick
    cli();
    bool t = tick;
    tick = false;
    sei();

    if (t)
        onTick();

    sleepUntilEvent();
}


// Button handling
void handleButton(uint8_t button)
{
    switch (button)
    {
        case BTN_ON:
            if (state == StateOff)
                startUp();
            break;

        case BTN_OFF:
            if (state != StateOff)
                changeState(StateOff);
            break;

        case BTN_RESET:
            if (state != StateOff)
                resetSystem();
            break;
    }
}


void startUp()
{
    errorCause = CauseNone;
    haveTemp = false;
    waterLowTicks = 0;
    adcBadTicks = 0;
    shutdownToggles = 0;

    lastDhtGood = millis();
    lastDhtRead = millis() - DHT_READ_MS;

    adcInit(WATER_ADC_CHANNEL);
    changeState(StateIdle);
}


void resetSystem()
{
    bool wasFanOn = fanOn;

    cli();
    *tccr1_b &= 0b11111000;
    pendingButtons = BTN_NONE;
    buttonEvents = BTN_NONE;
    sei();

    errorCause = CauseNone;
    haveTemp = false;
    waterLowTicks = 0;
    adcBadTicks = 0;

    lastDhtGood = millis();
    lastDhtRead = millis() - DHT_READ_MS;

    state = StateIdle;

    captureSnapshot(false);
    applyOutputs();

    logMsg(F("Reset -> IDLE"));

    if (wasFanOn)
        logMsg(F("Fan OFF"));
}


// Temperature sensor
void readTemperature()
{
    if (millis() - lastDhtRead >= DHT_READ_MS)
    {
        lastDhtRead = millis();

        float h = dht.readHumidity();
        float t = dht.readTemperature(true);

        if (!isnan(h) && !isnan(t))
        {
            tempF = t;
            humidity = h;
            haveTemp = true;
            lastDhtGood = millis();

            if (state == StateIdle &&
                tempF > TEMP_ON_F &&
                waterIsSufficient())
            {
                changeState(StateActive);
            }
            else if (state == StateActive &&
                     tempF < TEMP_OFF_F)
            {
                changeState(StateIdle);
            }
            else if (!shownHaveTemp)
            {
                captureSnapshot(true);
            }
        }
    }

    if (millis() - lastDhtGood > DHT_TIMEOUT_MS)
    {
        errorCause = CauseSensor;
        changeState(StateError);
    }
}


// Water sensor
uint16_t readWater()
{
    cli();
    uint16_t v = waterLevel;
    sei();

    return v;
}

bool waterIsSufficient()
{
    if (!waterValid)
        return false;

    uint16_t w = readWater();

    return w > WATER_ERROR_LEVEL &&
           w <= WATER_MAX_VALID;
}


// Timer tick and water checks
void onTick()
{
    tickCount++;

    if (state == StateOff)
    {
        if (shutdownToggles > 0)
        {
            *port_a ^= (1 << LED_OFF);

            if (--shutdownToggles == 0)
            {
                useLED(LED_OFF);
                refreshDisplay();
            }
        }

        return;
    }

#if !ADC_FREE_RUNNING
    *adcsr_a |= (1 << 6);
#endif

    if (waterValid &&
        (state == StateIdle || state == StateActive))
    {
        uint16_t w = readWater();

        if (w > WATER_MAX_VALID)
        {
            waterLowTicks = 0;

            if (++adcBadTicks >= BAD_TICKS_LIMIT)
            {
                errorCause = CauseSensor;
                changeState(StateError);
                return;
            }
        }
        else if (w <= WATER_ERROR_LEVEL)
        {
            adcBadTicks = 0;

            if (++waterLowTicks >= BAD_TICKS_LIMIT)
            {
                errorCause = CauseWater;
                changeState(StateError);
                return;
            }
        }
        else
        {
            waterLowTicks = 0;
            adcBadTicks = 0;
        }
    }

    refreshDisplay();
}


// State changes
void changeState(State next)
{
    State prev = state;
    bool wasFanOn = fanOn;

    state = next;
    waterLowTicks = 0;
    adcBadTicks = 0;

    if (next == StateOff)
    {
        uint16_t lastWater = readWater();

        adcDisable();

        shutdownToggles = 6;

        cli();
        *tcnt_3 = TICK_PRELOAD;
        sei();

        applyOutputs();

        logTime();
        uFlash(stateName(prev));
        uFlash(F(" -> OFF"));
        uNL();

        if (wasFanOn)
            logMsg(F("Fan OFF"));

        logTime();
        uFlash(F("Final reading: temp "));

        if (haveTemp)
        {
            uFloat1(tempF);
            uFlash(F(" F, humidity "));
            uFloat1(humidity);
            uChar('%');
        }
        else
        {
            uFlash(F("n/a"));
        }

        uFlash(F(", water "));
        uNum(lastWater);
        uNL();

        return;
    }

    captureSnapshot(false);
    applyOutputs();

    if (next == StateError)
    {
        logMsg(errorCause == CauseWater
               ? F("ERROR: Water too low!")
               : F("ERROR: Sensor Fault"));
    }
    else
    {
        logTime();
        uFlash(stateName(prev));
        uFlash(F(" -> "));
        uFlash(stateName(next));
        uNL();
    }

    if (fanOn != wasFanOn)
        logMsg(fanOn ? F("Fan ON") : F("Fan OFF"));
}


// LCD snapshot and logging
void captureSnapshot(bool logIt)
{
    shownHaveTemp = haveTemp;
    shownTemp = tempF;
    shownHumid = humidity;
    shownWater = readWater();

    lastDisplayMs = millis();

    refreshDisplay();

    if (logIt)
    {
        logTime();
        uFlash(F("Reading: temp "));

        if (shownHaveTemp)
        {
            uFloat1(shownTemp);
            uFlash(F(" F, humidity "));
            uFloat1(shownHumid);
            uChar('%');
        }
        else
        {
            uFlash(F("n/a"));
        }

        uFlash(F(", water "));
        uNum(shownWater);
        uNL();
    }
}


// Outputs and LCD
void applyOutputs()
{
    setFan(state == StateActive);

    switch (state)
    {
        case StateOff:
            ledsOff();
            break;

        case StateIdle:
            useLED(LED_IDLE);
            break;

        case StateActive:
            useLED(LED_ACTIVE);
            break;

        case StateError:
            useLED(LED_ERROR);
            break;
    }

    refreshDisplay();
}


void refreshDisplay()
{
    const char* line1 = "";
    char line2[17] = "";

    switch (state)
    {
        case StateOff:
            line1 = shutdownToggles > 0
                    ? "Goodbye!"
                    : "System OFF";
            break;

        case StateIdle:
        case StateActive:
        {
            line1 = state == StateIdle ? "IDLE" : "ACTIVE";

            uint16_t w = readWater();

            bool warn = waterValid &&
                        w <= WATER_WARN_LEVEL &&
                        w > WATER_ERROR_LEVEL;

            if (warn && ((tickCount >> 2) & 1))
                line1 = "Add water soon!";

            if (shownHaveTemp)
            {
                char t[8];
                dtostrf(shownTemp, 1, 1, t);

                snprintf(line2, sizeof(line2),
                         "%s F %d%%",
                         t,
                         (int)(shownHumid + 0.5));
            }
            else
            {
                strcpy(line2, "Reading...");
            }

            break;
        }

        case StateError:
            if (errorCause == CauseWater)
            {
                line1 = "ERROR: Water low";
                snprintf(line2, sizeof(line2),
                         "Level: %u", shownWater);
            }
            else
            {
                line1 = "ERROR: Sensor";
                strcpy(line2, "Press RESET");
            }

            break;
    }

    drawRow(0, line1);
    drawRow(1, line2);
}


void drawRow(uint8_t row, const char* text)
{
    char buf[17];
    uint8_t i = 0;

    while (i < 16 && text[i])
    {
        buf[i] = text[i];
        i++;
    }

    while (i < 16)
        buf[i++] = ' ';

    buf[16] = '\0';

    if (memcmp(buf, shown[row], 17) != 0)
    {
        lcd.setCursor(0, row);
        lcd.print(buf);
        memcpy(shown[row], buf, 17);
    }
}


void setFan(bool on)
{
    if (on)
        *port_a |= (1 << FAN_BIT);
    else
        *port_a &= ~(1 << FAN_BIT);

    fanOn = on;
}


void useLED(uint8_t led)
{
    *port_a &= ~0b00001111;
    *port_a |= (1 << led);
}


void ledsOff()
{
    *port_a &= ~0b00001111;
}


// State names and logging
const __FlashStringHelper* stateName(State s)
{
    switch (s)
    {
        case StateOff:
            return F("OFF");

        case StateIdle:
            return F("IDLE");

        case StateActive:
            return F("ACTIVE");

        case StateError:
            return F("ERROR");
    }

    return F("?");
}


void logTime()
{
    DateTime now = rtc.now();

    uNum2(now.hour());
    uChar(':');

    uNum2(now.minute());
    uChar(':');

    uNum2(now.second());
    uFlash(F(" - "));
}


void logMsg(const __FlashStringHelper* msg)
{
    logTime();
    uFlash(msg);
    uNL();
}


// UART0
void uartInit()
{
    *ucsr0a = 0;
    *ubrr0 = (F_CPU / 16 / 9600) - 1;
    *ucsr0c = 0b00000110;
    *ucsr0b = (1 << 3);
}


void uChar(char c)
{
    while (!(*ucsr0a & (1 << 5)))
    {
    }

    *ucsr0a = (1 << 6);
    *udr0 = c;

    uartSent = true;
}


void uartFlush()
{
    if (uartSent)
    {
        while (!(*ucsr0a & (1 << 6)))
        {
        }
    }
}


void uStr(const char* s)
{
    while (*s)
        uChar(*s++);
}


void uFlash(const __FlashStringHelper* f)
{
    const char* p = (const char*) f;
    char c;

    while ((c = pgm_read_byte(p++)))
        uChar(c);
}


void uNum(uint32_t v)
{
    char b[11];
    uint8_t i = 0;

    do
    {
        b[i++] = '0' + (v % 10);
        v /= 10;
    }
    while (v);

    while (i)
        uChar(b[--i]);
}


void uNum2(uint8_t v)
{
    uChar('0' + (v / 10));
    uChar('0' + (v % 10));
}


void uFloat1(float v)
{
    char b[12];

    dtostrf(v, 1, 1, b);
    uStr(b);
}


void uNL()
{
    uChar('\r');
    uChar('\n');
}


// Hardware setup
void buttonSetup()
{
    // timer 1 setup
    *tccr1_a = 0;                   // reset settings
    *tccr1_b = 0;                   // stop timer
    *timsk_1 = 1;                   // enable interrupt

    // ON button
    *ddr_e &= ~(1 << 5);            // set as input
    *port_e |= (1 << 5);            // enable pull-up

    // OFF and RESET buttons
    *ddr_d &= ~((1 << 2) | (1 << 3)); // set as inputs
    *port_d |= (1 << 2) | (1 << 3);   // enable pull-ups

    // interrupt settings
    *eicra = (1 << 5) | (1 << 7);   // falling edge for OFF and RESET
    *eicrb = (1 << 3);              // falling edge for ON

    // clear and enable interrupts
    *eifr = (1 << 2) | (1 << 3) | (1 << 5);
    *eimsk |= (1 << 2) | (1 << 3) | (1 << 5);
}


void tickTimerSetup()
{
    *tccr3_a = 0;
    *tcnt_3 = TICK_PRELOAD;
    *timsk_3 = 1;
    *tccr3_b = (1 << 2);
}


// ADC
void adcInit(uint8_t channel)
{
    waterValid = false;

    *admux = 0b01000000 | (channel & 0x07);
    *adcsr_b = (channel >= 8) ? (1 << 3) : 0;

    *adcsr_a = 0b10001111;
    *adcsr_a |= (1 << 6);
}


void adcDisable()
{
    *adcsr_a = 0;
    waterValid = false;
}


// Sleep
void sleepUntilEvent()
{
    bool deep = false;

    cli();

    if (buttonEvents != BTN_NONE || tick)
    {
        sei();
        return;
    }

#if POWER_DOWN_WHEN_OFF
    deep = (state == StateOff) &&
           (shutdownToggles == 0) &&
           !(*tccr1_b & 0x07);
#endif

    if (deep)
    {
        uartFlush();

        set_sleep_mode(SLEEP_MODE_PWR_DOWN);

        *eicrb &= ~((1 << 3) | (1 << 2));
        *eifr = (1 << 5);
    }
    else
    {
        set_sleep_mode(SLEEP_MODE_IDLE);
    }

    sleep_enable();
    sei();
    sleep_cpu();
    sleep_disable();
}
