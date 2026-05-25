/*
 * ================================================================
 *  DASHBOARD HIBRID — ATmega328P Xplained Mini
 *  Monitorizare Resurse PC + Factori Ambientali
 * ================================================================
 *
 *  LAYOUT PINI:
 *    PD7  (D7)  -> Servo Stanga Sus   [CPU Temp  / Temp Ambientala]
 *    PB0  (D8)  -> Servo Dreapta Sus  [CPU Usage / Umiditate]
 *    PB1  (D9)  -> Servo Stanga Jos   [GPU Usage / Presiune]
 *    PB2  (D10) -> Servo Dreapta Jos  [Baterie   / Wellness Index]
 *    PC0  (A0)  -> KY-018 Senzor lumina (ADC0)
 *    PD2  (D2)  -> DHT11 Data
 *    PC4  (A4)  -> BMP280 SDA (I2C hardware)
 *    PC5  (A5)  -> BMP280 SCL (I2C hardware)
 *    PD6  (D6)  -> WS2812B DIN
 *    PD3  (D3)  -> Buton schimbare mod (INT1)
 *
 *  LABORATOARE ACOPERITE:
 *    Lab 0 - GPIO       : DHT11, KY-018, buton ca I/O digitali/analogici
 *    Lab 1 - UART       : Comunicare master-slave cu scriptul Python
 *                         (registre USART0 directe, ISR RX)
 *    Lab 2 - Intreruperi: INT1 pe PD3, debouncing hardware prin EICRA/EIMSK
 *    Lab 3 - Timere/PWM : Servo.h (Timer1), interpolare liniara per pas
 *    Lab 4 - ADC        : Citire KY-018 pe ADC0 (ADMUX, ADCSRA, ADC)
 *    Lab 6 - I2C/TWI    : BMP280 pe TWI hardware (Wire.h = TWI)
 *
 *  PROTOCOL UART (master = placa, slave = Python):
 *    Cerere : "GET CPU_TEMP\n" | "GET CPU_USAGE\n" |
 *             "GET GPU_USAGE\n" | "GET BATTERY\n"
 *    Raspuns: valoare numerica + '\n', ex: "67.3\n"
 *    Startup: placa trimite "READY\n"
 *
 *  MODURI DE FUNCTIONARE:
 *    MODE_PC       (default) -- servouri afiseaza date de la PC
 *    MODE_WELLNESS           -- servouri afiseaza date ambientale
 *    MODE_STANDBY            -- fara conexiune PC, ace la zero, LED mov pulsant
 *
 *  CONSUM CURENT -- masuri de protectie MB102:
 *    - Banda LED mereu aprinsa, dar la max 55/255 brightness (~21%)
 *    - Luminozitatea se reduce automat la intuneric (min 8/255)
 *    - Servomotoare miscate SECVENTIAL (niciodata simultan)
 *    - servo.detach() dupa fiecare miscare -> fara curent de tinere
 *    - Servo miscat doar daca delta unghi >= 2 grade fata de target curent
 *    - Datele lente (baterie) cerute rar (60s)
 * ================================================================
 */

// --- Includes -------------------------------------------------
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdlib.h>      // atof()
#include <string.h>      // strncpy()
#include <math.h>        // fabsf(), isnan()

#include <Servo.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>
#include <Adafruit_NeoPixel.h>

// --- Pini (numere Arduino = numerele AVR portului) ------------
#define PIN_SERVO_TL      7   // PD7 -- Stanga Sus
#define PIN_SERVO_TR      8   // PB0 -- Dreapta Sus
#define PIN_SERVO_BL      9   // PB1 -- Stanga Jos
#define PIN_SERVO_BR     10   // PB2 -- Dreapta Jos
#define PIN_DHT           2   // PD2
#define PIN_LED           6   // PD6
#define PIN_BTN           3   // PD3 (INT1)
#define ADC_CH_LIGHT      0   // PC0 = ADC0

// --- Configuratie hardware ------------------------------------
#define DHT_TYPE          DHT11
#define LED_COUNT         15
#define LED_MAX_BR        55     // 55/255 aprox 21% -- protectie MB102
#define LED_MIN_BR        8      // luminozitate minima noapte

// --- UART -----------------------------------------------------
#define BAUD              9600UL
#define UBRR_VAL          (F_CPU / 16UL / BAUD - 1)
// La 16MHz: 16000000/16/9600 - 1 = 103 -> eroare <0.2%

// --- Intervale de timp (ms) -----------------------------------
#define T_PC_MIN_MS       700UL    // Interval minim intre cereri consecutive
#define T_BATTERY_MS    60000UL    // Cerere baterie la 60s
#define T_AMBIENT_MS     5000UL    // Citire senzori ambientali la 5s
#define T_LED_MS           80UL    // Refresh banda LED
#define T_REQ_TIMEOUT    2500UL    // Timeout asteptare raspuns PC
#define T_PC_TIMEOUT     8000UL    // Timeout conexiune -> intrare standby
#define DEBOUNCE_MS       200UL    // Anti-bouncing buton

// --- Praguri minime pentru miscarea unui servo ----------------
// Sub aceste valori, diferenta e considerata zgomot si se ignora
#define THR_CPU_TEMP      1.5f    // grade C
#define THR_CPU_USAGE     2.0f    // %
#define THR_GPU_USAGE     2.0f    // %
#define THR_BATTERY       1.0f    // %
#define THR_AMB_TEMP      0.5f    // grade C
#define THR_HUMIDITY      1.5f    // %
#define THR_PRESSURE      0.8f    // hPa
#define THR_WELLNESS      2.5f    // puncte index

// --- Parametri servo ------------------------------------------
#define SRV_MIN          12       // unghi minim (evita fortarea la capat mecanic)
#define SRV_MAX         168       // unghi maxim
#define SRV_STEP          1       // grad per pas (interpolare liniara)
#define SRV_STEP_MS      18       // ms intre pasi consecutivi

// --- Stari si tipuri ------------------------------------------
typedef enum : uint8_t {
    MODE_PC = 0,        // mod monitorizare PC (default)
    MODE_WELLNESS,      // mod factori ambientali
    MODE_STANDBY,    // fara conexiune PC
} SystemMode;


typedef enum : uint8_t {
    REQ_NONE = 0,
    REQ_CPU_TEMP,
    REQ_CPU_USAGE,
    REQ_GPU_USAGE,
    REQ_BATTERY
} ReqType;

// --- Structuri de date ----------------------------------------

// Date primite de la PC via UART
struct PCData {
    float cpuTemp   = 50.0f;
    float cpuUsage  =  0.0f;
    float gpuUsage  =  0.0f;
    float battery   = 100.0f;
    bool  valid     = false;
};

// Date citite de la senzorii locali
struct AmbData {
    float temp      = 22.0f;
    float hum       = 50.0f;
    float pres      = 1013.25f;
    float wellness  = 75.0f;
    bool  valid     = false;
};

// Control individual pentru fiecare servo
struct ServoCtrl {
    Servo    obj;           // obiect Servo.h (Timer1)
    uint8_t  pin;           // pinul fizic
    int16_t  cur;           // unghi curent (pozitie reala)
    int16_t  tgt;           // unghi tinta
    bool     moving;        // are miscare activa?
    uint32_t lastStep;      // timestamp ultimul pas (ms)
};

// --- Obiecte periferice ---------------------------------------
Adafruit_BMP280   bmp;                                     // Lab 6 -- I2C
DHT               dht(PIN_DHT, DHT_TYPE);                  // Lab 0 -- GPIO
Adafruit_NeoPixel leds(LED_COUNT, PIN_LED,                 // PD6 -- bit-bang
                       NEO_GRB + NEO_KHZ800);

// --- Variabile globale ----------------------------------------
PCData      pc;
AmbData     amb;
ServoCtrl   sv[4];          // 0=TL, 1=TR, 2=BL, 3=BR

SystemMode  sysMode     = MODE_PC;
ReqType     pendingReq  = REQ_NONE;
uint8_t     pcRound     = 0;        // index round-robin cereri (0..2)
bool        bmpOk       = false;    // flag initializare BMP280

// Timere (toate in ms, uint32_t pentru compatibilitate millis())
uint32_t tLastPcReq   = 0;
uint32_t tLastBattery = 0;
uint32_t tLastAmbient = 0;
uint32_t tLastLed     = 0;
uint32_t tLastPcResp  = 0;    // timestamp ultimul raspuns primit de la PC
uint32_t tReqSent     = 0;    // timestamp cerere curenta trimisa

// Stare curenta LED (pentru interpolare graduala)
uint8_t ledR = 0, ledG = 80, ledB = 0;

// Buffer receptie UART
#define RX_BUF_SIZE  48
char             rxBuf[RX_BUF_SIZE];
uint8_t          rxIdx   = 0;
volatile bool    rxReady = false;

// Buton (accesat din ISR si din loop)
volatile bool     btnEv   = false;
volatile uint32_t btnLast = 0;


// ================================================================
//  UART -- Lab 1 (registre USART0 directe)
// ================================================================

void uartInit() {
    // Setare baud rate
    UBRR0H = (uint8_t)(UBRR_VAL >> 8);
    UBRR0L = (uint8_t) UBRR_VAL;
    // Enable TX, RX si intreruperea RX Complete
    UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
    // Format cadru: 8 biti date, 1 stop bit, fara paritate
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
}

static inline void uartTxChar(char c) {
    // Asteapta ca registrul de date sa fie gol (UDRE0=1)
    while (!(UCSR0A & _BV(UDRE0)));
    UDR0 = c;
}

void uartStr(const char *s) {
    while (*s) uartTxChar(*s++);
}

// ISR receptie UART -- acumuleaza caractere pana la '\n'
ISR(USART_RX_vect) {
    char c = UDR0;
    if (c == '\n' || c == '\r') {
        if (rxIdx > 0) {
            rxBuf[rxIdx] = '\0';
            rxReady = true;
            rxIdx   = 0;
        }
    } else if (rxIdx < RX_BUF_SIZE - 1) {
        rxBuf[rxIdx++] = c;
    }
}


// ================================================================
//  ADC -- Lab 4 (registre ADMUX/ADCSRA directe)
// ================================================================

void adcInit() {
    // Referinta AVCC (VCC = 5V), canal implicit ADC0
    ADMUX  = _BV(REFS0);
    // Enable ADC, prescaler /128 -> Fadc = 16MHz/128 = 125kHz
    // Optim pentru rezolutie 10-bit: 50-200kHz (datasheet ATmega328P)
    ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
}

uint16_t adcRead(uint8_t ch) {
    // Selectam canalul (bitii MUX2:0 din ADMUX)
    ADMUX  = (ADMUX & 0xF8) | (ch & 0x07);
    // Pornire conversie
    ADCSRA |= _BV(ADSC);
    // Asteptam finalizarea (ADSC devine 0)
    while (ADCSRA & _BV(ADSC));
    return ADC;  // registrul ADC = ADCL + ADCH (right-adjusted implicit)
}

// Returneaza nivelul de lumina: 0.0 = intuneric complet, 1.0 = luminos maxim
// KY-018: rezistenta fotorezistorului scade la lumina -> tensiunea pe ADC creste
// Rezultatul este inversat fata de lectura bruta
float lightLevel() {
    return 1.0f - (float)adcRead(ADC_CH_LIGHT) / 1023.0f;
}


// ================================================================
//  BUTON -- Lab 2 (INT1 pe PD3, front descendent)
// ================================================================

void btnInit() {
    DDRD  &= ~_BV(PD3);     // PD3 = intrare
    PORTD |=  _BV(PD3);     // Pull-up intern activat

    // INT1: declansare pe front descendent (ISC11=1, ISC10=0)
    EICRA  = (EICRA & ~_BV(ISC10)) | _BV(ISC11);
    EIMSK |=  _BV(INT1);    // Enable INT1
}

// ISR buton: debouncing software in ISR (suficient cu 200ms fereastra)
ISR(INT1_vect) {
    uint32_t now = (uint32_t)millis();
    if (now - btnLast > DEBOUNCE_MS) {
        btnEv   = true;
        btnLast = now;
    }
}


// ================================================================
//  SERVO -- Lab 3 (Timer1 via Servo.h + interpolare liniara)
//
//  Servo.h foloseste Timer1 cu overflow interrupt pentru a genera
//  semnale PWM software pe orice pin digital. Perioada PWM servo
//  = 20ms; impuls 1ms (0 grade) -> 2ms (180 grade).
//
//  Strategie pentru consum redus MB102:
//  - servo.detach() dupa fiecare miscare (zero curent de tinere)
//  - Miscare SECVENTIALA: un singur servo activ simultan
//  - Interpolare 1 grad/pas la 18ms -> viteza ~55 grade/s (naturala vizual)
// ================================================================

void servoInit() {
    const uint8_t pins[4] = {
        PIN_SERVO_TL, PIN_SERVO_TR,
        PIN_SERVO_BL, PIN_SERVO_BR
    };
    for (uint8_t i = 0; i < 4; i++) {
        sv[i].pin      = pins[i];
        sv[i].cur      = SRV_MIN;
        sv[i].tgt      = SRV_MIN;
        sv[i].moving   = false;
        sv[i].lastStep = 0;
        sv[i].obj.attach(pins[i]);
        sv[i].obj.write(SRV_MIN);
    }
    delay(600);  // Timp pentru ca servele sa ajunga la pozitia initiala
    for (uint8_t i = 0; i < 4; i++) sv[i].obj.detach();
}

// Converteste o valoare [lo..hi] la un unghi [SRV_MIN..SRV_MAX]
int angleFrom(float val, float lo, float hi) {
    val = constrain(val, lo, hi);
    return (int)(SRV_MIN + (val - lo) / (hi - lo) * (SRV_MAX - SRV_MIN));
}

// Seteaza unghi tinta pentru servo idx
// Nu misca daca diferenta fata de target actual e sub 2 grade
void servoSet(uint8_t idx, int angle) {
    angle = constrain(angle, SRV_MIN, SRV_MAX);
    if (abs(angle - sv[idx].tgt) >= 2) {
        sv[idx].tgt    = angle;
        sv[idx].moving = true;
    }
}

// Proceseaza SECVENTIAL miscarile servo:
// Gaseste primul servo cu moving=true si il avanseaza cu 1 pas.
// Niciodata doi servo nu se misca simultan.
void servoTick() {
    uint32_t now = millis();
    for (uint8_t i = 0; i < 4; i++) {
        if (!sv[i].moving) continue;

        // Acest servo e activ -- verificam daca e momentul unui nou pas
        if (now - sv[i].lastStep < SRV_STEP_MS) return; // Nu -- revenim
        sv[i].lastStep = now;

        // Attach daca semnalul a fost oprit anterior (detach)
        if (!sv[i].obj.attached()) sv[i].obj.attach(sv[i].pin);

        // Avans cu un grad in directia corecta
        if      (sv[i].cur < sv[i].tgt) sv[i].cur += SRV_STEP;
        else if (sv[i].cur > sv[i].tgt) sv[i].cur -= SRV_STEP;

        // Clamp la tinta (pasul poate depasi exact valoarea tinta)
        sv[i].cur = constrain(sv[i].cur, SRV_MIN, SRV_MAX);
        sv[i].obj.write(sv[i].cur);

        // Am ajuns la tinta? Detach pentru economie de curent.
        if (sv[i].cur == sv[i].tgt) {
            sv[i].moving = false;
            sv[i].obj.detach();
        }
        return; // Un singur servo per apel tick()
    }
}


// ================================================================
//  WELLNESS INDEX
//  Scor 0-100 bazat pe confort termic, umiditate si presiune.
//  Ponderi: temperatura 40%, umiditate 40%, presiune 20%
// ================================================================

float calcWellness(float t, float h, float p) {
    // Valori de confort optim
    const float T_IDEAL = 22.0f;       // grade C
    const float H_IDEAL = 50.0f;       // %
    const float P_IDEAL = 1013.25f;    // hPa (presiune la nivelul marii)

    // Scor per parametru: 100 = ideal, scade proportional cu abaterea
    float ts = 100.0f - constrain(fabsf(t - T_IDEAL) *  8.0f, 0.0f, 100.0f);
    float hs = 100.0f - constrain(fabsf(h - H_IDEAL) *  2.0f, 0.0f, 100.0f);
    float ps = 100.0f - constrain(fabsf(p - P_IDEAL) *  0.4f, 0.0f, 100.0f);

    return ts * 0.40f + hs * 0.40f + ps * 0.20f;
}


// ================================================================
//  LED STRIP -- WS2812B
//  - Mereu aprinsa (luminozitate adaptiva fata de lumina camerei)
//  - Culoare: verde (wellness bun) -> galben -> rosu (wellness slab)
//  - Standby: mov pulsant (semnalizare lipsa conexiune PC)
//  - Interpolare graduala pentru tranzitii fine (fara salt brusc)
// ================================================================

// Mapare wellness -> culoare RGB gradata
void wellnessColor(float w, uint8_t &r, uint8_t &g, uint8_t &b) {
    w = constrain(w, 0.0f, 100.0f);
    b = 0;
    if (w >= 50.0f) {
        // 100 -> 50 : Verde pur -> Galben-verde
        float t = (w - 50.0f) / 50.0f;   // 1.0 la w=100, 0.0 la w=50
        r = (uint8_t)((1.0f - t) * 220.0f);
        g = 180;
    } else {
        // 50 -> 0 : Galben -> Rosu
        float t = w / 50.0f;              // 1.0 la w=50, 0.0 la w=0
        r = 220;
        g = (uint8_t)(t * 180.0f);
    }
}

// Interpolare uint8_t cu pas fix
static inline uint8_t lerp8(uint8_t a, uint8_t b, uint8_t step) {
    if (a < b) return (uint8_t)min((int)a + (int)step, (int)b);
    if (a > b) return (uint8_t)max((int)a - (int)step, (int)b);
    return a;
}

void ledTick() {
    uint32_t now = millis();
    if (now - tLastLed < T_LED_MS) return;
    tLastLed = now;

    // Luminozitate adaptiva: intuneric -> LED_MIN_BR, luminos -> LED_MAX_BR
    float lum   = lightLevel();
    uint8_t br  = (uint8_t)(LED_MIN_BR + lum * (float)(LED_MAX_BR - LED_MIN_BR));

    // Mod STANDBY: mov ce pulseaza (lipsa conexiune PC)
    if (sysMode == MODE_STANDBY) {
        static uint8_t  pulse = 5;
        static int8_t   pDir  = 2;
        pulse = (uint8_t)constrain((int)pulse + (int)pDir, 5, 50);
        if (pulse >= 50 || pulse <= 5) pDir = -pDir;

        leds.setBrightness(pulse);
        for (uint8_t i = 0; i < LED_COUNT; i++)
            leds.setPixelColor(i, leds.Color(140, 0, 140)); // Mov
        leds.show();
        return;
    }

    // Culoare tinta bazata pe wellness index
    uint8_t tR, tG, tB;
    if (amb.valid) {
        wellnessColor(amb.wellness, tR, tG, tB);
    } else {
        tR = 0; tG = 80; tB = 0;  // Verde implicit (inainte de prima citire)
    }

    // Interpolare graduala: 4 unitati per refresh (la 80ms -> ~5s tranzitie completa)
    ledR = lerp8(ledR, tR, 4);
    ledG = lerp8(ledG, tG, 4);
    ledB = lerp8(ledB, tB, 4);

    leds.setBrightness(br);
    for (uint8_t i = 0; i < LED_COUNT; i++)
        leds.setPixelColor(i, leds.Color(ledR, ledG, ledB));
    leds.show();
}


// ================================================================
//  SENZORI AMBIENTALI (DHT11 + BMP280)
//  Apelat la fiecare T_AMBIENT_MS (5s)
//  Servourile se misca DOAR daca diferenta depaseste pragul
// ================================================================

void readAmbient() {
    float nt = dht.readTemperature();
    float nh = dht.readHumidity();
    float np = bmpOk ? (bmp.readPressure() / 100.0f) : amb.pres;

    // DHT11 returneaza NaN in caz de eroare de citire
    if (isnan(nt) || isnan(nh)) return;

    bool changed = false;

    if (fabsf(nt - amb.temp) >= THR_AMB_TEMP) { amb.temp = nt; changed = true; }
    if (fabsf(nh - amb.hum)  >= THR_HUMIDITY)  { amb.hum  = nh; changed = true; }
    if (fabsf(np - amb.pres) >= THR_PRESSURE)  { amb.pres = np; changed = true; }

    if (changed || !amb.valid) {
        float nw = calcWellness(amb.temp, amb.hum, amb.pres);
        if (fabsf(nw - amb.wellness) >= THR_WELLNESS || !amb.valid)
            amb.wellness = nw;
        amb.valid = true;

        // Actualizam servourile doar daca suntem in modul wellness
        if (sysMode == MODE_WELLNESS) {
            servoSet(0, angleFrom(amb.temp,     15.0f,  40.0f));
            servoSet(1, angleFrom(amb.hum,      20.0f,  90.0f));
            servoSet(2, angleFrom(amb.pres,    980.0f, 1040.0f));
            servoSet(3, angleFrom(amb.wellness,  0.0f, 100.0f));
        }
    }
}


// ================================================================
//  Masina de stari sistem
// ================================================================

// Aplica valorile curente la servouri in functie de modul activ
void applyMode() {
    switch (sysMode) {
        case MODE_PC:
            if (pc.valid) {
                servoSet(0, angleFrom(pc.cpuTemp,  30.0f, 100.0f));
                servoSet(1, angleFrom(pc.cpuUsage,  0.0f, 100.0f));
                servoSet(2, angleFrom(pc.gpuUsage,  0.0f, 100.0f));
                servoSet(3, angleFrom(pc.battery,   0.0f, 100.0f));
            }
            break;
        case MODE_WELLNESS:
            if (amb.valid) {
                servoSet(0, angleFrom(amb.temp,     15.0f,  40.0f));
                servoSet(1, angleFrom(amb.hum,      20.0f,  90.0f));
                servoSet(2, angleFrom(amb.pres,    980.0f, 1040.0f));
                servoSet(3, angleFrom(amb.wellness,  0.0f, 100.0f));
            }
            break;
        case MODE_STANDBY:
            // Muta toate acele la pozitia zero
            if (pc.valid) {
                servoSet(0, angleFrom(pc.cpuTemp,  30.0f, 100.0f));
                servoSet(1, angleFrom(pc.cpuUsage,  0.0f, 100.0f));
                servoSet(2, angleFrom(pc.gpuUsage,  0.0f, 100.0f));
                servoSet(3, angleFrom(pc.battery,   0.0f, 100.0f));
            }
            break;
    }
}

// Gestioneaza evenimentul de apasare buton (din loop, nu din ISR)
void btnHandle() {
    if (!btnEv) return;
    btnEv = false;

    // Mesaj de debug vizual pe seriala
    uartStr("\n>>> BUTON APASAT! Schimbam modul...\n");

    switch (sysMode) {
        case MODE_PC:
            sysMode = MODE_WELLNESS;
            uartStr(">>> MOD NOU: WELLNESS (Senzori Ambientali)\n");
            break;
        case MODE_WELLNESS:
            sysMode = MODE_PC;
            uartStr(">>> MOD NOU: PC (Astept date de la Python)\n");
            break;
        case MODE_STANDBY:
            sysMode     = MODE_PC;
            tLastPcResp = millis();
            pc.valid    = false;
            uartStr(">>> IESIRE DIN STANDBY! MOD NOU: PC\n");
            break;
    }
    applyMode();
}

// Verifica daca conexiunea cu PC-ul a expirat
void checkPcTimeout() {
    if (sysMode == MODE_STANDBY) return;
    if ((uint32_t)millis() - tLastPcResp > T_PC_TIMEOUT) {
        sysMode = MODE_STANDBY;
        applyMode();
    }
}


// ================================================================
//  Comunicare uart cu pc (Master-Slave)
//  Placa initiaza toate cererile; Python raspunde cu valori brute.
//  Un singur request activ la un moment dat (pendingReq != REQ_NONE)
// ================================================================

void sendReq(ReqType r) {
    pendingReq = r;
    tReqSent   = millis();
    switch (r) {
        case REQ_CPU_TEMP:  uartStr("GET CPU_TEMP\n");  break;
        case REQ_CPU_USAGE: uartStr("GET CPU_USAGE\n"); break;
        case REQ_GPU_USAGE: uartStr("GET GPU_USAGE\n"); break;
        case REQ_BATTERY:   uartStr("GET BATTERY\n");   break;
        default: pendingReq = REQ_NONE; break;
    }
}

// Parsare raspuns de la PC: linia contine direct valoarea numerica
void parsePcResp(const char *line) {
    tLastPcResp = millis();
    pc.valid    = true;
    float v     = atof(line);

    switch (pendingReq) {
        case REQ_CPU_TEMP:
            if (fabsf(v - pc.cpuTemp) >= THR_CPU_TEMP) {
                pc.cpuTemp = v;
                if (sysMode == MODE_PC)
                    servoSet(0, angleFrom(pc.cpuTemp, 30.0f, 100.0f));
            }
            break;
        case REQ_CPU_USAGE:
            if (fabsf(v - pc.cpuUsage) >= THR_CPU_USAGE) {
                pc.cpuUsage = v;
                if (sysMode == MODE_PC)
                    servoSet(1, angleFrom(pc.cpuUsage, 0.0f, 100.0f));
            }
            break;
        case REQ_GPU_USAGE:
            if (fabsf(v - pc.gpuUsage) >= THR_GPU_USAGE) {
                pc.gpuUsage = v;
                if (sysMode == MODE_PC)
                    servoSet(2, angleFrom(pc.gpuUsage, 0.0f, 100.0f));
            }
            break;
        case REQ_BATTERY:
            if (fabsf(v - pc.battery) >= THR_BATTERY) {
                pc.battery = v;
                if (sysMode == MODE_PC)
                    servoSet(3, angleFrom(pc.battery, 0.0f, 100.0f));
            }
            break;
        default: break;
    }
    pendingReq = REQ_NONE;
}

// Planificator cereri PC:
// - Round-robin: CPU_TEMP -> CPU_USAGE -> GPU_USAGE (ciclic, la T_PC_MIN_MS)
// - Baterie injectata cu prioritate la T_BATTERY_MS
// - Request timeout: daca PC nu raspunde in T_REQ_TIMEOUT, resetam
void pcScheduler() {
    if (sysMode == MODE_STANDBY) return;
    uint32_t now = millis();

    // Timeout request activ (PC nu a raspuns)
    if (pendingReq != REQ_NONE) {
        if (now - tReqSent > T_REQ_TIMEOUT) pendingReq = REQ_NONE;
        else return;  // Asteptam raspunsul
    }

    // Interval minim intre cereri consecutive
    if (now - tLastPcReq < T_PC_MIN_MS) return;
    tLastPcReq = now;

    // Prioritate: baterie (ceruta rar)
    if (now - tLastBattery >= T_BATTERY_MS) {
        tLastBattery = now;
        sendReq(REQ_BATTERY);
        return;
    }

    // Round-robin celelalte trei valori
    switch (pcRound % 3) {
        case 0: sendReq(REQ_CPU_TEMP);  break;
        case 1: sendReq(REQ_CPU_USAGE); break;
        case 2: sendReq(REQ_GPU_USAGE); break;
    }
    pcRound++;
}


// ================================================================
//  SETUP
// ================================================================

void setup() {
    // Lab 1: Initializare UART (registre directe)
    uartInit();

    // Lab 4: Initializare ADC (registre directe)
    adcInit();

    // Lab 2: Configurare INT1 pentru buton
    btnInit();

    // Activam intreruperile globale (necesar pentru ISR-urile de mai sus)
    sei();

    // Lab 6: I2C + BMP280
    Wire.begin();
    bmpOk = bmp.begin(0x76);           // Adresa implicita BMP280
    if (!bmpOk) bmpOk = bmp.begin(0x77);  // Adresa alternativa
    if (bmpOk) {
        bmp.setSampling(
            Adafruit_BMP280::MODE_NORMAL,
            Adafruit_BMP280::SAMPLING_X2,    // Temperatura: oversampling x2
            Adafruit_BMP280::SAMPLING_X16,   // Presiune: oversampling x16
            Adafruit_BMP280::FILTER_X16,     // Filtru IIR (stabilitate)
            Adafruit_BMP280::STANDBY_MS_500  // Standby 500ms intre citiri
        );
    }

    // DHT11 (Lab 0: GPIO, protocol 1-wire single-bus)
    dht.begin();

    // Lab 3: Initializare servouri (Timer1 via Servo.h)
    servoInit();

    // LED strip: pornire, brightness initial, clear
    leds.begin();
    leds.setBrightness(LED_MAX_BR);
    leds.clear();
    leds.show();

    // Animatie startup: albastru 1.2s -> sistem online
    for (uint8_t i = 0; i < LED_COUNT; i++)
        leds.setPixelColor(i, leds.Color(0, 0, 50));
    leds.show();

    // DHT11 necesita minim 1s dupa power-up pentru prima citire valida
    delay(1200);

    // Prima citire ambientala (inainte de a intra in loop)
    readAmbient();

    // Initializare timere (toate raportate fata de momentul curent)
    tLastPcResp  = millis();
    tLastAmbient = millis();

    // Anuntam PC-ul ca suntem pregatiti
    uartStr("READY\n");
}


// ================================================================
//  Loop principal
//  Ordinea pasilor e deliberata: raspuns UART primul (latenta mica),
//  apoi stare si senzori, la final servo + LED (consumatoare de timp)
// ================================================================

void loop() {
    uint32_t now = millis();

    // -- 1. Procesare raspuns UART de la PC --------------------
    // rxReady e setat din ISR; copiem buffer-ul cu IRQ dezactivat
    if (rxReady) {
        UCSR0B &= ~_BV(RXCIE0);          // Dezactivam RXCIE temporar
        char tmp[RX_BUF_SIZE];
        strncpy(tmp, rxBuf, RX_BUF_SIZE);
        rxReady = false;
        UCSR0B |=  _BV(RXCIE0);          // Reactivam RXCIE

        parsePcResp(tmp);
    }

    // -- 2. Gestionare buton (schimbare mod) -------------------
    // btnEv setat din INT1 ISR; handler-ul ruleaza in loop (safe)
    btnHandle();

    // -- 3. Verificare timeout conexiune PC --------------------
    checkPcTimeout();

    // -- 4. Planificator cereri PC -----------------------------
    pcScheduler();

    // -- 5. Citire senzori ambientali (la 5s) ------------------
    if (now - tLastAmbient >= T_AMBIENT_MS) {
        tLastAmbient = now;
        readAmbient();
    }

    // -- 6. Interpolare servo (un pas per iteratie, secvential) -
    servoTick();

    // -- 7. Update banda LED (la 80ms, cu interpolare culoare) --
    // NOTA: leds.show() dezactiveaza IRQ ~240us pentru 15 LED-uri.
    // La 9600 baud, un byte UART = ~1ms -> nu exista risc de pierdere date.
    ledTick();
}