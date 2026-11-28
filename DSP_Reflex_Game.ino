#include <LiquidCrystal_I2C.h>
#include "ModelData.h"   


//  PINOVI
#define MIC_PIN 1
#define BUZZER_PIN 4

LiquidCrystal_I2C lcd(0x27, 16, 2);

//  PARAMETRI IGRE
const int REACTION_LIMIT_MS = 5000;   
const int CHEAT_GUARD_MS = 100;
const int SAMPLE_WINDOW_MS = 25;


//  PARAMETRI DETEKCIJE 
const float NOISE_MULTIPLIER = 2.5;
const int MIN_THRESHOLD = 450;
const int MAX_THRESHOLD = 1500;
int dynamicThreshold = 600;


//  PARAMETRI FFT KLASIFIKACIJE 
const int CAPTURE_SAMPLE_RATE_HZ = 8000;   
const int CAPTURE_SAMPLES = 2048;          

// Kruzni (ring) buffer 
float ringBuffer[CAPTURE_SAMPLES];
int ringIndex = 0;                
unsigned long lastMicSampleTime = 0;

// Leaderboard za top tri mjesta
const int LB_SIZE = 3;
int leaderboard[LB_SIZE] = { 9999, 9999, 9999 };

// Stanja igre
enum GameState { IDLE, WAITING, MEASURING, RESULT, SHOW_LEADERBOARD };
GameState currentState = IDLE;

unsigned long startTime = 0;
unsigned long reactionTime = 0;
bool newRecord = false;


//  DSP: Complex broj
class Complex {
public:
    float real;
    float imaginary;

    Complex(float r = 0.0, float i = 0.0) {
        real = r;
        imaginary = i;
    }

    Complex Add(Complex c) { return Complex(this->real + c.real, this->imaginary + c.imaginary); }
    Complex Subtract(Complex c) { return Complex(this->real - c.real, this->imaginary - c.imaginary); }

    Complex Multiply(Complex c) {
        return Complex((this->real * c.real) - (this->imaginary * c.imaginary),
                       (this->real * c.imaginary) + (this->imaginary * c.real));
    }
};

class FFT {
public:
    Complex* Samples = nullptr;
    int Count = 512;

    void transform(Complex* s) {
        Samples = s;
        if (Count % 2 != 0) return;

        decimation_in_time(Samples, Count);
        int twiddle_step = Count / 2;

        for (int block_size = 2; block_size <= Count; block_size *= 2) {
            int half = block_size / 2;
            for (int start = 0; start < Count; start += block_size) {
                for (int jump = 0; jump < half; jump++) {
                    int t_idx = jump * twiddle_step;
                    Complex w(twiddle_real[t_idx], twiddle_imag[t_idx]);

                    Complex second = Samples[start + jump + half].Multiply(w);
                    Complex first = Samples[start + jump];
                    Samples[start + jump + half] = first.Subtract(second);
                    Samples[start + jump] = first.Add(second);
                }
            }
            twiddle_step /= 2;
        }
    }

    void decimation_in_time(Complex* s, int N) {
        int carry = 0;
        int msb = N / 2;
        for (int i = 0; i < N - 1; i++) {
            if (i < carry) {
                Complex temp = s[i];
                s[i] = s[carry];
                s[carry] = temp;
            }
            int power = msb;
            while (carry >= power) {
                carry -= power;
                power /= 2;
            }
            carry += power;
        }
    }
};

class Processing {
public:
    Complex* input_samples;
    int Count = 512;
    int step = 256;
    bool isPadded = false;
    int original_size = 0;

    Processing() { input_samples = new Complex[Count]; }
    ~Processing() { delete[] input_samples; }

    void ZeroPadding(float* s, int orig_size) {
        original_size = orig_size;
        for (int i = 0; i < Count; i++) {
            if (i < original_size) input_samples[i] = Complex(s[i], 0.0f);
            else input_samples[i] = Complex(0.0f, 0.0f);
        }
        isPadded = (original_size < Count);
    }

    void ZCR(float* s, float& zcr) {
        float sum = 0.0f, crosses = 0.0f, max_val = 0.0f;
        for (int i = 0; i < original_size; i++) sum += s[i];
        float mean_val = sum / (original_size + 1e-6);
        for (int i = 0; i < original_size; i++) {
            float val = fabs(s[i] - mean_val);
            if (val > max_val) max_val = val;
        }
        float threshold = 0.05f * max_val;
        bool high_state = (s[0] - mean_val) > threshold;
        for (int i = 1; i < original_size; i++) {
            float current = s[i] - mean_val;
            if (high_state && current < -threshold) { high_state = false; crosses++; }
            else if (!high_state && current > threshold) { high_state = true; crosses++; }
        }
        zcr = crosses / (float)original_size;
    }

    void Energy(float* s, float& energy) {
        energy = 0.0f;
        float sum = 0.0f;
        for (int i = 0; i < original_size; i++) sum += s[i];
        float mean_val = sum / (original_size + 1e-6);
        for (int i = 0; i < original_size; i++) {
            float val = s[i] - mean_val;
            energy += (val * val);
        }
    }

    void SpectralFeatures(Complex* s, int length, float& centroid, float& variance) {
        float num = 0, den = 0;

        for (int i = 2; i < length / 2; i++) {
            float mag = (s[i].real * s[i].real) + (s[i].imaginary * s[i].imaginary);
            num += mag * i;
            den += mag;
        }

        if (den < 0.05f) {
            centroid = 0.0f;
            variance = 0.0f;
            return;
        }

        centroid = num / den;

        num = 0;
        for (int i = 2; i < length / 2; i++) {
            float mag = (s[i].real * s[i].real) + (s[i].imaginary * s[i].imaginary);
            num += mag * fabs(i - centroid);
        }
        variance = num / den;
    }

    void ExtractFeatures(float* s, int s_length, FFT& fft, float& zm, float& zv, float& em, float& ev, float& cm, float& cv, float& vm, float& vv) {
        int max_frames = (s_length / step) + 1;
        float* f_zcr = new float[max_frames];
        float* f_en  = new float[max_frames];
        float* f_cent = new float[max_frames];
        float* f_var = new float[max_frames];
        float* buffer = new float[Count];
        int frame_count = 0;

        for (int i = 0; i < s_length; i += step) {
            int cur_size = 0;
            for (int j = 0; j < Count; j++) {
                if ((i + j) < s_length) { buffer[j] = s[i + j]; cur_size++; }
                else buffer[j] = 0;
            }
            ZeroPadding(buffer, cur_size);
            for (int k = 0; k < Count; k++) input_samples[k].real *= hamming_coeff[k];
            fft.transform(input_samples);

            ZCR(buffer, f_zcr[frame_count]);
            Energy(buffer, f_en[frame_count]);
            SpectralFeatures(input_samples, Count, f_cent[frame_count], f_var[frame_count]);
            frame_count++;
            if (isPadded) break;
        }

        auto calc_mv_active = [&](float* arr, int n, float& m, float& v) {
            float sum = 0;
            int active_count = 0;

            for (int i = 0; i < n; i++) {
                if (arr[i] > 0.0001f) {
                    sum += arr[i];
                    active_count++;
                }
            }

            if (active_count == 0) {
                m = 0; v = 0;
                return;
            }

            m = sum / active_count;

            float vsum = 0;
            for (int i = 0; i < n; i++) {
                if (arr[i] > 0.0001f) {
                    vsum += (arr[i] - m) * (arr[i] - m);
                }
            }
            v = vsum / active_count;
        };

        calc_mv_active(f_zcr, frame_count, zm, zv);
        calc_mv_active(f_en, frame_count, em, ev);
        calc_mv_active(f_cent, frame_count, cm, cv);
        calc_mv_active(f_var, frame_count, vm, vv);

        delete[] f_zcr; delete[] f_en; delete[] f_cent; delete[] f_var; delete[] buffer;
    }
};

class NewSample {
public:
    float em_value;   // koristimo samo znacajku za energiju

    // Prima svih 8 izracunatih znacajki , ali za klasifikaciju koristimo samo em (energija)
    void AddFeatures(float zm, float zv, float em, float ev, float cm, float cv, float vm, float vv) {
        em_value = em;
    }

    void LDA() {
    }

    // Binarna klasifikacija: Pljesak/Nije pljesak, na temelju energije.
    const char* Classify(float ev, float zm) {
        if (em_value > EM_THRESHOLD) return "Pljesak";
        return "Nije pljesak";
    }
};

Processing inputProc;
FFT fft;

//  SETUP
void setup() {
    Serial.begin(115200);
    delay(500);

    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
    pinMode(MIC_PIN, INPUT);

    // LCD
    lcd.init();
    lcd.backlight();
    lcd.clear();
    lcd.setCursor(2, 0);
    lcd.print("REFLEX GAME");
    lcd.setCursor(1, 1);
    lcd.print("DSP Edition v6");

    Serial.println();
    Serial.println("================================");
    Serial.println(" DSP REFLEX GAME (FFT/LDA) ");
    Serial.println("================================");
    Serial.println(" Spreman!");
    Serial.println();

    delay(2000);
}
//  GLAVNA PETLJA 

void loop() {
    switch (currentState) {

    // stanje "spremi se"
    case IDLE: {
        Serial.println("--- NOVA RUNDA ---");
        Serial.println("[IDLE] Kalibriram mikrofon...");

        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print(" Kalibracija.. ");
        lcd.setCursor(0, 1);
        lcd.print(" Budi tih! ");

        dynamicThreshold = calibrateNoise();

        Serial.print("[IDLE] Razina suma: ");
        Serial.print(dynamicThreshold / (int)NOISE_MULTIPLIER);
        Serial.print(" -> Prag: ");
        Serial.println(dynamicThreshold);
        Serial.println("[IDLE] Spremi se... (2s)");

        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print(" SPREMI SE... ");
        lcd.setCursor(0, 1);
        lcd.print(" Prag: ");
        lcd.print(dynamicThreshold);
        lcd.print(" ");

        delay(2000);
        currentState = WAITING;
        break;
    }

    // stanje "cekaj"
    case WAITING: {
        Serial.println("[WAITING] Slusaj... cekaj zvucni signal.");

        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print("*** SLUSAJ! *** ");
        lcd.setCursor(0, 1);
        lcd.print(" Cekaj signal.. ");

        int waitMs = random(2000, 5000);
        Serial.print("[WAITING] Signal za: ");
        Serial.print(waitMs);
        Serial.println(" ms");

        // Praznimo ring buffer 
        resetRingBuffer();

        unsigned long waitStart = millis();
        while (millis() - waitStart < waitMs) {
            if (sampleMicAndDetectBurst()) {
                Serial.println("[WAITING] !! PREURANJENO!");

                lcd.clear();
                lcd.setCursor(0, 0);
                lcd.print(" PREURANJENO! ");
                lcd.setCursor(0, 1);
                lcd.print(" Cekaj signal! ");

                playBuzzer(300, 3);
                delay(1500);
                currentState = IDLE;
                return;
            }
        }

        // Signal
        playTone(BUZZER_PIN, 1200, 200);
        startTime = millis();

        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print(">> PLJESNI! << ");
        lcd.setCursor(0, 1);
        lcd.print(" ");

        Serial.println();
        Serial.println(">>> SIGNAL! PLJESNI SADA! <<<");
        currentState = MEASURING;
        break;
    }

    // stanje "mjerenje"
    case MEASURING: {
        unsigned long elapsed = millis() - startTime;

        if (elapsed > REACTION_LIMIT_MS) {
            Serial.print("[MEASURING] !! PRESPORO — ");
            Serial.print(elapsed);
            Serial.print(" ms, limit ");
            Serial.print(REACTION_LIMIT_MS);
            Serial.println(" ms.");

            lcd.clear();
            lcd.setCursor(0, 0);
            lcd.print(" PRESPORO!!! ");
            lcd.setCursor(0, 1);
            lcd.print(" Pokusaj opet! ");

            playBuzzer(250, 2);
            delay(1500);
            currentState = IDLE;
            break;
        }

        if (sampleMicAndDetectBurst()) {
            // Vrijeme reakcije se odma biljezi
            reactionTime = millis() - startTime;

            Serial.print("[MEASURING] Detektiran zvucni burst! Vrijeme: ");
            Serial.print(reactionTime);
            Serial.println(" ms");

            if (reactionTime < CHEAT_GUARD_MS) {
                Serial.println("[MEASURING] !! VARANJE — ispod 100ms!");

                lcd.clear();
                lcd.setCursor(0, 0);
                lcd.print(" VARANJE!!! ");
                lcd.setCursor(0, 1);
                lcd.print(" Prebrzo<100ms ");

                playBuzzer(200, 4);
                delay(1500);
                currentState = IDLE;
                break;
            }

            // Naknadna FFT/LDA provjera?
            lcd.clear();
            lcd.setCursor(0, 0);
            lcd.print(" Analiza zvuka..");
            lcd.setCursor(0, 1);
            lcd.print(" Molim pricekaj ");

            const char* soundType = classifyLastSound();

            Serial.print("[MEASURING] Klasifikacija: ");
            Serial.println(soundType);

            if (strcmp(soundType, "Pljesak") == 0) {
                currentState = RESULT;
            } else {
                lcd.clear();
                lcd.setCursor(0, 0);
                lcd.print(" NIJE PLJESAK! ");
                lcd.setCursor(0, 1);
                lcd.print(" Cuo se: ");
                lcd.print(soundType);

                playBuzzer(180, 2);
                delay(1800);
                currentState = IDLE;
            }
        }
        break;
    }

    // REZULTAT
    case RESULT: {
        newRecord = updateLeaderboard((int)reactionTime);

        const char* ocjena;
        if (reactionTime < 200) ocjena = "IZVANREDNO!";
        else if (reactionTime < 350) ocjena = "ODLICNO!";
        else if (reactionTime < 550) ocjena = "DOBRO.";
        else ocjena = "LOSE.";

        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print(ocjena);
        lcd.setCursor(0, 1);
        lcd.print(reactionTime);
        lcd.print(" ms");
        if (newRecord) {
            lcd.setCursor(8, 1);
            lcd.print("* REKORD!");
        } else {
            lcd.setCursor(8, 1);
            lcd.print("Rek:");
            lcd.print(leaderboard[0]);
        }

        Serial.println();
        Serial.print(" REZULTAT : ");
        Serial.print(reactionTime);
        Serial.println(" ms");
        Serial.print(" Ocjena : ");
        Serial.println(ocjena);
        if (newRecord) {
            Serial.println(" *** NOVI REKORD! ***");
            playBuzzer(1500, 3);
        } else {
            Serial.print(" Rekord : ");
            Serial.print(leaderboard[0]);
            Serial.println(" ms");
        }

        delay(3000);
        currentState = SHOW_LEADERBOARD;
        break;
    }

    // Leaderboard
    case SHOW_LEADERBOARD: {
        Serial.println();
        Serial.println("-------- TOP 3 --------");

        for (int i = 0; i < LB_SIZE; i++) {
            lcd.clear();
            lcd.setCursor(0, 0);
            lcd.print("=== TOP ");
            lcd.print(i + 1);
            lcd.print(" === ");
            lcd.setCursor(0, 1);

            Serial.print(" ");
            Serial.print(i + 1);
            Serial.print(". ");

            if (leaderboard[i] >= 9999) {
                lcd.print(" --- ");
                Serial.println("---");
            } else {
                lcd.print(" ");
                lcd.print(leaderboard[i]);
                lcd.print(" ms ");
                Serial.print(leaderboard[i]);
                Serial.println(" ms");
            }
            delay(1500);
        }

        Serial.println("-----------------------");
        Serial.println();
        delay(500);
        currentState = IDLE;
        break;
    }
    }
}


//  KALIBRACIJA ŠUMA
int calibrateNoise() {
    const int CAL_DURATION_MS = 1000;  
    const int NUM_WINDOWS = CAL_DURATION_MS / SAMPLE_WINDOW_MS;
    int p2pReadings[NUM_WINDOWS];

    for (int w = 0; w < NUM_WINDOWS; w++) {
        unsigned long t0 = millis();
        unsigned int maxV = 0;
        unsigned int minV = 4095;
        while (millis() - t0 < SAMPLE_WINDOW_MS) {
            int s = readMicAveraged();
            if ((unsigned int)s > maxV) maxV = s;
            if ((unsigned int)s < minV) minV = s;
        }
        p2pReadings[w] = maxV - minV;
    }

    // Sortiranje
    for (int i = 1; i < NUM_WINDOWS; i++) {
        int key = p2pReadings[i];
        int j = i - 1;
        while (j >= 0 && p2pReadings[j] > key) {
            p2pReadings[j + 1] = p2pReadings[j];
            j--;
        }
        p2pReadings[j + 1] = key;
    }

    // Medijan 
    int medianNoise = p2pReadings[NUM_WINDOWS / 2];

    int thresh = (int)(medianNoise * NOISE_MULTIPLIER);
    thresh = max(thresh, MIN_THRESHOLD);
    thresh = min(thresh, MAX_THRESHOLD);
    return thresh;
}

const int MIC_OVERSAMPLE = 4;

int readMicAveraged() {
    long sum = 0;
    for (int i = 0; i < MIC_OVERSAMPLE; i++) sum += analogRead(MIC_PIN);
    return (int)(sum / MIC_OVERSAMPLE);
}

void resetRingBuffer() {
    float baseline = ((float)readMicAveraged() - 2048.0f) / 2048.0f;
    for (int i = 0; i < CAPTURE_SAMPLES; i++) ringBuffer[i] = baseline;
    ringIndex = 0;
    lastMicSampleTime = micros();
}

bool sampleMicAndDetectBurst() {
    const unsigned long SAMPLE_INTERVAL_US = 1000000UL / CAPTURE_SAMPLE_RATE_HZ;
    unsigned long now = micros();
    if (now - lastMicSampleTime < SAMPLE_INTERVAL_US) return false;
    lastMicSampleTime = now;

    float raw = ((float)readMicAveraged() - 2048.0f) / 2048.0f;
    ringBuffer[ringIndex] = raw;
    ringIndex = (ringIndex + 1) % CAPTURE_SAMPLES;

    const int DETECT_WINDOW_SAMPLES = (CAPTURE_SAMPLE_RATE_HZ * SAMPLE_WINDOW_MS) / 1000;
    float maxV = -1e9f, minV = 1e9f;
    for (int k = 0; k < DETECT_WINDOW_SAMPLES; k++) {
        int idx = (ringIndex - 1 - k + CAPTURE_SAMPLES) % CAPTURE_SAMPLES;
        float v = ringBuffer[idx];
        if (v > maxV) maxV = v;
        if (v < minV) minV = v;
    }
    float p2pRaw = (maxV - minV) * 2048.0f; 

    return (p2pRaw > dynamicThreshold);
}

//  SNIMAK TRENUTNOG SADRZAJA RING BUFFERA 

void snapshotRingBuffer(float* out) {
    for (int i = 0; i < CAPTURE_SAMPLES; i++) {
        int idx = (ringIndex + i) % CAPTURE_SAMPLES; // najstariji uzorak prvi
        out[i] = ringBuffer[idx];
    }

    // Uklanjanje DC offseta 
    float avg = 0;
    for (int i = 0; i < CAPTURE_SAMPLES; i++) avg += out[i];
    avg /= CAPTURE_SAMPLES;
    for (int i = 0; i < CAPTURE_SAMPLES; i++) out[i] -= avg;
}


const char* classifyLastSound() {
    static float snippet[CAPTURE_SAMPLES];
    snapshotRingBuffer(snippet);

    
    float peakMin = 1e9f, peakMax = -1e9f;
    for (int i = 0; i < CAPTURE_SAMPLES; i++) {
        if (snippet[i] > peakMax) peakMax = snippet[i];
        if (snippet[i] < peakMin) peakMin = snippet[i];
    }
    float signalSwingRaw = (peakMax - peakMin) * 2048.0f;

    float zm, zv, em, ev, cm, cv, vm, vv;
    inputProc.ExtractFeatures(snippet, CAPTURE_SAMPLES, fft, zm, zv, em, ev, cm, cv, vm, vv);

    static NewSample sample;
    sample.AddFeatures(zm, zv, em, ev, cm, cv, vm, vv);
    sample.LDA();
    const char* result = sample.Classify(ev, zm);

    Serial.print("[SIGNAL] iskoristeni ADC raspon (od ~4096): ");
    Serial.println(signalSwingRaw, 0);

    Serial.print("[RAW] zm=");
    Serial.print(zm, 6);
    Serial.print(" zv=");
    Serial.print(zv, 6);
    Serial.print(" em=");
    Serial.print(em, 6);
    Serial.print(" ev=");
    Serial.print(ev, 6);
    Serial.print(" cm=");
    Serial.print(cm, 4);
    Serial.print(" cv=");
    Serial.print(cv, 4);
    Serial.print(" vm=");
    Serial.print(vm, 4);
    Serial.print(" vv=");
    Serial.println(vv, 4);

    Serial.print("[EM] energija=");
    Serial.print(sample.em_value, 4);
    Serial.print(" (prag=");
    Serial.print(EM_THRESHOLD, 2);
    Serial.print(")  -> ");
    Serial.println(result);

    return result;
}

//  BUZZER

void playTone(int pin, int freq, int durationMs) {
    long halfPeriod = 1000000L / freq / 2;
    long cycles = (long)freq * durationMs / 1000;
    for (long i = 0; i < cycles; i++) {
        digitalWrite(pin, HIGH);
        delayMicroseconds(halfPeriod);
        digitalWrite(pin, LOW);
        delayMicroseconds(halfPeriod);
    }
}

void playBuzzer(int freq, int n) {
    for (int i = 0; i < n; i++) {
        playTone(BUZZER_PIN, freq, 200);
        delay(280);
    }
    digitalWrite(BUZZER_PIN, LOW);
}

//  LEADERBOARD

bool updateLeaderboard(int t) {
    bool isRecord = false;
    for (int i = 0; i < LB_SIZE; i++) {
        if (t < leaderboard[i]) {
            for (int j = LB_SIZE - 1; j > i; j--)
                leaderboard[j] = leaderboard[j - 1];
            leaderboard[i] = t;
            if (i == 0) isRecord = true;
            break;
        }
    }
    return isRecord;
}
