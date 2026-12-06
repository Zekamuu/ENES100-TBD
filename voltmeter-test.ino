// Voltmeter test: reads the voltage on A5 once a second, takes a 5-sample
// vote, and prints the result to Serial Monitor (9600 baud).
// No motors, color sensor or Enes100 code is used.

#define PIN_VOLTMETER A5

// ========================= VOLTMETER SETTINGS ========================

const int VOLT_MIN          = 1;    // lowest possible answer (V)
const int VOLT_MAX          = 5;    // highest possible answer (V)
const int NUM_VOLT_VALUES   = VOLT_MAX - VOLT_MIN + 1;
const int NUM_VOLT_SAMPLES  = 5;    // votes per readVoltmeter() call
const int READS_PER_SAMPLE  = 4;    // analogRead()s averaged into each vote

// Arduino ADC reference voltage. Uno/Nano running on 5 V -> 5.0.
const float ADC_REF_VOLTS = 5.0;

// If you measure through a voltage divider, set this to the divider ratio
// (e.g. 10k/10k divider -> 2.0). Direct connection -> 1.0.
const float VOLT_SCALE = 1.0;

// A sample only votes if it is this close to a whole number. 3.48 V is
// almost halfway between 3 and 4, so it would be ignored rather than guessed.
// 0.5 = every sample votes.
const float MAX_ROUNDING_ERROR = 0.35;

// Function prototypes
float readVoltageSample();
int takeVoltageVote(float &roundingError);
int readVoltmeter();

// =====================================================================


void setup() {
  Serial.begin(9600);
  pinMode(PIN_VOLTMETER, INPUT);
  Serial.println("Voltmeter test starting...");
}


void loop() {
  int volts = readVoltmeter();

  Serial.print("RESULT: ");
  if (volts == 0) {
    Serial.println("UNKNOWN");
  } else {
    Serial.print(volts);
    Serial.println(" V");
  }
  Serial.println("-----");

  delay(1000);
}


// ============================= VOLTMETER =============================

// Averages READS_PER_SAMPLE analogRead()s and converts to volts.
float readVoltageSample() {
  long sum = 0;
  for (int i = 0; i < READS_PER_SAMPLE; i++) {
    sum += analogRead(PIN_VOLTMETER);
    delay(2);
  }
  float raw = (float)sum / READS_PER_SAMPLE;          // 0 - 1023
  return raw * (ADC_REF_VOLTS / 1023.0) * VOLT_SCALE;  // volts
}

// Takes ONE voltage sample and rounds it to the nearest whole volt.
// Returns 1-5, or 0 if the sample is out of range or too close to halfway
// between two values. roundingError receives |voltage - rounded value|.
int takeVoltageVote(float &roundingError) {
  float volts = readVoltageSample();
  int rounded = (int)(volts + 0.5);    // round to nearest integer
  roundingError = fabs(volts - rounded);

  Serial.print("  voltage= ");
  Serial.print(volts, 2);
  Serial.print(" V");

  if (rounded < VOLT_MIN || rounded > VOLT_MAX) {
    Serial.println("  -> out of range, ignored");
    return 0;
  }
  if (roundingError > MAX_ROUNDING_ERROR) {
    Serial.println("  -> too close to halfway, ignored");
    return 0;
  }

  Serial.print("  -> ");
  Serial.print(rounded);
  Serial.println(" V");
  return rounded;
}

// Takes NUM_VOLT_SAMPLES samples, lets each one vote, and returns the whole
// voltage (1-5) with the most votes, or 0 if no sample voted.
// Ties are broken by whichever value the samples sat closest to on average.
int readVoltmeter() {
  int votes[NUM_VOLT_VALUES] = { 0 };
  float errSum[NUM_VOLT_VALUES] = { 0 };

  Serial.println("Reading voltmeter...");

  for (int i = 0; i < NUM_VOLT_SAMPLES; i++) {
    float err;
    int v = takeVoltageVote(err);
    if (v != 0) {
      int idx = v - VOLT_MIN;
      votes[idx]++;
      errSum[idx] += err;
    }
    delay(20);
  }

  int best = -1;
  for (int i = 0; i < NUM_VOLT_VALUES; i++) {
    if (votes[i] == 0) continue;
    if (best == -1 ||
        votes[i] > votes[best] ||
        (votes[i] == votes[best] &&
         errSum[i] / votes[i] < errSum[best] / votes[best])) {
      best = i;
    }
  }

  Serial.print("Detected voltage: ");
  if (best == -1) {
    Serial.println("UNKNOWN");
    return 0;
  }
  Serial.print(best + VOLT_MIN);
  Serial.print(" V (");
  Serial.print(votes[best]);
  Serial.print("/");
  Serial.print(NUM_VOLT_SAMPLES);
  Serial.println(" samples)");

  return best + VOLT_MIN;
}

// =====================================================================
