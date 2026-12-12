
// Sampling parameters
const int mic_pin=A0; // Analog microphone input
const int adc_bits=12; // 12-bit ADC, values between 0 and 4095
const int fs=8000; // Sampling frequency in Hz
const unsigned long Ts=1000000UL/fs; // Sampling period in microseconds
const int N=1024; // Number of samples
const float delta_f=(float)fs/N; // Frequency bin spacing in Hz
uint16_t x[N]; // Raw microphone samples

// Read the analog microphone signal
uint16_t analog_mic_read(){
  return analogRead(mic_pin);
}

// Take N samples at Ts intervals
void sampling(){
  unsigned long start_time=micros();
  unsigned long time_for_next_sample=0;
  unsigned long micro_sec_time;
  for(int n=0;n<N;n++){
    // Wait until the next sampling time
    do{
      micro_sec_time=micros()-start_time;
    }while(micro_sec_time<time_for_next_sample);
    x[n]=analog_mic_read();
    time_for_next_sample+=Ts;
  }
}

void setup(){
  Serial.begin(115200); // Serial communication for testing
  analogReadResolution(adc_bits); // Set ADC resolution to 12 bits
}

// Sampling test
void loop(){
  sampling();
  // Print samples after sampling to avoid affecting the sampling time
  for(int n=0;n<N;n++){
    Serial.println(x[n]);
  }
  delay(1000); // Wait 1 second before the next test
}
