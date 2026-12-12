// Sampling parameters
const int mic_pin=A0; // Microphone input pin
const int adc_bits=12; // ADC resolution
const int fs=8000; // Sampling frequency in Hz
const unsigned long Ts=1000000UL/fs; // Sampling period in microseconds
const int N=1024; // Number of samples
const float delta_f=(float)fs/N; // Frequency bin spacing in Hz

uint16_t x[N]; // Raw microphone samples
unsigned long sample_time[N]; // Sampling times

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
    sample_time[n]=micro_sec_time; // Save the sampling time
    x[n]=analog_mic_read(); // Save the sample
    time_for_next_sample+=Ts;
  }
}

// Check the sampling timing
void sampling_timing_test(){
  // Find the time between the first and last samples
  unsigned long total_time=sample_time[N-1]-sample_time[0];
  float actual_Ts=(float)total_time/(N-1); // Average sampling period
  float actual_fs=1000000.0/actual_Ts; // Average sampling frequency

  // Find the minimum and maximum sampling intervals
  unsigned long min_interval=sample_time[1]-sample_time[0];
  unsigned long max_interval=min_interval;
  for(int n=1;n<N;n++){
    unsigned long sample_interval=sample_time[n]-sample_time[n-1];
    if(sample_interval<min_interval){
      min_interval=sample_interval;
    }
    if(sample_interval>max_interval){
      max_interval=sample_interval;
    }
  }

  // Print the test results
  Serial.println("Sampling Timing Test");
  Serial.print("Total time (us): ");
  Serial.println(total_time);
  Serial.print("Actual Ts (us): ");
  Serial.println(actual_Ts,3);
  Serial.print("Actual fs (Hz): ");
  Serial.println(actual_fs,3);
  Serial.print("Minimum interval (us): ");
  Serial.println(min_interval);
  Serial.print("Maximum interval (us): ");
  Serial.println(max_interval);
  Serial.println("--------------------");
}

void setup(){
  Serial.begin(115200); // Start serial communication
  analogReadResolution(adc_bits); // Set ADC resolution
}

void loop(){
  sampling();
  sampling_timing_test();
  delay(1000); // Wait 1 second before the next test
}