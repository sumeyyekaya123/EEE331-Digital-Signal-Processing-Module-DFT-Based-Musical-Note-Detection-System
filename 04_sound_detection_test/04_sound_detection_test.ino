#include <math.h> // For the square root function

// Sampling parameters
const int mic_pin=A0; // Analog microphone input pin
const int adc_bits=12; // 12-bit ADC, values from 0 to 4095
const int fs=8000; // Number of samples per second
const unsigned long Ts=1000000UL/fs; // Time between two samples in microseconds
const int N=1024; // Total number of samples
const float delta_f=(float)fs/N; // Frequency bin spacing in Hz

// Sound detection parameter
const float sound_threshold=3.0; // Initial sound threshold for testing

// Signal variables
uint16_t x[N]; // Store the raw microphone samples
float x_dc_removed[N]; // Store the samples after DC removal
float x_mean; // Average value of all samples
float signal_power; // Average power of the sample block
float rms; // RMS value of the signal
bool sound_detected; // True if sound is detected

// Read the analog microphone signal
uint16_t analog_mic_read(){
  return analogRead(mic_pin); // Read the ADC value from A0
}

// Take N samples at Ts intervals
void sampling(){
  unsigned long start_time=micros(); // Starting time of sampling
  unsigned long time_for_next_sample=0; // Time of the next sample
  unsigned long micro_sec_time; // Time passed since the start

  // Repeat until N samples are taken
  for(int n=0;n<N;n++){
    // Wait until the next sampling time
    do{
      micro_sec_time=micros()-start_time;
    }while(micro_sec_time<time_for_next_sample);

    x[n]=analog_mic_read(); // Read and save the sample
    time_for_next_sample+=Ts; // Set the next sampling time
  }
}

// Remove the DC component from the signal
void dc_removal(){
  float sum=0; // Start the sum from zero

  // Add all the samples together
  for(int n=0;n<N;n++){
    sum+=x[n];
  }

  // Divide the sum by the number of samples
  x_mean=sum/N;

  // Subtract the mean from each sample
  // This centers the signal around zero
  for(int n=0;n<N;n++){
    x_dc_removed[n]=x[n]-x_mean;
  }
}

// Check if there is sound
void sound_detection(){
  float sum_of_squares=0; // Start the sum from zero

  // Square each sample and add them together
  for(int n=0;n<N;n++){
    sum_of_squares+=x_dc_removed[n]*x_dc_removed[n];
  }

  // Calculate the average power of the sample block
  signal_power=sum_of_squares/N;

  // Take the square root to find the RMS value
  rms=sqrt(signal_power);

  // Compare the RMS value with the threshold
  if(rms>=sound_threshold){
    sound_detected=true; // Sound is detected
  }
  else{
    sound_detected=false; // Sound is not detected
  }
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
  analogReadResolution(adc_bits); // Set the ADC resolution to 12 bits
}

// Repeat the test
void loop(){
  sampling(); // Collect the microphone samples
  dc_removal(); // Remove the DC component
  sound_detection(); // Check if there is sound

  // Print the calculated power and RMS value
  Serial.print("Signal Power: ");
  Serial.println(signal_power,3);

  Serial.print("RMS: ");
  Serial.println(rms,3);

  // Print the sound detection result
  if(sound_detected){
    Serial.println("Sound Detected");
  }
  else{
    Serial.println("No Sound");
  }

  Serial.println("--------------------");
  delay(1000); // Wait 1 second before the next test
}