#include <math.h> // For sine, cosine and square root

// Sampling parameters
const int mic_pin=A0; // Analog microphone input pin
const int adc_bits=12; // 12-bit ADC, values from 0 to 4095
const int fs=8000; // Number of samples per second
const unsigned long Ts=1000000UL/fs; // Time between two samples in microseconds
const int N=1024; // Total number of samples
const float delta_f=(float)fs/N; // Frequency bin spacing in Hz
const int num_bins=N/2+1; // Bins from zero to Nyquist frequency

// Sound detection parameter
const float sound_threshold=3.0; // Initial sound threshold

// Signal variables
uint16_t x[N]; // Store the raw microphone samples
float x_dc_removed[N]; // Store the samples after DC removal
float x_mean; // Average value of all samples
float signal_power; // Average power of the sample block
float rms; // RMS value of the signal
bool sound_detected; // True if sound is detected

// Lookup tables
float cos_table[N]; // Store cosine values
float sin_table[N]; // Store sine values

// DFT variables
float X_magnitude[num_bins]; // Store the magnitude values
// Real and imaginary parts are not stored in separate arrays
// This reduces RAM usage

// Peak detection variables
int peak_bin; // Bin with the highest magnitude
float peak_magnitude; // Highest magnitude value
float peak_frequency; // Frequency of the highest peak

// Calculate sine and cosine values only once
void create_lookup_tables(){
  for(int n=0;n<N;n++){
    float angle=2*PI*n/N; // Calculate the angle in radians
    cos_table[n]=cosf(angle); // Save the cosine value
    sin_table[n]=sinf(angle); // Save the sine value
  }
}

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

  // Calculate the average power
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

// Calculate the DFT manually using lookup tables
void manual_dft(){
  // Calculate each frequency bin
  for(int k=0;k<num_bins;k++){
    float real_sum=0; // Start the real sum from zero
    float imag_sum=0; // Start the imaginary sum from zero
    int table_index=0; // Start from the first table value

    // Use all samples for each frequency bin
    for(int n=0;n<N;n++){
      // Calculate the real part using the saved cosine
      real_sum+=x_dc_removed[n]*cos_table[table_index];

      // Calculate the imaginary part using the saved sine
      imag_sum-=x_dc_removed[n]*sin_table[table_index];

      // Move to the next table value
      table_index+=k;

      // Keep the index inside the table
      // Sine and cosine repeat every 2*pi
      if(table_index>=N){
        table_index-=N;
      }
    }

    // Calculate the magnitude from the real and imaginary parts
    // Save only the magnitude to use less RAM
    X_magnitude[k]=sqrt(real_sum*real_sum+imag_sum*imag_sum);
  }
}

// Find the highest peak in the spectrum
void find_peak(){
  // Start from bin 1 to ignore the DC component
  peak_bin=1;
  peak_magnitude=X_magnitude[1];

  // Compare the magnitude of each frequency bin
  for(int k=2;k<num_bins;k++){
    if(X_magnitude[k]>peak_magnitude){
      peak_magnitude=X_magnitude[k]; // Save the highest magnitude
      peak_bin=k; // Save its bin number
    }
  }

  // Convert the peak bin number to frequency
  peak_frequency=peak_bin*delta_f;
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
  analogReadResolution(adc_bits); // Set the ADC resolution to 12 bits
  create_lookup_tables(); // Calculate the table values once
}

// Repeat the test
void loop(){
  sampling(); // Collect the microphone samples
  dc_removal(); // Remove the DC component
  sound_detection(); // Check if there is sound

  Serial.print("RMS: ");
  Serial.println(rms,3);

  // Calculate the DFT only when sound is detected
  if(sound_detected){
    Serial.println("Sound Detected");

    // Measure the DFT calculation time
    unsigned long dft_start_time=micros();
    manual_dft();
    unsigned long dft_time=micros()-dft_start_time;

    find_peak(); // Find the strongest frequency

    // Print the peak results
    Serial.print("Peak Bin: ");
    Serial.println(peak_bin);

    Serial.print("Peak Frequency (Hz): ");
    Serial.println(peak_frequency,3);

    Serial.print("Peak Magnitude: ");
    Serial.println(peak_magnitude,3);

    // Convert microseconds to milliseconds
    Serial.print("DFT Time (ms): ");
    Serial.println(dft_time/1000.0,3);
  }
  else{
    Serial.println("No Sound"); // Skip the DFT calculation
  }

  Serial.println("--------------------");
  delay(1000); // Wait before the next test
}