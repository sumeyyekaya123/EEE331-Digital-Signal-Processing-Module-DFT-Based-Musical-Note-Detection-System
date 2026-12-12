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

// Plotter parameter
const int plot_points=50; // Number of points shown in the plotter

// Test signal parameters
const float f1=500.0; // First frequency in Hz
const float f2=1000.0; // Second frequency in Hz
const float amplitude1=10.0; // Amplitude of the first signal
const float amplitude2=5.0; // Amplitude of the second signal

// Signal variables
uint16_t x[N]; // Store the raw microphone samples
float x_dc_removed[N]; // Store the signal for DFT
float x_mean; // Average value of all samples
float signal_power; // Average power of the sample block
float rms; // RMS value of the signal
bool sound_detected; // True if sound is detected

// Lookup tables
float cos_table[N]; // Store cosine values
float sin_table[N]; // Store sine values

// DFT variables
float X_magnitude[num_bins]; // Store the magnitude of each bin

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

  // Calculate the mean value
  x_mean=sum/N;

  // Subtract the mean from each sample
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

  // Calculate the average power and RMS
  signal_power=sum_of_squares/N;
  rms=sqrt(signal_power);

  // Compare the RMS value with the threshold
  if(rms>=sound_threshold){
    sound_detected=true;
  }
  else{
    sound_detected=false;
  }
}

// Create a signal with two known frequencies
void generate_test_signal(){
  for(int n=0;n<N;n++){
    // Create a cosine signal and a sine signal
    float signal1=amplitude1*cosf(2*PI*f1*n/fs);
    float signal2=amplitude2*sinf(2*PI*f2*n/fs);

    // Add the two signals together
    // Use the same array to save RAM
    x_dc_removed[n]=signal1+signal2;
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
      // Calculate the real and imaginary parts
      real_sum+=x_dc_removed[n]*cos_table[table_index];
      imag_sum-=x_dc_removed[n]*sin_table[table_index];

      // Move to the next table value
      table_index+=k;

      // Keep the index inside the table
      if(table_index>=N){
        table_index-=N;
      }
    }

    // Calculate and save the magnitude
    X_magnitude[k]=sqrt(real_sum*real_sum+imag_sum*imag_sum);
  }
}

// Find the highest peak in the spectrum
void find_peak(){
  peak_bin=1; // Ignore the DC component
  peak_magnitude=X_magnitude[1];

  // Compare the magnitude of each frequency bin
  for(int k=2;k<num_bins;k++){
    if(X_magnitude[k]>peak_magnitude){
      peak_magnitude=X_magnitude[k];
      peak_bin=k;
    }
  }

  // Convert the bin number to frequency
  peak_frequency=peak_bin*delta_f;
}

// Print all frequency and magnitude values
void print_spectrum(){
  Serial.println("Bin,Frequency_Hz,Magnitude");

  // Send all spectrum values to the computer
  for(int k=0;k<num_bins;k++){
    Serial.print(k);
    Serial.print(",");
    Serial.print(k*delta_f,4);
    Serial.print(",");
    Serial.println(X_magnitude[k],3);
  }
}

// Send the spectrum to the Serial Plotter
void plot_spectrum(){
  // Divide the spectrum into 50 groups
  for(int i=0;i<plot_points;i++){
    int start_bin=i*num_bins/plot_points; // First bin in the group
    int end_bin=(i+1)*num_bins/plot_points; // End of the group

    float max_magnitude=0; // Highest magnitude in the group

    // Find the highest magnitude in each group
    for(int k=start_bin;k<end_bin;k++){
      if(X_magnitude[k]>max_magnitude){
        max_magnitude=X_magnitude[k];
      }
    }

    // Send the highest magnitude to the plotter
    Serial.print("Group_Max_Magnitude:");
    Serial.println(max_magnitude,3);
    delay(20); // Send the points slowly
  }
}

// Calculate the DFT and print the results
void spectrum_test(){
  // Measure the DFT calculation time
  unsigned long dft_start_time=micros();
  manual_dft();
  unsigned long dft_time=micros()-dft_start_time;

  find_peak(); // Find the strongest frequency

  Serial.print("Peak Frequency (Hz): ");
  Serial.println(peak_frequency,3);

  Serial.print("Peak Magnitude: ");
  Serial.println(peak_magnitude,3);

  Serial.print("DFT Time (ms): ");
  Serial.println(dft_time/1000.0,3);

  print_spectrum(); // Send the full spectrum
  Serial.println("End of Spectrum");
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
  analogReadResolution(adc_bits); // Set the ADC resolution
  create_lookup_tables(); // Calculate the table values once
}

// Wait for a test command
void loop(){
  if(Serial.available()>0){
    char command=Serial.read(); // Read the command

    // Mathematical signal - Serial Monitor
    if(command=='t'){
      Serial.println("Mathematical Signal Test");
      generate_test_signal();
      spectrum_test();
    }

    // Microphone signal - Serial Monitor
    if(command=='m'){
      Serial.println("Microphone Signal Test");
      sampling();
      dc_removal();
      sound_detection();

      Serial.print("RMS: ");
      Serial.println(rms,3);

      // Calculate the DFT if sound is detected
      if(sound_detected){
        spectrum_test();
      }
      else{
        Serial.println("No Sound");
      }
    }

    // Mathematical signal - Serial Plotter
    if(command=='p'){
      generate_test_signal(); // Create the test signal
      manual_dft(); // Calculate the DFT
      plot_spectrum(); // Send the spectrum to the plotter
    }

    // Microphone signal - Serial Plotter
    if(command=='g'){
      sampling(); // Collect the microphone samples
      dc_removal(); // Remove the DC component
      sound_detection(); // Check if there is sound

      // Draw the spectrum if sound is detected
      if(sound_detected){
        manual_dft();
        plot_spectrum();
      }
    }
  }
}