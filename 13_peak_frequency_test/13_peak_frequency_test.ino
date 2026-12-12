#include <math.h> // For sine, cosine and square root

// Sampling parameters
const int mic_pin=A0; // Analog microphone input pin
const int adc_bits=12; // ADC resolution
const int fs=8000; // Sampling frequency in Hz
const unsigned long Ts=1000000UL/fs; // Sampling period in microseconds
const int N=1024; // Number of samples used for DFT
const float delta_f=(float)fs/N; // Frequency bin spacing in Hz
const int num_bins=N/2+1; // Bins from zero to Nyquist frequency

// Sound detection parameter
const float sound_threshold=3.0; // Initial sound threshold

// FIR filter parameters
const float fc=2200.0; // Cutoff frequency in Hz
const int M=49; // Number of filter taps
const int filter_order=M-1; // Order of the FIR filter
const int center_index=filter_order/2; // Filter delay in samples
const float omega_c=2*PI*fc/fs; // Normalized cutoff frequency
const int input_length=N+filter_order; // Include extra filter samples

// Test signal parameter
const float test_amplitude=10.0; // Amplitude of the test signal

// Plotter parameter
const int plot_points=50; // Number of points in the plotter

// Signal variables
float x_dc_removed[input_length]; // Store the input signal
float y_filtered[N]; // Store the filtered signal
float h[M]; // Store the FIR filter coefficients
float x_mean; // Average value of the input samples
float signal_power; // Average power of the signal
float rms; // RMS value of the signal
bool sound_detected; // True if sound is detected

// Lookup tables
float cos_table[N]; // Store cosine values
float sin_table[N]; // Store sine values

// Spectrum variables
float group_magnitude[plot_points]; // Store the largest value in each group

// Peak detection variables
int peak_bin; // Bin with the highest magnitude
float peak_magnitude; // Highest magnitude value
float peak_frequency; // Frequency of the highest peak
unsigned long dft_time; // DFT calculation time in microseconds

// Calculate sine and cosine values only once
void create_lookup_tables(){
  for(int n=0;n<N;n++){
    float angle=2*PI*n/N;
    cos_table[n]=cosf(angle);
    sin_table[n]=sinf(angle);
  }
}

// Calculate the FIR filter coefficients
void design_fir_filter(){
  float coefficient_sum=0;

  for(int n=0;n<M;n++){
    int shifted_index=n-center_index;
    float ideal_value;

    // Calculate the center value separately
    // This prevents division by zero
    if(shifted_index==0){
      ideal_value=omega_c/PI;
    }
    else{
      ideal_value=sinf(omega_c*shifted_index)/(PI*shifted_index);
    }

    // Calculate the Hamming window value
    float window_value=0.54-0.46*cosf(2*PI*n/filter_order);

    // Multiply the ideal response by the window
    h[n]=ideal_value*window_value;

    // Add the coefficient to the sum
    coefficient_sum+=h[n];
  }

  // Normalize the coefficients for a DC gain of one
  for(int n=0;n<M;n++){
    h[n]=h[n]/coefficient_sum;
  }
}

// Read the analog microphone signal
uint16_t analog_mic_read(){
  return analogRead(mic_pin);
}

// Collect the microphone samples
void sampling(){
  unsigned long start_time=micros();
  unsigned long time_for_next_sample=0;
  unsigned long micro_sec_time;

  for(int n=0;n<input_length;n++){

    // Wait until the next sampling time
    do{
      micro_sec_time=micros()-start_time;
    }while(micro_sec_time<time_for_next_sample);

    // Read and save the microphone sample
    x_dc_removed[n]=analog_mic_read();

    // Set the next sampling time
    time_for_next_sample+=Ts;
  }
}

// Remove the DC component
void dc_removal(){
  float sum=0;

  // Add all input samples
  for(int n=0;n<input_length;n++){
    sum+=x_dc_removed[n];
  }

  // Calculate the average value
  x_mean=sum/input_length;

  // Center the signal around zero
  for(int n=0;n<input_length;n++){
    x_dc_removed[n]-=x_mean;
  }
}

// Check if there is sound
void sound_detection(){
  float sum_of_squares=0;

  // Calculate the sum of squared samples
  for(int n=0;n<N;n++){
    float sample=x_dc_removed[n+center_index];
    sum_of_squares+=sample*sample;
  }

  // Calculate the average power and RMS
  signal_power=sum_of_squares/N;
  rms=sqrt(signal_power);

  // Compare RMS with the sound threshold
  sound_detected=(rms>=sound_threshold);
}

// Calculate one output sample using linear convolution
float linear_convolution(const float input[],int input_size,
                         const float coefficients[],int taps,int n){
  float sum=0;

  for(int k=0;k<taps;k++){
    int input_index=n-k;

    // Samples outside the array are treated as zero
    if(input_index>=0 && input_index<input_size){
      sum+=coefficients[k]*input[input_index];
    }
  }

  return sum;
}

// Apply the FIR filter
void apply_fir_filter(){
  for(int n=0;n<N;n++){

    // Skip the first 48 output samples
    // This avoids the starting effect of the filter
    int output_index=n+filter_order;

    // Calculate and save the filtered sample
    y_filtered[n]=linear_convolution(
      x_dc_removed,input_length,h,M,output_index
    );
  }
}

// Apply the Hann window
void apply_hann_window(){
  for(int n=0;n<N;n++){

    // Calculate the periodic Hann window value
    float window_value=0.5-0.5*cos_table[n];

    // Multiply each sample by its window value
    y_filtered[n]*=window_value;
  }
}

// Calculate the DFT magnitude of one frequency bin
float dft_magnitude(int k){
  float real_sum=0;
  float imag_sum=0;
  int table_index=0;

  // Use all N samples
  for(int n=0;n<N;n++){

    // Calculate the real and imaginary parts
    real_sum+=y_filtered[n]*cos_table[table_index];
    imag_sum-=y_filtered[n]*sin_table[table_index];

    // Move to the next table value
    table_index+=k;

    // Keep the index inside the table
    if(table_index>=N){
      table_index-=N;
    }
  }

  // Calculate and return the magnitude
  return sqrt(real_sum*real_sum+imag_sum*imag_sum);
}

// Calculate the spectrum and find its highest peak
void find_peak_frequency(){
  peak_bin=1;
  peak_magnitude=0;

  // Divide the spectrum into 50 groups for plotting
  for(int i=0;i<plot_points;i++){
    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;

    float max_magnitude=0;

    // Calculate every frequency bin in the group
    for(int k=start_bin;k<end_bin;k++){

      // Calculate the DFT magnitude
      float magnitude=dft_magnitude(k);

      // Find the highest magnitude in the group
      if(magnitude>max_magnitude){
        max_magnitude=magnitude;
      }

      // Find the highest peak in the full spectrum
      // Ignore bin zero because it is the DC component
      if(k>0 && magnitude>peak_magnitude){
        peak_magnitude=magnitude;
        peak_bin=k;
      }
    }

    // Save the group magnitude for the plotter
    group_magnitude[i]=max_magnitude;
  }

  // Convert the peak bin number to frequency
  peak_frequency=peak_bin*delta_f;
}

// Process the input signal
void process_signal(){
  apply_fir_filter(); // Apply the FIR filter
  apply_hann_window(); // Apply the Hann window

  // Measure the DFT and peak search time
  unsigned long dft_start_time=micros();

  find_peak_frequency();

  dft_time=micros()-dft_start_time;
}

// Create a cosine signal with a known frequency
void generate_test_signal(float test_frequency){
  for(int n=0;n<input_length;n++){

    // Calculate the cosine signal
    x_dc_removed[n]=test_amplitude*
      cosf(2*PI*test_frequency*n/fs);
  }
}

// Print the frequency detection results
void print_results(){
  Serial.print("Peak Bin: ");
  Serial.println(peak_bin);

  Serial.print("Peak Frequency (Hz): ");
  Serial.println(peak_frequency,3);

  Serial.print("Peak Magnitude: ");
  Serial.println(peak_magnitude,3);

  Serial.print("DFT and Peak Search Time (ms): ");
  Serial.println(dft_time/1000.0,3);
}

// Test the algorithm with a known frequency
void mathematical_test(float test_frequency){
  generate_test_signal(test_frequency);
  process_signal();

  Serial.print("Test Frequency (Hz): ");
  Serial.println(test_frequency,3);

  print_results();

  // Calculate the difference from the reference frequency
  float frequency_error=peak_frequency-test_frequency;

  Serial.print("Frequency Error (Hz): ");
  Serial.println(frequency_error,3);

  Serial.println("--------------------");
}

// Send the spectrum to the Serial Plotter
void plot_spectrum(){
  for(int i=0;i<plot_points;i++){

    // Find the bin limits of the group
    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;

    float peak_marker=0;

    // Mark the group containing the selected peak
    if(peak_bin>=start_bin && peak_bin<end_bin){
      peak_marker=peak_magnitude;
    }

    // Send the spectrum and peak marker
    Serial.print("Magnitude_Spectrum:");
    Serial.print(group_magnitude[i],3);

    Serial.print("\t");

    Serial.print("Selected_Peak:");
    Serial.println(peak_marker,3);

    delay(20); // Send the points slowly
  }
}

// Initial settings
void setup(){
  Serial.begin(115200);
  analogReadResolution(adc_bits);

  design_fir_filter();
  create_lookup_tables();
}

// Wait for a test command
void loop(){
  if(Serial.available()>0){
    char command=Serial.read();

    // Mathematical tests - Serial Monitor
    if(command=='t'){
      mathematical_test(500.0);
      mathematical_test(440.0);
      mathematical_test(174.61);
      mathematical_test(1046.5);
    }

    // Mathematical spectrum - Serial Plotter
    if(command=='p'){
      generate_test_signal(440.0);
      process_signal();
      plot_spectrum();
    }

    // Microphone tests
    if(command=='m' || command=='g'){
      sampling();
      dc_removal();
      sound_detection();

      // Process the signal only if sound is detected
      if(sound_detected){
        process_signal();

        // Numerical results - Serial Monitor
        if(command=='m'){
          Serial.print("RMS: ");
          Serial.println(rms,3);
          print_results();
          Serial.println("--------------------");
        }

        // Frequency spectrum - Serial Plotter
        if(command=='g'){
          plot_spectrum();
        }
      }
      else{
        if(command=='m'){
          Serial.println("No Sound");
        }
      }
    }
  }
}