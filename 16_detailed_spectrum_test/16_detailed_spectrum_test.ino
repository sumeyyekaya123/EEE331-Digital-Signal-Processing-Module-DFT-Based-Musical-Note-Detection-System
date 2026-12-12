#include <math.h> // For sine, cosine and square root

// Sampling parameters
const int mic_pin=A0; // Analog microphone input pin
const int adc_bits=12; // ADC resolution
const int fs=8000; // Sampling frequency in Hz
const unsigned long Ts=1000000UL/fs; // Sampling period
const int N=1024; // Number of DFT samples
const float delta_f=(float)fs/N; // Frequency bin spacing
const int num_bins=N/2+1; // Positive frequency bins

// Sound detection parameter
const float sound_threshold=3.0;

// FIR filter parameters
const float fc=2200.0; // Cutoff frequency in Hz
const int M=49; // Number of filter taps
const int filter_order=M-1; // Filter order
const int center_index=filter_order/2; // Filter delay
const float omega_c=2*PI*fc/fs; // Normalized cutoff frequency
const int input_length=N+filter_order; // Total input samples

// Spectrum analysis parameters
const int plot_points=50;
const float display_ratio=0.01; // Print peaks above 1% of the maximum

// Signal variables
float x_dc_removed[input_length];
float y_filtered[N];
float h[M];
float x_mean;
float signal_power;
float rms;
bool sound_detected;
bool capture_valid=false;

// Cosine lookup table
float cos_table[N];

// Magnitude spectrum arrays
float magnitude_before[num_bins];
float magnitude_after[num_bins];

// Calculate cosine values only once
void create_lookup_table(){
  for(int n=0;n<N;n++){
    float angle=2*PI*n/N;
    cos_table[n]=cosf(angle);
  }
}

// Calculate the FIR filter coefficients
void design_fir_filter(){
  float coefficient_sum=0;

  for(int n=0;n<M;n++){
    int shifted_index=n-center_index;
    float ideal_value;

    // Calculate the center coefficient separately
    if(shifted_index==0){
      ideal_value=omega_c/PI;
    }
    else{
      ideal_value=sinf(omega_c*shifted_index)/
        (PI*shifted_index);
    }

    // Calculate the Hamming window
    float window_value=0.54-0.46*
      cosf(2*PI*n/filter_order);

    h[n]=ideal_value*window_value;
    coefficient_sum+=h[n];
  }

  // Normalize the filter coefficients
  for(int n=0;n<M;n++){
    h[n]=h[n]/coefficient_sum;
  }
}

// Read the microphone signal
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

    x_dc_removed[n]=analog_mic_read();
    time_for_next_sample+=Ts;
  }
}

// Remove the DC component
void dc_removal(){
  float sum=0;

  for(int n=0;n<input_length;n++){
    sum+=x_dc_removed[n];
  }

  // Calculate the average value
  x_mean=sum/input_length;

  for(int n=0;n<input_length;n++){
    x_dc_removed[n]-=x_mean;
  }
}

// Check if there is sound
void sound_detection(){
  float sum_of_squares=0;

  for(int n=0;n<N;n++){
    float sample=x_dc_removed[n+center_index];
    sum_of_squares+=sample*sample;
  }

  signal_power=sum_of_squares/N;
  rms=sqrt(signal_power);

  sound_detected=(rms>=sound_threshold);
}

// Calculate one output sample using linear convolution
float linear_convolution(const float input[],
                         int input_size,
                         const float coefficients[],
                         int taps,int n){
  float sum=0;

  for(int k=0;k<taps;k++){
    int input_index=n-k;

    if(input_index>=0 && input_index<input_size){
      sum+=coefficients[k]*input[input_index];
    }
  }

  return sum;
}

// Apply the FIR filter
void apply_fir_filter(){
  for(int n=0;n<N;n++){

    // Skip the initial filter samples
    int output_index=n+filter_order;

    y_filtered[n]=linear_convolution(
      x_dc_removed,input_length,h,M,output_index
    );
  }
}

// Calculate the DFT magnitude of one frequency bin
float dft_magnitude(const float signal[],int k){
  float real_sum=0;
  float imag_sum=0;
  int table_index=0;

  for(int n=0;n<N;n++){

    // Apply the Hann window
    float window_value=0.5-0.5*cos_table[n];
    float windowed_sample=signal[n]*window_value;

    // Obtain sine from the cosine table
    // sin(theta)=cos(theta-PI/2)
    int sin_index=table_index+3*N/4;

    // Keep the sine index inside the table
    if(sin_index>=N){
      sin_index-=N;
    }

    // Calculate the real and imaginary parts
    real_sum+=windowed_sample*cos_table[table_index];
    imag_sum-=windowed_sample*cos_table[sin_index];

    // Move to the next table value
    table_index+=k;

    if(table_index>=N){
      table_index-=N;
    }
  }

  // Calculate the magnitude
  return sqrt(real_sum*real_sum+imag_sum*imag_sum);
}

// Calculate both magnitude spectra
void calculate_spectra(){
  for(int k=0;k<num_bins;k++){

    // Use aligned samples before filtering
    magnitude_before[k]=dft_magnitude(
      x_dc_removed+center_index,k
    );

    // Calculate the spectrum after filtering
    magnitude_after[k]=dft_magnitude(y_filtered,k);
  }
}

// Find the bin with the highest magnitude
int find_maximum_bin(const float spectrum[]){
  int maximum_bin=1;

  for(int k=2;k<num_bins;k++){
    if(spectrum[k]>spectrum[maximum_bin]){
      maximum_bin=k;
    }
  }

  return maximum_bin;
}

// Print the significant peaks of a spectrum
void print_peaks(const float spectrum[]){
  int maximum_bin=find_maximum_bin(spectrum);
  float maximum_magnitude=spectrum[maximum_bin];

  // Calculate the minimum magnitude for printing
  float display_limit=display_ratio*maximum_magnitude;

  Serial.print("Maximum Frequency (Hz): ");
  Serial.println(maximum_bin*delta_f,3);

  Serial.print("Maximum Magnitude: ");
  Serial.println(maximum_magnitude,3);

  Serial.println("Bin | Frequency (Hz) | Magnitude");

  for(int k=1;k<num_bins-1;k++){

    // Check if the magnitude is a local peak
    if(spectrum[k]>spectrum[k-1] &&
       spectrum[k]>=spectrum[k+1] &&
       spectrum[k]>=display_limit){

      Serial.print(k);
      Serial.print(" | ");
      Serial.print(k*delta_f,3);
      Serial.print(" | ");
      Serial.println(spectrum[k],3);
    }
  }

  // Check the Nyquist bin separately
  if(spectrum[num_bins-1]>spectrum[num_bins-2] &&
     spectrum[num_bins-1]>=display_limit){

    Serial.print(num_bins-1);
    Serial.print(" | ");
    Serial.print((num_bins-1)*delta_f,3);
    Serial.print(" | ");
    Serial.println(spectrum[num_bins-1],3);
  }
}

// Capture and process a microphone signal
void capture_microphone(){
  capture_valid=false;

  sampling();
  dc_removal();
  sound_detection();

  if(sound_detected){
    apply_fir_filter();
    calculate_spectra();
    capture_valid=true;
  }
}

// Print the main spectrum peaks
void print_results(){
  Serial.print("RMS: ");
  Serial.println(rms,3);

  if(!capture_valid){
    Serial.println("No Sound");
    return;
  }

  Serial.println("--------------------");
  Serial.println("Before Filtering");
  print_peaks(magnitude_before);

  Serial.println("--------------------");
  Serial.println("After Filtering");
  print_peaks(magnitude_after);

  Serial.println("--------------------");
}

// Print every frequency bin
void print_full_spectrum(){

  if(!capture_valid){
    Serial.println("No Recording");
    return;
  }

  Serial.println("Bin,Frequency_Hz,Before,After");

  for(int k=0;k<num_bins;k++){
    Serial.print(k);
    Serial.print(",");
    Serial.print(k*delta_f,3);
    Serial.print(",");
    Serial.print(magnitude_before[k],3);
    Serial.print(",");
    Serial.println(magnitude_after[k],3);
  }
}

// Plot both magnitude spectra
void plot_spectra(){
  for(int i=0;i<plot_points;i++){

    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;

    float max_before=0;
    float max_after=0;

    // Find the maximum magnitude in each group
    for(int k=start_bin;k<end_bin;k++){
      if(magnitude_before[k]>max_before){
        max_before=magnitude_before[k];
      }

      if(magnitude_after[k]>max_after){
        max_after=magnitude_after[k];
      }
    }

    Serial.print("Spectrum_Before:");
    Serial.print(max_before,3);
    Serial.print("\t");
    Serial.print("Spectrum_After:");
    Serial.println(max_after,3);

    delay(20);
  }
}

// Initial settings
void setup(){
  Serial.begin(115200);
  analogReadResolution(adc_bits);

  design_fir_filter();
  create_lookup_table();
}

// Wait for a test command
void loop(){
  if(Serial.available()>0){
    char command=Serial.read();

    // Capture a new signal and print the main peaks
    if(command=='m'){
      capture_microphone();
      print_results();
    }

    // Print the peaks of the saved recording
    if(command=='r'){
      print_results();
    }

    // Print all 513 frequency bins
    if(command=='s'){
      print_full_spectrum();
    }

    // Plot the saved spectra
    if(command=='g'){
      if(capture_valid){
        plot_spectra();
      }
    }
  }
}