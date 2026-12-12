#include <math.h> // For sine, cosine and square root

// Sampling parameters
const int mic_pin=A0; // Analog microphone input pin
const int adc_bits=12; // 12-bit ADC resolution
const int fs=8000; // Number of samples per second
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

// Extra samples for FIR filtering
const int input_length=N+filter_order; // Total number of input samples

// Plotter parameters
const int plot_points=50; // Number of points in the plotter
const float high_band_start=2600.0; // Start of the comparison band

// Signal variables
float x_dc_removed[input_length]; // Store raw samples, then remove DC
float y_filtered[N]; // Store the filtered signal
float h[M]; // Store the FIR filter coefficients
float x_mean; // Average value of the input samples
float signal_power; // Average power of the input signal
float rms; // RMS value of the input signal
bool sound_detected=false; // True if sound is detected
bool capture_valid=false; // True if a sound recording is ready
unsigned long fir_time; // FIR calculation time in microseconds

// Lookup tables
float cos_table[N]; // Store cosine values
float sin_table[N]; // Store sine values

// Calculate sine and cosine values only once
void create_lookup_tables(){
  for(int n=0;n<N;n++){
    float angle=2*PI*n/N; // Calculate the angle in radians
    cos_table[n]=cosf(angle); // Save the cosine value
    sin_table[n]=sinf(angle); // Save the sine value
  }
}

// Calculate the FIR filter coefficients
void design_fir_filter(){
  float coefficient_sum=0; // Start the sum from zero

  // Calculate each filter coefficient
  for(int n=0;n<M;n++){
    int shifted_index=n-center_index; // Shift the center
    float ideal_value; // Ideal impulse response value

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
  return analogRead(mic_pin); // Read the ADC value from A0
}

// Collect the microphone samples
void sampling(){
  unsigned long start_time=micros(); // Starting time of sampling
  unsigned long time_for_next_sample=0; // Time of the next sample
  unsigned long micro_sec_time; // Time passed since the start

  // Take all samples, including the extra filter samples
  for(int n=0;n<input_length;n++){

    // Wait until the next sampling time
    do{
      micro_sec_time=micros()-start_time;
    }while(micro_sec_time<time_for_next_sample);

    // Save the raw microphone sample
    x_dc_removed[n]=analog_mic_read();

    // Set the next sampling time
    time_for_next_sample+=Ts;
  }
}

// Remove the DC component from the signal
void dc_removal(){
  float sum=0; // Start the sum from zero

  // Add all the samples together
  for(int n=0;n<input_length;n++){
    sum+=x_dc_removed[n];
  }

  // Calculate the average value
  x_mean=sum/input_length;

  // Subtract the mean from each sample
  // Use the same array to save RAM
  for(int n=0;n<input_length;n++){
    x_dc_removed[n]-=x_mean;
  }
}

// Check if there is sound
void sound_detection(){
  float sum_of_squares=0; // Start the sum from zero

  // Use the N samples selected for comparison
  for(int n=0;n<N;n++){
    float sample=x_dc_removed[n+center_index];

    // Square each sample and add them together
    sum_of_squares+=sample*sample;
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

// Calculate one output sample using linear convolution
float linear_convolution(const float input[],int input_size,
                         const float coefficients[],int taps,int n){
  float sum=0; // Start the convolution sum from zero

  // Use all filter coefficients
  for(int k=0;k<taps;k++){
    int input_index=n-k; // Find the input sample index

    // Samples outside the array are treated as zero
    if(input_index>=0 && input_index<input_size){

      // Multiply the input sample by the coefficient
      // Add the result to the convolution sum
      sum+=coefficients[k]*input[input_index];
    }
  }

  return sum; // Return the output sample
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

// Collect and prepare a new microphone signal
void capture_signal(){
  capture_valid=false; // Clear the previous recording status

  sampling(); // Collect the microphone samples
  dc_removal(); // Remove the DC component
  sound_detection(); // Check if there is sound

  // Apply the filter only when sound is detected
  if(sound_detected){
    unsigned long fir_start_time=micros();

    apply_fir_filter();

    // Measure the FIR calculation time
    fir_time=micros()-fir_start_time;

    capture_valid=true; // The recording is ready
  }
}

// Use the saved recording or collect a new one
void prepare_signals(){
  if(!capture_valid){
    capture_signal();
  }
}

// Send the original and filtered signals to the plotter
void plot_time_signals(){

  // Select 50 samples from the middle of the signal
  int first_sample=N/2-plot_points/2;

  for(int i=0;i<plot_points;i++){
    int n=first_sample+i;

    // Compensate for the filter delay
    float original=x_dc_removed[n+center_index];

    // Send both signals on the same line
    Serial.print("Before_Filtering:");
    Serial.print(original,3);

    Serial.print("\t");

    Serial.print("After_Filtering:");
    Serial.println(y_filtered[n],3);

    delay(20); // Send the points slowly
  }
}

// Calculate the DFT magnitude of one frequency bin
float dft_magnitude(const float signal[],int k){
  float real_sum=0; // Start the real sum from zero
  float imag_sum=0; // Start the imaginary sum from zero
  int table_index=0; // Start from the first table value

  // Use all N samples
  for(int n=0;n<N;n++){

    // Calculate the Hann window value
    float window_value=0.5-0.5*cos_table[n];

    // Apply the window without changing the original array
    float windowed_sample=signal[n]*window_value;

    // Calculate the real and imaginary parts
    real_sum+=windowed_sample*cos_table[table_index];
    imag_sum-=windowed_sample*sin_table[table_index];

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

// Compare the spectra before and after filtering
void compare_spectra(bool plot_mode){
  float peak_before=0; // Highest magnitude before filtering
  float peak_after=0; // Highest magnitude after filtering

  int peak_bin_before=0; // Peak bin before filtering
  int peak_bin_after=0; // Peak bin after filtering

  float high_band_sum_before=0; // Sum of squared magnitudes
  float high_band_sum_after=0; // Sum of squared magnitudes

  // Divide the spectrum into 50 groups
  for(int i=0;i<plot_points;i++){
    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;

    float max_before=0; // Highest original magnitude in the group
    float max_after=0; // Highest filtered magnitude in the group

    // Calculate the DFT bins in each group
    for(int k=start_bin;k<end_bin;k++){

      // Calculate the original spectrum
      float before=dft_magnitude(
        x_dc_removed+center_index,k
      );

      // Calculate the filtered spectrum
      float after=dft_magnitude(y_filtered,k);

      // Find the highest magnitude in each group
      if(before>max_before){
        max_before=before;
      }

      if(after>max_after){
        max_after=after;
      }

      // Find the strongest frequency, excluding DC
      if(k>0 && before>peak_before){
        peak_before=before;
        peak_bin_before=k;
      }

      if(k>0 && after>peak_after){
        peak_after=after;
        peak_bin_after=k;
      }

      // Compare the high-frequency components
      if(k*delta_f>=high_band_start){
        high_band_sum_before+=before*before;
        high_band_sum_after+=after*after;
      }
    }

    // Send both spectra to the Serial Plotter
    if(plot_mode){
      Serial.print("Spectrum_Before:");
      Serial.print(max_before,3);

      Serial.print("\t");

      Serial.print("Spectrum_After:");
      Serial.println(max_after,3);

      delay(20); // Send the points slowly
    }
  }

  // Print numerical results in Serial Monitor
  if(!plot_mode){
    Serial.println("Microphone Filter Test");

    Serial.print("DC Mean: ");
    Serial.println(x_mean,3);

    Serial.print("RMS: ");
    Serial.println(rms,3);

    Serial.print("FIR Time (ms): ");
    Serial.println(fir_time/1000.0,3);

    Serial.print("Peak Frequency Before (Hz): ");
    Serial.println(peak_bin_before*delta_f,3);

    Serial.print("Peak Magnitude Before: ");
    Serial.println(peak_before,3);

    Serial.print("Peak Frequency After (Hz): ");
    Serial.println(peak_bin_after*delta_f,3);

    Serial.print("Peak Magnitude After: ");
    Serial.println(peak_after,3);

    Serial.print("High Band Sum Before: ");
    Serial.println(high_band_sum_before,6);

    Serial.print("High Band Sum After: ");
    Serial.println(high_band_sum_after,6);

    // Calculate the reduction in squared magnitudes
    if(high_band_sum_before>0){
      float reduction=100.0*
        (1.0-high_band_sum_after/high_band_sum_before);

      Serial.print("High Band Reduction (%): ");
      Serial.println(reduction,3);
    }

    Serial.println("--------------------");
  }
}

// Print the recording status
void print_capture_status(){
  Serial.print("RMS: ");
  Serial.println(rms,3);

  if(capture_valid){
    Serial.println("Sound Detected");
    Serial.println("Recording Ready");
  }
  else{
    Serial.println("No Sound");
  }
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
  analogReadResolution(adc_bits); // Set the ADC resolution
  design_fir_filter(); // Calculate the filter coefficients
  create_lookup_tables(); // Calculate the table values
}

// Wait for a test command
void loop(){
  if(Serial.available()>0){
    char command=Serial.read(); // Read the test command

    // Capture a new signal - Serial Monitor
    if(command=='m'){
      capture_signal();
      print_capture_status();
    }

    // Capture a new signal without printing
    if(command=='c'){
      capture_signal();
    }

    // Time domain comparison - Serial Plotter
    if(command=='p'){
      prepare_signals();

      if(capture_valid){
        plot_time_signals();
      }
    }

    // Frequency domain comparison - Serial Plotter
    if(command=='s'){
      prepare_signals();

      if(capture_valid){
        compare_spectra(true);
      }
    }

    // Numerical results - Serial Monitor
    if(command=='f'){
      prepare_signals();

      if(capture_valid){
        compare_spectra(false);
      }
      else{
        print_capture_status();
      }
    }
  }
}