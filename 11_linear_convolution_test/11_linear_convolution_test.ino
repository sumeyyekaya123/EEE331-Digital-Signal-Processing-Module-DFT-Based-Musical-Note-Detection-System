#include <math.h> // For sine, cosine and square root

// Sampling parameters
const int fs=8000; // Sampling frequency in Hz
const int N=1024; // Number of samples used for DFT
const float delta_f=(float)fs/N; // Frequency bin spacing in Hz
const int num_bins=N/2+1; // Bins from zero to Nyquist frequency

// FIR filter parameters
const float fc=2200.0; // Cutoff frequency in Hz
const int M=49; // Number of filter taps
const int filter_order=M-1; // Order of the FIR filter
const int center_index=filter_order/2; // Filter delay in samples
const float omega_c=2*PI*fc/fs; // Normalized cutoff frequency

// Test signal parameters
const float low_frequency=500.0; // Frequency to pass
const float high_frequency=3000.0; // Frequency to reduce
const float test_amplitude=10.0; // Amplitude of each signal
const int input_length=N+filter_order; // Include extra samples for filtering

// Plotter parameters
const int plot_points=50; // Number of points in the plotter

// Signal variables
float x_test[input_length]; // Store the original signal
float y_filtered[N]; // Store the filtered signal
float h[M]; // Store the FIR filter coefficients

// Lookup tables
float cos_table[N]; // Store cosine values
float sin_table[N]; // Store sine values

// Calculate sine and cosine values only once
void create_lookup_tables(){
  for(int n=0;n<N;n++){
    float angle=2*PI*n/N; // Calculate the angle in radians
    cos_table[n]=cosf(angle);
    sin_table[n]=sinf(angle);
  }
}

// Calculate the FIR filter coefficients
void design_fir_filter(){
  float coefficient_sum=0; // Start the sum from zero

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

    // Add all filter coefficients
    coefficient_sum+=h[n];
  }

  // Normalize the coefficients for a DC gain of one
  for(int n=0;n<M;n++){
    h[n]=h[n]/coefficient_sum;
  }
}

// Calculate one output sample using linear convolution
float linear_convolution(const float input[],int input_size,
                         const float coefficients[],int taps,int n){
  float sum=0; // Start the convolution sum from zero

  // Use all filter coefficients
  for(int k=0;k<taps;k++){
    int input_index=n-k; // Find the input sample index

    // Check if the sample is inside the input array
    // Samples outside the array are treated as zero
    if(input_index>=0 && input_index<input_size){

      // Multiply the input sample by the coefficient
      // Add the result to the convolution sum
      sum+=coefficients[k]*input[input_index];
    }
  }

  return sum; // Return the output sample
}

// Test convolution with two small arrays
void small_convolution_test(){
  const int x_length=3; // Length of the input signal
  const int h_length=3; // Length of the impulse response
  const int y_length=x_length+h_length-1; // Output length

  float x_small[x_length]={1,2,3};
  float h_small[h_length]={-1,1,-1};

  // Expected results from manual calculation
  float expected[y_length]={-1,-1,-2,1,-3};
  bool test_passed=true;

  Serial.println("Linear Convolution Test");
  Serial.println("x[n] = {1, 2, 3}");
  Serial.println("h[n] = {-1, 1, -1}");

  Serial.print("Output Length: ");
  Serial.println(y_length);

  // Calculate all output samples
  for(int n=0;n<y_length;n++){
    float result=linear_convolution(
      x_small,x_length,h_small,h_length,n
    );

    Serial.print("y[");
    Serial.print(n);
    Serial.print("] = ");
    Serial.println(result,3);

    // Compare the result with the expected value
    if(fabsf(result-expected[n])>0.0001){
      test_passed=false;
    }
  }

  // Print the final test result
  if(test_passed){
    Serial.println("Test Passed");
  }
  else{
    Serial.println("Test Failed");
  }
}

// Create a signal with low and high frequencies
void generate_test_signal(){
  for(int n=0;n<input_length;n++){

    // Create the 500 Hz signal
    float signal1=test_amplitude*cosf(2*PI*low_frequency*n/fs);

    // Create the 3000 Hz signal
    float signal2=test_amplitude*cosf(2*PI*high_frequency*n/fs);

    // Add the two signals together
    x_test[n]=signal1+signal2;
  }
}

// Apply the FIR filter using linear convolution
void apply_fir_filter(){
  for(int n=0;n<N;n++){

    // Skip the first 48 output samples
    // This avoids the starting effect of the filter
    int output_index=n+filter_order;

    // Calculate and save the filtered sample
    y_filtered[n]=linear_convolution(
      x_test,input_length,h,M,output_index
    );
  }
}

// Prepare the original and filtered signals
void prepare_signals(){
  generate_test_signal(); // Create the test signal
  apply_fir_filter(); // Apply the FIR filter
}

// Send both signals to the Serial Plotter
void plot_time_signals(){
  for(int n=0;n<plot_points;n++){

    // Use the center index to align both signals
    // This compensates for the FIR filter delay
    float original=x_test[n+center_index];

    // Send the original signal
    Serial.print("Before_Filtering:");
    Serial.print(original,3);

    Serial.print("\t");

    // Send the filtered signal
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

    // Calculate the real and imaginary parts
    real_sum+=signal[n]*cos_table[table_index];
    imag_sum-=signal[n]*sin_table[table_index];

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

// Compare both frequency spectra
void plot_spectra(){
  // Divide the spectrum into 50 groups
  for(int i=0;i<plot_points;i++){
    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;

    float max_before=0; // Highest original magnitude
    float max_after=0; // Highest filtered magnitude

    // Calculate the DFT bins in each group
    for(int k=start_bin;k<end_bin;k++){

      // Calculate the original magnitude
      float before=dft_magnitude(
        x_test+center_index,k
      );

      // Calculate the filtered magnitude
      float after=dft_magnitude(y_filtered,k);

      // Find the highest magnitude in each group
      if(before>max_before){
        max_before=before;
      }

      if(after>max_after){
        max_after=after;
      }
    }

    // Send both magnitudes to the plotter
    Serial.print("Spectrum_Before:");
    Serial.print(max_before,3);

    Serial.print("\t");

    Serial.print("Spectrum_After:");
    Serial.println(max_after,3);

    delay(20); // Send the points slowly
  }
}

// Print the filtering result at one frequency
void print_frequency_result(float frequency){

  // Convert the frequency to its nearest DFT bin
  int k=(int)(frequency/delta_f+0.5);

  // Calculate the magnitudes before and after filtering
  float before=dft_magnitude(x_test+center_index,k);
  float after=dft_magnitude(y_filtered,k);

  Serial.print("Frequency (Hz): ");
  Serial.println(frequency,3);

  Serial.print("Bin: ");
  Serial.println(k);

  Serial.print("Before Filtering: ");
  Serial.println(before,3);

  Serial.print("After Filtering: ");
  Serial.println(after,3);

  // Compare the output magnitude with the input magnitude
  if(before>0){
    float gain=after/before;

    Serial.print("Measured Gain: ");
    Serial.println(gain,6);
  }

  Serial.println("--------------------");
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
  design_fir_filter(); // Calculate the filter coefficients
  create_lookup_tables(); // Calculate the table values
}

// Wait for a test command
void loop(){
  if(Serial.available()>0){
    char command=Serial.read(); // Read the test command

    // Small convolution test - Serial Monitor
    if(command=='t'){
      small_convolution_test();
    }

    // Time domain comparison - Serial Plotter
    if(command=='p'){
      prepare_signals();
      plot_time_signals();
    }

    // Frequency domain comparison - Serial Plotter
    if(command=='s'){
      prepare_signals();
      plot_spectra();
    }

    // Numerical comparison - Serial Monitor
    if(command=='f'){
      prepare_signals();
      print_frequency_result(low_frequency);
      print_frequency_result(high_frequency);
    }
  }
}