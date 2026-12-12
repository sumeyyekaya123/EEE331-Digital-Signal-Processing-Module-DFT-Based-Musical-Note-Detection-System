#include <math.h> // For sine, cosine and square root

// Sampling parameters
const int fs=8000; // Sampling frequency in Hz

// FIR filter parameters
const float fc=2200.0; // Cutoff frequency in Hz
const int M=49; // Number of filter taps
const int filter_order=M-1; // Order of the FIR filter
const int center_index=filter_order/2; // Center of the filter
const float omega_c=2*PI*fc/fs; // Normalized cutoff frequency

// Frequency response parameters
const int frequency_step=100; // Frequency step in Hz
const int max_frequency=fs/2; // Nyquist frequency

// Filter variables
float h[M]; // Store the FIR filter coefficients
float coefficient_sum; // Sum of the filter coefficients

// Calculate the FIR filter coefficients
void design_fir_filter(){
  coefficient_sum=0; // Start the sum from zero

  // Calculate each filter coefficient
  for(int n=0;n<M;n++){
    int shifted_index=n-center_index; // Shift the center of the filter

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

  // Normalize the filter coefficients
  // This makes the DC gain equal to one
  for(int n=0;n<M;n++){
    h[n]=h[n]/coefficient_sum;
  }

  // Calculate the sum after normalization
  coefficient_sum=0;
  for(int n=0;n<M;n++){
    coefficient_sum+=h[n];
  }
}

// Calculate the magnitude of the frequency response
float frequency_response(float frequency){
  // Convert the frequency from Hz to rad/sample
  float omega=2*PI*frequency/fs;

  float real_sum=0; // Start the real sum from zero
  float imag_sum=0; // Start the imaginary sum from zero

  // Use all filter coefficients
  for(int n=0;n<M;n++){
    float angle=omega*n; // Calculate the angle

    // Calculate the real part using cosine
    real_sum+=h[n]*cosf(angle);

    // Calculate the imaginary part using negative sine
    imag_sum-=h[n]*sinf(angle);
  }

  // Calculate and return the magnitude
  return sqrt(real_sum*real_sum+imag_sum*imag_sum);
}

// Send the impulse response to the Serial Plotter
void plot_impulse_response(){
  // Send all filter coefficients
  for(int n=0;n<M;n++){
    Serial.print("Impulse_Response:");
    Serial.println(h[n],6);

    delay(20); // Send the points slowly
  }
}

// Send the frequency response to the Serial Plotter
void plot_frequency_response(){
  // Calculate the response from 0 Hz to 4000 Hz
  for(int frequency=0;frequency<=max_frequency;frequency+=frequency_step){

    // Find the magnitude at this frequency
    float magnitude=frequency_response(frequency);

    // Send the magnitude to the plotter
    Serial.print("Frequency_Response:");
    Serial.println(magnitude,6);

    delay(20); // Send the points slowly
  }
}

// Check the symmetry of the filter coefficients
float check_symmetry(){
  float max_error=0; // Largest difference between two sides

  // Compare the left and right sides of the filter
  for(int n=0;n<center_index;n++){
    float error=fabsf(h[n]-h[M-1-n]);

    // Save the largest difference
    if(error>max_error){
      max_error=error;
    }
  }

  return max_error;
}

// Print the numerical test results
void print_results(){
  Serial.println("FIR Filter Design Test");

  Serial.print("Sampling Frequency (Hz): ");
  Serial.println(fs);

  Serial.print("Cutoff Frequency (Hz): ");
  Serial.println(fc);

  Serial.print("Number of Taps: ");
  Serial.println(M);

  Serial.print("Filter Order: ");
  Serial.println(filter_order);

  Serial.print("Center Index: ");
  Serial.println(center_index);

  Serial.print("Coefficient Sum: ");
  Serial.println(coefficient_sum,6);

  Serial.print("Symmetry Error: ");
  Serial.println(check_symmetry(),8);

  // Print all filter coefficients
  Serial.println("Index,Coefficient");

  for(int n=0;n<M;n++){
    Serial.print(n);
    Serial.print(",");
    Serial.println(h[n],6);
  }

  // Print the frequency response values
  Serial.println("Frequency_Hz,Magnitude");

  for(int frequency=0;frequency<=max_frequency;frequency+=frequency_step){
    Serial.print(frequency);
    Serial.print(",");
    Serial.println(frequency_response(frequency),6);
  }

  Serial.println("End of Test");
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
  design_fir_filter(); // Calculate the filter coefficients once
}

// Wait for a test command
void loop(){
  if(Serial.available()>0){
    char command=Serial.read(); // Read the command

    // Numerical results - Serial Monitor
    if(command=='t'){
      print_results();
    }

    // Impulse response - Serial Plotter
    if(command=='i'){
      plot_impulse_response();
    }

    // Frequency response - Serial Plotter
    if(command=='p'){
      plot_frequency_response();
    }
  }
}