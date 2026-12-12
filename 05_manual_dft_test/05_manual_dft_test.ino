#include <math.h> // For sine, cosine and square root

// Sampling parameters
const int fs=8000; // Sampling frequency in Hz
const int N=1024; // Number of samples
const float delta_f=(float)fs/N; // Frequency bin spacing in Hz
const int num_bins=N/2+1; // Bins from zero to Nyquist frequency

// Test signal parameters
const float f1=500.0; // First frequency in Hz
const float f2=1000.0; // Second frequency in Hz
const float amplitude1=10.0; // Amplitude of the first signal
const float amplitude2=5.0; // Amplitude of the second signal

// Signal variables
float x_test[N]; // Store the test signal
float X_real[num_bins]; // Store the real parts
float X_imag[num_bins]; // Store the imaginary parts
float X_magnitude[num_bins]; // Store the magnitude values

// Create a signal with two known frequencies
void generate_test_signal(){
  for(int n=0;n<N;n++){
    // Create a cosine signal and a sine signal
    float signal1=amplitude1*cosf(2*PI*f1*n/fs);
    float signal2=amplitude2*sinf(2*PI*f2*n/fs);

    // Add the two signals together
    x_test[n]=signal1+signal2;
  }
}

// Calculate the DFT manually
void manual_dft(){
  // Calculate each frequency bin
  for(int k=0;k<num_bins;k++){
    float real_sum=0; // Start the real sum from zero
    float imag_sum=0; // Start the imaginary sum from zero

    // Use all samples for each frequency bin
    for(int n=0;n<N;n++){
      // Calculate the DFT angle in radians
      float angle=2*PI*k*n/N;

      // Calculate the real part using cosine
      real_sum+=x_test[n]*cosf(angle);

      // Calculate the imaginary part using negative sine
      imag_sum-=x_test[n]*sinf(angle);
    }

    // Save the real and imaginary parts
    X_real[k]=real_sum;
    X_imag[k]=imag_sum;

    // Calculate and save the magnitude
    X_magnitude[k]=sqrt(real_sum*real_sum+imag_sum*imag_sum);
  }
}

// Print the result of one frequency bin
void print_bin(int k){
  float frequency=k*delta_f; // Convert the bin number to Hz

  Serial.print("Bin: ");
  Serial.println(k);

  Serial.print("Frequency (Hz): ");
  Serial.println(frequency,3);

  Serial.print("Real Part: ");
  Serial.println(X_real[k],3);

  Serial.print("Imaginary Part: ");
  Serial.println(X_imag[k],3);

  Serial.print("Magnitude: ");
  Serial.println(X_magnitude[k],3);

  Serial.println("--------------------");
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
}

// Repeat the test
void loop(){
  generate_test_signal(); // Create the known signal
  manual_dft(); // Calculate the DFT

  Serial.println("Manual DFT Test");

  // Print the expected bins and nearby bins
  print_bin(0);
  print_bin(63);
  print_bin(64);
  print_bin(65);
  print_bin(127);
  print_bin(128);
  print_bin(129);

  delay(1000); // Wait before the next test
}