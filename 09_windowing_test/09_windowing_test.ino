#include <math.h> // For sine, cosine and square root

// Sampling parameters
const int fs=8000; // Sampling frequency in Hz
const int N=1024; // Number of samples
const float delta_f=(float)fs/N; // Frequency bin spacing in Hz
const int num_bins=N/2+1; // Bins from zero to Nyquist frequency

// Test signal parameters
const float test_frequency=440.0; // Frequency of the test signal
const float test_amplitude=10.0; // Amplitude of the test signal

// Plotter parameters
const int plot_points=50; // Number of points shown in the plotter
const int first_bin=32; // First bin shown in the plotter

// Signal variables
float x_test[N]; // Store the test signal
float X_magnitude[num_bins]; // Store the DFT magnitude values
float X_without_window[plot_points]; // Save the bins before windowing

// Peak variables
float peak_without_window; // Maximum magnitude before windowing
float peak_with_window; // Maximum magnitude after windowing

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

// Create a signal with a known frequency
void generate_test_signal(){
  for(int n=0;n<N;n++){
    // Create a 440 Hz cosine signal
    x_test[n]=test_amplitude*cosf(2*PI*test_frequency*n/fs);
  }
}

// Apply the Hann window to the signal
void apply_hann_window(){
  for(int n=0;n<N;n++){
    // Calculate the Hann window value
    float window_value=0.5-0.5*cos_table[n];

    // Multiply each sample by its window value
    x_test[n]=x_test[n]*window_value;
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
      real_sum+=x_test[n]*cos_table[table_index];
      imag_sum-=x_test[n]*sin_table[table_index];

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

// Find the maximum magnitude in the spectrum
float find_max_magnitude(){
  float max_magnitude=0;

  // Compare all magnitude values
  for(int k=0;k<num_bins;k++){
    if(X_magnitude[k]>max_magnitude){
      max_magnitude=X_magnitude[k];
    }
  }
  return max_magnitude;
}

// Compare the signal before and after windowing
void windowing_test(){
  generate_test_signal(); // Create the original signal

  // Calculate the DFT without windowing
  manual_dft();
  peak_without_window=find_max_magnitude();

  // Save the required bins before windowing
  for(int i=0;i<plot_points;i++){
    X_without_window[i]=X_magnitude[first_bin+i];
  }

  // Apply the Hann window to the same signal
  apply_hann_window();

  // Calculate the DFT after windowing
  manual_dft();
  peak_with_window=find_max_magnitude();
}

// Send both spectra to the Serial Plotter
void plot_spectrum(){
  for(int i=0;i<plot_points;i++){
    int k=first_bin+i; // Find the frequency bin

    // Divide each spectrum by its own peak value
    // This makes both maximum values equal to 1
    float without_window=X_without_window[i]/peak_without_window;
    float with_window=X_magnitude[k]/peak_with_window;

    // Send both values on the same line
    Serial.print("Without_Window:");
    Serial.print(without_window,5);
    Serial.print("\t");
    Serial.print("With_Hann_Window:");
    Serial.println(with_window,5);

    delay(20); // Send the points slowly
  }
}

// Print the numerical results
void print_results(){
  Serial.println("Windowing Test");

  Serial.print("Test Frequency (Hz): ");
  Serial.println(test_frequency,3);

  Serial.print("Peak Without Window: ");
  Serial.println(peak_without_window,3);

  Serial.print("Peak With Hann Window: ");
  Serial.println(peak_with_window,3);

  Serial.println("Bin,Frequency_Hz,Without_Window,With_Window");

  // Print the original magnitude values
  for(int i=0;i<plot_points;i++){
    int k=first_bin+i;

    Serial.print(k);
    Serial.print(",");
    Serial.print(k*delta_f,4);
    Serial.print(",");
    Serial.print(X_without_window[i],3);
    Serial.print(",");
    Serial.println(X_magnitude[k],3);
  }
  Serial.println("End of Test");
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
  create_lookup_tables(); // Calculate the table values once
}

// Wait for a test command
void loop(){
  if(Serial.available()>0){
    char command=Serial.read(); // Read the command

    // Numerical results - Serial Monitor
    if(command=='t'){
      windowing_test();
      print_results();
    }

    // Spectrum comparison - Serial Plotter
    if(command=='p'){
      windowing_test();
      plot_spectrum();
    }
  }
}