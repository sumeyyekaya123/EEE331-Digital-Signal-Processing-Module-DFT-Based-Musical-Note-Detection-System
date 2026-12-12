#include <math.h> // For sine, cosine, square root and absolute value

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

// Note detection parameters
const int num_notes=32; // Number of supported notes

// Reference frequencies from F3 to C6
const float note_frequencies[num_notes]={
  174.614,184.997,195.998,207.652,
  220.000,233.082,246.942,261.626,
  277.183,293.665,311.127,329.628,
  349.228,369.994,391.995,415.305,
  440.000,466.164,493.883,523.251,
  554.365,587.330,622.254,659.255,
  698.456,739.989,783.991,830.609,
  880.000,932.328,987.767,1046.502
};

// English note names
const char* note_names[num_notes]={
  "F3","F#3","G3","G#3",
  "A3","A#3","B3","C4",
  "C#4","D4","D#4","E4",
  "F4","F#4","G4","G#4",
  "A4","A#4","B4","C5",
  "C#5","D5","D#5","E5",
  "F5","F#5","G5","G#5",
  "A5","A#5","B5","C6"
};

// Turkish note names
const char* solfege_names[num_notes]={
  "Fa3","Fa#3","Sol3","Sol#3",
  "La3","La#3","Si3","Do4",
  "Do#4","Re4","Re#4","Mi4",
  "Fa4","Fa#4","Sol4","Sol#4",
  "La4","La#4","Si4","Do5",
  "Do#5","Re5","Re#5","Mi5",
  "Fa5","Fa#5","Sol5","Sol#5",
  "La5","La#5","Si5","Do6"
};

// Frequencies of the notes outside our range
const float previous_note_frequency=164.814; // E3
const float next_note_frequency=1108.731; // C#6

// Calculate the lower and upper frequency limits
const float min_frequency=(previous_note_frequency+
  note_frequencies[0])/2.0;

const float max_frequency=(note_frequencies[num_notes-1]+
  next_note_frequency)/2.0;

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
bool capture_valid=false; // True if a microphone result is ready

// Lookup tables
float cos_table[N]; // Store cosine values
float sin_table[N]; // Store sine values

// Spectrum variables
float group_magnitude[plot_points]; // Store spectrum group values

// Peak detection variables
int peak_bin; // Bin with the highest magnitude
float peak_magnitude; // Highest magnitude value
float peak_frequency; // Frequency of the highest peak

// Note detection variables
int detected_note; // Index of the detected note
float frequency_error; // Difference from the reference frequency

// Processing time variables
unsigned long fir_time;
unsigned long dft_time;
unsigned long total_time;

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

  // Calculate the magnitude
  return sqrt(real_sum*real_sum+imag_sum*imag_sum);
}

// Calculate the spectrum and find the highest peak
void find_peak_frequency(){
  peak_bin=0;
  peak_magnitude=0;

  // Divide the spectrum into 50 groups for plotting
  for(int i=0;i<plot_points;i++){
    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;

    float max_magnitude=0;

    // Calculate every frequency bin
    for(int k=start_bin;k<end_bin;k++){

      float magnitude=dft_magnitude(k);

      // Find the highest magnitude in the group
      if(magnitude>max_magnitude){
        max_magnitude=magnitude;
      }

      // Find the highest peak in the full spectrum
      // Ignore the DC component
      if(k>0 && magnitude>peak_magnitude){
        peak_magnitude=magnitude;
        peak_bin=k;
      }
    }

    // Save the group value for plotting
    group_magnitude[i]=max_magnitude;
  }

  // Convert the peak bin to frequency
  peak_frequency=peak_bin*delta_f;
}

// Find the nearest note using the frequency table
int find_nearest_note(float frequency){

  // Reject frequencies outside the supported range
  if(!(frequency>=min_frequency &&
       frequency<=max_frequency)){
    return -1;
  }

  int best_note=0;

  // Start with the error of the first note
  float min_error=fabsf(frequency-note_frequencies[0]);

  // Compare the frequency with all other notes
  for(int i=1;i<num_notes;i++){

    // Calculate the absolute frequency difference
    float error=fabsf(frequency-note_frequencies[i]);

    // Save the note with the smallest error
    if(error<min_error){
      min_error=error;
      best_note=i;
    }
  }

  return best_note;
}

// Convert the detected frequency to a note
void note_detection(){
  detected_note=find_nearest_note(peak_frequency);
  frequency_error=0;

  // Calculate the error if a valid note is found
  if(detected_note>=0){
    frequency_error=peak_frequency-
      note_frequencies[detected_note];
  }
}

// Process the input signal
void process_signal(){

  // Measure the FIR calculation time
  unsigned long fir_start_time=micros();

  apply_fir_filter();

  fir_time=micros()-fir_start_time;

  apply_hann_window();

  // Measure the DFT and peak search time
  unsigned long dft_start_time=micros();

  find_peak_frequency();

  dft_time=micros()-dft_start_time;

  note_detection();
}

// Print a note name
void print_note(int note_index){

  // Check if the note is valid
  if(note_index<0 || note_index>=num_notes){
    Serial.print("Out of Range");
    return;
  }

  Serial.print(note_names[note_index]);
  Serial.print(" / ");
  Serial.print(solfege_names[note_index]);
}

// Print the detected frequency and note
void print_results(){
  Serial.print("Peak Bin: ");
  Serial.println(peak_bin);

  Serial.print("Detected Frequency (Hz): ");
  Serial.println(peak_frequency,3);

  Serial.print("Peak Magnitude: ");
  Serial.println(peak_magnitude,3);

  Serial.print("Detected Note: ");
  print_note(detected_note);
  Serial.println();

  if(detected_note>=0){

    Serial.print("Reference Frequency (Hz): ");
    Serial.println(note_frequencies[detected_note],3);

    Serial.print("Frequency Error (Hz): ");
    Serial.println(frequency_error,3);
  }

  Serial.print("FIR Time (ms): ");
  Serial.println(fir_time/1000.0,3);

  Serial.print("DFT Time (ms): ");
  Serial.println(dft_time/1000.0,3);

  Serial.print("Total Time (ms): ");
  Serial.println(total_time/1000.0,3);

  Serial.println("--------------------");
}

// Test note mapping using the nearest DFT bins
void note_mapping_test(){
  int correct_notes=0;

  Serial.println("Frequency Table Mapping Test");

  for(int i=0;i<num_notes;i++){

    // Find the nearest DFT bin
    int bin=(int)roundf(note_frequencies[i]/delta_f);

    // Convert the bin to frequency
    float frequency=bin*delta_f;

    // Find the nearest note in the table
    int result=find_nearest_note(frequency);

    Serial.print("Expected: ");
    print_note(i);

    Serial.print(" | Frequency: ");
    Serial.print(frequency,3);

    Serial.print(" | Detected: ");
    print_note(result);

    if(result==i){
      correct_notes++;
      Serial.println(" | Pass");
    }
    else{
      Serial.println(" | Fail");
    }
  }

  Serial.print("Correct Notes: ");
  Serial.print(correct_notes);
  Serial.print("/");
  Serial.println(num_notes);

  // Check frequencies outside the supported range
  Serial.print("130.813 Hz: ");
  print_note(find_nearest_note(130.813));
  Serial.println();

  Serial.print("1200 Hz: ");
  print_note(find_nearest_note(1200.0));
  Serial.println();

  Serial.print("0 Hz: ");
  print_note(find_nearest_note(0.0));
  Serial.println();

  Serial.println("--------------------");
}

// Create a cosine signal with a known frequency
void generate_test_signal(float frequency){
  for(int n=0;n<input_length;n++){
    x_dc_removed[n]=10.0*cosf(2*PI*frequency*n/fs);
  }
}

// Test the DSP processing with all 32 notes
void mathematical_note_test(){
  int correct_notes=0;
  capture_valid=false;

  Serial.println("Complete Mathematical Note Test");

  for(int i=0;i<num_notes;i++){

    // Create a signal using the reference frequency
    generate_test_signal(note_frequencies[i]);

    // Apply FIR, Hann window, DFT and note mapping
    process_signal();

    Serial.print("Expected: ");
    print_note(i);

    Serial.print(" | Frequency: ");
    Serial.print(peak_frequency,3);

    Serial.print(" | Detected: ");
    print_note(detected_note);

    // Compare the detected note with the expected note
    if(detected_note==i){
      correct_notes++;
      Serial.println(" | Pass");
    }
    else{
      Serial.println(" | Fail");
    }
  }

  Serial.print("Correct Notes: ");
  Serial.print(correct_notes);
  Serial.print("/");
  Serial.println(num_notes);

  Serial.println("--------------------");
}

// Capture and process a microphone signal
void capture_microphone(){
  capture_valid=false;
  detected_note=-1;

  unsigned long start_time=micros();

  sampling();
  dc_removal();
  sound_detection();

  // Process the signal only if sound is detected
  if(sound_detected){
    process_signal();
    capture_valid=true;
  }

  // Measure the total acquisition and processing time
  total_time=micros()-start_time;
}

// Send the spectrum to the Serial Plotter
void plot_spectrum(){
  for(int i=0;i<plot_points;i++){

    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;

    float peak_marker=0;

    // Mark the group containing the selected peak
    if(peak_bin>=start_bin && peak_bin<end_bin){
      peak_marker=peak_magnitude;
    }

    Serial.print("Magnitude_Spectrum:");
    Serial.print(group_magnitude[i],3);

    Serial.print("\t");

    Serial.print("Selected_Peak:");
    Serial.println(peak_marker,3);

    delay(20);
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

    // Frequency table test
    if(command=='t'){
      note_mapping_test();
    }

    // Complete mathematical note detection test
    if(command=='b'){
      mathematical_note_test();
    }

    // Capture a microphone signal and print the results
    if(command=='m'){
      capture_microphone();

      Serial.print("RMS: ");
      Serial.println(rms,3);

      if(capture_valid){
        print_results();
      }
      else{
        Serial.println("No Sound");
      }
    }

    // Plot the spectrum of the saved microphone signal
    if(command=='g'){
      if(capture_valid){
        plot_spectrum();
      }
    }

    // Capture a new signal and plot its spectrum
    if(command=='c'){
      capture_microphone();

      if(capture_valid){
        plot_spectrum();
      }
    }
  }
}