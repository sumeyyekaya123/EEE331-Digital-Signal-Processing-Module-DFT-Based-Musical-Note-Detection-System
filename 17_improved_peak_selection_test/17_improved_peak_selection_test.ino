#include <math.h> // For mathematical calculations

// Sampling parameters
const int mic_pin=A0; // Analog microphone input
const int adc_bits=12; // ADC resolution
const int fs=8000; // Sampling frequency in Hz
const unsigned long Ts=1000000UL/fs; // Sampling period
const int N=1024; // Number of DFT samples
const float delta_f=(float)fs/N; // Frequency bin spacing
const int num_bins=N/2+1; // Non-negative frequency bins

// Sound detection parameter
const float sound_threshold=3.0;

// FIR filter parameters
const float fc=2200.0; // Cutoff frequency in Hz
const int M=49; // Number of filter taps
const int filter_order=M-1; // Filter order
const int center_index=filter_order/2; // Filter delay
const float omega_c=2*PI*fc/fs;
const int input_length=N+filter_order;

// Peak selection parameters
const float peak_ratio=0.10; // Minimum relative magnitude
const int plot_points=50;

// Note detection parameters
const int num_notes=32;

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

// Frequencies of the adjacent notes outside our range
const float previous_note_frequency=164.814;
const float next_note_frequency=1108.731;

// Calculate the supported frequency limits
const float min_frequency=
  (previous_note_frequency+note_frequencies[0])/2.0;

const float max_frequency=
  (note_frequencies[num_notes-1]+next_note_frequency)/2.0;

// Signal variables
float x_dc_removed[input_length];
float y_filtered[N];
float h[M];
float x_mean;
float signal_power;
float rms;
bool sound_detected=false;
bool capture_valid=false;

// Cosine lookup table
float cos_table[N];

// Magnitude spectrum
float X_magnitude[num_bins];

// Maximum peak variables
int maximum_bin;
float maximum_magnitude;
float maximum_frequency;

// Selected peak variables
int selected_bin;
float selected_magnitude;
float selected_frequency;
float minimum_magnitude;

// Note detection variables
int detected_note;
float frequency_error;

// Processing time variables
unsigned long fir_time;
unsigned long dft_time;
unsigned long total_time;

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

  x_mean=sum/input_length;

  // Center the signal around zero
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

// Apply the Hann window
void apply_hann_window(){
  for(int n=0;n<N;n++){
    float window_value=0.5-0.5*cos_table[n];
    y_filtered[n]*=window_value;
  }
}

// Calculate the DFT magnitude of one bin
float dft_magnitude(int k){
  float real_sum=0;
  float imag_sum=0;
  int table_index=0;

  for(int n=0;n<N;n++){

    // Obtain sine from the cosine table
    // sin(theta)=cos(theta-PI/2)
    int sin_index=table_index+3*N/4;

    if(sin_index>=N){
      sin_index-=N;
    }

    // Calculate the real and imaginary parts
    real_sum+=y_filtered[n]*cos_table[table_index];
    imag_sum-=y_filtered[n]*cos_table[sin_index];

    table_index+=k;

    if(table_index>=N){
      table_index-=N;
    }
  }

  return sqrt(real_sum*real_sum+imag_sum*imag_sum);
}

// Calculate all DFT magnitude values
void calculate_spectrum(){
  for(int k=0;k<num_bins;k++){
    X_magnitude[k]=dft_magnitude(k);
  }
}

// Find the strongest frequency component
void find_maximum_peak(){
  maximum_bin=1;
  maximum_magnitude=X_magnitude[1];

  for(int k=2;k<num_bins;k++){
    if(X_magnitude[k]>maximum_magnitude){
      maximum_magnitude=X_magnitude[k];
      maximum_bin=k;
    }
  }

  maximum_frequency=maximum_bin*delta_f;
}

// Check if a bin is a local peak
bool is_local_peak(int k){

  if(k<=0 || k>=num_bins-1){
    return false;
  }

  return X_magnitude[k]>X_magnitude[k-1] &&
         X_magnitude[k]>=X_magnitude[k+1];
}

// Select the lowest significant peak
void select_frequency_peak(){

  // Reset the previous result
  selected_bin=-1;
  selected_frequency=0;
  selected_magnitude=0;

  // Calculate the minimum required magnitude
  minimum_magnitude=peak_ratio*maximum_magnitude;

  if(maximum_magnitude<=0){
    return;
  }

  // Search from lower to higher frequencies
  for(int k=1;k<num_bins-1;k++){

    float frequency=k*delta_f;

    // Check the supported note frequency range
    if(frequency<min_frequency ||
       frequency>max_frequency){
      continue;
    }

    // Check the local peak and magnitude conditions
    if(is_local_peak(k) &&
       X_magnitude[k]>=minimum_magnitude){

      selected_bin=k;
      selected_frequency=frequency;
      selected_magnitude=X_magnitude[k];

      // Stop after finding the first suitable peak
      break;
    }
  }
}

// Find the nearest note using the frequency table
int find_nearest_note(float frequency){

  if(!(frequency>=min_frequency &&
       frequency<=max_frequency)){
    return -1;
  }

  int best_note=0;
  float min_error=fabsf(frequency-note_frequencies[0]);

  for(int i=1;i<num_notes;i++){

    // Calculate the absolute frequency difference
    float error=fabsf(frequency-note_frequencies[i]);

    if(error<min_error){
      min_error=error;
      best_note=i;
    }
  }

  return best_note;
}

// Convert the selected frequency to a note
void note_detection(){
  detected_note=-1;
  frequency_error=0;

  if(selected_bin>=0){
    detected_note=find_nearest_note(selected_frequency);
  }

  if(detected_note>=0){
    frequency_error=selected_frequency-
      note_frequencies[detected_note];
  }
}

// Process the input signal
void process_signal(){

  unsigned long fir_start_time=micros();

  apply_fir_filter();

  fir_time=micros()-fir_start_time;

  apply_hann_window();

  unsigned long dft_start_time=micros();

  calculate_spectrum();
  find_maximum_peak();
  select_frequency_peak();

  dft_time=micros()-dft_start_time;

  note_detection();
}

// Print the note name
void print_note(int note_index){

  if(note_index<0 || note_index>=num_notes){
    Serial.print("No Valid Note");
    return;
  }

  Serial.print(note_names[note_index]);
  Serial.print(" / ");
  Serial.print(solfege_names[note_index]);
}

// Print the detection results
void print_results(){

  Serial.print("RMS: ");
  Serial.println(rms,3);

  if(!capture_valid){
    Serial.println("No Sound");
    return;
  }

  Serial.print("Maximum Peak Bin: ");
  Serial.println(maximum_bin);

  Serial.print("Maximum Peak Frequency (Hz): ");
  Serial.println(maximum_frequency,3);

  Serial.print("Maximum Magnitude: ");
  Serial.println(maximum_magnitude,3);

  Serial.print("Minimum Magnitude: ");
  Serial.println(minimum_magnitude,3);

  Serial.print("Selected Bin: ");
  Serial.println(selected_bin);

  Serial.print("Selected Frequency (Hz): ");
  Serial.println(selected_frequency,3);

  Serial.print("Selected Magnitude: ");
  Serial.println(selected_magnitude,3);

  Serial.print("Selected Peak Ratio (%): ");
  Serial.println(
    100.0*selected_magnitude/maximum_magnitude,3
  );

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

  Serial.print("DFT and Peak Search Time (ms): ");
  Serial.println(dft_time/1000.0,3);

  Serial.print("Total Time (ms): ");
  Serial.println(total_time/1000.0,3);

  Serial.println("--------------------");
}

// Generate a mathematical test signal
void generate_test_signal(float frequency1,
                          float amplitude1,
                          float frequency2,
                          float amplitude2){

  for(int n=0;n<input_length;n++){

    float signal1=amplitude1*
      cosf(2*PI*frequency1*n/fs);

    float signal2=amplitude2*
      cosf(2*PI*frequency2*n/fs);

    x_dc_removed[n]=signal1+signal2;
  }
}

// Test all 32 notes using pure cosine signals
void mathematical_note_test(){

  capture_valid=false;
  int correct_notes=0;

  Serial.println("Improved Mathematical Note Test");

  for(int i=0;i<num_notes;i++){

    generate_test_signal(note_frequencies[i],10.0,0,0);

    dc_removal();
    process_signal();

    Serial.print("Expected: ");
    print_note(i);

    Serial.print(" | Frequency: ");
    Serial.print(selected_frequency,3);

    Serial.print(" | Detected: ");
    print_note(detected_note);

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

// Test signals containing more than one component
void multiple_frequency_test(){

  capture_valid=false;

  Serial.println("Test 1 - Weak F3 Component");

  generate_test_signal(174.614,2.0,1222.298,10.0);
  dc_removal();
  process_signal();

  Serial.print("Maximum Frequency: ");
  Serial.println(maximum_frequency,3);

  Serial.print("Selected Frequency: ");
  Serial.println(selected_frequency,3);

  Serial.print("Detected Note: ");
  print_note(detected_note);
  Serial.println();

  Serial.println("--------------------");

  Serial.println("Test 2 - Weak Lower Frequency Component");

  generate_test_signal(1046.502,10.0,406.25,0.1);
  dc_removal();
  process_signal();

  Serial.print("Maximum Frequency: ");
  Serial.println(maximum_frequency,3);

  Serial.print("Selected Frequency: ");
  Serial.println(selected_frequency,3);

  Serial.print("Detected Note: ");
  print_note(detected_note);
  Serial.println();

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

  if(sound_detected){
    process_signal();
    capture_valid=true;
  }

  total_time=micros()-start_time;
}

// Plot the spectrum and both peak values
void plot_spectrum(){

  for(int i=0;i<plot_points;i++){

    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;

    float group_maximum=0;
    float maximum_marker=0;
    float selected_marker=0;

    // Find the highest magnitude in the group
    for(int k=start_bin;k<end_bin;k++){
      if(X_magnitude[k]>group_maximum){
        group_maximum=X_magnitude[k];
      }
    }

    // Mark the maximum peak
    if(maximum_bin>=start_bin && maximum_bin<end_bin){
      maximum_marker=maximum_magnitude;
    }

    // Mark the selected peak
    if(selected_bin>=start_bin && selected_bin<end_bin){
      selected_marker=selected_magnitude;
    }

    Serial.print("Magnitude_Spectrum:");
    Serial.print(group_maximum,3);
    Serial.print("\t");

    Serial.print("Maximum_Peak:");
    Serial.print(maximum_marker,3);
    Serial.print("\t");

    Serial.print("Selected_Peak:");
    Serial.println(selected_marker,3);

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

    // Test all 32 notes
    if(command=='t'){
      mathematical_note_test();
    }

    // Test signals with multiple frequency components
    if(command=='b'){
      multiple_frequency_test();
    }

    // Capture a new microphone signal
    if(command=='m'){
      capture_microphone();
      print_results();
    }

    // Print the saved microphone results
    if(command=='r'){
      print_results();
    }

    // Plot the saved microphone spectrum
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