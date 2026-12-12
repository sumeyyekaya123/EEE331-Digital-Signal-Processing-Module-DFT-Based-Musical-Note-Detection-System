#include <math.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

// TFT and push button pins
const int button_pin=7;
const int tft_cs=8;
const int tft_reset=9;
const int tft_dc=10;
Adafruit_ILI9341 tft(tft_cs,tft_dc,tft_reset);

// Sampling parameters
const int mic_pin=A0;
const int adc_bits=12;
const int fs=8000;
const unsigned long Ts=1000000UL/fs;
const int N=1024;
const float delta_f=(float)fs/N;
const int num_bins=N/2+1;
const float sound_threshold=3.0;

// FIR filter parameters
const float fc=2200.0;
const int M=49;
const int filter_order=M-1;
const int center_index=filter_order/2;
const float omega_c=2*PI*fc/fs;
const int input_length=N+filter_order;

// Peak selection parameters
const float peak_ratio=0.10;
const int plot_points=50;
const int num_notes=32;

// Reference note frequencies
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

// Standard note names
const char* note_names[num_notes]={
  "F3","F#3","G3","G#3","A3","A#3","B3","C4",
  "C#4","D4","D#4","E4","F4","F#4","G4","G#4",
  "A4","A#4","B4","C5","C#5","D5","D#5","E5",
  "F5","F#5","G5","G#5","A5","A#5","B5","C6"
};

// Solfege note names
const char* solfege_names[num_notes]={
  "Fa3","Fa#3","Sol3","Sol#3","La3","La#3","Si3","Do4",
  "Do#4","Re4","Re#4","Mi4","Fa4","Fa#4","Sol4","Sol#4",
  "La4","La#4","Si4","Do5","Do#5","Re5","Re#5","Mi5",
  "Fa5","Fa#5","Sol5","Sol#5","La5","La#5","Si5","Do6"
};

// Melodica key labels
const char* melodica_note_names[num_notes]={
  "F","F#","G","G#",
  "A","A#","B","C1",
  "C#1","D1","D#1","E1",
  "F1","F#1","G1","G#1",
  "A1","A#1","B1","C2",
  "C#2","D2","D#2","E2",
  "F2","F#2","G2","G#2",
  "A2","A#2","B2","C3"
};

// Supported frequency range
const float previous_note_frequency=164.814;
const float next_note_frequency=1108.731;
const float min_frequency=(previous_note_frequency+note_frequencies[0])/2.0;
const float max_frequency=(note_frequencies[num_notes-1]+next_note_frequency)/2.0;

// Signal variables
float x_dc_removed[input_length];
float y_filtered[N];
float h[M];
float x_mean;
float signal_power;
float rms;
bool sound_detected=false;
bool capture_valid=false;

// Cosine lookup table and magnitude spectrum
float cos_table[N];
float X_magnitude[num_bins];

// Maximum and selected peaks
int maximum_bin;
float maximum_magnitude;
float maximum_frequency;
int selected_bin;
float selected_magnitude;
float selected_frequency;
float minimum_magnitude;
int detected_note;
float frequency_error;
unsigned long fir_time;
unsigned long dft_time;
unsigned long total_time;

// Screen states
const int start_screen=0;
const int listening_screen=1;
const int note_screen=2;
const int input_screen=3;
const int filtered_screen=4;
const int spectrum_screen=5;
int current_screen=start_screen;

// Button debounce variables
const unsigned long debounce_time=30;
bool last_button_reading=HIGH;
bool stable_button_state=HIGH;
unsigned long last_button_change=0;

// Graph parameters
const int graph_left=48;
const int graph_right=304;
const int graph_top=58;
const int graph_bottom=182;
const int graph_middle=(graph_top+graph_bottom)/2;
const int time_intervals=256;
const int spectrum_columns=graph_right-graph_left+1;
float time_scale=1.0;
float magnitude_before[spectrum_columns];

// Screen colors
const uint16_t background_color=ILI9341_BLACK;
const uint16_t text_color=ILI9341_WHITE;
const uint16_t input_color=ILI9341_ORANGE;
const uint16_t filtered_color=ILI9341_CYAN;
const uint16_t selected_color=ILI9341_GREEN;
const uint16_t axis_color=ILI9341_DARKGREY;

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
    if(shifted_index==0){
      ideal_value=omega_c/PI;
    }
    else{
      ideal_value=sinf(omega_c*shifted_index)/(PI*shifted_index);
    }

    // Apply the Hamming window
    float window_value=0.54-0.46*cosf(2*PI*n/filter_order);
    h[n]=ideal_value*window_value;
    coefficient_sum+=h[n];
  }

  // Normalize the filter coefficients
  for(int n=0;n<M;n++){
    h[n]/=coefficient_sum;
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
float linear_convolution(const float input[],int input_size,
                         const float coefficients[],int taps,int n){
  float sum=0;
  for(int k=0;k<taps;k++){
    int input_index=n-k;
    if(input_index>=0 && input_index<input_size){
      sum+=coefficients[k]*input[input_index];
    }
  }
  return sum;
}

// Apply the FIR filter and skip the initial samples
void apply_fir_filter(){
  for(int n=0;n<N;n++){
    int output_index=n+filter_order;
    y_filtered[n]=linear_convolution(
      x_dc_removed,input_length,h,M,output_index);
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
    // sin(theta)=cos(theta-PI/2)
    int sin_index=table_index+3*N/4;
    if(sin_index>=N){
      sin_index-=N;
    }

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
  selected_bin=-1;
  selected_frequency=0;
  selected_magnitude=0;
  minimum_magnitude=peak_ratio*maximum_magnitude;

  if(maximum_magnitude<=0){
    return;
  }

  for(int k=1;k<num_bins-1;k++){
    float frequency=k*delta_f;

    if(frequency<min_frequency || frequency>max_frequency){
      continue;
    }

    if(is_local_peak(k) && X_magnitude[k]>=minimum_magnitude){
      selected_bin=k;
      selected_frequency=frequency;
      selected_magnitude=X_magnitude[k];
      break;
    }
  }
}

// Find the nearest note using the frequency table
int find_nearest_note(float frequency){
  if(!(frequency>=min_frequency && frequency<=max_frequency)){
    return -1;
  }

  int best_note=0;
  float min_error=fabsf(frequency-note_frequencies[0]);

  for(int i=1;i<num_notes;i++){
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
    frequency_error=selected_frequency-note_frequencies[detected_note];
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

// Print the melodica label and standard note names
void print_note(int note_index){
  if(note_index<0 || note_index>=num_notes){
    Serial.print("No Valid Note");
    return;
  }

  Serial.print(melodica_note_names[note_index]);
  Serial.print(" (");
  Serial.print(note_names[note_index]);
  Serial.print(" / ");
  Serial.print(solfege_names[note_index]);
  Serial.print(")");
}

// Print the detection results
void print_results(){
  Serial.print("RMS: ");Serial.println(rms,3);

  if(!capture_valid){
    Serial.println("No Sound");
    return;
  }

  Serial.print("Maximum Peak Bin: ");Serial.println(maximum_bin);
  Serial.print("Maximum Peak Frequency (Hz): ");Serial.println(maximum_frequency,3);
  Serial.print("Maximum Magnitude: ");Serial.println(maximum_magnitude,3);
  Serial.print("Minimum Magnitude: ");Serial.println(minimum_magnitude,3);
  Serial.print("Selected Bin: ");Serial.println(selected_bin);
  Serial.print("Selected Frequency (Hz): ");Serial.println(selected_frequency,3);
  Serial.print("Selected Magnitude: ");Serial.println(selected_magnitude,3);

  float selected_ratio=0;
  if(maximum_magnitude>0){
    selected_ratio=100.0*selected_magnitude/maximum_magnitude;
  }

  Serial.print("Selected Peak Ratio (%): ");Serial.println(selected_ratio,3);
  Serial.print("Detected Note: ");print_note(detected_note);Serial.println();

  if(detected_note>=0){
    Serial.print("Reference Frequency (Hz): ");Serial.println(note_frequencies[detected_note],3);
    Serial.print("Frequency Error (Hz): ");Serial.println(frequency_error,3);
  }

  Serial.print("FIR Time (ms): ");Serial.println(fir_time/1000.0,3);
  Serial.print("DFT and Peak Search Time (ms): ");Serial.println(dft_time/1000.0,3);
  Serial.print("Total Time (ms): ");Serial.println(total_time/1000.0,3);
  Serial.println("--------------------");
}

// Generate a mathematical test signal
void generate_test_signal(float frequency1,float amplitude1,
                          float frequency2,float amplitude2){
  for(int n=0;n<input_length;n++){
    float signal1=amplitude1*cosf(2*PI*frequency1*n/fs);
    float signal2=amplitude2*cosf(2*PI*frequency2*n/fs);
    x_dc_removed[n]=signal1+signal2;
  }
}

// Test all 32 notes using pure cosine signals
void mathematical_note_test(){
  capture_valid=false;
  int correct_notes=0;
  Serial.println("Mathematical Note Test");

  for(int i=0;i<num_notes;i++){
    generate_test_signal(note_frequencies[i],10.0,0,0);
    dc_removal();
    process_signal();

    Serial.print("Expected: ");print_note(i);
    Serial.print(" | Frequency: ");Serial.print(selected_frequency,3);
    Serial.print(" | Detected: ");print_note(detected_note);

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

  Serial.print("Maximum Frequency: ");Serial.println(maximum_frequency,3);
  Serial.print("Selected Frequency: ");Serial.println(selected_frequency,3);
  Serial.print("Detected Note: ");print_note(detected_note);Serial.println();
  Serial.println("--------------------");

  Serial.println("Test 2 - Weak Lower Frequency Component");
  generate_test_signal(1046.502,10.0,406.25,0.1);
  dc_removal();
  process_signal();

  Serial.print("Maximum Frequency: ");Serial.println(maximum_frequency,3);
  Serial.print("Selected Frequency: ");Serial.println(selected_frequency,3);
  Serial.print("Detected Note: ");print_note(detected_note);Serial.println();
  Serial.println("--------------------");
}

// Plot the spectrum and both peak values
void plot_spectrum(){
  for(int i=0;i<plot_points;i++){
    int start_bin=i*num_bins/plot_points;
    int end_bin=(i+1)*num_bins/plot_points;
    float group_maximum=0;
    float maximum_marker=0;
    float selected_marker=0;

    for(int k=start_bin;k<end_bin;k++){
      if(X_magnitude[k]>group_maximum){
        group_maximum=X_magnitude[k];
      }
    }

    if(maximum_bin>=start_bin && maximum_bin<end_bin){
      maximum_marker=maximum_magnitude;
    }

    if(selected_bin>=start_bin && selected_bin<end_bin){
      selected_marker=selected_magnitude;
    }

    Serial.print("Magnitude_Spectrum:");Serial.print(group_maximum,3);Serial.print("\t");
    Serial.print("Maximum_Peak:");Serial.print(maximum_marker,3);Serial.print("\t");
    Serial.print("Selected_Peak:");Serial.println(selected_marker,3);
    delay(20);
  }
}

// Detect one button press using debounce
bool button_pressed(){
  bool button_reading=digitalRead(button_pin);

  if(button_reading!=last_button_reading){
    last_button_change=millis();
  }

  last_button_reading=button_reading;

  if(millis()-last_button_change>=debounce_time){
    if(button_reading!=stable_button_state){
      stable_button_state=button_reading;

      if(stable_button_state==LOW){
        return true;
      }
    }
  }
  return false;
}

// Print centered text on the TFT
void centered_text(const char* text,int y,int text_size,uint16_t color){
  int text_width=strlen(text)*6*text_size;
  int x=(320-text_width)/2;

  if(x<0){
    x=0;
  }

  tft.setTextColor(color);
  tft.setTextSize(text_size);
  tft.setCursor(x,y);
  tft.print(text);
}

// Draw a common screen header
void draw_header(const char* title,int page){
  tft.fillScreen(background_color);
  tft.fillRect(0,0,320,32,ILI9341_NAVY);

  tft.setTextColor(text_color);
  tft.setTextSize(2);
  tft.setCursor(8,8);
  tft.print(title);

  if(page>0){
    tft.setTextSize(1);
    tft.setCursor(284,12);
    tft.print(page);
    tft.print("/4");
  }
}

// Draw a common screen footer
void draw_footer(const char* text){
  tft.drawFastHLine(0,218,320,axis_color);
  centered_text(text,228,1,text_color);
}

// Display the start screen
void show_start_screen(){
  current_screen=start_screen;
  capture_valid=false;

  draw_header("EEE331 - DSP",0);

  centered_text("DFT-BASED",55,3,filtered_color);
  centered_text("MUSICAL NOTE",88,3,text_color);
  centered_text("DETECTION",121,3,text_color);

  tft.drawRoundRect(25,168,270,40,8,selected_color);
  centered_text("Press Button to Start",181,2,selected_color);

  draw_footer("32-Key Melodica");
}

// Display the listening screen
void show_listening_screen(){
  current_screen=listening_screen;
  capture_valid=false;

  draw_header("NOTE DETECTION",0);

  centered_text("Listening...",75,3,selected_color);
  centered_text("Play a single note",130,2,text_color);
  centered_text("Hold the note briefly",163,1,text_color);

  draw_footer("Waiting for a valid note");
}

// Display the detected musical note
void show_note_screen(){
  current_screen=note_screen;

  draw_header("DETECTED NOTE",1);

  centered_text(melodica_note_names[detected_note],48,7,selected_color);

  tft.setTextSize(2);
  tft.setTextColor(text_color);
  tft.setCursor(82,116);
  tft.print(note_names[detected_note]);
  tft.print(" / ");
  tft.print(solfege_names[detected_note]);

  tft.setCursor(14,150);
  tft.print("Measured: ");
  tft.print(selected_frequency,3);
  tft.print(" Hz");

  tft.setTextSize(1);
  tft.setCursor(14,180);
  tft.print("Reference Frequency: ");
  tft.print(note_frequencies[detected_note],3);
  tft.print(" Hz");

  tft.setCursor(14,198);
  tft.print("Frequency Error: ");
  if(frequency_error>0){
    tft.print("+");
  }
  tft.print(frequency_error,3);
  tft.print(" Hz");

  draw_footer("Press Button - Time Domain");
}

// Restore the unwindowed FIR output and find a common scale
void prepare_time_graphs(){
  // Use the same stored microphone samples
  apply_fir_filter();

  float maximum_amplitude=0;

  for(int n=0;n<=time_intervals;n++){
    float input_amplitude=fabsf(x_dc_removed[n+center_index]);
    float filtered_amplitude=fabsf(y_filtered[n]);

    if(input_amplitude>maximum_amplitude){
      maximum_amplitude=input_amplitude;
    }

    if(filtered_amplitude>maximum_amplitude){
      maximum_amplitude=filtered_amplitude;
    }
  }

  time_scale=ceilf(maximum_amplitude);

  if(time_scale<1){
    time_scale=1;
  }
}

// Convert a time-domain amplitude to a screen coordinate
int time_graph_y(float amplitude){
  float half_height=(graph_bottom-graph_top)/2.0;
  return graph_middle-roundf(amplitude*half_height/time_scale);
}

// Draw the time-domain graph axes
void draw_time_axes(){
  tft.setTextSize(1);
  tft.setTextColor(text_color);

  tft.setCursor(5,40);
  tft.print("Amplitude (ADC counts)");

  tft.drawFastVLine(graph_left,graph_top,
                    graph_bottom-graph_top+1,axis_color);

  tft.drawFastHLine(graph_left,graph_middle,
                    graph_right-graph_left+1,axis_color);

  tft.setCursor(2,graph_top-3);
  tft.print("+");
  tft.print(time_scale,0);

  tft.setCursor(30,graph_middle-3);
  tft.print("0");

  tft.setCursor(2,graph_bottom-3);
  tft.print("-");
  tft.print(time_scale,0);

  tft.drawFastHLine(graph_left,graph_bottom,
                    graph_right-graph_left+1,axis_color);

  for(int i=0;i<=4;i++){
    int x=graph_left+i*64;

    tft.drawFastVLine(x,graph_bottom,4,axis_color);
    tft.setCursor(x-5,190);
    tft.print(i*8);
  }

  centered_text("Time (ms)",204,1,text_color);
}

// Display the DC-centered or filtered time-domain signal
void show_time_screen(bool filtered){
  if(filtered){
    current_screen=filtered_screen;
    draw_header("FIR FILTERED SIGNAL",3);
  }
  else{
    current_screen=input_screen;
    prepare_time_graphs();
    draw_header("DC-CENTERED SIGNAL",2);
  }

  draw_time_axes();

  uint16_t line_color=filtered ? filtered_color : input_color;

  float previous_sample;

  if(filtered){
    previous_sample=y_filtered[0];
  }
  else{
    previous_sample=x_dc_removed[center_index];
  }

  int previous_x=graph_left;
  int previous_y=time_graph_y(previous_sample);

  for(int n=1;n<=time_intervals;n++){
    float sample;

    if(filtered){
      sample=y_filtered[n];
    }
    else{
      sample=x_dc_removed[n+center_index];
    }

    int x=graph_left+n;
    int y=time_graph_y(sample);

    tft.drawLine(previous_x,previous_y,x,y,line_color);

    previous_x=x;
    previous_y=y;
  }

  if(filtered){
    draw_footer("Press Button - Frequency Domain");
  }
  else{
    draw_footer("Press Button - Filtered Signal");
  }
}

// Calculate the spectrum before FIR filtering
void calculate_before_spectrum(){
  // Reuse the working array to reduce memory usage
  for(int n=0;n<N;n++){
    y_filtered[n]=x_dc_removed[n+center_index];
  }

  // Apply the same Hann window before the DFT
  apply_hann_window();

  // Store the maximum magnitude in each display group
  for(int i=0;i<spectrum_columns;i++){
    int start_bin=i*num_bins/spectrum_columns;
    int end_bin=(i+1)*num_bins/spectrum_columns;
    float group_maximum=0;

    for(int k=start_bin;k<end_bin;k++){
      float magnitude=dft_magnitude(k);

      if(magnitude>group_maximum){
        group_maximum=magnitude;
      }
    }

    magnitude_before[i]=group_maximum;
  }

  // Restore the original unwindowed FIR output
  apply_fir_filter();
}

// Find the filtered magnitude for one display group
float filtered_group_magnitude(int group){
  int start_bin=group*num_bins/spectrum_columns;
  int end_bin=(group+1)*num_bins/spectrum_columns;
  float group_maximum=0;

  for(int k=start_bin;k<end_bin;k++){
    if(X_magnitude[k]>group_maximum){
      group_maximum=X_magnitude[k];
    }
  }
  return group_maximum;
}

// Convert a DFT magnitude to a screen coordinate
int spectrum_graph_y(float magnitude,float magnitude_scale){
  float graph_height=graph_bottom-graph_top;
  return graph_bottom-roundf(magnitude*graph_height/magnitude_scale);
}

// Draw the frequency-domain graph axes
void draw_spectrum_axes(float magnitude_scale){
  tft.setTextSize(1);

  tft.setTextColor(input_color);
  tft.setCursor(10,40);
  tft.print("Before FIR");

  tft.setTextColor(filtered_color);
  tft.setCursor(110,40);
  tft.print("After FIR");

  tft.setTextColor(selected_color);
  tft.setCursor(210,40);
  tft.print("Selected");

  tft.setTextColor(text_color);

  tft.drawFastVLine(graph_left,graph_top,
                    graph_bottom-graph_top+1,axis_color);

  tft.drawFastHLine(graph_left,graph_bottom,
                    graph_right-graph_left+1,axis_color);

  tft.setCursor(2,graph_top-3);
  tft.print(magnitude_scale,0);

  tft.setCursor(30,graph_bottom-3);
  tft.print("0");

  for(int i=0;i<=4;i++){
    int x=graph_left+i*64;

    tft.drawFastVLine(x,graph_bottom,4,axis_color);
    tft.setCursor(x-8,190);
    tft.print(i*1000);
  }
}

// Display the before and after FIR magnitude spectra
void show_spectrum_screen(){
  current_screen=spectrum_screen;

  draw_header("DFT SPECTRUM",4);
  centered_text("Calculating spectrum...",115,2,text_color);

  calculate_before_spectrum();

  // Use the same magnitude scale for both spectra
  float magnitude_scale=1;

  for(int i=0;i<spectrum_columns;i++){
    float before=magnitude_before[i];
    float after=filtered_group_magnitude(i);

    if(before>magnitude_scale){
      magnitude_scale=before;
    }

    if(after>magnitude_scale){
      magnitude_scale=after;
    }
  }

  magnitude_scale=ceilf(magnitude_scale);

  draw_header("DFT SPECTRUM",4);
  draw_spectrum_axes(magnitude_scale);

  // Draw the spectrum before FIR filtering
  for(int i=1;i<spectrum_columns;i++){
    int previous_y=spectrum_graph_y(
      magnitude_before[i-1],magnitude_scale);

    int current_y=spectrum_graph_y(
      magnitude_before[i],magnitude_scale);

    tft.drawLine(graph_left+i-1,previous_y,
                 graph_left+i,current_y,input_color);
  }

  // Draw the spectrum after FIR filtering
  for(int i=1;i<spectrum_columns;i++){
    float previous_magnitude=filtered_group_magnitude(i-1);
    float current_magnitude=filtered_group_magnitude(i);

    int previous_y=spectrum_graph_y(
      previous_magnitude,magnitude_scale);

    int current_y=spectrum_graph_y(
      current_magnitude,magnitude_scale);

    tft.drawLine(graph_left+i-1,previous_y,
                 graph_left+i,current_y,filtered_color);
  }

  // Mark the selected frequency peak
  if(selected_bin>=0){
    int selected_group=((selected_bin+1)*spectrum_columns-1)/num_bins;
    int peak_x=graph_left+selected_group;
    int peak_y=spectrum_graph_y(selected_magnitude,magnitude_scale);

    tft.fillCircle(peak_x,peak_y,3,selected_color);
  }

  tft.setTextSize(1);
  tft.setTextColor(text_color);
  tft.setCursor(8,204);
  tft.print("Frequency (Hz)");

  tft.setTextColor(selected_color);
  tft.setCursor(153,204);
  tft.print("Selected: ");
  tft.print(selected_frequency,3);
  tft.print(" Hz");

  draw_footer("Press Button - New Measurement");
}

// Handle screen changes
void change_screen(){
  if(current_screen==start_screen){
    show_listening_screen();
  }
  else if(current_screen==note_screen){
    show_time_screen(false);
  }
  else if(current_screen==input_screen){
    show_time_screen(true);
  }
  else if(current_screen==filtered_screen){
    show_spectrum_screen();
  }
  else if(current_screen==spectrum_screen){
    show_start_screen();
  }
}

// Handle Serial Monitor test commands
void serial_commands(){
  if(Serial.available()>0){
    char command=Serial.read();

    // Read stored results without making a new capture
    if(command=='r'){
      print_results();
    }

    if(command=='g' && capture_valid){
      plot_spectrum();
    }

    // New test signals are only allowed on the start screen
    if(current_screen==start_screen){
      if(command=='t'){
        mathematical_note_test();
      }

      if(command=='b'){
        multiple_frequency_test();
      }

      if(command=='m'){
        capture_microphone();
        print_results();
      }

      if(command=='c'){
        capture_microphone();
        if(capture_valid){
          plot_spectrum();
        }
      }
    }
  }
}

void setup(){
  Serial.begin(115200);
  analogReadResolution(adc_bits);

  pinMode(button_pin,INPUT_PULLUP);

  // Initialize the TFT with the tested SPI frequency
  tft.begin(2000000);
  tft.setRotation(1);
  tft.setTextWrap(false);

  // Prepare the DSP parameters
  design_fir_filter();
  create_lookup_table();

  show_start_screen();
}

void loop(){
  serial_commands();

  if(button_pressed()){
    change_screen();
  }

  // Continue listening until a valid note is detected
  if(current_screen==listening_screen){
    unsigned long capture_start_time=micros();

    capture_microphone();

    if(capture_valid && detected_note>=0){
      show_note_screen();

      unsigned long display_time=micros()-capture_start_time;

      print_results();

      Serial.print("Capture to TFT Time (ms): ");
      Serial.println(display_time/1000.0,3);
      Serial.println("--------------------");
    }
  }
}