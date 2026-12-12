#include <math.h> // For logarithm, power and rounding

// Sampling parameters
const int fs=8000; // Sampling frequency in Hz
const int N=1024; // Number of DFT samples
const float delta_f=(float)fs/N; // Frequency bin spacing

// Reference note parameters
const float reference_frequency=440.0; // A4 frequency in Hz
const int reference_note=69; // MIDI number of A4
const int notes_per_octave=12; // Number of notes in one octave

// Melodica note range
const int min_note=53; // F3 - lowest note
const int max_note=84; // C6 - highest note

// English note names
const char* note_names[12]={
  "C","C#","D","D#","E","F",
  "F#","G","G#","A","A#","B"
};

// Turkish note names
const char* solfege_names[12]={
  "Do","Do#","Re","Re#","Mi","Fa",
  "Fa#","Sol","Sol#","La","La#","Si"
};

// Calculate the reference frequency of a note
float note_frequency(int note_number){

  // Find the distance from the reference note
  float note_difference=note_number-reference_note;

  // Use the equal temperament formula
  return reference_frequency*
    powf(2.0,note_difference/notes_per_octave);
}

// Convert a frequency to a note number
int frequency_to_note(float frequency){

  // Reject invalid frequencies
  if(!(frequency>0 && frequency<=fs/2.0)){
    return -1;
  }

  // Calculate the MIDI note number
  float calculated_note=reference_note+
    notes_per_octave*log2f(frequency/reference_frequency);

  // Round to the nearest note number
  int note_number=(int)roundf(calculated_note);

  // Check the supported melodica range
  if(note_number<min_note || note_number>max_note){
    return -1;
  }

  return note_number;
}

// Print the note name and octave
void print_note(int note_number){

  // Check if the note is valid
  if(note_number<min_note || note_number>max_note){
    Serial.print("Out of Range");
    return;
  }

  // Find the note name
  int note_index=note_number%notes_per_octave;

  // Calculate the octave number
  int octave=note_number/notes_per_octave-1;

  // Print the English note name
  Serial.print(note_names[note_index]);
  Serial.print(octave);

  Serial.print(" / ");

  // Print the Turkish note name
  Serial.print(solfege_names[note_index]);
  Serial.print(octave);
}

// Test the mapping of one frequency
void test_note(float frequency,int expected_note){

  // Convert the input frequency to a note
  int note_number=frequency_to_note(frequency);

  Serial.print("Input Frequency (Hz): ");
  Serial.println(frequency,3);

  Serial.print("Expected Note: ");
  print_note(expected_note);
  Serial.println();

  Serial.print("Detected Note: ");
  print_note(note_number);
  Serial.println();

  // Print the reference frequency of the detected note
  if(note_number>=min_note && note_number<=max_note){

    float reference=note_frequency(note_number);

    Serial.print("Reference Frequency (Hz): ");
    Serial.println(reference,3);

    Serial.print("Frequency Error (Hz): ");
    Serial.println(frequency-reference,3);
  }

  // Compare the detected note with the expected note
  if(note_number==expected_note){
    Serial.println("Test Passed");
  }
  else{
    Serial.println("Test Failed");
  }

  Serial.println("--------------------");
}

// Test known frequencies and previous DFT results
void note_mapping_test(){

  Serial.println("Note Mapping Test");
  Serial.println("--------------------");

  test_note(440.0,69); // A4
  test_note(437.5,69); // A4 from DFT
  test_note(171.875,53); // F3 from DFT
  test_note(187.5,54); // F#3
  test_note(261.626,60); // C4
  test_note(523.251,72); // C5
  test_note(1046.875,84); // C6 from DFT
  test_note(500.0,71); // B4

  // Test frequencies outside the supported range
  test_note(130.813,-1); // C3
  test_note(1200.0,-1); // High frequency
  test_note(0.0,-1); // Invalid frequency
}

// Check the effect of DFT bin spacing on all 32 notes
void frequency_spacing_test(){

  int correct_notes=0; // Number of correct results
  int total_notes=max_note-min_note+1;

  Serial.println("DFT Bin Spacing Test");
  Serial.println("--------------------");

  for(int note=min_note;note<=max_note;note++){

    // Calculate the theoretical note frequency
    float reference=note_frequency(note);

    // Find the nearest DFT bin
    int peak_bin=(int)roundf(reference/delta_f);

    // Calculate the frequency of this bin
    float bin_frequency=peak_bin*delta_f;

    // Convert the bin frequency back to a note
    int detected_note=frequency_to_note(bin_frequency);

    Serial.print("Expected: ");
    print_note(note);

    Serial.print(" | Reference: ");
    Serial.print(reference,3);

    Serial.print(" | Bin Frequency: ");
    Serial.print(bin_frequency,3);

    Serial.print(" | Detected: ");
    print_note(detected_note);

    // Check if the note is correct
    if(detected_note==note){
      correct_notes++;
      Serial.println(" | Pass");
    }
    else{
      Serial.println(" | Fail");
    }
  }

  Serial.println("--------------------");

  Serial.print("Correct Notes: ");
  Serial.print(correct_notes);
  Serial.print("/");
  Serial.println(total_notes);
}

// Initial settings
void setup(){
  Serial.begin(115200); // Start serial communication
}

// Wait for a test command
void loop(){
  if(Serial.available()>0){
    char command=Serial.read();

    // Test note and octave mapping
    if(command=='t'){
      note_mapping_test();
    }

    // Test DFT bin spacing for all notes
    if(command=='b'){
      frequency_spacing_test();
    }
  }
}