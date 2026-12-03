#include <kraussserial.h>
#include <rtblockdiagram.h>

#define encoderPinA 2
#define squarewave_pin 12
byte inByte;

// --- Create the sensors, actuators, and blocks ---
//bdsysinitcode
summing_junction sum_junct = summing_junction();
PD_control_block D = PD_control_block(1, 0);
saturation_block sat = saturation_block();
h_bridge_actuator HB_actuator = h_bridge_actuator(6, 4, 9);
encoder encoder_sensor = encoder(11);

void encoder_sensor_isr_wrapper() {
    encoder_sensor.encoderISR();
}

plant G = plant(&HB_actuator, &encoder_sensor);
swept_sine_input U2 = swept_sine_input(0.1, 20, 1);

int nISR;
int nIn;
int ISR_Happened;
int mypause = 1;
int ISRstate = 0;
int motor_speed, raw_motor_speed, vOut,error;
bool send_ser;

unsigned long t0;
unsigned long t;
unsigned long t1;
unsigned long cur_t;
float t_ms, t_sec, prev_t, dt;
float stop_t = 3;

void setup(){
   Serial.begin(115200);
   //bdsyswelcomecode
   Serial.println("auto-generated Arduino code");

   Serial.println("using rtblockdiagram library");
   pinMode(squarewave_pin, OUTPUT);

   // --- Connect the block inputs and do any
   //     initialization tasks ---
   //bdsyssetupcode
   sum_junct.set_inputs(&U2, &G);
   D.set_input_block1(&sum_junct);
   sat.set_input_block1(&D);
   HB_actuator.setup();
   attachInterrupt(0, encoder_sensor_isr_wrapper, RISING);
   G.set_input_block1(&sat);


   // set up the Timer2 interrupt
   cli();// disable global interrupts temporarily
   TCCR2A = 0;// set entire TCCR3A register to 0
   TCCR2B = 0;// same for TCCR3B
   OCR2A = 57;// = (16*10^6) / (8000*8) - 1 (must be <255)
   TCCR2B |= (1 << WGM12);
   TCCR2B |= (1 << CS10);
   TCCR2B |= (1 << CS12);
   TIMSK2 |= (1 << OCIE2A);
   sei();// re-enable global interrupts
   //----
   menu();
}


void menu(){
  Serial.println("enter any character to start a test");
  char mychar = get_char();
  //--- Get block parameters from the serial menu ---
  //bdsysmenucode
  stop_t = get_float_with_message_no_pointer("stop_t");
  U2.slope = get_float_with_message_no_pointer("U2.slope");
  U2.amp = get_float_with_message_no_pointer("U2.amp");
  D.Kp = get_float_with_message_no_pointer("D.Kp");
  D.Kd = get_float_with_message_no_pointer("D.Kd");
  encoder_sensor.encoder_count = 0;
  U2.set_t_on(1);
  U2.set_t_off(stop_t);

  t0 = micros();
  ISR_Happened = 0;// clear flag and wait for next time step
  Serial.print("t0 =");
  Serial.println(t0);
  //bdsyscsvlabels
  Serial.print("t_ms,sum_junct,D,sat,G,U2");
  mynewline();

}

// (*@\pagebreak@*)

void loop(){
  if (ISR_Happened == 1){
    ISR_Happened = 0;
    cur_t = micros();
    t = cur_t-t0;
    if (t < 0){
      t += 65536;
    }
    t_ms = t/1000.0;
    t_sec = t_ms/1000.0;

    if (t_sec > stop_t){
      G.send_command(0);
      menu();
    }
    else{
        dt = t_sec - prev_t;
        //--- execute each block to find its output ---
        //--- do this each pass through the loop function ---
        //bdsysloopcode
        U2.find_output(t_sec);
        G.find_output(t_sec);
        sum_junct.find_output(t_sec);
        D.find_output(t_sec);
        sat.find_output(t_sec);
        G.send_command();
        
        // --- print data to the serial monitor ---
        Serial.print(t_ms);

        //bdsysprintcode
        print_comma_then_int(sum_junct.read_output());
        print_comma_then_int(D.read_output());
        print_comma_then_int(sat.read_output());
        print_comma_then_int(G.read_output());
        print_comma_then_int(U2.read_output());

        mynewline();

        prev_t = t_sec;
        //PD.save_values(t_sec);
     }
  }
}


ISR(TIMER2_COMPA_vect)
{
  ISR_Happened = 1;
  nISR++;

  //G.send_command(motor_speed);

  if (ISRstate == 1){
    ISRstate = 0;
    digitalWrite(squarewave_pin, LOW);
  }
  else{
    ISRstate = 1;
    digitalWrite(squarewave_pin, HIGH);
  }
}
