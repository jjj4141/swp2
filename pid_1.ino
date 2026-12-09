#include <Servo.h>

// Arduino pin assignment
#define PIN_LED   9
#define PIN_SERVO 10
#define PIN_IR    A0

// Debug mode
#define MODE   0  // 0: serial plotter, 1: serial monitor, 2: evaluation
#define CALIB  0  // 1: calibration (servo fixed), 0: normal PID

// Event interval parameters
#define _INTERVAL_DIST    20     // distance sensor interval (unit: ms)
#define _INTERVAL_SERVO   20     // servo interval (unit: ms)

//////////////// DO NOT modify below section!! //////////////////////////    
#define _INTERVAL_SERIAL  100    // serial interval (unit: ms)
#define _INTERVAL_MOVE    10000  // Target move interval (unit: ms)
/////////////////////////////////////////////////////////////////////////

// EMA filter configuration for the IR distance sensor
#define _EMA_ALPHA 0.4    // EMA weight of new sample (range: 0 to 1)
                          // Setting EMA to 1 effectively disables EMA filter

// Servo adjustment - Set _DUTY_MAX, _NEU, _MIN with your own numbers
#define _DUTY_MAX 1750 // 2000
#define _DUTY_NEU 1300 // 1500
#define _DUTY_MIN 550  // 1000

#define _SERVO_ANGLE_DIFF  122  // Replace with |D - E| degree
#define _SERVO_SPEED       140  // servo speed 

// PID parameters
#define _KP 3            // proportional gain 2.3
#define _KD 700            // derivative gain
#define _KD_FAR2NEAR 650.0 // derivative gain when error < 0 (far -> near)
#define _KI 0.06         // integral gain 0.08
#define _ITERM_MAX 100000.0   // iterm limit (+/-)

// global variables

Servo myservo;      // Servo instance
float dist_ema;     // filtered distance

// Event periods
unsigned long last_sampling_time_dist, last_sampling_time_servo, last_sampling_time_serial; // unit: ms
bool event_dist, event_servo, event_serial; // event triggered?

//////////////// DO NOT modify below section!! /////////////////////////        
unsigned long error_sum, error_cnt, toggle_cnt;
unsigned long last_sampling_time_move; // unit: msec
float dist_target = 55;

#define _TIME_TO_STABILIZE  3000  // time to control 
#define _ERROR_ALLOWED      3     // allowable error (unit: mm)
////////////////////////////////////////////////////////////////////////

// Servo speed control
int duty_chg_per_interval;     // maximum duty difference per interval

// Servo position
int duty_target, duty_current;

// PID variables
int error_current;             // for evaluation (int, same as example)
float err_f, error_prev;       // for PID calculation
float pterm, dterm, iterm;
float prev_target = 55;        // to detect target change

// IR calibration table: ADC median (descending) <-> real distance (mm)
const int adc_tbl[] = {
  638, 579, 561, 517, 474, 444, 432, 411, 396, 369,   //   0 ~  80
  338, 315, 300, 285, 271, 259, 252,                  // 100 ~ 220
  244, 240, 232, 224, 220, 212, 204, 200,              // 230 ~ 300
  192, 188, 184
};
const float dist_tbl[] = {
    0,  10,  20,  30,  40,  50,  55,  60,  70,  80,
  100, 120, 140, 160, 180, 200, 220,
  230, 240, 250, 255, 270, 280, 290, 300,
  310, 320, 328
};
const int TBL_N = sizeof(adc_tbl) / sizeof(adc_tbl[0]);

void setup() {
  // initialize GPIO pins
  pinMode(PIN_LED,OUTPUT);
  
  myservo.attach(PIN_SERVO);
  duty_target = duty_current = _DUTY_NEU;
  myservo.writeMicroseconds(duty_current);

  // convert angle speed into duty change per interval
  duty_chg_per_interval = 
    (float)(_DUTY_MAX - _DUTY_MIN) * ((float)_SERVO_SPEED / _SERVO_ANGLE_DIFF) * (_INTERVAL_SERVO / 1000.0); 

  // initialize serial port
  Serial.begin(1000000);

  // initialize EMA and error with the first reading
  dist_ema = volt_to_distance(ir_sensor_filtered(30, 0.5, 0));
  err_f = error_prev = dist_target - dist_ema;
  error_current = err_f;
  iterm = 0;
}

void loop() {
  unsigned long time_current = millis();

  // calibration mode: servo fixed at _DUTY_NEU, print sensor values only
  if (CALIB) {
    static unsigned long last_print = 0;
    if (millis() - last_print >= 200) {
      last_print = millis();
      unsigned int adc = ir_sensor_filtered(30, 0.5, 0);
      dist_ema = _EMA_ALPHA * volt_to_distance(adc) + (1.0 - _EMA_ALPHA) * dist_ema;
      Serial.print("ADC:");    Serial.print(adc);
      Serial.print(",DIST:");  Serial.print(volt_to_distance(adc));
      Serial.print(",EMA:");   Serial.println(dist_ema);
    }
    return;
  }
  
  // wait until next event time
  if (time_current >= (last_sampling_time_dist + _INTERVAL_DIST)) {
    last_sampling_time_dist += _INTERVAL_DIST;
    event_dist = true;
  }
  if (time_current >= (last_sampling_time_servo + _INTERVAL_SERVO)) {
    last_sampling_time_servo += _INTERVAL_SERVO;
    event_servo = true;
  }
  if (time_current >= (last_sampling_time_serial + _INTERVAL_SERIAL)) {
    last_sampling_time_serial += _INTERVAL_SERIAL;
    event_serial = true;
  }

//////////////// DO NOT modify below section!! /////////////////////////        
  if (time_current >= (last_sampling_time_move + _INTERVAL_MOVE)) {
        last_sampling_time_move += _INTERVAL_MOVE;
        dist_target = 310 - dist_target;
        if (MODE == 2 && ++toggle_cnt == 5) {
          Serial.println("--------------------------------------------------");
          Serial.print("ERR_cnt:");
          Serial.print(error_cnt);
          Serial.print(",ERR_sum:");
          Serial.print(error_sum);
          Serial.print(",ERR_ave:");
          Serial.println(error_sum / (float) error_cnt);
          exit(0);
        }
  }
////////////////////////////////////////////////////////////////////////

  if (event_dist) {
    float dist_filtered; // unit: mm
    int control;
    
    event_dist = false;

    // get a distance reading from the distance sensor
    dist_filtered = volt_to_distance(ir_sensor_filtered(30, 0.5, 0));
    dist_ema = _EMA_ALPHA * dist_filtered + (1.0 - _EMA_ALPHA) * dist_ema;

    // PID control logic
    err_f = dist_target - dist_ema;   // for PID (float)
    error_current = err_f;            // for evaluation (int)

//////////////// DO NOT modify below section!! /////////////////////////
    if (time_current >= last_sampling_time_move + _TIME_TO_STABILIZE) {
      error_cnt++;
      if (abs(error_current) > _ERROR_ALLOWED) {
        error_sum += abs(error_current);
      }
    }
    if (abs(error_current) <= _ERROR_ALLOWED) {
      digitalWrite(PIN_LED, 0);      
    } else {
      digitalWrite(PIN_LED, 1);
    }
////////////////////////////////////////////////////////////////////////

    // reset iterm when target changes
    if (dist_target != prev_target) {
      iterm = 0;
      error_prev = err_f;
      prev_target = dist_target;
    }

    float kd = (err_f < 0) ? _KD_FAR2NEAR : _KD;

    pterm = _KP * err_f;
    dterm = kd * (err_f - error_prev);

    // 오차 부호가 바뀌면(공이 목표를 지나치면) iterm 초기화
    if (err_f * iterm < 0)
      iterm = 0;
    
    iterm += _KI * err_f;
    // iterm = constrain(iterm, -_ITERM_MAX, _ITERM_MAX);   // anti-windup

    control = pterm + dterm + iterm;
    error_prev = err_f;

    duty_target = _DUTY_NEU + control;

    // Limit duty_target within the range of [_DUTY_MIN, _DUTY_MAX]
    if (duty_target < _DUTY_MIN)
      duty_target = _DUTY_MIN; // lower limit
    if (duty_target > _DUTY_MAX)
      duty_target = _DUTY_MAX; // upper limit      
  }
  
  if (event_servo) {
    event_servo = false;

    // adjust duty_current toward duty_target by duty_chg_per_interval
    if (duty_target > duty_current) {
      duty_current += duty_chg_per_interval;
      if (duty_current > duty_target)
        duty_current = duty_target;
    } else {
      duty_current -= duty_chg_per_interval;
      if (duty_current < duty_target)
        duty_current = duty_target;
    }
    
    // update servo position
    myservo.writeMicroseconds(duty_current);    
  }

  //////////////// DO NOT modify below section!! /////////////////////////        
  if (event_serial) {
    event_serial = false;
    
    if (MODE == 0) { // use for debugging with serial plotter
      Serial.print("MIN:0,MAX:310,TARGET:"); Serial.print(dist_target);
      Serial.print(",DIST:");                Serial.print(dist_ema);
      Serial.print(",ERR_ave(10X):");        Serial.println(error_sum / (float) error_cnt * 10);
    }

    if (MODE == 1) { // use for debugging with serial monitor
      Serial.print("MIN:0,MAX:310,TARGET:"); Serial.print(dist_target);
      Serial.print(",DIST:");    Serial.print(dist_ema);
      Serial.print(",pterm:");   Serial.print(pterm);
      Serial.print(",dterm:");   Serial.print(dterm);
      Serial.print(",iterm:");   Serial.print(iterm);
      Serial.print(",ERR_cnt:"); Serial.print(error_cnt);
      Serial.print(",ERR_sum:"); Serial.print(error_sum);
 
      Serial.print(",ERR_current:"); Serial.print(abs(error_current));
      Serial.print(",ERR_ave:"); Serial.println(error_sum / (float) error_cnt);
    }

    if (MODE == 2) { // use for evaluation
      Serial.print("ERR_cnt:");
      Serial.print(error_cnt);
      Serial.print(",ERR_current:");
      Serial.print(abs(error_current));
      Serial.print(",ERR_sum:");
      Serial.print(error_sum);
      Serial.print(",ERR_ave:");
      Serial.println(error_sum / (float) error_cnt);
    }
  }
}
/////////////////////////////////////////////////////////////////////////

float volt_to_distance(int a_value)
{
  // piecewise linear interpolation using measured calibration table
  if (a_value >= adc_tbl[0])         return dist_tbl[0];
  if (a_value <= adc_tbl[TBL_N - 1]) return dist_tbl[TBL_N - 1];

  for (int i = 0; i < TBL_N - 1; i++) {
    if (a_value <= adc_tbl[i] && a_value > adc_tbl[i + 1]) {
      float t = (float)(adc_tbl[i] - a_value) / (adc_tbl[i] - adc_tbl[i + 1]);
      return dist_tbl[i] + t * (dist_tbl[i + 1] - dist_tbl[i]);
    }
  }
  return dist_tbl[TBL_N - 1];
}

int compare(const void *a, const void *b) {
  return (*(unsigned int *)a - *(unsigned int *)b);
}

unsigned int ir_sensor_filtered(unsigned int n, float position, int verbose)
{
  unsigned int *ir_val, ret_val;
  unsigned int start_time;
 
  if (verbose >= 2)
    start_time = millis(); 

  if ((n == 0) || (n > 100) || (position < 0.0) || (position > 1))
    return 0;
    
  if (position == 1.0)
    position = 0.999;

  if (verbose == 1) {
    Serial.print("n: "); Serial.print(n);
    Serial.print(", position: "); Serial.print(position); 
    Serial.print(", ret_idx: ");  Serial.println((unsigned int)(n * position)); 
  }

  ir_val = (unsigned int *)malloc(sizeof(unsigned int) * n);
  if (ir_val == NULL)
    return 0;

  if (verbose == 1)
    Serial.print("IR:");
  
  for (int i = 0; i < n; i++) {
    ir_val[i] = analogRead(PIN_IR);
    if (verbose == 1) {
        Serial.print(" ");
        Serial.print(ir_val[i]);
    }
  }

  if (verbose == 1)
    Serial.print  ("  => ");

  qsort(ir_val, n, sizeof(unsigned int), compare);
  ret_val = ir_val[(unsigned int)(n * position)];

  if (verbose == 1) {
    for (int i = 0; i < n; i++) {
        Serial.print(" ");
        Serial.print(ir_val[i]);
    }
    Serial.print(" :: ");
    Serial.println(ret_val);
  }
  free(ir_val);

  if (verbose >= 2) {
    Serial.print("Elapsed time: "); Serial.print(millis() - start_time); Serial.println("ms");
  }
  
  return ret_val;
}
