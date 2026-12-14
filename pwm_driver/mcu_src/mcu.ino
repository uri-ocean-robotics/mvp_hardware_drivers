
#include <Wire.h>
#include <avr/wdt.h>


int pwm_status;
const uint8_t PWM_DISABLE_PIN = PB1;          // HIGH = PWM off, LOW = PWM on

int heartbeatTimeout = 10000;
unsigned long lastHeartbeatTime;
volatile bool heartbeatReceived = false;      // set in ISR, cleared in loop()
bool pwmEnabled = false;


void setup() {
  MCUSR = 0;
  wdt_disable();

  Wire.begin(8);                // join i2c bus with address #8
  Wire.onReceive(receiveEvent); // register event


  pinMode(PWM_DISABLE_PIN, OUTPUT);
  digitalWrite(PWM_DISABLE_PIN, HIGH);   //Enable the PWM

  lastHeartbeatTime = millis();
  wdt_enable(WDTO_1S);

}

void loop() {
  wdt_reset();

  if (heartbeatReceived) 
  {
    heartbeatReceived = false;
    lastHeartbeatTime = millis();
    if (!pwmEnabled) {
      digitalWrite(PWM_DISABLE_PIN, LOW);     // enable PWM
      pwmEnabled = true;
    }

  }

  if (pwmEnabled && (millis() - lastHeartbeatTime > heartbeatTimeout)) 
  {
    digitalWrite(PWM_DISABLE_PIN, HIGH);      // disable PWM
    pwmEnabled = false;
  }
  delay(10);
}

void receiveEvent(int howMany) {
  char data = Wire.read(); // receive byte as a character
  while (Wire.available()) 
  {
    if (Wire.read() == 'H') {
      heartbeatReceived = true;
  }
  }
}
