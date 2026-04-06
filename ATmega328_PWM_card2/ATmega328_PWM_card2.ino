/*
   ATmega328_PWM_card1.ino - Modified for SIKTEC LTD
   
   Left bridge used for fundamental signal (50Hz/60Hz), Right bridge for SPWM (10kHz carrier freq.)
   Sampling per Cycle: 10kHz/50Hz = 200 (100 entries per half cycle)
*/

#include <avr/io.h>
#include <avr/interrupt.h>
#include <Wire.h>
#include <EEPROM.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);  // set the LCD address to 0x27 for a 20 chars and 4 line display

const byte vfbPin = A0,
           tfbPin = A1,
           battPin = A2,
           acInPin = A3,        // Replaces F
           currentPin = A6,     // zmct103c Current Sensor
           J2 = 12,
           buttonDownPin = 5,   //PD5      
           buttonUpPin = 4,     //PD4
           buttonSetPin = 2,    //PD2
           buttonPin = 52,      //0b00xx0x00 --> button pin mapped to port D
           buzzerCtl = 13,      //PB5 Buzzer and LED
           fanCtl = 8,          //PB0
           sPWM1 = 9,           //PB1
           sPwm2 = 10,          //PB2
           fund1 = 11,          //PB3
           fund2 = 3,           //PD3
           ocPin = 6,           //PD6 External OC Interrupt (LM393 Open Collector)
           acRelay = 7,         //PD7 AC IN Relay
           buttonDown = 36,     //0b0001 0100   PORTD = 0b0xx01x1xx    
           buttonUp = 20,       //0b0010 0100   PORTD = 0b0xx10x1xx 
           buttonSet = 48,      //0b0011 0000   PORTD = 0b0xx11x0xx 
           buttonSetUp = 16;    //0b0010 0000   PORTD = 0b0xx10x0xx --> button SET and UP pressed simultaneously

const int fMod = 50,
          icr = (16000000/10000)/2,
          samples= (10000/fMod)/2;
const float deg=180.0/samples;

// 220V / 24V System Parameters
volatile int fanOnTemp=716,         // fan ON @70C (Assume 1023=100C)
          fanOffTemp =614,          // fan OFF @60C
          fanOverTemp=818,          // over temp @80C
          underVoltage = 631,       // 185VAC Output
          outputVoltage = 750,      // 220VAC Target
          overVoltage = 818,        // 240VAC Output
          lowBatt = 733,            // 21.5V (Assuming 1023=30V)
          fullBatt = 955,           // 28V
          systemBatt = 24,          // 24V system
          acInMin = 631,            // 185VAC Input
          acInMax = 818;            // 240VAC Input
volatile float percentMod;
volatile int num;
volatile int phs;
volatile byte alarmOC;
int activeWarn = 0;       // 0: None, 2: Under, 3: Over, 4: Temp, 5: Battery, 6: Short Circuit, 7: Over Current
int vfbValueHold;         // Holds peak voltage for feedback
bool alarmLocker = false; // Prevents re-triggering alarm display logic 

// Display variables
int displayMode = 0;              // 0: Battery, 1: AC IN, 2: AC OUT, 3: Temp, 4: Current, 5: Watt
unsigned long lastButtonPress = 0;

int LUT[samples];

void initLUT() {
  for (int i=0; i<samples; i++){
    int sineVal = int(sin(radians(deg*i))*icr + 0.5);
    LUT[i] = sineVal;
  }
}

void initTimer(){
  TCCR1A = 0b10110000;
  TCCR1B = 0b00010001;
  TIMSK1 = 0b00000001;    // TOV1 Flag interrupt enable. 
  ICR1 = icr;             
  sei();                  // Enable global interrupts.
  DDRB = 0b10011110;      // Disable Output
  PORTB = 0;
}

void initPort(){
  pinMode(fanCtl, OUTPUT);
  pinMode(buzzerCtl, OUTPUT);
  pinMode(buttonSetPin, INPUT_PULLUP);     
  pinMode(buttonUpPin, INPUT_PULLUP);           
  pinMode(buttonDownPin, INPUT_PULLUP);
  pinMode(fund1, OUTPUT);
  pinMode(fund2, OUTPUT);
  pinMode(J2, INPUT_PULLUP);
  pinMode(acInPin, INPUT);
  pinMode(currentPin, INPUT);
  
  // Custom SIKTEC hardware
  pinMode(acRelay, OUTPUT);
  digitalWrite(acRelay, LOW);
  
  // D6 (ocPin) is External OC Interrupt (LM393 Open Collector)
  pinMode(ocPin, INPUT_PULLUP); 
}

void welcomeScreen(){
  lcd.init();  
  lcd.backlight();
  lcd.setCursor(3, 0);
  lcd.print("   SIKTEC LTD   "); 
  lcd.setCursor(0, 1);
  lcd.print(" ATmega328 SPWM ");
}

void softStart(){
  percentMod = 0.01;
  for (int i = 0; i < 80; i++) { 
    percentMod = percentMod + 0.01;
    delay(20);
  }  
}

void uploadEEPROM(){
  EEPROM.begin();
  if (EEPROM.read(0) == 0) {                                
    lowBatt = (EEPROM.read(2)<<8) + (EEPROM.read(1));       
    underVoltage = (EEPROM.read(4)<<8) + (EEPROM.read(3));  
    overVoltage = (EEPROM.read(6)<<8) + (EEPROM.read(5));   
    fanOverTemp = (EEPROM.read(8)<<8) + (EEPROM.read(7));
    acInMin = (EEPROM.read(10)<<8) + (EEPROM.read(9));
    acInMax = (EEPROM.read(12)<<8) + (EEPROM.read(11));
  } else {
    // Write defaults if first run
    lowBatt = 716;  // 21V
    acInMin = 511;  // 150V
    acInMax = 1023; // 300V
  }
}

void initExternalComp(){
  // Setup Pin Change Interrupt on PD6 for external LM393
  PCICR |= (1 << PCIE2);
  PCMSK2 |= (1 << PCINT22);
  alarmOC = 0;
}

ISR(PCINT2_vect) {
  if ((PIND & (1 << 6)) == 0) { // LOW trigger from LM393
    TCCR1A = 0;
    alarmOC = 1;
  }
}

void resumeSPWM() {
  if (percentMod < 0.4) percentMod = 0.5; // Instant ramp to healthy start point
  TCCR1A = 0b10110000;
  TCCR1B = 0b00010001;
  TIMSK1 = 0b00000001;
  alarmOC = 0;
  activeWarn = 0;
  alarmLocker = false;
  lcd.clear(); 
}

void setup() {
  initLUT();
  initTimer();
  initPort();
  initExternalComp(); 
  welcomeScreen();
  softStart();
  uploadEEPROM();
  alarmOC=0;
  activeWarn = 0;
  Serial.begin(115200);
  lcd.clear(); 
}

void alarmIndication(int alarm) {
  if (alarmLocker && activeWarn == alarm) return; 
  
  if (alarm != 2 && alarm != 3) {
    // Hard shutdown for anything other than voltage calibration faults
    TCCR1A = 0;  
    TIMSK1 = 0;
    PORTB &= 0b11100001;
    PORTD &= 0b11110111;
  }
  
  digitalWrite(acRelay, LOW); // Always disconnect load during alarm

  activeWarn = alarm;
  alarmLocker = true;

  lcd.clear();
  lcd.setCursor(4, 0);
  lcd.print("WARNING!");
  lcd.setCursor(0, 1);
  if (alarm == 2) lcd.print(" UNDER VOLTAGE");
  if (alarm == 3) lcd.print("  OVER VOLTAGE");
  if (alarm == 4) lcd.print("OVER TEMPERATURE");
  if (alarm == 5) lcd.print("  LOW BATTERY");
  if (alarm == 6) lcd.print(" SHORT CIRCUIT");
  if (alarm == 7) lcd.print("  OVER CURRENT ");

  // Initial long beep
  digitalWrite(buzzerCtl, HIGH);  
  delay(300);
  digitalWrite(buzzerCtl, LOW);  
}

void feedBackTest(float vfbIn, int tfbIn, int battIn, int acIn, int currentIn) {
  long alrm;
  static int alrmCnt;
  static int dispCnt;
  static int beepCnt = 0;

  if (digitalRead(J2) == LOW) {
    if (activeWarn > 0) resumeSPWM();
    goto noFeedBackTest;
  }
  if (phs != 1) return;

  // -- ALARM RECOVERY LOGIC --
  if (activeWarn > 0) {
    bool canRecover = false;
    // Voltage recovery: System is in diagnostic mode (SPWM is ACTIVE)
    if (activeWarn == 2 && vfbIn >= (underVoltage + 10)) canRecover = true; 
    if (activeWarn == 3 && vfbIn <= (overVoltage - 10)) canRecover = true;
    if (activeWarn == 4 && tfbIn < fanOffTemp) canRecover = true;
    if (activeWarn == 5 && battIn > (lowBatt + 20)) canRecover = true; 
    if (activeWarn == 7 && alarmOC == 0) canRecover = true;

    if (canRecover) {
      alrmCnt = 0;
      resumeSPWM();
      return;
    }
    
    // Diagnostic Mode: Hold SPWM at safe level during voltage alarms to allow sensor reading
    if (activeWarn == 2 || activeWarn == 3) {
      percentMod = 0.4; 
    }
  }

  // -- PROTECTION LOGIC --
  alrm = constrain(vfbIn, underVoltage, overVoltage);
  if (alrm != vfbIn) alrmCnt++;  
  else alrmCnt = 0;
  
  if (alrm == underVoltage && alrmCnt >= 150) alarmIndication(2);              
  if (alrm == overVoltage && alrmCnt >= 15) alarmIndication(3);                
  if (tfbIn >= fanOverTemp) alarmIndication(4);                                 
  if (tfbIn >= fanOnTemp && digitalRead(fanCtl) == LOW) digitalWrite(fanCtl, HIGH);  
  if (tfbIn <= fanOffTemp && digitalRead(fanCtl) == HIGH) digitalWrite(fanCtl, LOW); 
  if (battIn <= lowBatt) alarmIndication(5);

noFeedBackTest:

  // AC Relay logic (Bypass) - Decoupled from Inverter Alarms
  if (acIn >= acInMin && acIn <= acInMax) {
    digitalWrite(acRelay, HIGH);
  } else {
    digitalWrite(acRelay, LOW);
  }

  // Display cycle logic (Auto-revert after 3 seconds)
  if (millis() - lastButtonPress > 3000) {
    displayMode = 0; 
  }

  if (activeWarn > 0) {
    // Persistent beeping (50% duty cycle)
    if (beepCnt % 40 < 20) {
       digitalWrite(buzzerCtl, HIGH);
    } else {
       digitalWrite(buzzerCtl, LOW);
    }
    beepCnt++;

    if (dispCnt >= 50) {  
      lcd.setCursor(0, 1);
      lcd.print("V:"); lcd.print(String(vfbIn * 300.0 / 1023.0, 0));
      lcd.print("V B:"); lcd.print(String(battIn * 30.0 / 1023.0, 1));
      lcd.print("V T:"); lcd.print(String(tfbIn * 100.0 / 1023.0, 0));
      lcd.print("C");
      dispCnt = 0;
    }
    dispCnt++;
  } else {
    if (dispCnt >= 50) {  
      lcd.clear();
      
      // Scale Values
      float voltsBatt = battIn * (30.0 / 1023.0);
      float voltsAcIn = acIn * (300.0 / 1023.0);
      float voltsAcOut= vfbIn * (300.0 / 1023.0);
      float temps     = (tfbIn * 100.0 / 1023.0); // 0-100C mapping
      float amps      = currentIn * (20.0 / 1023.0);
      float watts     = voltsAcOut * amps;

      lcd.setCursor(0, 0);
      switch(displayMode) {
        case 0:
          lcd.print("BATTERY VOLTAGE:");
          lcd.setCursor(0, 1);
          lcd.print(String(voltsBatt, 1) + " V");
          break;
        case 1:
          lcd.print("AC INPUT:");
          lcd.setCursor(0, 1);
          lcd.print(String(voltsAcIn, 0) + " VAC");
          break;
        case 2:
          lcd.print("AC OUTPUT:");
          lcd.setCursor(0, 1);
          lcd.print(String(voltsAcOut, 0) + " VAC");
          break;
        case 3:
          lcd.print("TEMPERATURE:");
          lcd.setCursor(0, 1);
          lcd.print(String(temps, 1) + " C");
          break;
        case 4:
          lcd.print("LOAD CURRENT:");
          lcd.setCursor(0, 1);
          lcd.print(String(amps, 2) + " A");
          break;
        case 5:
          lcd.print("LOAD WATTAGE:");
          lcd.setCursor(0, 1);
          lcd.print(String(watts, 0) + " W");
          break;
      }
      dispCnt = 0;
    }
    dispCnt++;
  }
}

void editParameters(){
  int lowBattTmp = lowBatt, 
      underVoltageTmp = underVoltage, 
      overVoltageTmp = overVoltage, 
      fanOverTempTmp = fanOverTemp,
      acInMinTmp = acInMin,
      acInMaxTmp = acInMax;

  lcd.cursor();
  lcd.blink();

  // ----- BATTERY LOW -----
  lcd.clear();  
  lcd.print("  Low Battery: "); 
  lcd.setCursor(6, 1); 
  lcd.print(float(lowBattTmp * 30.0 / 1023.0),1);
  while ((PIND & buttonPin) != buttonPin) delay(1);   
  do {
    if ((PIND & buttonPin) == buttonUp) {
      lowBattTmp += 10;
      lcd.setCursor(6,1); lcd.print(float(lowBattTmp * 30.0 / 1023.0),1);  
    } 
    while ((PIND & buttonPin) == buttonUp) delay(1);
    if ((PIND & buttonPin) == buttonDown) {
      lowBattTmp -= 10;
      lcd.setCursor(6, 1); lcd.print(float(lowBattTmp * 30.0 / 1023.0),1); 
    } 
    while ((PIND & buttonPin) == buttonDown) delay(1);
  } while ((PIND & buttonPin) != buttonSet);
  while ((PIND & buttonPin) == buttonSet) delay(1);

  // ----- UNDER VOLTAGE -----
  lcd.clear();
  lcd.print(" Under Voltage: "); 
  lcd.setCursor(5, 1);
  lcd.print(float(underVoltageTmp * 300.0 / 1023.0),0); 
  do {
    if ((PIND & buttonPin) == buttonUp) {
      underVoltageTmp += 5;
      lcd.setCursor(5,1); lcd.print(float(underVoltageTmp * 300.0 / 1023.0),0);  
    }  
    while ((PIND & buttonPin) == buttonUp) delay(1);
    if ((PIND & buttonPin) == buttonDown) {
      underVoltageTmp -= 5;
      lcd.setCursor(5,1); lcd.print(float(underVoltageTmp * 300.0 / 1023.0),0); 
    }
    while ((PIND & buttonPin) == buttonDown) delay(1);
  } while ((PIND & buttonPin) != buttonSet);
  while ((PIND & buttonPin) == buttonSet) delay(1); 

  // ----- OVER VOLTAGE -----
  lcd.clear();
  lcd.print("  Over Voltage: "); 
  lcd.setCursor(5, 1);
  lcd.print(float(overVoltageTmp * 300.0 / 1023.0),0); 
  do {
    if ((PIND & buttonPin) == buttonUp) {
      overVoltageTmp += 5;
      lcd.setCursor(5,1); lcd.print(float(overVoltageTmp * 300.0 / 1023.0),0);  
    }  
    while ((PIND & buttonPin) == buttonUp) delay(1);
    if ((PIND & buttonPin) == buttonDown) {
      overVoltageTmp -= 5;
      lcd.setCursor(5,1); lcd.print(float(overVoltageTmp * 300.0 / 1023.0),0); 
    }
    while ((PIND & buttonPin) == buttonDown) delay(1);
  } while ((PIND & buttonPin) != buttonSet);
  while ((PIND & buttonPin) == buttonSet) delay(1); 

  // ----- AC IN MIN -----
  lcd.clear();
  lcd.print("  AC In Min: "); 
  lcd.setCursor(5, 1);
  lcd.print(float(acInMinTmp * 300.0 / 1023.0),0); 
  do {
    if ((PIND & buttonPin) == buttonUp) {
      acInMinTmp += 5;
      lcd.setCursor(5,1); lcd.print(float(acInMinTmp * 300.0 / 1023.0),0);  
    }  
    while ((PIND & buttonPin) == buttonUp) delay(1);
    if ((PIND & buttonPin) == buttonDown) {
      acInMinTmp -= 5;
      lcd.setCursor(5,1); lcd.print(float(acInMinTmp * 300.0 / 1023.0),0); 
    }
    while ((PIND & buttonPin) == buttonDown) delay(1);
  } while ((PIND & buttonPin) != buttonSet);
  while ((PIND & buttonPin) == buttonSet) delay(1); 

  // ----- AC IN MAX -----
  lcd.clear();
  lcd.print("  AC In Max: "); 
  lcd.setCursor(5, 1);
  lcd.print(float(acInMaxTmp * 300.0 / 1023.0),0); 
  do {
    if ((PIND & buttonPin) == buttonUp) {
      acInMaxTmp += 5;
      lcd.setCursor(5,1); lcd.print(float(acInMaxTmp * 300.0 / 1023.0),0);  
    }  
    while ((PIND & buttonPin) == buttonUp) delay(1);
    if ((PIND & buttonPin) == buttonDown) {
      acInMaxTmp -= 5;
      lcd.setCursor(5,1); lcd.print(float(acInMaxTmp * 300.0 / 1023.0),0); 
    }
    while ((PIND & buttonPin) == buttonDown) delay(1);
  } while ((PIND & buttonPin) != buttonSet);
  while ((PIND & buttonPin) == buttonSet) delay(1); 


  // ----- OVER TEMP -----
  lcd.clear();
  lcd.print("   Over Temp: "); 
  lcd.setCursor(5, 1);
  lcd.print(float(((fanOverTempTmp - 512) / 11.0) + 25.0),1); 
  do {
      if ((PIND & buttonPin) == buttonUp) {
      fanOverTempTmp += 9;
      lcd.setCursor(5,1); lcd.print(float(((fanOverTempTmp - 512) / 11.0) + 25.0),1);  
    }  
    while ((PIND & buttonPin) == buttonUp) delay(1);
    if ((PIND & buttonPin) == buttonDown) {
      fanOverTempTmp -= 9;
      lcd.setCursor(5, 1); lcd.print(float(((fanOverTempTmp - 512) / 11.0) + 25.0),1); 
    }
    while ((PIND & buttonPin) == buttonDown) delay(1);
  } while ((PIND & buttonPin) != buttonSet);
  while ((PIND & buttonPin) == buttonSet) delay(1); 

  lcd.clear();
  lcd.print("  SET = UPDATE  ");
  lcd.setCursor(0, 1); 
  lcd.print("UP/DOWN = CANCEL");

  while ((PIND & buttonPin) == buttonPin) delay(1); 

  if ((PIND & buttonPin) == buttonSet) {
    lowBatt = lowBattTmp;
    underVoltage = underVoltageTmp; 
    overVoltage = overVoltageTmp;
    fanOverTemp = fanOverTempTmp;
    acInMin = acInMinTmp;
    acInMax = acInMaxTmp;
    
    EEPROM.update(0, 0);  
    EEPROM.update(1, lowByte(lowBatt));             
    EEPROM.update(2, highByte(lowBatt));            
    EEPROM.update(3, lowByte(underVoltage));        
    EEPROM.update(4, highByte(underVoltage));
    EEPROM.update(5, lowByte(overVoltage));
    EEPROM.update(6, highByte(overVoltage));
    EEPROM.update(7, lowByte(fanOverTemp));
    EEPROM.update(8, highByte(fanOverTemp));
    EEPROM.update(9,  lowByte(acInMin));
    EEPROM.update(10, highByte(acInMin));
    EEPROM.update(11, lowByte(acInMax));
    EEPROM.update(12, highByte(acInMax));
    
    lcd.clear();
    lcd.println("    UPDATED       ");
    delay(1000);
  }
  while ((PIND & buttonPin) != buttonPin) delay(1);
  
  lcd.clear();
  displayMode = 0; // Return to default
}

void loop() {
  static int vfbValue;
  static int vfbValue1;
  static int vfbRise = 0;
  static int vMax;
  static int peakProcessed = 0;
  float ampDiff;
  static unsigned long arduinoTime, buttonTime;
  static bool btnPressed = false;

  // Handle Menu Entry (Hold D2 + ???) - Actually user said D2 now cycles.
  // We keep the SET+UP combo for menu if possible, but D2 is buttonSetPin.
  if ((PIND & (1 << 2)) == 0) { // buttonSetPin (D2) Pressed
    if (!btnPressed) {
      displayMode++;
      if (displayMode > 5) displayMode = 0;
      lastButtonPress = millis();
      btnPressed = true;
    }
  } else {
    btnPressed = false;
  }

  // Handle Alarm OC recovery
  if (activeWarn == 7 && alarmOC == 0) {
     resumeSPWM();
  }

  if (phs == 1) {
    vfbValue1 = vfbValue;
    vMax=max(vMax,vfbValue);
    vfbValue = analogRead(vfbPin);  

    if (vfbValue > vfbValue1 && vfbValue > 150) vfbRise = 1;  

    if (vfbValue < vfbValue1 && vfbRise == 1 && peakProcessed == 0) {               
      vfbRise = 0;
      peakProcessed = 1;
      vfbValueHold = vfbValue1;
      
      // Regulation Gain Damping
      ampDiff = outputVoltage - vfbValueHold;
      if (ampDiff > 5 || ampDiff < -5) {
        percentMod = percentMod + (ampDiff * 0.001);  
        if (percentMod > 0.97) percentMod = 0.97;
        if (percentMod < 0.05) percentMod = 0.05;    
      }
      feedBackTest(vfbValueHold, analogRead(tfbPin), analogRead(battPin), analogRead(acInPin), analogRead(currentPin));    
    }
  } else  {
    /* -- SHORT CIRCUIT DISABLED --
    if (vMax <= 50 && digitalRead(J2) == HIGH && activeWarn == 0) {
       static int scCnt = 0;
       scCnt++;
       if (scCnt >= 50) alarmIndication(6);
    }
    */
    vMax = 0;
    vfbRise = 0;
    peakProcessed = 0;
  }
}

ISR(TIMER1_OVF_vect) {
  static int num;
  static int ph;
  static int dtA = 0;
  static int dtB = 5;
  
  if (num >= samples-1) {          // 50 Hz
    if (ph == 0) {          // OC1A as SPWM out
      TCCR1A = 0b10110000;  // clear OC1A, set OC1B on compare match
      dtA = 0;              
      dtB = 5;              
    } else {
      TCCR1A = 0b11100000;  // OC1B as SPWM out
      dtA = 5;
      dtB = 0;
    }
    ph ^= 1;
  }
  OCR1A = int(LUT[num] * percentMod) + dtA;  
  OCR1B = int(LUT[num] * percentMod) + dtB;  

  num++;
  if (num >= samples) {  // toggle left bridge
    delayMicroseconds(60);
    if (ph == 1) {
      digitalWrite(fund1, LOW);     
      digitalWrite(fund2, HIGH);
      phs = 1;
    } else {
      digitalWrite(fund2, LOW);
      digitalWrite(fund1, HIGH);
      phs = 0;
    }
    num = 0;
  }
}
