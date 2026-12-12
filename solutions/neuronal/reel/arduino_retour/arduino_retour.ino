#include <Arduino.h>
#include <util/atomic.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// 0 : dernier brochage confirme sur photo. 1 : arduino.ino du depot.
#define PROFIL_DEPOT 0
#if PROFIL_DEPOT
const uint8_t DIR_G=7, PWM_G=6, DIR_D=4, PWM_D=5;
const uint8_t GA=2, GB=3, DA=18, DB=19;
#else
const uint8_t DIR_G=2, PWM_G=3, DIR_D=4, PWM_D=5;
const uint8_t GA=19, GB=18, DA=20, DB=21;
#endif
// Conventions du fichier arduino.ino : moteur droit inverse.
const int8_t MOTOR_G=1, MOTOR_D=-1, ENCODER_G=1, ENCODER_D=1;
const double RAYON=.10, ENTRAXE=.515;
const double CPR_G=64.0*131.0, CPR_D=64.0*131.0;
// Gains repris de arduino.ino ; aucun reglage moteur pretendu ici.
const double KP=4., KI=20., KD=.02, KF=2., KP_W=.8, KI_W=1.5;
const uint32_t CONTROL_US=7813, REPORT_US=100000, WATCHDOG_MS=500;
volatile int32_t countG=0,countD=0;
volatile uint8_t prevG=0,prevD=0;
bool armed=false;
double targetV=0,targetW=0,currentV=0,currentW=0;
double rpmG=0,rpmD=0,sumG=0,sumD=0,oldErrG=0,oldErrD=0,sumW=0;
uint8_t kickG=0,kickD=0;
uint32_t lastControl=0,lastReport=0,lastCommand=0,sequence=0;
int32_t controlG=0,controlD=0,reportG=0,reportD=0;
char buffer[80];uint8_t used=0;bool overflow=false;
int8_t step(uint8_t a,uint8_t b){
 static const int8_t table[16]={0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
 return table[(a<<2)|b];
}
void irqG(){uint8_t s=(digitalRead(GA)<<1)|digitalRead(GB);countG+=ENCODER_G*step(prevG,s);prevG=s;}
void irqD(){uint8_t s=(digitalRead(DA)<<1)|digitalRead(DB);countD+=ENCODER_D*step(prevD,s);prevD=s;}
void snapshot(int32_t &g,int32_t &d){ATOMIC_BLOCK(ATOMIC_RESTORESTATE){g=countG;d=countD;}}
void motor(int out,uint8_t pwm,uint8_t dir,int8_t sign){
 out=constrain(out,-255,255);if(out>0&&out<20)out=20;if(out<0&&out>-20)out=-20;
 out*=sign;digitalWrite(dir,out<0?HIGH:LOW);analogWrite(pwm,abs(out));
}
void stop(){
 armed=false;targetV=targetW=currentV=currentW=0;sumG=sumD=sumW=0;oldErrG=oldErrD=0;kickG=kickD=0;
 analogWrite(PWM_G,0);analogWrite(PWM_D,0);
}
void info(){
 Serial.println(F("RETOUR_ROBOT_V1"));
 Serial.print(F("GEOM:"));Serial.print(ENTRAXE,6);Serial.print(',');Serial.print(RAYON,6);Serial.print(',');Serial.print(CPR_G,1);Serial.print(',');Serial.print(CPR_D,1);Serial.println(F(",100"));
 Serial.print(F("PINS:"));Serial.print(DIR_G);Serial.print(',');Serial.print(PWM_G);Serial.print(',');Serial.print(GA);Serial.print(',');Serial.print(GB);Serial.print(',');Serial.print(DIR_D);Serial.print(',');Serial.print(PWM_D);Serial.print(',');Serial.print(DA);Serial.print(',');Serial.println(DB);
}
bool number(const char *s,double &v){char *end;v=strtod(s,&end);return end!=s&&*end=='\0'&&isfinite(v);}
void parse(char *line){
 if(!strcmp(line,"?")){info();return;}
 if(!strcmp(line,"STOP")){stop();return;}
 if(!strcmp(line,"ARM")){stop();armed=true;lastCommand=millis();return;}
 if(line[0]=='M'){
  char *sep=strchr(line+1,':');double v,w;
  if(!sep){stop();return;}*sep='\0';
  if(!number(line+1,v)||!number(sep+1,w)||fabs(v)>.201||fabs(w)>.201){stop();return;}
  if(armed){targetV=v;targetW=w;lastCommand=millis();}
 }
}
double slew(double now,double wanted,double acc,double dec,double dt){
 double rate=fabs(wanted)>fabs(now)?acc:dec;
 if(now*wanted<0)wanted=0;
 return now+constrain(wanted-now,-rate*dt,rate*dt);
}
double pid(double wanted,double measured,double dt,double &sum,double &old,uint8_t &kick){
 if(fabs(wanted)<.01&&fabs(measured)<1){sum=old=0;kick=0;return 0;}
 double e=wanted-measured;sum=constrain(sum+e*dt,-4.,4.);
 bool slip=fabs(e)>30;if(slip)sum*=.5;
 double out=KP*e+KI*sum+KD*(e-old)/dt+KF*wanted;old=e;
 if(slip)out*=.6;
 if(fabs(wanted)>1&&fabs(measured)<2&&kick<20){out+=(wanted>0?45:-45);kick++;}
 else if(fabs(measured)>=2)kick=0;
 return constrain(out,-255.,255.);
}
void control(uint32_t now){
 double dt=(uint32_t)(now-lastControl)*1e-6;lastControl=now;
 int32_t g,d;snapshot(g,d);int32_t dg=g-controlG,dd=d-controlD;controlG=g;controlD=d;
 double rawG=dg*60./(CPR_G*dt),rawD=dd*60./(CPR_D*dt);
 double alpha=(fabs(rawG)<5||fabs(rawD)<5)?.15:.30;
 rpmG=alpha*rawG+(1-alpha)*rpmG;rpmD=alpha*rawD+(1-alpha)*rpmD;
 if(!armed){analogWrite(PWM_G,0);analogWrite(PWM_D,0);return;}
 currentV=slew(currentV,targetV,.16,.22,dt);currentW=slew(currentW,targetW,.5,.5,dt);
 double measuredW=(rpmD-rpmG)*2*PI*RAYON/(60*ENTRAXE),wc=currentW;
 if(fabs(currentV)>.02||fabs(currentW)>.02){double e=currentW-measuredW;sumW=constrain(sumW+e*dt,-.5,.5);wc+=KP_W*e+KI_W*sumW;}
 else sumW=0;
 double wantedG=(currentV-wc*ENTRAXE/2)*60/(2*PI*RAYON),wantedD=(currentV+wc*ENTRAXE/2)*60/(2*PI*RAYON);
 motor((int)pid(wantedG,rpmG,dt,sumG,oldErrG,kickG),PWM_G,DIR_G,MOTOR_G);
 motor((int)pid(wantedD,rpmD,dt,sumD,oldErrD,kickD),PWM_D,DIR_D,MOTOR_D);
}
void report(uint32_t now){
 int32_t g,d;snapshot(g,d);
 Serial.print(F("ENC:"));Serial.print(sequence++);Serial.print(',');Serial.print((uint32_t)(now-lastReport)/1000.,3);Serial.print(',');Serial.print(g-reportG);Serial.print(',');Serial.println(d-reportD);
 reportG=g;reportD=d;lastReport=now;
}
void setup(){
 Serial.begin(57600);pinMode(DIR_G,OUTPUT);pinMode(PWM_G,OUTPUT);pinMode(DIR_D,OUTPUT);pinMode(PWM_D,OUTPUT);stop();
 pinMode(GA,INPUT_PULLUP);pinMode(GB,INPUT_PULLUP);pinMode(DA,INPUT_PULLUP);pinMode(DB,INPUT_PULLUP);
 prevG=(digitalRead(GA)<<1)|digitalRead(GB);prevD=(digitalRead(DA)<<1)|digitalRead(DB);
 attachInterrupt(digitalPinToInterrupt(GA),irqG,CHANGE);attachInterrupt(digitalPinToInterrupt(GB),irqG,CHANGE);attachInterrupt(digitalPinToInterrupt(DA),irqD,CHANGE);attachInterrupt(digitalPinToInterrupt(DB),irqD,CHANGE);
 lastControl=lastReport=micros();info();
}
void loop(){
 while(Serial.available()){
  char c=Serial.read();if(c=='\r')continue;
  if(c=='\n'){if(overflow)stop();else{buffer[used]='\0';parse(buffer);}used=0;overflow=false;}
  else if(used<sizeof(buffer)-1)buffer[used++]=c;else overflow=true;
 }
 if(armed&&(uint32_t)(millis()-lastCommand)>WATCHDOG_MS)stop();
 uint32_t now=micros();if((uint32_t)(now-lastControl)>=CONTROL_US)control(now);
 now=micros();if((uint32_t)(now-lastReport)>=REPORT_US)report(now);
}
