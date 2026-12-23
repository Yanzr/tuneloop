// ESP32 PID bench. The load is a numerical first-order process with delay.
#include <Arduino.h>
constexpr float dt = 0.02f;
float gain, tau, kp, ki, kd, y, previous, integral, derivative, queueU[251];
unsigned long nextTick;
int stepIndex = 601, delayTicks;

void beginRun(String cmd) {
  float g,t,l,p,i,d;
  if (sscanf(cmd.c_str(),"RUN %f %f %f %f %f %f",&g,&t,&l,&p,&i,&d)!=6 ||
      !(g>0 && g<=10 && t>=.05f && t<=20 && l>=0 && l<=5 &&
        p>=0 && p<=100 && i>=0 && i<=100 && d>=0 && d<=50)) {
    Serial.println("ERROR parameters"); return;
  }
  gain=g; tau=t; delayTicks=roundf(l/dt); kp=p; ki=i; kd=d;
  y=previous=integral=derivative=0;
  memset(queueU,0,sizeof(queueU));
  stepIndex=0;
  Serial.println("BEGIN "+cmd);
  nextTick=millis();
}
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(100);
  beginRun("RUN 1.35 1.6 0.48 1.2 0.7 0.15");
}
void loop() {
  if(Serial.available()) beginRun(Serial.readStringUntil('\n'));
  if(stepIndex>600 || (int32_t)(millis()-nextTick)<0) {delay(1);return;}
  nextTick+=20;
  const float e=1-y;
  derivative+=dt/(1.f/12+dt)*((previous-y)/dt-derivative);
  const float proposed=integral+dt*e;
  const float raw=kp*e+ki*proposed+kd*derivative;
  if(!((raw>6 && e>0)||(raw<-6 && e<0))) integral=proposed;
  const float u=fminf(6,fmaxf(-6,kp*e+ki*integral+kd*derivative));
  queueU[stepIndex%251]=u;
  Serial.printf("DATA,%.2f,%.6f,%.6f\n",stepIndex*dt,u,y);
  previous=y;
  y+=(gain*queueU[(stepIndex+251-delayTicks)%251]-y)*(1-expf(-dt/tau));
  if(++stepIndex==601) Serial.println("END");
}
