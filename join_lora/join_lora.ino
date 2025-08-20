#include <lmic.h>
#include <hal/hal.h>
#include <SPI.h>
#include <DHT.h>

#define DHTPIN A0
#define DHTTYPE DHT11
#define SOIL_PIN A1
#define POMPE_PIN 11
#define TX_INTERVAL 60
#define SEUIL_SOL_SECHERESSE 30
#define POMPE_DUREE_MS 4000

DHT dht(DHTPIN, DHTTYPE);

static const u1_t PROGMEM APPEUI[8] = {0x21,0x11,0x11,0x11,0x11,0x11,0x11,0x21};
static const u1_t PROGMEM DEVEUI[8] = {0x21,0x22,0x22,0x22,0x22,0x22,0x22,0x21};
static const u1_t PROGMEM APPKEY[16] = {0x21,0x22,0x22,0x22,0x22,0x22,0x22,0x22,
                                        0x22,0x22,0x22,0x22,0x22,0x22,0x22,0x21};

void os_getArtEui(u1_t* buf){memcpy_P(buf,APPEUI,8);}
void os_getDevEui(u1_t* buf){memcpy_P(buf,DEVEUI,8);}
void os_getDevKey(u1_t* buf){memcpy_P(buf,APPKEY,16);}

static osjob_t sendjob;
const lmic_pinmap lmic_pins={8,LMIC_UNUSED_PIN,4,{7,6,LMIC_UNUSED_PIN}};
unsigned long pompeStart=0;

int soilPct(int v){return constrain(map(v,1023,300,0,100),0,100);}
void pompeOn(){digitalWrite(POMPE_PIN,HIGH);pompeStart=millis();}
void pompeOff(){digitalWrite(POMPE_PIN,LOW);}

void do_send(osjob_t*){
  if(LMIC.opmode&OP_TXRXPEND)return;
  float t=dht.readTemperature(),h=dht.readHumidity();
  int sRaw=analogRead(SOIL_PIN),s=soilPct(sRaw);
  if(isnan(t)||isnan(h))t=h=0;
  if(s<SEUIL_SOL_SECHERESSE&&digitalRead(POMPE_PIN)==LOW)pompeOn();
  uint8_t p[6]={highByte((int16_t)(t*10)),lowByte((int16_t)(t*10)),
               highByte((int16_t)(h*10)),lowByte((int16_t)(h*10)),
               highByte(sRaw),lowByte(sRaw)};
  LMIC_setTxData2(1,p,sizeof(p),1);
}

void onEvent(ev_t ev){
  switch(ev){
    case EV_JOINING: Serial.println("Joining..."); break;
    case EV_JOINED: Serial.println("Joined"); LMIC_setLinkCheckMode(0); do_send(&sendjob); break;
    case EV_TXCOMPLETE:
      Serial.println("TX complete");
      if(LMIC.dataLen){
        uint8_t port=LMIC.frame[LMIC.dataBeg-1],cmd=LMIC.frame[LMIC.dataBeg];
        Serial.print("Downlink port ");Serial.print(port);
        Serial.print(" cmd 0x");if(cmd<16)Serial.print('0');Serial.println(cmd,HEX);
        if(port==2)cmd==0x01?pompeOn():pompeOff();
      }
      os_setTimedCallback(&sendjob,os_getTime()+sec2osticks(TX_INTERVAL),do_send);
      break;
    default: break;
  }
}

void setup(){
  Serial.begin(9600);delay(2000);Serial.println("Démarrage...");
  dht.begin();
  pinMode(POMPE_PIN,OUTPUT);
  pompeOff();
  os_init();LMIC_reset();
  LMIC_setClockError(MAX_CLOCK_ERROR*1/100);
  LMIC_setDrTxpow(DR_SF7,14);
  LMIC_startJoining();
}

void loop(){
  os_runloop_once();
  if(digitalRead(POMPE_PIN)==HIGH&&millis()-pompeStart>=POMPE_DUREE_MS)pompeOff();
}
