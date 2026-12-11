#include <Wire.h>  // Include the I2C communication library
#include <math.h> // for use mathematical functions
#include <driver/i2s.h> // for use i2s interfacing


// for ble
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

#define DEBUG_SERIAL 1


#define AMPLITUDE pow(2, 31) * ((float)vrms / 707.0f)

#define TLV_ADDR 0x18

#define I2C_SDA 21
#define I2C_SCL 22

#define RESET_PIN 13

#define I2S_BCLK   26
#define I2S_LRCLK  25
#define I2S_DOUT   33
#define I2S_DIN   32
#define I2S_MCLK  35


#define SAMPLE_RATE 48000


#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
//#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define VRMS_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define RESET_UUID "beb5483e-36e1-4688-b7f5-ea07361b26b8"
#define FREQ_UUID "beb5483e-36e1-4688-b7f5-ea07361b26fe"
#define FREQ_TABLE_UUID "beb5483e-36e1-4688-b7f5-ea07361b26aa"


long int packetcounter = 0;

uint32_t header = 0xDEADBEEF;

int32_t buffer[11*1024];
int32_t sb[512];

int lastpage = 0;

uint32_t vrms = 180;
uint32_t frequencyuint32 = 1000;

float playtime = 0.34133f;

uint32_t freqtable[11 + 1] = {11,125,250,500,750,1000,1500,2000,3000,4000,6000,8000};

uint32_t len = sizeof(buffer);

// reset variable 

bool reset = false;

float gtime = 0.0f;

#define SINGLE_TONE_PLAY_TIME 0.02133

uint32_t playpacketcountermax = 44;
uint32_t readpacketcountermax = 49;


class BoolCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pchar) {
    String sval = pchar->getValue();
    reset = true;
  }

  void onRead(BLECharacteristic* pChar) {
    // when client reads back, return current stored value
    pChar->setValue((uint8_t*)&reset, sizeof(reset));
    Serial.println("Client read the characteristic");
  }
};

void printstrtohex(std::string s) {
  for (size_t i = 0; i < s.size(); i++) {
    Serial.printf("%02X ", (uint8_t)s[i]);
  }

  Serial.println();
}




class Uint32ArrayCallback : public BLECharacteristicCallbacks {

    uint32_t* array;

public:

    Uint32ArrayCallback(uint32_t* a) {
        array = a;
    }

    void onWrite(BLECharacteristic* pChar) {

    uint8_t* data = pChar->getData();
    size_t len = pChar->getLength();

    Serial.printf("Received %u bytes\n", len);

    if (len < 4) {
        Serial.println("Packet too short");
        return;
    }

    uint32_t fcount;
    memcpy(&fcount, data, sizeof(uint32_t));

    Serial.printf("Count = %u\n", fcount);

    if (fcount > 11) {
        Serial.println("Too many frequencies");
        return;
    }

    size_t expected = (fcount + 1) * sizeof(uint32_t);

    if (len < expected) {
        Serial.println("Incomplete packet");
        return;
    }

    memcpy(array, data, expected);

    for (uint32_t i = 0; i < fcount + 1; i++) {
        Serial.printf("%u : %u\n", i, array[i]);
    }

    playpacketcountermax = fcount*4;
    readpacketcountermax = fcount*4 + 5;
}
};

// callback for ble server so when device is disconnected then ble is start to advertise
class ServerCDCallback : public BLEServerCallbacks {

  void onConnect(BLEServer* server) {
    #ifdef DEBUG_SERIAL
      Serial.println("Connected");
    #endif
  }

  void onDisconnect(BLEServer* server) {
    #ifdef DEBUG_SERIAL
      Serial.println("Disconnected");
    #endif

    BLEDevice::startAdvertising();
  }
};



class Uint32Callback : public BLECharacteristicCallbacks {

  uint32_t* uptr = nullptr;

public :
  Uint32Callback(uint32_t* ptr) {
    uptr = ptr;
  }

  void onWrite(BLECharacteristic* pChar) {
    String sval = pChar->getValue();
    std::string raw = std::string(sval.c_str());

    uint32_t val = 0;
    memcpy(&val, raw.data(), sizeof(uint32_t));
    #ifdef DEBUG_SERIAL
      printstrtohex(raw);
    #endif
    *uptr = val;
    Serial.println(val);
  }

  void onRead(BLECharacteristic* pChar) {
    // when client reads back, return current stored value
    pChar->setValue((uint8_t*)uptr, sizeof(uint32_t));
  }
};  


void playTone() {
  static float phase = 0.0f;

  int32_t index = gtime / SINGLE_TONE_PLAY_TIME;

  int32_t freqindex = index/2;
  int32_t silent = index%2;

 

  uint32_t freq = freqtable[1+freqindex];
  if(silent)
    freq = 0;

  Serial.printf("%d\n",freq);

  const float inc = 2.0f * M_PI * freq / (float)SAMPLE_RATE;

  const int N = 512;
  static int32_t buf[512];  // mono only
  for (int i = 0; i < N; i++) {
      int32_t s = AMPLITUDE * sinf(phase);
      buf[i] = s;
      phase += inc;
      if (phase >= 2.0f * M_PI) phase -= 2.0f * M_PI;
  }
  size_t written = 0;
  i2s_write(I2S_NUM_0, buf, sizeof(buf), &written, portMAX_DELAY);
  //i2s_read(I2S_NUM_0, buf, sizeof(buf), &written, ])
  if (written != sizeof(buf))
    Serial.printf("i2s_write short: %u / %u\n", written, sizeof(buf));
}

void tlv_write(uint8_t device_address, uint8_t page, uint8_t reg_address, uint8_t data) {

  uint8_t err;
  if(page != lastpage) {
    lastpage = page;
    Wire.beginTransmission(device_address);
    Wire.write((uint8_t)0);
    Wire.write(page);
    err = Wire.endTransmission();
    if(err != 0) {
      Serial.println("Error in page set.");
    }

    
  }

  Wire.beginTransmission(device_address);
    Wire.write(reg_address);
    Wire.write(data);
    err = Wire.endTransmission();
    if(err != 0) {
      Serial.printf("Error in Register %d set\n", reg_address);
      Serial.printf("Error code : %d\n", err);
    }
}


void tlv_init() {
  
  tlv_write(TLV_ADDR, 0, 2, 0b00000000); // set ADC and DAC sample rate fs / 1
  tlv_write(TLV_ADDR, 0, 7, 0b00001010); // set ADC and DAC sample rate to 48kHz, power up ADC and DAC, enable auto clock detection
  tlv_write(TLV_ADDR, 0, 3, 0b10010001); // PLL Q AND P Value
  tlv_write(TLV_ADDR, 0, 4, 0b01000000); // PLL J Value
  tlv_write(TLV_ADDR, 0, 11, 0b00000001); // set PLL R values and ADC DAC overflow bits
  tlv_write(TLV_ADDR, 0, 5, 0b00000000); // set pll D value first 8 msb
  tlv_write(TLV_ADDR, 0, 6, 0b00000000); // set pll D value last 6 lsb 
  tlv_write(TLV_ADDR, 0, 101, 0b00000000); // set tlv clock in
  tlv_write(TLV_ADDR, 0, 102, 0b10100010); // set clkdivin source, and pllclk source
  tlv_write(TLV_ADDR, 0, 8, 0b00000000); // set clock direction
  tlv_write(TLV_ADDR, 0, 9, 0b00110000); // set interface mode of i2s, and word length
  tlv_write(TLV_ADDR, 0, 10, 0b00000000); // set i2s data offset and i2s data delay
  tlv_write(TLV_ADDR, 0, 41,  0b00000010); // set left and right channel volume and switching control
  tlv_write(TLV_ADDR, 0, 43, 0b00000000); // set gain and enable and disable dac mute
  tlv_write(TLV_ADDR, 0, 37, 0b11010000); // set output type, and power up DAC 
  tlv_write(TLV_ADDR, 0, 38, 0b00001000); // SET hprcom output driver
  tlv_write(TLV_ADDR, 0, 64, 0b10000000); // dac r1 to hprout
  tlv_write(TLV_ADDR, 0, 47, 0b10000000); // i dont know
  tlv_write(TLV_ADDR, 0, 51, 0b00001101); // SET HPLOUT PARAMETERS // and set output volume level of hplout
  tlv_write(TLV_ADDR, 0, 65, 0b00001101); // SET HPROUT PARAMETERS
  //tlv_write(TLV_ADDR, 0, 68, 0b10000000); // set dacl to hprcom 

  //tlv_write(TLV_ADDR, 0, 36, 0b11000000); // for set power up ADC left and right and set gains of pga
  tlv_write(TLV_ADDR, 0, 15, 0b00000000); // enable left adc pga and set its gain
  tlv_write(TLV_ADDR, 0, 17, 0b00001111); // for set mic2l/mic2r to adc path to left adc only with mixer gain its only for single ended input
  tlv_write(TLV_ADDR, 0, 19, 0b01111100); // power up left adc channel and set mic1l

  //tlv_write(TLV_ADDR, 0, 12, 0b01000000); // on high pass filter after left adc



  // for route pga l to hpl
  //tlv_write(TLV_ADDR, 0, 46, 0b10000000); // set rout pgal to hpl

}

void init_i2s() {
  i2s_config_t cfg = {
    .mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX),
    .sample_rate          = SAMPLE_RATE,
    .bits_per_sample      = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count        = 8,
    .dma_buf_len          = 128,
    .use_apll             = false,
    .tx_desc_auto_clear   = true,
    .fixed_mclk           = SAMPLE_RATE * 256   // 256 * Fs MCLK to WM8960
  };

  i2s_pin_config_t pins = {        
    .bck_io_num   = I2S_BCLK,
    .ws_io_num    = I2S_LRCLK,
    .data_out_num = I2S_DOUT,
    .data_in_num  = I2S_DIN
  };

  esp_err_t e;
  e = i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  #ifdef DEBUG_SERIAL
    Serial.printf("i2s_driver_install: %s\n", esp_err_to_name(e));
  #endif

  e = i2s_set_pin(I2S_NUM_0, &pins);
  #ifdef DEBUG_SERIAL
    Serial.printf("i2s_set_pin: %s\n", esp_err_to_name(e));
  #endif

  e = i2s_set_clk(I2S_NUM_0, SAMPLE_RATE, I2S_BITS_PER_SAMPLE_32BIT, I2S_CHANNEL_MONO);
  #ifdef DEBUG_SERIAL
    Serial.printf("i2s_set_clk: %s\n", esp_err_to_name(e));
  

    Serial.println("I2S init done");
  #endif
}


void ble_init() {
  BLEDevice::init("ESP32 Wroom32");
  BLEServer* pserver = BLEDevice::createServer();

  BLEService* pservice = pserver->createService(SERVICE_UUID);
  BLECharacteristic *vrmschar = pservice->createCharacteristic(
    VRMS_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE 
  );

  BLECharacteristic *freqchar = pservice->createCharacteristic(
    FREQ_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE 
  );

  BLECharacteristic *resetchar = pservice->createCharacteristic(
    RESET_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE 
  );

  BLECharacteristic* freqtablechar = pservice->createCharacteristic(
    FREQ_TABLE_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE 
  );

  vrmschar->setCallbacks(new Uint32Callback(&vrms));
  freqchar->setCallbacks(new Uint32Callback(&frequencyuint32));
  resetchar->setCallbacks(new BoolCallback());
  freqtablechar->setCallbacks(new Uint32ArrayCallback(freqtable));
  pserver->setCallbacks(new ServerCDCallback());
  pservice->start();

  BLEDevice::startAdvertising();

}

void setup() {
  // Initialize Serial communication for debugging
  Serial.begin(500000);
  
  // Wait a moment for Serial to stabilize
  delay(1000);

  pinMode(RESET_PIN, OUTPUT);
  digitalWrite(RESET_PIN, LOW);
  delay(100);

  digitalWrite(RESET_PIN, HIGH);
  
  // Initialize the I2C bus
  // If you used GPIO 21 (SDA) and GPIO 22 (SCL), this works automatically
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  Wire.beginTransmission(TLV_ADDR);
  uint8_t err = Wire.endTransmission();

  Serial.printf("err Code of i2c : %d\n", err);
  
  tlv_init();
  init_i2s();

  ble_init();

  //Serial.println("tlv init done.");
}

void loop() {

  unsigned long smillis = millis();
  if(reset) {
    reset = false;
    gtime = 0.0f;
    packetcounter = 0;
  }


  

  //playTone();
  if(packetcounter < playpacketcountermax) {
    Serial.printf("%d p\n", packetcounter);
    playTone();
  }
  //playTone();
  

  if(packetcounter < readpacketcountermax && (packetcounter-5) % 4 <= 1 && packetcounter >= 5) {


  
    // put your main code here, to run repeatedly:
    //int32_t buffer[256];
    size_t bytes_read;


    i2s_read(I2S_NUM_0, sb, sizeof(sb), &bytes_read, portMAX_DELAY);


    
   
    int32_t max = INT32_MIN;
    int32_t min = INT32_MAX;
    for(unsigned int i = 0; i<512; i++) {
      int32_t pindex = (packetcounter-5)/4;
      int32_t m = (packetcounter-5)%2;
    
      buffer[pindex*1024 + m*512 + i] = sb[i];
      
    }


    
    
  }

  
  packetcounter++;

  if(packetcounter == 49) {
    
    
    Serial.write((uint8_t*)&header, 4);
    Serial.write((uint8_t*)&len, sizeof(uint32_t));
    Serial.write((uint8_t*)buffer, freqtable[0]*4*1024);
    Serial.flush();

    
    
    //packetcounter = 0;
  }

  
 
  
  unsigned long emillis = millis();
  gtime += ((float)emillis - (float)smillis)/1000.0f;
}