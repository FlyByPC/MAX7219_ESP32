#include <Arduino.h>
#include <SPI.h>

// ---------- Wiring (per your request) ----------
static constexpr int PIN_DIN = 27;  // MOSI
static constexpr int PIN_CS  = 26;  // CS / LOAD
static constexpr int PIN_CLK = 25;  // SCK

// ---------- MAX7219 registers ----------
static constexpr uint8_t REG_NOOP        = 0x00;
static constexpr uint8_t REG_DIGIT0      = 0x01; // row 0
static constexpr uint8_t REG_DIGIT7      = 0x08; // row 7
static constexpr uint8_t REG_DECODE_MODE = 0x09;
static constexpr uint8_t REG_INTENSITY   = 0x0A;
static constexpr uint8_t REG_SCAN_LIMIT  = 0x0B;
static constexpr uint8_t REG_SHUTDOWN    = 0x0C;
static constexpr uint8_t REG_DISPLAYTEST = 0x0F;

// ---------- Display geometry ----------
static constexpr uint8_t MODULES = 4;          // four 8x8 modules
static constexpr uint8_t WIDTH   = 8 * MODULES; // 32
static constexpr uint8_t HEIGHT  = 8;

// ---- Orientation probes (set true/false and re-upload) ----
static constexpr bool FlipModuleX  = true; // mirror inside each 8x8 (left<->right)
static constexpr bool FlipModuleY  = true; // flip rows inside each 8x8 (top<->bottom)
static constexpr bool FlipDisplayX = false; // reverse module order across the chain
static constexpr bool FlipDisplayY = false; // flip the whole 32x8 vertically

class Matrix32x8 {
public:
  // Framebuffer: [y][x] where x=0..31, y=0..7
  // Values are uint8_t as requested. By default: 0=off, >0=on.
  uint8_t fb[HEIGHT][WIDTH];

  void begin() {
    // Use ESP32 SPI with custom pins (MISO unused)
    SPI.begin(PIN_CLK, -1, PIN_DIN, PIN_CS);
    pinMode(PIN_CS, OUTPUT);
    digitalWrite(PIN_CS, HIGH);

    // Init all cascaded MAX7219s
    sendCommandAll(REG_DISPLAYTEST, 0x00); // test off
    sendCommandAll(REG_SCAN_LIMIT,  0x07); // scan all 8 rows
    sendCommandAll(REG_DECODE_MODE, 0x00); // no BCD decode (we're driving a matrix)
    setBrightness(8);                      // 0..15
    sendCommandAll(REG_SHUTDOWN,    0x01); // normal operation

    clear();
    update(); // push blank frame
  }

  void clear() {
    memset(fb, 0, sizeof(fb));
  }

  // Set global brightness (MAX7219 intensity): 0..15
  void setBrightness(uint8_t intensity0to15) {
    if (intensity0to15 > 15) intensity0to15 = 15;
    sendCommandAll(REG_INTENSITY, intensity0to15);
  }

  // Set a single pixel. val: 0=off, >0=on (stored as-is).
  void setPixel(int x, int y, uint8_t val = 255) {
    if (x < 0 || x >= WIDTH || y < 0 || y >= HEIGHT) return;
    fb[y][x] = val;
  }

  // Convenience: turn pixel on/off
  void pixelOn(int x, int y)  { setPixel(x, y, 255); }
  void pixelOff(int x, int y) { setPixel(x, y, 0); }

  uint8_t getPixel(int x, int y) const {
    if (x < 0 || x >= WIDTH || y < 0 || y >= HEIGHT) return 0;
    return fb[y][x];
  }

  // Bulk write helper: copy in a user-provided 32x8 array [y][x]
  void loadFromArray(const uint8_t src[HEIGHT][WIDTH]) {
    memcpy(fb, src, sizeof(fb));
  }

  // Push the framebuffer to the display chain.
  // Default behavior: any nonzero fb[y][x] is ON.
  void update() {
    // MAX7219 rows are addressed 1..8 (REG_DIGIT0..REG_DIGIT7)
    for (uint8_t y = 0; y < HEIGHT; y++) {
      // Build and send one "row write" across all modules.
      // Important: for daisy-chain, you shift data for the LAST module first.
      digitalWrite(PIN_CS, LOW);
      spiBeginFast_();

      for (int8_t m = MODULES - 1; m >= 0; m--) {
        uint8_t rowByte = rowByteForModule(y, (uint8_t)m);
        SPI.transfer(REG_DIGIT0 + y);
        SPI.transfer(rowByte);
      }

      spiEnd_();
      digitalWrite(PIN_CS, HIGH);
    }
  }

private:
  // Convert fb[y][x] for module m into an 8-bit row bitmap.
  // Assumption (common on many modules):
  // - module 0 is the LEFT-most 8 columns (x=0..7)
  // - within a module, bit7 corresponds to leftmost column, bit0 to rightmost
uint8_t rowByteForModule(uint8_t yReg, uint8_t moduleIndexReg) const {
  // yReg: which *physical* MAX7219 row register we are writing (0..7)
  // moduleIndexReg: which *physical* module in the chain we're targeting (0..MODULES-1)

  // Map physical module index -> which logical 8-column slice to read from framebuffer
  uint8_t moduleIndexFb = moduleIndexReg;
  if (FlipDisplayX) {
    moduleIndexFb = (MODULES - 1) - moduleIndexFb;
  }

  // Map physical row register -> which framebuffer row to read
  uint8_t yFb = yReg;
  if (FlipDisplayY) yFb = 7 - yFb;   // whole-display vertical flip
  if (FlipModuleY)  yFb = 7 - yFb;   // additional per-module flip (often redundant, but useful)

  // Base X for the selected module slice in the framebuffer
  const uint8_t xBase = moduleIndexFb * 8;

  // Build the 8-bit row value.
  // Baseline assumption (same as earlier): physical column 0 uses bit7, column 7 uses bit0.
  uint8_t b = 0;

  for (uint8_t xColReg = 0; xColReg < 8; xColReg++) {
    // xColReg is the physical column index within this module (0..7)

    // Which framebuffer column should drive this physical column?
    uint8_t xColFb = xColReg;
    if (FlipModuleX) xColFb = 7 - xColFb; // mirror within the 8x8

    const uint8_t xFb = xBase + xColFb;

    // Which bit corresponds to this physical column?
    const uint8_t bitPos = 7 - xColReg;   // baseline wiring assumption

    if (fb[yFb][xFb] != 0) {
      b |= (1u << bitPos);
    }
  }

  return b;
}

  void sendCommandAll(uint8_t reg, uint8_t data) {
    // Send the same (reg,data) to every module in the chain.
    digitalWrite(PIN_CS, LOW);
    spiBeginFast_();
    for (uint8_t i = 0; i < MODULES; i++) {
      SPI.transfer(reg);
      SPI.transfer(data);
    }
    spiEnd_();
    digitalWrite(PIN_CS, HIGH);
  }

  void spiBeginFast_() {
    // MAX7219 can handle fairly high SPI clocks. 10MHz is usually safe.
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
  }

  void spiEnd_() {
    SPI.endTransaction();
  }
};

Matrix32x8 matrix;

// -------------------- Example usage --------------------

int db[32][8][2];

void setup() {
  Serial.begin(115200);
  matrix.begin();
  matrix.setBrightness(1);
  matrix.clear();

  for(int x=0;x<32;x++){
    for(int y=0;y<8;y++){
      if(rand()%2){
        db[x][y][0]=1;
        matrix.setPixel(x,y,255);
        }
      else{
        db[x][y][0]=0;
        }
      }//y
    }//x

  matrix.update();

  delay(1000);
  
  }

void rotateDown(){
  for(int x=0;x<32;x++){
    db[x][0][1]=rand()%2&rand()%2; //25% at random
    for(int y=1;y<8;y++){
      db[x][y][1]=db[x][(y-1)%8][0];
      }
    }
  for(int x=0;x<32;x++){
    for(int y=0;y<8;y++){
      db[x][y][0]=db[x][y][1];
      }
    }
  }


void loop() {

  matrix.clear();
  for(int x=0;x<32;x++){
    for(int y=0;y<8;y++){
      matrix.setPixel(x,y,db[x][y][0]*255);
      }
    }
  
  matrix.update();

  rotateDown();
  delay(200);
}
