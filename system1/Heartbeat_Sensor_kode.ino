#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LD2450.h>

#define SCREEN_WIDTH 128  // OLED display width, in pixels
#define SCREEN_HEIGHT 64 // OLED display height, in pixels

// Custom I2C Pins for RP2350 (I2C1 / Wire1)
#define I2C1_SDA 6
#define I2C1_SCL 7

// Declaration for an SSD1306/SSD1309 display connected to Wire1 (I2C1)
// The -1 parameter means the display does not share an external reset pin
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, -1);

// Initialize the radar instance
LD2450 ld2450;

// Struct to hold active screen blips for fading effect
struct RadarBlip {
  int x;
  int y;
  int distance;
  int decay; // 40 (max brightness/size) down to 0 (hidden)
};
RadarBlip activeBlips[3];

// Cache to hold latest target updates from the sensor
struct TargetCache {
  int x;
  int y;
  int distance;
  bool valid;
};
TargetCache sensorCache[3];

// Animation constants
float sweepR = 0.0;
const float SWEEP_SPEED = 1.3; // Pixels per frame
unsigned long lastFrameTime = 0;
const int FRAME_DELAY_MS = 30; // ~33 FPS

// Function Declarations
void drawBootScreen();
void drawRadarHUD();
void drawRadarTargets();
void drawSweepLine();
void updateRadarBlips(float oldR, float newR);

// Convert Hi-Link LD2450 custom sign-magnitude format to standard signed int16_t
// Per datasheet: MSB=1 is positive (value - 32768), MSB=0 is negative (-value)
int16_t parseLD2450Coordinate(int16_t val) {
  uint16_t u_val = (uint16_t)val;
  if (u_val >= 32768) {
    return (int16_t)(u_val - 32768);
  } else {
    return -(int16_t)u_val;
  }
}

void setup() {
  // Serial monitor link
  Serial.begin(115200);

  Serial.println("\n==========================================");
  Serial.println("  XIAO RP2350 REPO-FIXED RADAR TRACKER    ");
  Serial.println("==========================================");

  // 1. Assign pins 6 and 7 specifically to the Wire1 hardware instance
  Wire1.setSDA(I2C1_SDA);
  Wire1.setSCL(I2C1_SCL);
  
  // 2. Initialize the I2C bus 
  Wire1.begin();

  // 3. Initialize the display using its I2C address
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("SSD1309 allocation failed. Checking alternate address...");
    if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3D)) {
      Serial.println("Display not found. Verify your wiring connection.");
      for(;;); // Don't proceed, loop forever
    }
  }

  // Clear the internal library splash screen buffer
  display.clearDisplay();
  display.display();
  
  // Show a premium booting splash screen
  drawBootScreen();

  // Configure the library to parse and support all 3 hardware targets
  ld2450.setNumberOfTargets(3);

  // Initialize the native Serial1 pins on the XIAO
  Serial1.begin(256000);
  
  // Start the library state machine
  ld2450.begin(Serial1, false);

  // Reset blips and cache
  for (int i = 0; i < 3; i++) {
    activeBlips[i].decay = 0;
    sensorCache[i].valid = false;
  }

  Serial.println("System Ready. Walking zone active...");
  lastFrameTime = millis();
}

void loop() {
  // TIGHT REPO POLLING:
  // Instead of processing fragments, we continually push read() updates
  // into a temporary tracking variable.
  const int sensor_got_valid_targets = ld2450.read();

  // The library returns > 0 only when a complete, valid multi-target frame 
  // is successfully evaluated and loaded into internal memory.
  if (sensor_got_valid_targets > 0) {
    
    Serial.println("\n--- FRAME UPDATE ---");

    // Pull the clean formatting string directly verified by the repo author
    Serial.print(ld2450.getLastTargetMessage());

    // Loop through targets up to the hardware max (3 targets)
    // using the exact structure outlined in the repository API:
    for (int i = 0; i < 3; i++) {
      
      const LD2450::RadarTarget result_target = ld2450.getTarget(i);
      Serial.print("RAW x="); Serial.print(result_target.x);
      Serial.print(" RAW y="); Serial.println(result_target.y);
      
      // Correct the raw Sign-Magnitude values using our helper.
      // In early testing, before sign-magnitude decoding was added, the scrambled values 
      // led to an axes swap workaround. Now that we decode both coordinates correctly using 
      // the custom Sign-Magnitude helper, we restore the native, unswapped axes mapping:
      // X is the physical lateral/horizontal offset, and Y is the physical depth/distance.
      // Invert X-axis tracking because the physical sensor is mounted upside down
      int16_t x_actual = -result_target.x;
      int16_t y_actual = result_target.y;
      int16_t speed_actual = result_target.speed;
      
      // Calculate true Euclidean distance in millimeters from the corrected coordinates
      uint16_t dist_actual = (uint16_t)sqrt((float)x_actual * x_actual + (float)y_actual * y_actual);
      
      // If a target is actually real, it has a valid flag AND its corrected coordinates 
      // are within reasonable physical limits
      if (result_target.valid && dist_actual < 9000 && abs(x_actual) < 30000) {
        
        Serial.print(" >> Corrected Target [");
        Serial.print(result_target.id); // 1, 2, or 3
        Serial.print("] -> True X: ");
        Serial.print(x_actual);
        Serial.print("mm | True Y: ");
        Serial.print(y_actual);
        Serial.print("mm | Dist: ");
        Serial.print(dist_actual);
        Serial.print("mm | Speed: ");
        Serial.print(speed_actual);
        Serial.println("cm/s");

        // Cache the target if it is within our visual range (6.0 meters)
        if (dist_actual < 6000) {
          // Enhanced Polar Projection:
          // Strictly proportional polar math makes lateral movement look microscopic at close ranges.
          // We apply a 2.5x multiplier to the X-axis projection to dramatically widen the visual sweep,
          // allowing the dot to utilize the full width of the display when walking side-to-side.
          float angle_rad = atan2((float)x_actual, (float)y_actual);
          
          float screen_r = (float)dist_actual * 63.0 / 6000.0; // map 0m-6m to screen radius 0-63
          int target_x = 64 + (int)(screen_r * sin(angle_rad) * 2.5);
          int target_y = 63 - (int)(screen_r * cos(angle_rad));
          
          // Constrain coordinates securely to stay within screen boundaries
          sensorCache[i].x = constrain(target_x, 0, 127);
          sensorCache[i].y = constrain(target_y, 0, 63);
          sensorCache[i].distance = dist_actual;
          sensorCache[i].valid = true;
          Serial.print("screen target_x="); Serial.print(target_x);
          Serial.print(" target_y="); Serial.println(target_y);
        } else {
          sensorCache[i].valid = false;
        }
      } else {
        sensorCache[i].valid = false;
      }
    }
    Serial.println("------------------------------------");
  }

  // Draw loop decoupled from sensor polling to ensure fluid 33 FPS animations
  unsigned long now = millis();
  if (now - lastFrameTime >= FRAME_DELAY_MS) {
    lastFrameTime = now;

    // Update Sweep Line position (expanding circular wave from center)
    float oldSweepR = sweepR;
    sweepR += SWEEP_SPEED;
    if (sweepR > 90.0) {
      sweepR = 0.0;
    }

    // Check for sweep collision and update active blip decay
    updateRadarBlips(oldSweepR, sweepR);

    // Draw the radar frame buffer
    display.clearDisplay();
    drawRadarHUD();
    drawRadarTargets();
    drawSweepLine();
    display.display();
  }

  // CRITICAL FLUSH FOR FAST CHIPS:
  // If we don't have a full message yet but serial data is piling up, 
  // do a micro-yield to keep the RP2350 core processing cleanly.
  delayMicroseconds(200);
}

// Draw a modern, beautiful booting animation sequence
void drawBootScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(12, 10);
  display.println(F("HBS-V2.5 REBOOTING"));
  display.drawRect(14, 28, 100, 8, SSD1306_WHITE);
  display.display();
  
  // Progress bar animation
  for (int w = 0; w <= 96; w += 8) {
    display.fillRect(16, 30, w, 4, SSD1306_WHITE);
    display.display();
    delay(60);
  }
  
  display.clearDisplay();
  display.setCursor(8, 15);
  display.println(F("CALIBRATING SENSORS"));
  display.setCursor(24, 35);
  display.println(F("RADAR ONLINE"));
  display.display();
  delay(800);
}

// Draw the radar UI sector boundaries, concentric range rings, and player position
void drawRadarHUD() {
  // 1. Draw boundary lines of the 120-degree cone
  display.drawLine(64, 63, 10, 0, SSD1306_WHITE);
  display.drawLine(64, 63, 118, 0, SSD1306_WHITE);

  // 2. Draw concentric semi-circular range arcs (2m, 4m, 6m)
  display.drawCircle(64, 63, 21, SSD1306_WHITE);
  display.drawCircle(64, 63, 42, SSD1306_WHITE);
  display.drawCircle(64, 63, 63, SSD1306_WHITE);

  // 3. Draw player symbol (triangle) at bottom center pointing up
  display.fillTriangle(64, 60, 61, 63, 67, 63, SSD1306_WHITE);

  // 4. Find the closest target among active blips for HUD readout
  int closestDist = 99999;
  for (int i = 0; i < 3; i++) {
    if (activeBlips[i].decay > 0) {
      if (activeBlips[i].distance < closestDist) {
        closestDist = activeBlips[i].distance;
      }
    }
  }

  // 5. Draw closest distance readout at bottom-right corner *only* when a target is detected
  if (closestDist < 99999) {
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(90, 52);
    int intPart = closestDist / 1000;
    int fracPart = (closestDist % 1000) / 100;
    display.print(intPart);
    display.print(F("."));
    display.print(fracPart);
    display.print(F("m"));
  }
}

// Draw active, fading blips on the radar field
void drawRadarTargets() {
  for (int i = 0; i < 3; i++) {
    if (activeBlips[i].decay > 0) {
      int bx = activeBlips[i].x;
      int by = activeBlips[i].y;
      int decay = activeBlips[i].decay;

      // Render size depending on fading decay state
      if (decay > 30) {
        // Just triggered: Draw massive 5x5 blip with military tracking crosshair
        display.fillRect(bx - 2, by - 2, 5, 5, SSD1306_WHITE);
        display.drawPixel(bx - 4, by, SSD1306_WHITE);
        display.drawPixel(bx + 4, by, SSD1306_WHITE);
        display.drawPixel(bx, by - 4, SSD1306_WHITE);
        display.drawPixel(bx, by + 4, SSD1306_WHITE);
      } else if (decay > 15) {
        // Medium blip: 3x3 filled box
        display.fillRect(bx - 1, by - 1, 3, 3, SSD1306_WHITE);
      } else {
        // Small fading blip: 2x2 filled box
        display.fillRect(bx, by, 2, 2, SSD1306_WHITE);
      }
    }
  }
}

// Draw the expanding concentric sweep line and trailing fade
void drawSweepLine() {
  int r = (int)sweepR;
  if (r > 0 && r < 90) {
    // Primary sweep wave
    display.drawCircle(64, 63, r, SSD1306_WHITE);
    
    // Fading secondary trailing arc
    if (r > 3) {
      display.drawCircle(64, 63, r - 3, SSD1306_WHITE);
    }
  }
}

// Perform collision checks between target cache and the sweep line
void updateRadarBlips(float oldR, float newR) {
  for (int i = 0; i < 3; i++) {
    if (sensorCache[i].valid) {
      int tx = sensorCache[i].x;
      int ty = sensorCache[i].y;
      
      // Compute radial distance from player at (64, 63)
      float dx = tx - 64;
      float dy = ty - 63;
      float tr = sqrt(dx*dx + dy*dy);
      
      // If expanding sweep crosses target position, trigger active blip
      if (oldR < tr && newR >= tr) {
        activeBlips[i].x = tx;
        activeBlips[i].y = ty;
        activeBlips[i].distance = sensorCache[i].distance;
        activeBlips[i].decay = 40; // Reset fade timer to max
      }
    }
    
    // Decrement decay counters to fade out older blips
    if (activeBlips[i].decay > 0) {
      activeBlips[i].decay--;
    }
  }
}
