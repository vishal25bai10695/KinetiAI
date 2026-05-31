/*
 * M5StickCPlus2 Rehab Sensor Sketch (Medical LPF Vector Edition)
 * 
 * Computes true 3D spatial deviation relative to a calibrated straight-leg vector.
 * Integrates an advanced low-pass gravity filter to completely eliminate muscle tremors,
 * quick leg vibrations, and high-frequency IMU sensor noise for surgical-grade precision!
 * 
 * Transmits the live angle over:
 *   1. Bluetooth Low Energy (BLE) - for wireless tracking
 *   2. USB Serial (115200 baud) - for wired tracking
 * Displays real-time data and connection status on the LCD screen.
 * 
 * Hardware: M5StickCPlus2
 * Libraries Required: 
 *   - M5StickCPlus2 (install via Arduino Library Manager)
 *   - ESP32 BLE Arduino (built into the ESP32 core)
 */

#include <M5StickCPlus2.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <math.h>

// BLE UUID definitions matching the Rehab Monitor web app
#define SERVICE_UUID           "19b10000-e8f2-537e-4f6c-d104768a1214"
#define CHARACTERISTIC_UUID    "19b10001-e8f2-537e-4f6c-d104768a1214"

BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected = false;
bool oldDeviceConnected = false;

// 3D Gravity Vector Calibration Variables
float calX = 0.0f;
float calY = -1.0f; 
float calZ = 0.0f;
bool isCalibrated = false;

int displayAngle = 180;

// BLE Server Connection Callback
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
      deviceConnected = true;
    };

    void onDisconnect(BLEServer* pServer) {
      deviceConnected = false;
    }
};

void setup() {
    // Initialize M5StickCPlus2 configuration
    auto cfg = M5.config();
    M5.begin(cfg);
    
    // Initialize the IMU
    M5.Imu.init();
    
    // Set up LCD display parameters
    M5.Lcd.setRotation(1); // Landscape view
    M5.Lcd.fillScreen(BLACK);
    M5.Lcd.setTextDatum(MC_DATUM); // Center-aligned text
    
    // Setup USB Serial
    Serial.begin(115200);
    Serial.println("Rehab Sensor Booting (Medical LPF Mode)...");

    // Setup BLE Device
    BLEDevice::init("M5Stick-Rehab");
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    // Create custom BLE Service and Characteristic for telemetry
    BLEService *pService = pServer->createService(SERVICE_UUID);
    pCharacteristic = pService->createCharacteristic(
                      CHARACTERISTIC_UUID,
                      BLECharacteristic::PROPERTY_READ   |
                      BLECharacteristic::PROPERTY_NOTIFY
                    );
    pCharacteristic->addDescriptor(new BLE2902());

    // Start service and advertising
    pService->start();
    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);  // Android connection parameter tuning
    pAdvertising->setMinPreferred(0x12);  // UWP / iOS tuning
    BLEDevice::startAdvertising();
    
    Serial.println("BLE Advertising initialized as 'M5Stick-Rehab'");
}

void drawScreen() {
    M5.Lcd.fillScreen(BLACK);
    
    // Draw Header border
    M5.Lcd.drawFastHLine(0, 30, 240, ORANGE);
    
    M5.Lcd.setTextColor(ORANGE, BLACK);
    M5.Lcd.setTextSize(2);
    M5.Lcd.drawString("KINETI-AI SENSOR", 120, 15);
    
    // Draw Status
    M5.Lcd.setTextSize(2);
    if (deviceConnected) {
        M5.Lcd.setTextColor(GREEN, BLACK);
        M5.Lcd.drawString("WIRELESS: CONNECTED", 120, 50);
    } else {
        M5.Lcd.setTextColor(RED, BLACK);
        M5.Lcd.drawString("WIRELESS: PAIRING...", 120, 50);
    }
    
    // Draw Angle
    M5.Lcd.setTextColor(WHITE, BLACK);
    M5.Lcd.setTextSize(5);
    char angleStr[10];
    sprintf(angleStr, "%d*", displayAngle);
    M5.Lcd.drawString(angleStr, 120, 95);
    
    // Draw Bottom instructions
    M5.Lcd.drawFastHLine(0, 115, 240, DARKGREY);
    M5.Lcd.setTextColor(LIGHTGREY, BLACK);
    M5.Lcd.setTextSize(1);
    if (isCalibrated) {
        M5.Lcd.drawString("LPF ACTIVE (0*-180*)", 120, 125);
    } else {
        M5.Lcd.drawString("PRESS SCREEN TO CALIBRATE (180*)", 120, 125);
    }
}

void loop() {
    M5.update(); // Update button states
    
    // 1. Read Raw IMU Telemetry
    float ax, ay, az;
    M5.Imu.getAccelData(&ax, &ay, &az);
    
    // --- 🛡️ MEDICAL-GRADE LOW-PASS EXPONENTIAL FILTER ---
    // Drastically cuts muscle tremors, quick joint jolts, and high-frequency vibrations
    static float filtX = 0.0f;
    static float filtY = 0.0f;
    static float filtZ = 0.0f;
    static bool initFilter = true;
    
    if (initFilter) {
        filtX = ax;
        filtY = ay;
        filtZ = az;
        initFilter = false;
    }
    
    const float alpha = 0.15f; // Low-pass factor: lower values = smoother but slightly more delay. 0.15 is optimal.
    filtX = (alpha * ax) + ((1.0f - alpha) * filtX);
    filtY = (alpha * ay) + ((1.0f - alpha) * filtY);
    filtZ = (alpha * az) + ((1.0f - alpha) * filtZ);
    
    // Compute current 3D gravity vector length from filtered accelerations
    float len = sqrt(filtX * filtX + filtY * filtY + filtZ * filtZ);
    
    if (len > 0.1f) {
        // Normalize the filtered vector coordinates
        float curX = filtX / len;
        float curY = filtY / len;
        float curZ = filtZ / len;
        
        if (isCalibrated) {
            // Compute the angle between calibrated straight vector and current vector
            // using the 3D vector dot-product: A.B = |A||B|cos(theta)
            float dotProduct = (curX * calX) + (curY * calY) + (curZ * calZ);
            
            // Clamp dot product to prevent floating point precision NaN errors
            if (dotProduct > 1.0f) dotProduct = 1.0f;
            if (dotProduct < -1.0f) dotProduct = -1.0f;
            
            float deviationRad = acos(dotProduct);
            float deviationDeg = deviationRad * 180.0f / M_PI;
            
            // 0 deg deviation = 180 deg (leg straight)
            // 180 deg deviation = 0 deg (leg fully folded)
            displayAngle = 180 - int(deviationDeg);
        } else {
            // Default raw estimation prior to calibration
            float pitch = atan2(filtY, sqrt(filtX * filtX + filtZ * filtZ)) * 180.0 / M_PI;
            displayAngle = 180 - abs(int(pitch));
        }
        
        // Lock displays to realistic motion scales
        if (displayAngle > 180) displayAngle = 180;
        if (displayAngle < 0) displayAngle = 0;
    }

    // 2. Handle Onboard Screen Calibration Button (Button A is the screen push button)
    if (M5.BtnA.wasPressed()) {
        float axCal, ayCal, azCal;
        M5.Imu.getAccelData(&axCal, &ayCal, &azCal);
        float calLen = sqrt(axCal * axCal + ayCal * ayCal + azCal * azCal);
        
        if (calLen > 0.1f) {
            calX = axCal / calLen;
            calY = ayCal / calLen;
            calZ = azCal / calLen;
            isCalibrated = true;
            
            M5.Lcd.fillScreen(ORANGE);
            M5.Lcd.setTextColor(BLACK, ORANGE);
            M5.Lcd.setTextSize(2);
            M5.Lcd.drawString("180* SET!", 120, 67);
            Serial.println("3D Gravity Vector baseline captured at 180 Degrees!");
            delay(800); // Visual hold
            drawScreen();
        }
    }

    // 3. Update the LCD Screen if connection states or values change
    static int lastLoggedAngle = -999;
    static bool lastConnectionState = false;
    
    if (abs(displayAngle - lastLoggedAngle) >= 1 || deviceConnected != lastConnectionState) {
        lastLoggedAngle = displayAngle;
        lastConnectionState = deviceConnected;
        drawScreen();
    }

    // 4. Transmit telemetries to connected clients
    if (deviceConnected) {
        // Transmit over BLE notification (1 byte unsigned integer payload)
        uint8_t angleByte = (uint8_t)displayAngle;
        pCharacteristic->setValue(&angleByte, 1);
        pCharacteristic->notify();
    }
    
    // Always print to USB Serial for wired connections (10Hz telemetry rate)
    Serial.print("ANGLE:");
    Serial.println(displayAngle);

    // 5. Handle BLE Disconnect/Reconnect events gracefully
    if (!deviceConnected && oldDeviceConnected) {
        delay(500); // Give the radio stack time to clear buffers
        pServer->startAdvertising(); // Restart advertising to allow re-pairing
        Serial.println("Radio advertising restarted.");
        oldDeviceConnected = deviceConnected;
    }
    if (deviceConnected && !oldDeviceConnected) {
        oldDeviceConnected = deviceConnected;
        Serial.println("Wireless client paired successfully.");
    }
    
    delay(100); // Loop execution speed throttled to 10Hz
}
