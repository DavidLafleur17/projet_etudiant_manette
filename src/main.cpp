#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

#define NUM_BUTTONS 7

// UP, DOWN, LEFT, RIGHT, SELECT, BACK, START
const uint8_t buttonPins[NUM_BUTTONS] = {10, 12, 11, 13, 14, 21, 4}; 

// Debounce
const unsigned long debounceDelay = 50;
uint8_t lastReading[7];
uint8_t stableState[7];
unsigned long lastDebounceTime[7];

// Broadcast address
uint8_t broadcastAddress[] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

// Receiver address
uint8_t receiverAddress[] = {0x80, 0xB5, 0x4E, 0xF4, 0xC6, 0x48}; // matrix MAC address

// Last sent state (bits 0..6 used, 1 = not pressed, 0 = pressed)
uint8_t lastStateByte = 0x7F;

// Send callback
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
	Serial.print("Send status: ");
	Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

// Convert raw ADC reading (after divider) to actual battery voltage
static float adcRawToVoltage(int raw) {
	const float adcMax = 4095.0f;
	const float vref = 3.30f;
	float vadc = (raw / adcMax) * vref;
	const float dividerRatio = (33.0f + 47.0f) / 47.0f; // matches hardware divider
	return vadc * dividerRatio;
}

// Map battery voltage to percentage: 4.2V -> 100%, 3.2V -> 0%
static int voltageToPercent(float v) {
	const float vMin = 3.2f;
	const float vMax = 4.2f;
	float pct = (v - vMin) / (vMax - vMin) * 100.0f;
	if (pct < 0.0f) pct = 0.0f;
	if (pct > 100.0f) pct = 100.0f;
	return (int)(pct + 0.5f);
}

void displayVoltage(){
	digitalWrite(8, LOW); // STATUS LED LOW
  	// read battery sense on GPIO5 through 33k/47k divider
  	const int vbatPin = 5;
  	int rawVBAT = analogRead(vbatPin);
  	// read VBUS sense on GPUIO18 through 33k/47k divider
  	const int vbusPin = 18;
  	int rawVBUS = analogRead(vbusPin);
  	// if VBUS is present but battery is not, display VBUS voltage, otherwise display battery voltage
	if (rawVBUS >= 30) {
		// toggle GPIO9 to indicate VBUS event
		// static bool vbusPinState = false;
		// vbusPinState = !vbusPinState;
		// digitalWrite(9, vbusPinState ? HIGH : LOW);
		digitalWrite(9, HIGH); // indicate VBUS with GPIO9 HIGH
		// convert ADC reading to voltage
		const float adcMax = 4095.0f;
		const float vref = 3.30f; // assumed ADC reference
		float vadc = (rawVBUS / adcMax) * vref;
		// divider: Vout = Vbus * R2/(R1+R2) with R1=33k, R2=47k
		const float dividerRatio = (33.0f + 47.0f) / 47.0f; // ~1.70212766
		float vbus = vadc * dividerRatio;
		// print with two decimal places
		char buf[32];
		snprintf(buf, sizeof(buf), "VBUS: %.2f V (raw=%d)", vbus, rawVBUS);
		Serial.println(buf);
	} else if (rawVBUS < 30 && rawVBAT >= 30) {
		// convert ADC reading to voltage
		const float adcMax = 4095.0f;
		const float vref = 3.30f; // assumed ADC reference
		float vadc = (rawVBAT / adcMax) * vref;
		// divider: Vout = Vbat * R2/(R1+R2) with R1=33k, R2=47k
		const float dividerRatio = (33.0f + 47.0f) / 47.0f; // ~1.70212766
		float vbat = vadc * dividerRatio;
		if (vbat >= 3.5f) {
			digitalWrite(9, HIGH); // indicate valid battery voltage with GPIO9 HIGH
		} else {
			static bool batteryPinState = false;
			batteryPinState = !batteryPinState; 
			digitalWrite(9, batteryPinState ? HIGH : LOW);
		}
		// print with two decimal places
		char buf[32];
		snprintf(buf, sizeof(buf), "Battery: %.2f V (raw=%d)", vbat, rawVBAT);
		Serial.println(buf);
	} else {
		Serial.println("No valid voltage detected");
	}
}

void displayMCP73871Status() {
	static int status = -1;
	// read MCP73871 STAT1 on GPIO6, STAT2 on GPIO7, PG' on GPIO17
	bool stat1 = digitalRead(6);
	bool stat2 = digitalRead(7);
	bool pg = digitalRead(17);
	status = (stat1 << 2) | (stat2 << 1) | pg;
	switch(status) {
		case 0b000: Serial.println("MCP73871: Shutdown (VDD = VBAT) or No Input Power Present"); break;
		case 0b001: Serial.println("MCP73871: Fault (Invalid combination)"); break;
		case 0b010: Serial.println("MCP73871: Preconditioning or Constant Current or Constant Voltage"); break;
		case 0b011: Serial.println("MCP73871: Low Battery Output"); break;
		case 0b100: Serial.println("MCP73871: Charge Complete - Standby"); break;
		case 0b101: Serial.println("MCP73871: Fault (Invalid combination)"); break;
		case 0b110: Serial.println("MCP73871: No Battery Present or Shutdown (VDD = IN) or Shutdown (CE = L)"); break;
		case 0b111: Serial.println("MCP73871: Temperature Fault or Timer Fault"); break;
		default: Serial.println("MCP73871: Unknown status"); break;
	}
}

void sendButtonByte(uint8_t b) {
	// b contains bits 0..6 representing button states (1=not pressed, 0=pressed)
	esp_err_t res = esp_now_send(receiverAddress, &b, sizeof(b));
	if (res != ESP_OK) {
		Serial.print("esp_now_send error: "); Serial.println(res);
	} else {
		Serial.print("Sent byte: 0x");
		if (b < 16) Serial.print('0');
		Serial.println(b, HEX);
	}
}

void handleButtonPresses() {
	unsigned long now = millis();
	for (uint8_t i = 0; i                                                                 < 7; ++i) {
		uint8_t reading = digitalRead(buttonPins[i]);
		if (reading != lastReading[i]) {
			lastDebounceTime[i] = now;
			lastReading[i] = reading;
		}

		if ((now - lastDebounceTime[i]) > debounceDelay) {
			if (reading != stableState[i]) {
				stableState[i] = reading;
				// compute current byte from stableState array
				uint8_t current = 0;
				for (uint8_t j = 0; j < 7; ++j) {
					if (stableState[j] == HIGH) current |= (1 << j); // HIGH = not pressed -> 1
				}
				current &= 0x7F; // ensure MSB is 0
				if (current != lastStateByte) {
					lastStateByte = current;
					// MSB = 1 indicates button payload; lower 7 bits are button states
					sendButtonByte((uint8_t)(0x80 | current));
				}
			}
		}
	}
}

void setup() {
	Serial.begin(115200);
	// give time for serial monitor to attach
	delay(50);
	Serial.println("ESP32-S3: startup");
	// wait a bit for any USB/serial host to be ready
	delay(2000);
	WiFi.mode(WIFI_STA);
  WiFi.setHostname("Controller");

	if (esp_now_init() != ESP_OK) {
		Serial.println("Error initializing ESP-NOW");
		while (true) { delay(1000); }
	}

	esp_now_register_send_cb(OnDataSent);

	esp_now_peer_info_t peerInfo;
	memset(&peerInfo, 0, sizeof(peerInfo));
	memcpy(peerInfo.peer_addr, receiverAddress, 6);
	peerInfo.channel = 0;
	peerInfo.encrypt = false;
	if (esp_now_add_peer(&peerInfo) != ESP_OK) {
		Serial.println("Failed to add broadcast peer (may already exist)");
	}

	// Initialize button pins and state
	for (uint8_t i = 0; i < 7; ++i) {
		pinMode(buttonPins[i], INPUT_PULLUP); // assumes buttons pull to GND
		lastReading[i] = digitalRead(buttonPins[i]);
		stableState[i] = lastReading[i];
		lastDebounceTime[i] = millis();
	}
	// print MAC address for ESP-NOW / networking
	String mac = WiFi.macAddress();
	Serial.print("MAC: ");
	Serial.println(mac);

	// configure ADC for battery sense on GPIO5 (divider: 33k / 47k)
	analogReadResolution(12); // 0-4095
	analogSetPinAttenuation(5, ADC_11db); // allow measuring up to ~3.3V on the pin
   // configure ADC for VBUS sense on GPIO18 (divider: 33k / 47k)
	analogReadResolution(12); // 0-4095
	analogSetPinAttenuation(18, ADC_11db); // allow measuring up to ~3.3V on the pin
	// configure GPIO8 for battery indication toggling
	pinMode(8, OUTPUT);
	digitalWrite(8, LOW);
	// configure GPIO9 for VBUS indication toggling
	pinMode(9, OUTPUT);
	digitalWrite(9, LOW);
   // configure GPIO6, GPIO7, GPIO17 for MCP73871 sensing (STAT1, STST2, PG')
	pinMode(6, INPUT);
	pinMode(7, INPUT);
	pinMode(17, INPUT);

	// send battery percentage once on boot if VBUS not present and VBAT present
	{
		const int vbatPin = 5;
		const int vbusPin = 18;
		int rawVBAT = analogRead(vbatPin);
		int rawVBUS = analogRead(vbusPin);
		if (rawVBAT >= 30) {
			float vbat = adcRawToVoltage(rawVBAT);
			int pct = voltageToPercent(vbat);
			uint8_t payload = (uint8_t)(pct & 0x7F); // MSB=0 -> battery percent
			sendButtonByte(payload);
			Serial.print("Boot: Battery % sent: "); Serial.println(pct);
		}
	}
}

void loop() {
	static unsigned long lastMs = 0;
	const unsigned long interval = 1000UL;
	unsigned long now = millis();

  	// display button presses immediately when they happen
  	handleButtonPresses();

  	// display voltage and MCP73871 status every `interval` milliseconds
	if (now - lastMs >= interval){
		lastMs = now;
    displayVoltage();
    //displayMCP73871Status();
	}

	// send battery percentage every 5 minutes when VBUS is NOT present but VBAT is
	static unsigned long lastBatterySendMs = 0;
	const unsigned long batteryInterval = 60000UL; // 1 minute
	if (now - lastBatterySendMs >= batteryInterval) {
		lastBatterySendMs = now;
		// read raw ADCs
		const int vbatPin = 5;
		const int vbusPin = 18;
		int rawVBAT = analogRead(vbatPin);
		int rawVBUS = analogRead(vbusPin);
		// only send battery percentage when VBUS not present (rawVBUS < 30) and VBAT has a reading
		if (rawVBAT >= 30) {
			float vbat = adcRawToVoltage(rawVBAT);
			int pct = voltageToPercent(vbat); // 0..100
			uint8_t payload = (uint8_t)(pct & 0x7F); // MSB=0 indicates battery percentage
			sendButtonByte(payload);
			Serial.print("Battery % sent: "); Serial.println(pct);
		}
	}
}