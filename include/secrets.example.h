// Optional: copy to include/secrets.h (ignored by Git) to join your own network.
// Without it, or when the network is not found, the simulator opens its own.
#pragma once
#define SIM_WIFI_SSID "your-network"
#define SIM_WIFI_PASSWORD "your-password"

// Radio to start with: Wifi (default) or Bluetooth. SIM:RADIO WIFI|BLE changes it later.
// #define SIM_RADIO Bluetooth
