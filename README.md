# CoD-RD03D-Tracker
# devices
- TFT 2.8" ili9341 240x320px with touch
- esp-wroom32U that board with 5V pin
- RD03D 24GHz

# connection

| Module / Component | Pin on Module | Pin on ESP32 (ESP-WROOM-32U) | Notes / Logic Level |
| :--- | :--- | :--- | :--- |
| **RD-03D (24 GHz Radar)** | `5V` / `VCC` | `5V` / `VIN` | Radar power supply (256000 baud, 8N1) |
| **RD-03D (24 GHz Radar)** | `GND` | `GND` | Common ground across the circuit |
| **RD-03D (24 GHz Radar)** | `TX` | `GPIO16` (`RX2`) | Crossover connection for receiving data into ESP32 |
| **RD-03D (24 GHz Radar)** | `RX` | `GPIO17` (`TX2`) | Crossover connection for sending commands to radar |
| **ILI9341 TFT Display** | `VCC` / `LED` | `3V3` / `5V` (per module) | Watch 3.3 V logic levels on ESP32 |
| **ILI9341 TFT Display** | `GND` | `GND` | Common ground |
| **ILI9341 TFT Display** | `MOSI` / `SDI` | `GPIO23` | SPI data line (`TFT_MOSI`) |
| **ILI9341 TFT Display** | `MISO` / `SDO` | `GPIO19` | SPI data line (`TFT_MISO`) |
| **ILI9341 TFT Display** | `SCK` / `SCLK` | `GPIO18` | SPI clock line (`TFT_SCLK`) |
| **ILI9341 TFT Display** | `CS` | `GPIO15` | Display Chip Select (`TFT_CS`) |
| **ILI9341 TFT Display** | `DC` / `RS` | `GPIO2` | Data / Command (`TFT_DC`) |
| **ILI9341 TFT Display** | `RST` | `GPIO4` | Display Reset (`TFT_RST`) |
| **Touch XPT2046 (Optional)** | `T_CS` | `GPIO21` | Used only when `USE_TOUCH 1` (`TOUCH_CS`) |
