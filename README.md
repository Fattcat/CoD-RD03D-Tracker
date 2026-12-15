# CoD-RD03D-Tracker

<p align="center">
  <img src="https://visitor-badge.laobi.icu/badge?page_id=Fattcat/CoD-RD03D-Tracker" alt="Visitors"/>
</p>

- how it looks like
<p align="center">
  <a href="Img1.jpg">
    <img src="obrazky/Img1.jpg" alt="rd03d demo on tft with 1 person tracking" height="550" />
  </a>
  <br/>
  <em>click for full resolution</em>
</p>

- pls give me a star on this repo

# devices
- TFT 2.8" ili9341 240x320px with touch
- esp-wroom32U that board with 5V pin
- RD03D 24GHz

### upload V2 cuz it is 100% good working as expected

# connection

| Component | Pin on Module | ESP-WROOM-32U | Notes / Logic Level |
| :--- | :--- | :--- | :--- |
| **RD-03D** | `5V` / `VCC` | `5V` / `VIN` | Radar power supply (256000 baud, 8N1) |
| **RD-03D** | `GND` | `GND` | Common ground across the circuit |
| **RD-03D** | `TX` | `GPIO16` (`RX2`) | Crossover connection for receiving data into ESP32 |
| **RD-03D** | `RX` | `GPIO17` (`TX2`) | Crossover connection for sending commands to radar |
| **TFT Display** | `VCC` / `LED` | `3V3` / `5V` (per module) | Watch 3.3 V logic levels on ESP32 |
| **TFT Display** | `GND` | `GND` | Common ground |
| **TFT Display** | `MOSI` / `SDI` | `GPIO23` | SPI data line (`TFT_MOSI`) |
| **TFT Display** | `MISO` / `SDO` | `GPIO19` | SPI data line (`TFT_MISO`) |
| **TFT Display** | `SCK` / `SCLK` | `GPIO18` | SPI clock line (`TFT_SCLK`) |
| **TFT Display** | `LED` | `3V` | Back Light (`LED`) |
| **TFT Display** | `CS` | `GPIO15` | Display Chip Select (`TFT_CS`) |
| **TFT Display** | `DC` / `RS` | `GPIO2` | Data / Command (`TFT_DC`) |
| **TFT Display** | `RST` | `GPIO4` | Display Reset (`TFT_RST`) |
| **TFT Touch Optional** | `T_CS` | `GPIO21` | Used only when `USE_TOUCH 1` (`TOUCH_CS`) |
