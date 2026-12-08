# Downtown B/C Subway Tracker

A minimalist desktop tracker that pulls live MTA arrival data for 116th St (Downtown) and pairs an ESP32 display with a physical countdown dial.

<img width="800" height="1422" alt="S7fp00CAX9NL7NsC8EEHFKiKHk-ezgif com-video-to-gif-converter (2)" src="https://github.com/user-attachments/assets/8d0435c4-5aca-4b0d-97c2-11eed4699464" />

## Hardware

- LilyGO TTGO T-Display
- Miuzei 9g / SG90 micro servo
- Some 3D printed parts

## Wiring

| Servo Pin | TTGO T-Display Pin |
| :--- | :--- |
| Signal (Orange/Yellow) | GPIO 27 |
| VCC (Red) | 5V |
| GND (Brown/Black) | GND |

## More Info & Credits

- Full build log and process notes: [Blog Post](https://yunte.studio/mta)
- Inspired by [Matt Ognibene's MBTA tracker](https://www.youtube.com/watch?v=jHDNbvv6Rjo).
