# casa-grind-sensor

English | [日本語](README.ja.md)

## Why I made this

The new app for the DE1Pro (Decaid) can store the grind setting with each shot.
My grinder, however, is adjusted by hand, so I thought it unlikely that anyone would add automatic logging for it.
So I set out to solve it with what I had around: a microcontroller board, a printer and a few other bits.

## What it does

It reads the grind setting of a coffee grinder with a printed paper tape and a small camera, and logs it automatically with your espresso shots.
It is built for the Option-O Lagom Casa and a Decent espresso machine (Decaid app). **No drilling and no wiring on the grinder.**

![Camera in front. The grinder is on the left, the camera is on the stand at the right](docs/images/setup.jpg)

![The tape on the Casa](docs/images/casa_with_tape.jpg)

> **Status: prototype (v0.1.0).** On one Lagom Casa and one DE1Pro, it works all the way from reading the setting to the shot history (the history was checked with one shot). See "What is known so far" for details.

## How it works

1. A tape goes around the rotating hopper. One turn is divided into 127 cells, black or white. Any 7 cells in a row appear in only one place on the whole turn (an M-sequence).
2. One vertical line, the mark, goes on the body, which does not rotate. Front, side or back are all fine, as long as the camera can see it.
3. A small camera (M5Stack AtomS3R-CAM) sees both. The angle between them is calculated from every stripe edge and the full length of the mark.
4. Once the value has not moved for 3 seconds, it is written to the Decaid recipe over Wi-Fi. When the shot ends, the value stays in the shot history.

The reading is always **the difference between the tape and the mark in the same image**, so it barely changes when the camera is nudged.
You can turn the dial while the power is off. The value is correct again after power-up.

![Camera images at 8, 9 and 0 (= 10)](docs/images/camera_8_9_10.png)

## What you need

- M5Stack AtomS3R-CAM (the GC0308 version; I paid 3,674 yen in Japan in December 2026)
- A USB-C cable that carries data, and a USB power supply
- Paper and a printer. The PDFs are A4 and must be printed at 100%. US Letter is a tight fit: check that nothing is cut off, or use Legal or larger. If you cover the tape, matte film works best because it reflects less
- A black vertical line, 1.5-2 mm wide and at least 8 mm long. A label maker is an easy way to make one
- Something to hold the camera. A helping-hands soldering stand is enough to start with
- A computer with [PlatformIO](https://platformio.org/) to flash the board. On macOS: `brew install platformio`

## Building it

### 1. Make the tape
Measure the circumference of the hopper with a tape measure. For the Lagom Casa (257 mm by tape measure), use [hardware/tape_lagom_casa_257mm.pdf](hardware/tape_lagom_casa_257mm.pdf) as it is. For other sizes:

```bash
python3 -m venv venv && source venv/bin/activate
pip install numpy scipy pillow reportlab
python3 tools/ringcode.py tape --circ 257 --height 15 12 8 6 -o tape.pdf
```

Add `--reverse` to print the numbers in the opposite order. `--code 2` gives another pattern without long black or white runs (for the Casa: [hardware/tape_lagom_casa_code2_256mm.pdf](hardware/tape_lagom_casa_code2_256mm.pdf)). In synthetic images it coped slightly better with shadows, with about the same accuracy. I have not tried a real one yet. After changing the tape, press "Find the tape again" on the page and it will work out which kind it is. After printing, check that the test line is exactly 100 mm.

### 2. Put it on
Wrap the tape around the hopper and close it with the tab. Keep it straight; a slight slant is corrected. A gap or overlap of about 1 mm at the seam is learned and corrected as you use it.
Put the mark on the fixed body, right below the reference point of the grinder. On the Casa this is a small notch at the front of the upper rim. Small placement errors disappear in the calibration.

### 3. Flash the board
```bash
cd firmware
cp include/secrets.example.h include/secrets.h   # enter your 2.4 GHz Wi-Fi name and password
pio run -t upload
```
If flashing fails, hold the reset button for about 2 seconds, release it when the green LED lights up, and try again.

After that you can update over Wi-Fi. Put a password of your own in `OTA_PASS` in `secrets.h`, flash once over USB, and from then on run `./ota.sh`. The password itself is never sent.

### 4. Set it up
1. With the USB port facing down, place the camera in front of the hopper, about 15 cm from its surface. **Put it at the height of the tape** so the stripes look level. Both ends of the visible tape and the mark must be in the image.
2. Open `http://casagrind.local/` in a browser. If that does not work, look up the board's IP address in your router and use that instead, here and below.
3. Adjust "Brightness target" until the tape is not overexposed and the stripes and the mark are clear. Then tick "Lock exposure".
4. Set the dial to one of the large dots, enter that value and press "Calibrate to this value". Nothing is sent to Decaid before this. Calibrate again after replacing the tape or the mark, or after moving the camera a lot.

![Side view. The camera faces the tape](docs/images/side.jpg)

**Camera at the side or behind:** if there is no room in front, it can go elsewhere.

1. Open "Camera position and direction" on the page and press "Clear calibration".
2. Move the camera and put a mark on the fixed body where the camera can see it.
3. Calibrate again to the current dial value.

The angle from the front is absorbed by the calibration, so you never have to measure it. The photo shows the camera about 12 cm behind the grinder. Wi-Fi gets weaker behind metal: moving mine out from behind the espresso machine improved the signal from about -82 to -70 dBm.

![Camera behind the grinder: the small square box at the back](docs/images/rear_camera.jpg)

If it takes long to start reading, move the camera or the light while watching "Machine's eye" on the page. The blue dashed line is the height of the camera. Bring the tape close to it and the stripes look level, which makes them easier to find. It is reading when the green line runs through the stripes and the blue box surrounds the mark. If shadows or glare hide something, the page tells you whether it is on the left, center or right.

![The Machine's eye display](docs/images/machine_eye.png)

### 5. Connect to Decaid
Put the IP address of the tablet in `DECAID_HOST` in `secrets.h`, or enter it on the page.
This is all that is sent. Nothing is written to the espresso machine itself.

```
PUT http://<tablet>:8080/api/v1/workflow
{"context":{"grinderSetting":"9.00"}}
```

It helps to give the tablet and the board fixed IP addresses in your router.

If you do not use Decaid, you can get the value as JSON from `http://casagrind.local/reading`.

## Using it with other grinders

On the page you can choose which way the numbers grow (clockwise or counterclockwise, seen from above). Other values, such as the number of units per turn, are in `firmware/include/grinder.h`. It suits grinders **whose rotating adjustment ring is visible from outside and used within one turn**. You also need:

- a cylindrical side to wrap the tape around (not a flat top dial or a tapered shape)
- room for the mark below the center of the tape, at a distance of 0.5 to 1.3 times the radius of the cylinder
- both sides of the tape inside the image (adjust the camera distance for thicker or thinner rings)

Grinders that turn several times are not supported. Diagonal stripes should make it possible to tell the turns apart by reading the vertical movement, but I have not tried it. If you want to take that on, please do.

## What is known so far

Results from 11 images taken with the real camera in front (one at 8.0, two at 10.0, and eight at 9.0, set again by hand each time):

| Item | Result |
|---|---|
| Readings of the 8 images set to 9.0 by hand | standard deviation 0.016, range 0.043 |
| Difference from the value measured from the dots on the grinder (constant offset removed, as calibration does) | standard deviation 0.006, maximum 0.010 |

One dot on the Casa is 0.2. Most of the spread at 9.0 came from setting the dial by hand, not from the reading. These images were all taken from the same camera position and read on a PC, and they come from a single grinder.

On the real device, after calibrating at 9, the display matched the dial at 8, 9.4 and 10. With the dial left at 10, nudging the camera several times gave 10.02, 10.02, 10.03 and 10.02.

With the camera about 12 cm behind the grinder, the display showed 8.99, 9.48 and 9.99 where photos of the front measured 9.00, 9.48 and 9.98 (one reading each).

![Top: photo of the front. Middle: image from the rear camera. Bottom: displayed value](docs/images/rear_check.jpg)

While grinding one dose, with the camera still behind the grinder, the display showed 9.18 before, 9.19 during and 9.19 after (one reading each).

One shot confirmed that a value sent by the board ends up in the shot history (2026-12-31, stored as `9.20`).

**Not checked yet**
- The camera at the side, and grinders whose numbers grow clockwise (both work in simulated images)
- How much the value shifts when the camera is moved a lot (calibrate again to be safe)
- Dirt on the tape and stretching over time
- A real `--code 2` tape
- Any grinder other than the Lagom Casa
- Any camera other than the AtomS3R-CAM

## Please note

- On the Casa, values below 3 are taken as the next turn and shown with 10 added (1 becomes 11). Change this with `GRINDER_WRAP_BELOW`.
- If you turn the dial before the shot ends, the new value is what gets stored.
- A grind setting typed into Decaid by hand is overwritten with the measured value within a minute.
- The video and settings page has no authentication. Use it only on your home network and never expose it to the internet.
- The page opens in English. You can switch to Japanese at the bottom, and your browser remembers the choice.
- Unplug the grinder before attaching the tape or the camera.

## Feedback

If you find this useful, a star would make my day.
If you try it on another grinder, please open an issue with the model and whether it worked. Reports that it did not work are just as welcome. Please include the version number shown at the bottom of the page.

## License

| Part | License |
|---|---|
| `firmware/`, `tools/` | [MIT](LICENSES/MIT.txt) |
| `hardware/` | [CERN-OHL-P-2.0](LICENSES/CERN-OHL-P-2.0.txt) |
| Documents and photos | [CC BY 4.0](LICENSES/CC-BY-4.0.txt) |

I made only a brief patent search, which does not establish that nothing is infringed. If you plan to use this commercially, for example in a product, please check for yourself.

## Who made this, and the use of AI

The idea, the choice of method, the build and the measurements are by Tsuchito Akagane (Akagane-no-Mori).
Most of the code and text was written with the help of Claude (Anthropic, claude-opus-5-6). Reading, sending to Decaid and updating over Wi-Fi have been checked on the real device.

This is a personal hobby prototype. It is not affiliated with Option-O, Decent Espresso or M5Stack. No warranty.

<sub>Translated from the Japanese version with Claude (claude-opus-5-6), 2027-01-01 JST</sub>
