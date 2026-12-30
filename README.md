# Kinect Lock

[Русская версия](README.ru.md)

A macOS menu bar app that uses an old Xbox 360 Kinect to tell whether you are at your desk.

- **You leave:** after a minute the Mac locks, music pauses and the lamp turns off.
- **You come back:** the display wakes up. Once you unlock, music resumes and the lamp turns on if it is dark.
- **At night (22:00 to 7:00):** the lamp turns on as you walk up to the desk, before you unlock. If you do not sit down, it turns off after a minute without movement.
- **Gestures:**
  - Swipe right or left to change tracks.
  - Raise your palm, fingers up, and hold it toward the sensor to pause. To start music, hold it closer than 66 cm (26 in).
  - Stretch your right arm out to the side and hold it for 1.5 seconds to turn the lamp on or off. Lower the arm before repeating.

Only the depth map is used. No camera image is captured or stored, and the log contains only numbers and event names.

The app is in English; code comments are in Russian.

## Requirements

- An Apple Silicon Mac. Tested only on a MacBook Pro M4 Pro with macOS 26.2.
- A Kinect v1 with its power supply. Tested with model 1473.
- `brew install libfreenect`

## Build

```bash
./build.sh
open ~/Applications/"Kinect Lock.app"
```

To start it at login, choose "Open at login" in the app's menu.

If the menu bar icon does not fit, open the app again (from Finder, the Dock or with `open`): the menu appears at the cursor.

## Particle silhouette

Choose "Particle silhouette" in the menu to see yourself drawn in moving particles. It opens full screen, on a portrait display if you have one.
Locking and gestures keep working while it is open.

- Space: color
- N: next display
- `[` and `]`: range
- B: learn the empty room (step out of view first)
- H: help
- Esc: close

## Lamp (optional)

You need a Xiaomi Wi-Fi smart plug; `chuangmi.plug.hmi206` is the one tested. You can get its ID and token with
[Xiaomi Cloud Tokens Extractor](https://github.com/PiotrMachowski/Xiaomi-cloud-tokens-extractor).

The token is kept in the macOS Keychain. This command prompts for it:

```bash
security add-generic-password -U -s kinect-lock-plug -a token -w
```

Set the plug's ID and address (if the address changes, the app finds the plug by its ID):

```bash
defaults write local.kinect-lock plugID -int 123456789
defaults write local.kinect-lock plugIP 192.168.1.50
```

Then restart the app and allow it to access the local network. If you use a VPN, your home network must stay directly reachable
(in Tailscale with an exit node, turn on Allow Local Network Access).

The darkness threshold is in lux, 15 by default: `defaults write local.kinect-lock lux -int 15`

Night hours, 22 to 7 by default: `defaults write local.kinect-lock nightFrom -int 22` and `defaults write local.kinect-lock nightTo -int 7`

At night the Mac must stay awake (the display may sleep), otherwise the Kinect sees nothing.

## Testing and debugging

The binary `~/Applications/Kinect Lock.app/Contents/MacOS/KinectLock` accepts these options:

- `--selftest`: tests the logic on synthetic scenes, no Kinect needed
- `--lamp`: checks the connection to the plug
- `--visual-shot file.png`: renders the silhouette with a synthetic figure, no Kinect needed
- `--map 12`, `--stats 20`: show what the sensor sees (quit the app first, only one program can use the Kinect)

Log file: `~/Library/Logs/KinectLock.log`

## Limitations

- Gesture thresholds are tuned for one desk and one Kinect position.
- For the lamp gesture, your outstretched arm must be in the frame. Tilt the Kinect down if it is not.
- The app cannot tell a head from a palm. It only checks size, shape, height, distance and stillness.
- Locking and music control rely on private macOS APIs and may break after a system update.
- With the lid closed the light sensor is unavailable, so the lamp does not turn on by itself.

## License

[MIT](LICENSE)
