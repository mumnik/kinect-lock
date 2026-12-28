#!/bin/zsh
# Собирает ~/Applications/Kinect Lock.app
set -e; cd "${0:A:h}"
F=$(brew --prefix libfreenect) U=$(brew --prefix libusb) APP="$HOME/Applications/Kinect Lock.app"; A="$APP/Contents"
mkdir -p "$A/MacOS"
clang++ -std=c++17 -O2 -fobjc-arc main.mm visual.mm -o "$A/MacOS/KinectLock" -I"$F/include/libfreenect" -I"$U/include/libusb-1.0" \
  -L"$F/lib" -lfreenect -framework Cocoa -framework IOKit -framework CoreAudio -framework ServiceManagement -framework Metal -framework MetalKit -framework QuartzCore
cat > "$A/Info.plist" <<'P'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleIdentifier</key><string>local.kinect-lock</string><key>CFBundleName</key><string>Kinect Lock</string>
<key>CFBundleExecutable</key><string>KinectLock</string><key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleShortVersionString</key><string>1.0</string><key>LSUIElement</key><true/>
<key>NSLocalNetworkUsageDescription</key><string>To turn your lamp on and off through a smart plug.</string>
</dict></plist>
P
codesign --force -s - "$APP"
