# Advanced-firmware-for-MatrixClocks

WORK IN PROGRESS!!!
THERE IS A LOT AND I MEAN A LOT TO TALK ABOUT REGARDING THIS FIRMWARE. I don't currently have the time, but I will be adding information in a regular basis. The absolute most important information is the following:

This is a Release Candidate (RC), so to speak. It stills needs a lot of work. You must change the 
following before anything else:

#define WEB_AUTH_ENABLED 1  // Change to 0 if you don't want your clock password protected. Yeah, it's on your local network, but do you trust your local users?

#define WEB_AUTH_USERNAME "admin" // Change it or leave it to whatever you like.

#define WEB_AUTH_PASSWORD "CHANGE_ME_TO_A_UNIQUE_PASSWORD" // There will be no access to your clock if you don't change this!!!

On first boot, your clock will generate and display a password that you enter in Access Point mode. This is what you use when the wifimanager runs so that you can set your credentials for your network. 
The device will be available on http://MatrixClock-XXXXXX.local:8080/  XXXXXX = your device's last six MAC address digits which you can get from when you are trying to connect to it. Keep in mind that you must have some sort of mDNS/DNS resolver available in your network (avahi, dnsmasq, bonjour, etc) in order to find your device and resolve to it. Otherwise, go to your main router and look for your device's IP address there, or do a network scan. Port 8080 is where all is at.
Configure your timezone and whatever else floats your boat. Timezone is set to -7 UTC by default, yeah I'm in Arizona. No automatic timezone available yet. Be careful with the advanced features. I will explain all the other features soon. I recommend that you DO NOT set your RTC Correction Threshold to less than 2 secs... 
