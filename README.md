# Advanced-firmware-for-MatrixClocks

OK, where do we start?

This firmware is meant to be used in MatrixClocks made by a company called NPHMbM (this company seems to go by other names as well). They are not the only ones manufacturing these devices either. You can get these clocks in popular retailer sites such as Amazon and Walmart in the US. There is no reason why this firmware cannot be slightly modified and used in other MatrixClocks made by other companies; the components are very similar, if not the same. These devices contain the following ICs:

ESP8266 (ESP-12S), a microcontroller. This uc is showing its age, and it lacks input capture pins, which makes it less precise for this device. Also, its WiFi reception leaves a lot to be desired (there is the occasional DUP packet in the WiFi transmissions; a small count of them could be OK, but in one of my devices it was higher than I wanted to see). Use v2 higher bandwidth for your lwIP variant if you are developing code for it; it seems to ameliorate this problem.

DS3231M, a real-time clock. While it’s temperature compensated, I still think it drifts too much with temperature changes. Also, its resolution is only seconds, +/- 1 second, to be exact.

CH340N USB to Serial IC. I don’t know what’s up with this chip. The official datasheet calls for a specific 3.3v implementation, and manufacturers are implementing it in different ways that do not follow what the maker recommends. This is the case for these devices. It was implemented with 5V, and every time you reset the clock, 5V goes to the RX serial pin of the ESP. I don’t know; this may be OK for a very brief period, but ESP devices are not tolerant to 5V.

Parola LED matrix modules. You must ID your correct modules; otherwise, this firmware will not work. PAROLA_HW, FC16_H, GENERIC_HW, ICSTATION_HW, etc. This firmware has the PAROLA_HW as its default.

MAX7219 matrix controllers.

AMS1117-3.3 voltage regulator.

Switches (2 or 3 depending on the version).

Tilt switch for clock orientation.

CR1220 coin battery.

USB-C port.

Before you continue, I highly recommend that you get hold of your original firmware (email the manufacturer or look for it online). Otherwise, if this does not work for you, you will struggle to bring back the clock to a functioning state. In fact, I don’t think even the manufacturer knows what versions are out there. There is no printed version on the PCB or in the software to ID the device (later versions do have software versioning). Some manufacturers do have IDing information on their PCB, from what I have seen. The main variations are in the SDA/SCL lines. SDA = IO5 and SCL = IO4 in some devices, and SDA = IO2 and SCL = IO4 in others. Who knows what has been produced out there, even from the same manufacturer.

I have made two improvements to the clock. I have enabled the SQW feature of the ds3231m (pin 3) with a 10K ohm pull-up resistor and connected it to I012 on the ESP. The second mod is an added DHT11 temp sensor to pin I02. This sensor will illuminate the embedded ESP LED every time there is a sensor reading. You may have to put a dab of paint or desolder it if you don’t want to see the annoying flashing blue LED. There are no other free pins available on the ESP other than the ADC. These are the default pins for this firmware. Power for the temp sensor was obtained from the AMS1117 voltage regulator.

This firmware will produce a 5x7 pattern display, meaning there will be no seconds, and only A or P for AM/PM. The display shows time, day, date, temperature, and humidity. The duration can be configured in the firmware as well as what it can be displayed (in aforementioned order though).

==========================================================================================================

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
