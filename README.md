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

This firmware will produce a 5x7 pattern display, meaning there will be no seconds, and only A or P for AM/PM. The display shows time, day, date, temperature, and humidity. The duration can be configured in the firmware as well as what it can be displayed (in the aforementioned order though).

Once you have characterized your device and identified your pins, modify the following lines of code BEFORE you load it.

- define WEB_AUTH_ENABLED. Change to 0 if you don't want the access to your clock to be password protected. Yeah, it's on your local network, but do you trust your local users?

- define WEB_AUTH_USERNAME "admin". Change it or leave it to whatever you like. I recommend you use something else here.

- define WEB_AUTH_PASSWORD "CHANGE_ME_TO_A_UNIQUE_PASSWORD". There will be no access to your clock if you don't change this!!!

On first boot, your clock will generate and display a password that you enter in Access Point mode. This device uses the wifimanager library to establish a connection to your WiFi. The password will be visible until you establish a WiFi connection, and in connection retry as well (AP connection retry that is). Once the WiFi connection is established, you can reach the device at http://MatrixClock-ABCDEF.local:8080/ . ABCDEF represents the last six characters of your device MAC address. This is initially your default hostname too, which you can change once you login. However, whether you change your hostname or not, the name for accessing the device remains the same: MatrixClock-plus the last 6 of your MAC address. You can get this information from the wifimanager setup page. In order to use this naming convention, your network must support mDNS/DNS resolving. If your network does not support this feature, go to your main router and look for your clock's assigned IP address there, or do a network scan. Do not forget to specify the 8080 port either way. Configure your timezone and whatever else floats your boat. The timezone is set to -7 UTC by default; yeah, I'm in Arizona. No automatic timezone is available yet, and I don’t know if this will be implemented given how much time/resources this feature takes. The UTC offset (minutes) adds or subtracts up to 45 minutes to the UTC offset (hours). Together, they cover ALL the timezones of the world. This is not an offset to adjust your actual clock’s time per se, so don’t use it for that (for example, don’t use it to correct +15 mins if your clock is running 15 mins slow). Be careful with the advanced features. I recommend that you set your RTC Correction Threshold to 2 secs, or to 0 secs with an ample NTP sync interval; this avoids constant corrections and unstable behavior. Setting the RTC correction threshold to 0 seconds will correct the RTC at every valid NTP sync interval. Keep in mind that if you set the NTP sync interval to a very short time, you will not be able to notice any stability issues, but there will be stability issues underneath it (1-second resolution boundaries and not allowing the device to stabilize itself). A 1-sec threshold suffers from the same issues, you need to relax the NTP sync interval to avoid these problems (it does not necessarily mean the device is off +/- 1 second; it just means it's not stable enough). At 2 seconds, you will have no issues. You can set the tightest NTP sync interval (which is a 1-min sync). How long would it take to drift 2 seconds? Well, that's anybody's guess (temperature, aging register setting, etc). It can take as little as a few days or as long as 1-year. Feel free to experiment with the RTC threshold and the NTP sync interval.


================================================================================

WORK IN PROGRESS!!! WORK IN PROGRESS!!! WORK IN PROGRESS!!! WORK IN PROGRESS!!!

================================================================================

THERE IS A LOT AND I MEAN A LOT TO TALK ABOUT REGARDING THIS FIRMWARE. I will be adding information in a regular basis.

This is a Release Candidate (RC), so to speak.

