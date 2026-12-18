# Advanced-firmware-for-MatrixClocks

INTRODUCTION

This project is an extensive, independently developed embedded-systems project that transforms an inexpensive LED MatrixClock into a highly configurable, network-connected timekeeping and monitoring platform.

Built around the ESP8266 microcontroller and DS3231M real-time clock, the firmware integrates NTP synchronization, advanced RTC monitoring, oscillator drift analysis, two aging-register estimation methods, temperature and humidity monitoring, OTA updates, and a comprehensive web-based configuration and diagnostics interface.

Going beyond conventional clock firmware, the project explores practical timing measurement, statistical analysis, and RTC calibration techniques, bringing sophisticated instrumentation concepts to relatively inexpensive consumer hardware.

It is an ambitious example of advanced hobbyist engineering incorporating professional embedded-systems design principles. 

In other words, big-boy stuff on hobbyist hardware.

<img width="4032" height="2268" alt="2026-06-19-06-13-02-565" src="https://github.com/user-attachments/assets/b45ae726-299a-4506-9e2a-917dbfbb03f2" />


This firmware is meant to be used in MatrixClocks made by a company called NPHMbM (this company seems to go by other names as well). They are not the only ones manufacturing these devices either. You can get these clocks at popular retailer sites such as Amazon and Walmart in the US for about $40-$45. There is no reason why this firmware cannot be slightly modified and used in other MatrixClocks made by other companies; the components are very similar, if not the same (if your device has an ESP32 based UC with secure boot/erase, then that would significantly more complicated). These clocks contain the following ICs:

ESP8266 (ESP-12S), a microcontroller. This uc is showing its age, and it lacks input capture pins, which makes it less precise for this device. Also, its WiFi reception leaves a lot to be desired (there is the occasional DUP packet in the WiFi transmissions; a small amount of them could be OK, but in one of my devices it was higher than I wanted to see). Use v2 higher bandwidth for your lwIP variant if you are developing code for it; it seems to ameliorate this problem.

DS3231M, a real-time clock. While it’s temperature compensated, I still think it drifts too much with temperature changes. Also, its resolution is only seconds, +/- 1 second, to be exact.

CH340N USB to Serial IC. I don’t know what’s up with this chip. The official datasheet calls for a specific 3.3v implementation, and manufacturers are implementing it in different ways that do not follow what the maker recommends. This is the case for these devices. It was implemented with 5V, and every time you reset the clock, 5V goes to the RX serial pin of the ESP. I don’t know; this may be OK for a very brief period, but ESP devices are not 5V tolerant.

Parola LED matrix modules. You must ID your correct modules; otherwise, this firmware will not work. PAROLA_HW, FC16_HW, GENERIC_HW, ICSTATION_HW, etc. This firmware has the PAROLA_HW as its default. This code is located at the beginning of the file. I remember seeing a sketch for identifying your modules somewhere on the net, I did it by trial and error.

MAX7219 matrix controllers.

AMS1117-3.3 voltage regulator.

Switches (2 or 3 depending on the version). The latest version has 3 switches on top (from the mentioned manufacturer)

Tilt switch for clock orientation.

CR1220 coin battery.

USB-C port.


<img width="4032" height="2268" alt="2026-12-12-04-16-20-380" src="https://github.com/user-attachments/assets/e0976081-5e28-44c6-9595-d2b947500d1a" />



https://github.com/user-attachments/assets/532761e0-7524-4c1a-a2be-00c15024233c

There is no flicker of the display, it's just how the video came out.

Before you continue, I highly recommend that you get hold of your original firmware (email the manufacturer or look for it online). Otherwise, if this does not work for you, you will struggle to bring back the clock to a functioning state. In some cases, it will be difficult to identify the device. In fact, I don’t think even the manufacturer knows what versions are out there. There is no printed version on the PCB or in the software to ID the device (later versions do have software versioning). Some manufacturers do have IDing information on their PCBs, from what I have seen. The main variations are in the SDA/SCL lines. SDA = IO5 and SCL = IO4 in some devices, and SDA = IO2 and SCL = IO4 in others. Who knows what has been produced out there, even from the same manufacturer.

I have made two improvements to the clock (you can see them in the second pic above). I have enabled the SQW feature of the ds3231m (pin 3) with a 10K ohm pull-up resistor and connected it to I012 on the ESP. The second mod is an added DHT11 temp sensor to pin I02. This sensor will illuminate the embedded ESP LED every time there is a sensor reading. You may have to put a dab of paint or desolder it if you don’t want to see the annoying flashing blue LED (I put electrical tape on it). There are no other free pins available on the ESP other than the ADC. These are the default pins for this firmware. Power for the temp sensor was obtained from the AMS1117 voltage regulator.


<img width="596" height="541" alt="Screenshot From 2026-12-12 04-58-05" src="https://github.com/user-attachments/assets/b106b6c4-706b-451b-a01b-355d663b685c" />

Current ESP8266 pinout for the 2-switched version, you can figure out the other versions. Keep in mind my two additions, GPIO 2, and GPIO 12. 

<img width="1002" height="442" alt="Screenshot From 2026-10-29 06-09-59" src="https://github.com/user-attachments/assets/c0503f8b-2f45-4934-ab45-48e0e9604e0f" /> 

A 10K ohms resistor will do for your pull-up. Probably, a 4.7K ohms would work too.


This firmware will produce a 5x7 pattern display, meaning there will be no seconds, and only A or P for AM/PM. The display shows time, day, date, temperature, and humidity. The duration can be configured in the firmware as well as what it can be displayed (in the aforementioned order though).

Once you have characterized your device and identified your pins, modify the following lines of code BEFORE you load it. Obviously, this code was produced in the Arduino IDE, there are a couple of settings you should set in your environment. 1. Flash size: 4MB (FS:1MB,OTA:1019KB), 2. lwIP: v2 higher bandwidth. All the other settings can remain at their defaults. The firmware is loaded like you do with any ESP8266 device. GPIO0 hold + reset (DOWNLOAD + reset).

- define WEB_AUTH_ENABLED. Change to 0 if you don't want the access to your clock to be password protected. Yeah, it's on your local network, but do you trust your local users?

- define WEB_AUTH_USERNAME "admin". Change it or leave it to whatever you like. I recommend you use something else here.

- define WEB_AUTH_PASSWORD "CHANGE_ME_TO_A_UNIQUE_PASSWORD". There will be no access to your clock web pages if you don't change this!!!

<img width="435" height="331" alt="Screenshot From 2026-12-12 06-09-54" src="https://github.com/user-attachments/assets/cbc060c0-2e69-43a0-b73b-74a4ee33d62b" />

Device with protected access. 

<img width="1085" height="490" alt="Screenshot From 2026-12-13 03-28-08" src="https://github.com/user-attachments/assets/be96d348-fb82-497c-8b17-203c0fece147" />

Device when you forgot to change the "CHANGE_ME_TO_A_UNIQUE_PASSWORD" attribute. 

THERE IS NO HTTPS WITH TLS/SSL, and I will probably not implement it due to the added complications (certs and limited resources of the ESP). Therefore, this means that this device is susceptible to man-in-the- middle attacks. A threat actor can setup a packet sniffer and get your logging credentials for the device (obviously, he/she would have to be in your local network before doing that, and that would be a bigger problem). The device does have CSRF protection, and per-session specific tokens are being investigated for future implementation. NEVER expose this device directly to the internet, not even with port redirection. If you need to access your device remotely, do it with a VPN connection. 

On first boot, your clock will generate and display a password that you enter in Access Point mode. This device uses the wifimanager library to establish a connection to your WiFi. The password will be visible until you establish a WiFi connection, and in connection retry as well (AP connection retry that is). Once the WiFi connection is established, you can reach the device at http://MatrixClock-ABCDEF.local:8080/ . ABCDEF represents the last six characters of your device MAC address. This is initially your default hostname too, which you can change once you login. However, whether you change your hostname or not, the SSID name for accessing the device during AP mode remains the same: MatrixClock-plus the last 6 of your MAC address. Once you change your hostname, you must use that hostname to access the device from that point forward. In order to use this naming convention, your network must support mDNS/DNS resolving. If your network does not support this feature, go to your main router and look for your clock's assigned IP address there, or do a network scan. Do not forget to specify the 8080 port either way. Configure your timezone and whatever else floats your boat. The timezone is set to America/Phoenix or MST7/UTC-7 by default; yeah, I'm in Arizona. Be careful with the advanced features. I recommend that you set your RTC Correction Threshold to 2 secs, or to 0 secs with an ample NTP sync interval; this avoids constant corrections and unstable behavior. Setting the RTC correction threshold to 0 seconds will correct the RTC at every valid NTP sync interval. Keep in mind that if you set the NTP sync interval to a very short time, you will not be able to notice any stability issues, but there will be stability issues underneath it (1-second resolution boundaries and not allowing the device to stabilize itself). A 1-sec threshold suffers from the same issues, you need to relax the NTP sync interval to avoid these problems (it does not necessarily mean the device is off by +/- 1 second; it just means it's not stable enough). At 2 seconds, you will have no issues. You can set the tightest NTP sync interval (which is a 1-min sync). How long would it take to drift 2 seconds? Well, that's anybody's guess (temperature, aging register setting, etc). It can take as little as a few days or as long as 1-year. Feel free to experiment with the RTC correction threshold and the NTP sync interval.

<img width="4032" height="2268" alt="2026-12-12-06-02-31-486" src="https://github.com/user-attachments/assets/61ee5ab4-3cbd-4ed0-93b4-f50c1f5aed87" />

A random generated password for the AP connection.

<img width="478" height="127" alt="Screenshot 2026-12-12 06-15-27" src="https://github.com/user-attachments/assets/3bc31d02-971c-42c3-a2cb-2bc605e2ccc7" />

Clock in AP mode

<img width="511" height="653" alt="Screenshot  2026-12-12 06-16-18" src="https://github.com/user-attachments/assets/dca1538f-ecc0-4ed2-949f-3016f9cdee2d" />

Wifimanager at work.



I will attempt to cover and summarize what the 8700+ lines of code do (probably 10,000 lines of code when all is said and done!). Hopefully it will not become a novel, by the time I’m done, ha (yeah, my technical writing composition teacher from back in the day would have a wet dream).

The latest firmware uses about 58% of RAM, 95% of IRAM (actually most of it reserved, with only 30K being used for code), 47% of flash, and about 20K of free heap left. So, what this means is that there isn’t much room for more interrupt calls (ISRs), so keep that in mind if you are developing code (I don’t see a reason for any more of them, but who knows). Many settings have been permanently saved to the file system (LittleFS), and the code has been optimized and hopefully thoughtfully written so that the filesystem writes and wear are minimized. The current code contains debugging code, so do not comment out that code if you don’t know what it actually does; in some cases, you could erase the entire filesystem!.

CONFIGURATION PAGE

This is where a non-techie would configure the clock, and that’s as far as he/she should get (the status page is OK too). I don’t recommend non-technical people playing with advanced settings. You could make the the device unstable; if you don't know what you are doing i.e. Not the end of the world, just saying though. 

- The AP generated password will be shown here. This password is for the life of the device. Actually, if your password gets compromised, you may generate a new one by erasing the txt file that contains it. Look for “FOR DEBUGGING ONLY” code, and it should be there with some comments. Keep in mind this is your AP password, NOT your WiFi password.

- Initially, the hostname is MatrixClock-plus the last 6 of your MAC. If you change your hostname, you must use that hostname for accessing your device or the direct IP address and the 8080 port. Changing the hostname will not change your AP broadcasting SSID, which will always be your original default hostname.

- This firmware provides a searchable catalog of 418 geographic IANA timezone locations, plus Etc/UTC, for a total of 419 selectable entries.The timezone identifiers and corresponding compact POSIX rules are stored in program flash (PROGMEM), minimizing RAM and heap consumption.The current and future timezone rules are derived from the IANA Time Zone Database, using the 2026b data as a foundation and incorporating applicable updates from releases 2026c through 2026f.The web interface includes a searchable timezone selector that displays a maximum of 18 matching results at a time.Daylight Saving Time (DST) adjustments are handled automatically according to the selected timezone rules, wherever applicable.Historical timezone transition tables and backward-compatibility aliases are not included. NTP synchronization and RTC oscillator measurements remain in UTC.

- NTP server behavior is exactly like my Calibration_Monitor versions (it will always be the last version). So, as to not repeat myself, you should go and consult that code if you want to know details about this.

- NTP syncing can be as often as 1 minute; this does not mean the clock will be corrected every minute. The RTC correction threshold has the last say when the clock will be corrected. The behavior was explained above.

- This firmware uses Parola’s 15 levels of LED brightness.

- This firmware uses a selectable 24-hr/12-hr format and a selectable leading zero as well. No seconds will be shown.

- The day can be displayed in Spanish if you select this feature (three letters have been implemented as opposed to two). I believe you can add your desired language without changing too much code here.

- The display will show an A/P for your AM/PM indicator. There is no room for the M character.

NIGHT MODE

- There are two modes, auto and manual. If you choose to enable night mode, you should enable only one at a time. Otherwise, manual mode takes priority, and auto mode is disabled.

- Auto mode has a dimmer and display off behavior. The behavior is on/off at the time you specify at night start and night end. Max brightness is 7. When you select DISPLAY OFF, one LED dot will be lit in the middle of the clock to indicate the clock is in night mode/display off. For the dimmer behavior, you must have a normal higher brightness and set the dimmer to a lower brightness. Otherwise the normal operating brightness takes precedence. For example. If the normal brightness is 3 and you are dimming it to 5, it will not work; the feature will not activate. If you set the brightness to the same level, you will not see the change either.

- Manual mode has a dimmer and a display off feature too. Once activated, manual mode is controlled by the physical DOWNLOAD button on the clock. If you press the button two times rapidly within 500 ms, the display will go into DIM mode (at the selected brightness, normal operating brightness applies here too). For DARK mode, you need to press the button three times rapidly. To get out of either mode, you must press and hold the same button for 5 seconds. You will see the EXIT notification. A manual night duration is implemented as a safeguard. We don’t want the clock forever in DARK/DIM mode, do we? Max selectable night duration is 168 hours (7 days). I’m aware this safeguard is missing in auto mode.

DISPLAY MODES

This is self-explanatory. You can enable or disable what you want and select its display duration. Time will always be enabled; there is no way to disable it; it’s a clock after all!

YOU MUST APPLY THE SAVE & REBOOT BUTTON SO YOUR SETTINGS APPLY.


<img width="701" height="836" alt="Screenshot 2026-12-12 03-58-15" src="https://github.com/user-attachments/assets/6eaa56e5-533c-45a5-b8f1-7f164b2271ef" />
<img width="699" height="873" alt="Screenshot From 2026-12-12 03-59-43" src="https://github.com/user-attachments/assets/acd67fbe-4850-495b-88ba-fa7381ebd637" />
<img width="699" height="873" alt="Screenshot From 2026-12-12 04-01-01" src="https://github.com/user-attachments/assets/9acd8a61-13dd-489a-be03-8a33b3d49c9d" />



STATUS PAGE


This page will show device information only. There is nothing to configure here. Some information is slightly sensitive. Temperature data is saved to LittleFS. The saving has been optimized in order to avoid excessive write wear. These saving attributes are configurable only in the code, not on the webpages. Some of the readings are not saved until 6 hours have elapsed to avoid writes, thus you may lose some temp data during that time if there is a power outage. Other information is only saved if there is a max or min change. You can see detailed statistics and saving counts in the serial console only. I think AI estimated the life of the flash memory to be 20+ years. So, the device will be obsolete before it wears out. If you need specific information about the writing to flash behavior, please post a comment in the discussion area, and I'll answer it for you. 

<img width="702" height="878" alt="Screenshot 2026-12-12 05-09-55" src="https://github.com/user-attachments/assets/87ec8528-e157-4c59-be8f-9be6ce3cb922" />
<img width="700" height="587" alt="Screenshot From 2026-12-12 05-10-28" src="https://github.com/user-attachments/assets/0ec0296d-e89f-4a6a-8b3b-9ad0a95b60f4" />



ADVANCED STATUS

This page displays advanced information about the status of the NTP, RTC, SQW, Aging Register calculation methods (A and B), and the last six rolling corrections of the RTC.

The display information pane is self-explanatory. I will probably look into moving this information out of here and putting it in the status page (if it is not too much work).

The NTP contains statistics about the NTP connection, and it also contains the estimated ESP timer drift. This is a measurement needed for calculating method A in this firmware (more about these methods later on).

The RTC information area is where all the fun stuff is. This area will tell you if the RTC is OK and its current OSF flag. The RTC correction threshold behavior has been explained at the beginning of this readme. A setting of 0 or 1 seconds can cause constant stability issues if you have a very tight NTP sync interval. Some devices can take in excess of 1 hour to stabilize themselves.

If you don’t know how far off the clock is, you can use the Manual RTC correction. It may take several seconds (in some cases up to a minute) for the correction to apply. This does sync and correct the time using NTP. BTW, the note should say, It does not change anything else besides the RTC.

The Manual RTC aging register changes the AR in your device. You can change it within the parameters of the RTC, which in this case are -127 to 127 (DS3231M). This software provides two methods that suggest an aging register. NO automatic/self-correcting setting of the aging register is performed by this firmware. The information about these methods is in my other repository called MatrixClock-RTC-calibration. If you need to know how these methods calculate the estimated AR, please consult that repository. This firmware does not implement the GPS PPS calibration monitor.

A cumulative oscillator drift will be presented with estimated values for the day, month, and year. The RTC DISCIPLINE information is NOT being used right now. There was an idea to have a self-correcting device using this learned information, and as of right now, I have not decided what I'm going to do with this.

Lastly, the firmware will report the last six RTC corrections (this includes any manual corrections you have done using the FORCE RTC manual button). It will also provide the offset being corrected (seconds only; unfortunately, this is the nature of the beast). There are no milliseconds, and yes, milliseconds can be fabricated via the SQW feature, but I feel that would be introducing a fabricated uncertainty. At any rate, this is a very useful feature because you will know how long it really took for the RTC to drift X amount of seconds and from what time to what time. This information resides in RAM only; it does not get permanently saved. The web pages are refreshed every five seconds.

<img width="672" height="781" alt="Screenshot From 2026-12-13 03-23-04" src="https://github.com/user-attachments/assets/bc54549f-8c9f-4a7b-86ad-493afce02b3b" />

<img width="678" height="875" alt="Screenshot From 2026-12-13 03-24-13" src="https://github.com/user-attachments/assets/2b6be511-dfcf-4aa9-a4af-e5bcc838a547" />

FIRMWARE/FILESYSTEM upgrade page

There isn't much to say about this page, other than to be careful about what it does. If you have a botched update, you will need the serial console along with your IDE to recover from it (especially if the filesystem becomes corrupted). Therefore, be careful with this page if you are unsure about what you are doing. 

<img width="693" height="552" alt="Screenshot From 2026-12-17 21-00-55" src="https://github.com/user-attachments/assets/3a800a6c-bdb2-4d9c-ba56-913e21c61d68" />



NOTE: NO TILT ORIENTATION IMPLEMENTED RIGHT NOW. Some of the code is already written and commented out at the end of the file; however, i ran into display re-draws due to all the notifications present in the firmware already (UPGRD, DIM, DARK, EXIT, etc). I will work on it ...eventually :)


FOR FUTURE DEVELOPMENT

- Auto night mode safeguard
- Session specific token protection
- Password hardening
- CSV logging to another network device
- Device orientation fix (tilt feature)
- Improve firmware upload behavior
- Code module segmentation for better maintainability (the file is huge already)
- Maybe HTTPS, but that's a big maybe.
  
This is not in any specific order.


CREDITS and LICENSES

The sketches have been extensively put through an AI engine for code debugging and optimization, and a LOT of code is AI generated. Firmware is distributed under GNU GPL v3, without warranty. Libraries retain their original licenses. Installing firmware is at your own risk!
