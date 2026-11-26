**1. Create .elf**

avr-gcc -mmcu=atmega328p -DF\_CPU=16000000UL -Os code\_file.c -o code\_file.elf



**2. Create .hex**

avr-objcopy -O ihex -R .eeprom code\_file.elf code\_file.hex



**3. Check Arduino port**

**3.1.** Connect your Arduino Uno to your computer using USB.

**3.2.** Open Arduino IDE.

**3.3.** Select Tools → Board → Arduino AVR Boards → Arduino Uno.

**3.4.** Select Tools → Port.

**3.5.** Note the COM port.



**4. Test connection**

avrdude -p m328p -c arduino -P **COM\_PORT** -b 115200



**5. Change to code dir**

cd code\_dir



**6. Upload code**

avrdude -p m328p -c arduino -P **COM\_PORT** -b 115200 -D -U flash:w:code\_file.hex:i

*** if fail ***

avrdude -p m328p -c arduino -P COM4 -b 115200 -D -V -U flash:w:code_file.hex:i
