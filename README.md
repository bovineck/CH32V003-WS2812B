# CH32V003-WS2812B
A quick bit of code that drives a WS2812B strip of LEDs. One file runs the whole time, the other uses a mosfet to turn on and off the strip to save daytime solar energy for the LiPo battery.

You'll need the ch32fun library: https://github.com/cnlohr/ch32fun

The file main-plain.c runs a WS2812b strip and there are lots of options to change to make the code unique for you, just follow the comments.

The file main-solar.c assumes a solar panel driving a 18650 LiPo battery charger, then boost circuit to the strip, monitoring of the light to save power during the day, and a HEAP of options to make the project your own.

Videos on this project may be found at: https://www.youtube.com/@onecircuit-as/videos

The blog for this channel is found at: https://onecircuit.blogspot.com/

Enjoy!

Bovineck (OneCircuit)
