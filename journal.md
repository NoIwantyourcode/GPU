# Journal

*51h 30m logged* | *19 journals*

## Journals (19)

### 19. Completely finished designing the project

**Author:** Naytik | **Time:** 2h | **Date:** 17 days ago

It has been a long journey to get to this part... They project design is finally complete and ready for fabricating, I just finished fully writing basic firmware for the CH572D and we are now almost ready to ship this project, I only need to make a BOM and add a readme.

<img width="125" height="337" alt="image" src="https://github.com/user-attachments/assets/63bea827-f647-47de-b607-b8897be140ed" />

---

### 18. Wrote code

**Author:** Naytik | **Time:** 4h | **Date:** 17 days ago

I completely wrote the code and somehow it compiled perfectly first try (thank you GPT5.6 Terra, Gemini and Github copilot for helping me debug I love you).
I completely wrote code for my STM32 Carrier board, It uses very little RAM and Flash but somehow uses 96.34% of my CCMRAM so everything runs scary fast on such slow hardware. We are nearing the end of our design stage of the project, I only now need complete the code for the Slave microcontroller cores and then I need to complete my BOM
Here are a few pictures of the code I wrote and how it compiled:

<img width="136" height="1051" alt="image" src="https://github.com/user-attachments/assets/0d3457e2-a4a3-4358-bc6d-2b060eefb92f" />
<img width="1417" height="443" alt="image" src="https://github.com/user-attachments/assets/96517b51-5947-487b-a977-ddfb2da87fca" />

---

### 17. Finally, fully routed the board

**Author:** Naytik | **Time:** 4h | **Date:** 19 days ago

I finally completely routed the board; here is a screenshot of it completely routed:

<img width="511" height="677" alt="image" src="https://github.com/user-attachments/assets/3c89bc19-8bc6-48ef-9435-d726a9617545" />

The board boasts over 2471 track segments + an astounding 499 vias, it is a 6-layer board as well with many ground planes and a dedicated power plane with no signal traces to help filter electrical noise.
Parts of the board such as the M.2 slots are extremely dense and have 385 vias themselves (here's an image):

<img width="1046" height="381" alt="image" src="https://github.com/user-attachments/assets/bc15309d-a67f-4d56-9971-71672a9511e0" />

I hope I have done everything correctly as otherwise it will be a pain to debug this board; we can now go onto creating the code for this to work completely

---

### 16. Done with routing the first part of the board!

**Author:** Naytik | **Time:** 2h | **Date:** 21 days ago

I am done with routing the first part of the board with the M.2 connectors and everything, here's a screenshot:

<img width="780" height="321" alt="image" src="https://github.com/user-attachments/assets/c642e0be-1b9b-4855-ba1f-6f06f0afb3da" />

After deciding to ditch the autorouter and routing this manually it took me nearly 2 hours to route everything as efficiently as I could, It currently uses over 350 vias and has 1817 track segments!
Because I had a few concerns about electrical noise coming from the 3.3v plane, I made a decision to turn this into a 6 layer board
The 3.3v plane is now sandwiched in between 2 ground planes with no tracks on them. This should help to remove unwanted noise
I now only have to route the MCU block, USB and power etc, it shouldn't take too much time (I hope)

---

### 15. Realised how bad auto routers were

**Author:** Naytik | **Time:** 2h | **Date:** 22 days ago

After going through what my autorouter did, I realised that apparently autorouters are really, really bad at optimizing circuits, So I deleted all the tracks and I am rerouting the whole board from scratch, So far I am fanoutting the M.2 connectors
PS: I had mocks so I wasn't able to devlog for a while I'm sorry

<img width="905" height="757" alt="image" src="https://github.com/user-attachments/assets/e9fb0239-fd25-46f6-b30c-584967c3ef73" />

---

### 14. I nearly fully routed the board

**Author:** Naytik | **Time:** 5h | **Date:** 41 days ago

The carrier board is now fully routed, I had to reroute this so many times because it was nearly always becoming impossible to reroute it, After like the 5th reroute, I had a autorouter route my board to show me how to route it, After seeing how the autoroute routed the board. I went back and checked all the connections that the autorouter did, and then routed the rest of the connections myself
P.S. I tried this new plugin I found thats called round tracks and it made the boar have all these round tracks which will definetly help with signal integritity as there are less sharp turns

<img width="381" height="402" alt="image" src="https://github.com/user-attachments/assets/8bc07741-5b42-403a-a701-c21cf6818fd2" />
<img width="583" height="615" alt="image" src="https://github.com/user-attachments/assets/178abda1-72b3-42a6-be06-a843a0d7f8ac" />
<img width="1062" height="763" alt="image" src="https://github.com/user-attachments/assets/da6cba79-ac26-4b06-b676-8ae7582eaa1e" />

---

### 13. I started to route the board!

**Author:** Naytik | **Time:** 2.5h | **Date:** 42 days ago

I started routing the carrier board!
So far I have placed nearly all the components, the M.2 connectors, buffers, MCU ect and I am currently focusing on placing all the passive components before routing the board.
It took me a long time to figure out which way the M.2 slots are supposed to face as the footprints didn't say so, I ended up figuring it out how to place it through the datasheet of the connector which had a diagram on what the connector looks like
It has taken a long time to reach here, I really hope this project works

<img width="570" height="477" alt="image" src="https://github.com/user-attachments/assets/49352322-ebd8-432c-8b41-46d0899980f8" />
<img width="705" height="530" alt="image" src="https://github.com/user-attachments/assets/1169481c-7031-4704-8884-8662936ebbfa" />

---

### 12. Fully completed the schematics

**Author:** Naytik | **Time:** 3h | **Date:** 45 days ago

I fully completed the schematics for the carrier board YAY.
I fully added all the MCU pins and then multiple checks of the whole schematic to spot any potential problems with the board. This took me while as I spotted many problems and also had to satisfy ERC repeatedly
I added a TVS Diode to the VBUS line right next to the USB-C power receptacle in order to protect the power circuit from static discharges.
here is a screenshot of the finished circuit:

<img width="672" height="660" alt="image" src="https://github.com/user-attachments/assets/7f8d1a2b-5aca-48d0-86f0-220259b9f070" />

and here is a picture of my finished MCU circuit (I almost ran out of pins):

<img width="676" height="510" alt="image" src="https://github.com/user-attachments/assets/8e97aa7b-7b49-4f07-8238-ff3ac0804bbd" />

---

### 11. Configured the STM32 in STM32CubeMX

**Author:** Naytik | **Time:** 2h | **Date:** 45 days ago

This was my first time using STM32CubeMX or even working with STM32 so this took me a very long time, I also used up nearly all the pins on my STM32 and realised that I will most likely need some kind of SWD programmer like an ST-Link or a Segger Jlink but we'll figure that out later, here are the updated pin configurations in STM32CubeMX:

<img width="790" height="798" alt="image" src="https://github.com/user-attachments/assets/372af09f-9b9b-4336-a91f-f2717779923e" />

---

### 10. I used 10 Quad buffer gates

**Author:** Naytik | **Time:** 1h | **Date:** 47 days ago

I used 10 quad buffer gates on the SCK and MOSI lines to help improve signal integrity and allow higher SPI clock speeds so the GPU can function faster.
The buffer gates help to improve signal integrity by acting as an amplifiers, each microcontroller pin can only output about 4 to 8mA, However because every single input pin acts as a capacitor to ground. it take dramatically more energy to pull the MOSI line high. The MCU cannot supply this much energy. The buffer gate amplifies the energy and dumps in much more current instantaneously allowing for a boosted signal. This allows for sharp, crisp vertical edges on the SPI line, instead of rounded waves, the square waves maintain signal integrity better while rounded waves can lead to corrupted SPI data
Without the Buffer, my SPI speeds would have to be much slower at below 500Khz while with the SPI buffer, I can increase my speed to more then 10-25Mhz

<img width="801" height="793" alt="image" src="https://github.com/user-attachments/assets/8aefdc9e-f874-4e32-bdbb-fb793075d535" />

---

### 9. Completed PD

**Author:** Naytik | **Time:** 2h | **Date:** 48 days ago

I fully completed the power delivery circuit, The normal USB-C power only delivers 5V at about 3A (15 watts) however most commonly it is capped at 900mA (which would be 4.5 watts), My GPU cluster may need a lot more power then this so I needed to add power delivery:

<img width="721" height="697" alt="image" src="https://github.com/user-attachments/assets/1d8ec6c8-1c58-42a9-b77d-864b96306b2b" />

I setup power delivery to accept 20 volts in at 1.5 to 3 amps which instead of 5v at 3 amps, this allows for a max power around 30 watts to 60 watts which means that the GPU will have enough power to function at its peak performance. the less current and higher voltage will also mean that the power traces can be thinner.
I convert the 20v at 1.5/3A to 3.3v using a TPS4560BDDA to make sure I can power each GPU blade sufficiently.
This took me two hours because it is my first time using PD on any circuit and I had to find components and datasheets to select the right PD chip and wire it up for my circuit.

---

### 8. Started designing the carrier board for all the GPU Blades

**Author:** Naytik | **Time:** 3h | **Date:** 52 days ago

I started designing the GPU carrier board, It has 5 M.2 slots and has 8 decoders t help shrink the 80 individual CS pins to just 16, This took me a prety long time as I needed to find ways to effectively manage pins throughout to make sure I didn't use too many, I also had to make sure JLCPCB had the decoders and then read through the datasheets for them
here are a few pictures of the decoders and the m.2 connectors:

<img width="1172" height="646" alt="image" src="https://github.com/user-attachments/assets/b5d36d9c-7a4c-42bd-bed2-62f92f692af8" />
<img width="207" height="147" alt="image" src="https://github.com/user-attachments/assets/6e37bf11-5140-4420-ba7e-da2ffe906554" />

---

### 7. Finally fully routed the first board

**Author:** Naytik | **Time:** 3h | **Date:** 53 days ago

This board is now fully routed, I ended up changing the board to be 6 layers as for some reason I just wasn't able to make it all fit on 4 layers, this board is designed to be in the 2260 m.2 formfactor so I knew it would be tough.
I will need to PCBA order about 5 of these boards to be able to use the GPU with all 80 cores
Now that this board is complete I can go ahead and design the Carrier board which will use an ESP32-P4 to control each of the GPU blades and synchronise them to make images. This completed board is designed to be plugged into the carrier board
here are some pictures for you:

<img width="761" height="532" alt="image" src="https://github.com/user-attachments/assets/ceb02dd5-8601-4ee7-9ddb-3892e3f3a130" />
<img width="396" height="932" alt="image" src="https://github.com/user-attachments/assets/384e12b4-8ffb-4ab0-a8a8-2093eeb283eb" />

---

### 6. Nearly fully routed the board

**Author:** Naytik | **Time:** 2h | **Date:** 54 days ago

The board is nearly fully routed however due to many many traces its very difficult for me to put down my traces properly near the M.2 connector, So I will probably have to delete and place them again properly, minimising my use of vias as much as possible:

<img width="268" height="626" alt="image" src="https://github.com/user-attachments/assets/4e8d48d4-6eb9-463b-97f6-3f6e9e8e3ca7" />
<img width="912" height="217" alt="image" src="https://github.com/user-attachments/assets/d09e01ec-a543-4cab-b590-eae1cb9d7508" />

---

### 5. I started to route the PCB

**Author:** Naytik | **Time:** 2h | **Date:** 55 days ago

I started routing the PCB, After a while of routing, placing all the MCUs and Crystals, I realised that there is a far more efficient way to route them, I'm probably going to reroute this now

## Picture of the current board:

<img width="251" height="667" alt="image" src="https://github.com/user-attachments/assets/a93a00b8-1dab-452a-9f27-3a5e7de3da9b" />

---

### 4. Absolute final check

**Author:** Naytik | **Time:** 3h | **Date:** 56 days ago

I asked two different AI's (Copilot and Gemini) to do the most comprehensive and technically advanced review possible of my design,
I ended up with about 10 critical errors across both which I fixed, this included, not having enough power pins, programming all the boards at once wouldn't work and placing down a much of extra 3.3v and GND connections, after about 3 hours of work, I declare this board ready to route:
here are the pictures

<img width="1762" height="916" alt="image" src="https://github.com/user-attachments/assets/85d84efb-1891-4c0d-8dcc-d0748a297bc4" />
<img width="363" height="530" alt="image" src="https://github.com/user-attachments/assets/3441f864-0e55-4c5a-9e2d-4c403bf592f7" />

---

### 3. Ran ERC

**Author:** Naytik | **Time:** 2h | **Date:** 56 days ago

I ran ERC and fixed all the errors, originally we have about 130 ERC errors and like 120 warnings, Most of the errors could be ignored so i resolved them, so errors like the Power input pins not being driven by any power output pins took a lot of time to diagnose and fix.
This process took me like 2 hours, heres a picture of the completed schematics, also finished the connector:

<img width="1363" height="701" alt="image" src="https://github.com/user-attachments/assets/c5c067df-4cb3-43d9-915a-f92afcbe9c4d" />

---

### 2. Successfully created copies of each GPU Core

**Author:** Naytik | **Time:** 4h | **Date:** 57 days ago

For some reason my copy and paste in KiCAD does not work so uh, I kind spent 3.5 hours replicating each core and then double checking to see if I accidently messed something up, this was a very slow and grueling part understandably especially the double checking part as it just me staring at the completed core to see if something is connected in a way it shouldn't be, this process alone probably took up like 1.5 hours of the 3.5 hours spent on this.
But I know that even though I am trying my hardest not mess up, with such a complex project it really can't be avoided until and unless you are kind of a god at KiCAD and Schematic design, it is what it is
heres a picture of the completed cores:

<img width="1117" height="727" alt="image" src="https://github.com/user-attachments/assets/4b898f19-1683-47f4-ab73-c42575574915" />

Each blade will feature about 16 cores.

## Testpoints

I also spent an additional 30 minutes just making sure and adding all the testpoints required to make debugging somewhat easier:

<img width="147" height="226" alt="image" src="https://github.com/user-attachments/assets/2ac20690-36e3-4066-824e-bb2edab30dec" />

## How does each blade work

What I ended up deciding along the way is that each core will have its one 32Mhz clock to keep time but share a single SPI line per full blade, each core is connected to every other core through the MOSI, MISO and SCK lines with the only unique pin to each being the CS pin.
I am now going to start designing the M.2 edge connector before routing the board

---

### 1. how this started

**Author:** Naytik | **Time:** 3h | **Date:** 57 days ago

So I was youtube and saw this amazing video by Bitluni where he made his own RISC-V GPU (Link here: https://www.youtube.com/watch?v=HRfbQJ6FdF0 ) Intrigued by the idea to, I am attempting to somehow build my one, lets hope this works

## Research

The first step to find what kind of RISC-V microcontroller/microprocessor can I chain together in order to make a GPU, At the very start I realised the Microcontroller would have to be easily and widely available and extremely low cost.
Bitluni used the CH32V003 chips in his original design, I wanted this GPU to be a copy and paste of his one while also wanting it to be a little more powerful so I opted for the CH572D, I choose the CH572D as it has a very small package size with only 20 pins yet still has enough processing power that when chained together can be incredibly powerful.
I am planning to have 16 CH572D on each GPU blade which will connect onto the motherboard using a M.2 Edge connector. I am planning to have a combined total of over 80 MCU's across 5 blades. each of the blades will be controlled by a ESP32-P4 which is more powerful then the individual server blades themselves and will be used to program them on bootup and command each MCU exactly what image to render. The resulting output should be rendered on a TFT LCD display.
The research section of finding the right MCU took me about 1.5 hours

## Designing each individual GPU "core"

From here on out, we will refer to each RISC-V MCU as a "core"/"shader units" of sorts. after reading the datasheet and translating it to english (the one I found was in chinese) and finding the sections I needed. I did a basic wiring of one up in KiCAD.
Here is a picture:

<img width="457" height="300" alt="image" src="https://github.com/user-attachments/assets/db2d3d71-8015-45b3-8d66-d3b2d96c1af9" />

Further steps:
From here on out, I need to replicate the MCU over and over again till there are 16 of them, I currently have 2:

<img width="932" height="315" alt="image" src="https://github.com/user-attachments/assets/af89bd53-9e3e-4d5f-a4f2-58d94df13ea6" />



