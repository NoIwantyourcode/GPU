# GPU

This is a modular Graphical Processing Unit I am designing and fabricating, it can be configured from anywhere between 16 to 80 RISC-V "cores" (every core is just a singular very weak microcontroller, it uses the CH572D), The microcontroller chips are all placed on individual "GPU Compute blades" which plug into a carrier board of sorts which can be used to interface each GPU blade, The host MCU on the carrier board is responsible for routing data to the individual microcontrollers in order for them to process it before sending them back out the host MCU (it is a STM32F405) where they are then sent over USB to my computer to be rendered on the display.

# Why did I make this project

I originally chose to make this project because I was interested in computer hardware and then got inspired by this video over here on YouTube by bitluni where he attempts a project very similar to mine: [](https://www.youtube.com/watch?v=HRfbQJ6FdF0)

# Screenshots - Carrier board

<img width="1283" height="855" alt="Screenshot 2026-12-01 120507" src="https://github.com/user-attachments/assets/1367c11e-b9a2-4285-a663-d183ac51ac70" />
<img width="597" height="792" alt="Screenshot 2026-12-01 120449" src="https://github.com/user-attachments/assets/38825ea3-77ee-40ca-ac26-414f7d4b9284" />
<img width="648" height="447" alt="Screenshot 2026-12-01 120530" src="https://github.com/user-attachments/assets/f03ef260-fecd-498d-a21d-27b889a386f4" />

# Screenshots - GPU Blades

<img width="1206" height="796" alt="Screenshot 2026-11-04 192724" src="https://github.com/user-attachments/assets/4473d827-51e9-4fa2-a828-7331575d4493" />
<img width="275" height="746" alt="Screenshot 2026-12-01 120402" src="https://github.com/user-attachments/assets/c2d83694-a0dd-43d0-b2fa-3a26d775c959" />
<img width="493" height="426" alt="Screenshot 2026-12-01 120601" src="https://github.com/user-attachments/assets/21eb30bd-4ea3-47f1-9b40-1c78081a4859" />
