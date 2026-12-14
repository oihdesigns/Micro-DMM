**# PCB Design Specification: Programmable USB Disconnect, Power Monitor and Hardware Test Controller**



**## 1. Project objective**



**Design a compact, inexpensive, four-layer PCB for use in electronics laboratories, automated hardware testing, and scientific instrumentation.**



**The board shall function as a software-controlled USB disconnect device, USB current and power monitor, and general-purpose relay controller.**



**The primary application is connecting a microcontroller development board (the device under test, or DUT) to a computer and being able to:**



**- Completely electrically disconnect the DUT from the computer, including ground and shield.**

**- Reconnect the DUT without physically handling cables.**

**- Perform automated hardware resets by interrupting USB power.**

**- Temporarily isolate battery-powered development boards while they collect measurements into RAM, then reconnect them to retrieve their data.**

**- Measure the current, voltage, power, charge and energy supplied through USB.**

**- Independently interrupt the DUT's battery supply using an auxiliary onboard relay.**

**- Control additional external relays and peripherals through expansion headers.**

**- Perform common operations using physical buttons without requiring computer software.**



**The board is intended for low-voltage benchtop instrumentation. It is not intended to provide safety-rated isolation from hazardous voltages.**



**Prioritize reliability, simplicity, measurement quality, ease of firmware development, and low-volume automated PCB assembly.**



**## 2. Overall architecture**



**The PCB shall have one USB-C upstream host connection and one USB-A female downstream DUT connection.**



**Use a dedicated two-port USB 2.0 hub controller to provide two downstream USB interfaces:**



**- Internal port 1: permanently connected to an onboard RP2040 microcontroller.**

**- External port 2: routed through mechanical relay contacts to the USB-A DUT connector.**



**The RP2040 shall enumerate as a USB CDC serial device and remain accessible when the DUT is disconnected.**



**A single USB cable from the computer shall provide normal communication and power to the entire instrument.**



**The RP2040 shall not be responsible for forwarding USB traffic to the DUT.**



**The USB-A output shall have all five conductors independently isolated as appropriate through mechanical contacts:**



**- VBUS**

**- GND**

**- D+**

**- D−**

**- Cable shield**



**The board shall also contain an INA228 current and power monitor, a fourth general-purpose mechanical relay, physical controls, expansion connections, and an optional external 5 V power input.**



**## 3. Preferred major components**



**Use the following components unless a documented technical or manufacturing reason warrants substitution:**



**| Function | Preferred component |**

**|---|---|**

**| MCU | Raspberry Pi RP2040 |**

**| MCU flash | W25Q16JV or compatible 2 MB QSPI NOR flash |**

**| USB hub controller | Microchip USB2512B |**

**| Current and power monitor | Texas Instruments INA228 |**

**| Current shunt | 50 mΩ, 0.1%, low TCR |**

**| Mechanical relays | Panasonic TQ2-5V or equivalent non-latching DPDT signal relay |**

**| Relay driver MOSFETs | AO3400A |**

**| Logic regulator | Suitable 3.3 V LDO or efficient switching regulator |**

**| Upstream connector | 16-pin USB 2.0 USB-C receptacle |**

**| Downstream connector | USB-A female receptacle |**

**| Auxiliary relay connector | Six-position screw terminal |**



**Prefer components that are readily available through LCSC and supported by JLCPCB assembly.**



**Verify the exact manufacturer part numbers, footprints, pin assignments, electrical ratings and assembly availability. Do not invent LCSC part numbers.**



**## 4. RP2040 controller subsystem**



**Implement the RP2040 directly on the PCB, not as a premade development module.**



**Base the circuit on the official Raspberry Pi minimal RP2040 hardware reference design.**



**Include:**



**- RP2040 microcontroller.**

**- 2 MB external QSPI flash.**

**- 12 MHz crystal and appropriate supporting components.**

**- All required supply decoupling.**

**- Internal core regulator support components.**

**- USB PHY supply connections.**

**- Required USB termination resistors, nominally 27 Ω, placed according to the reference design.**

**- BOOTSEL button.**

**- Hardware reset button connected to RUN.**

**- SWD programming and debugging pads.**

**- Accessible 3.3 V and GND test points.**



**The board must be programmable using the RP2040 ROM USB bootloader without requiring an external programmer.**



**BOOTSEL programming must work through the onboard USB hub.**



**Design the MCU subsystem to support the Arduino-Pico core, Raspberry Pi Pico SDK, and ordinary USB CDC serial communication.**



**If practical, organize the RP2040 circuitry into a reusable KiCad hierarchical schematic sheet.**



**## 5. USB-C host interface**



**Use a USB 2.0 USB-C receptacle configured as a fixed downstream-facing computer peripheral, also known as a UFP or sink.**



**The board must work with both:**



**- USB-A to USB-C data cables.**

**- USB-C to USB-C data cables.**



**Include independent 5.1 kΩ pull-down resistors on CC1 and CC2.**



**Connect the duplicate USB 2.0 data pins appropriately for reversible cable orientation.**



**Connect the USB-C data lines to the upstream interface of the USB hub controller, not directly to the RP2040.**



**Include suitable low-capacitance USB ESD protection near the connector.**



**Provide appropriate VBUS protection, input capacitance and power distribution.**



**No USB Power Delivery negotiation or elevated VBUS voltage is required.**



**Do not assume that a USB-C connector automatically provides more available current than an ordinary USB-A port.**



**## 6. USB hub subsystem**



**Use a Microchip USB2512B two-port USB 2.0 hub controller.**



**Implement its circuit according to the manufacturer's datasheet, hardware design checklist and evaluation board reference designs.**



**Include:**



**- Required 24 MHz clock circuitry.**

**- Supply decoupling and internal regulator filter capacitors.**

**- Correct bias resistor and reference connections.**

**- Reset circuitry.**

**- Upstream VBUS detection.**

**- Configuration straps or another documented configuration mechanism.**

**- Downstream port power control and overcurrent handling.**

**- Appropriate ground connections and exposed-pad layout.**



**Configure downstream port 1 as a non-removable internal USB device connected to the RP2040.**



**Configure downstream port 2 as a removable external USB device connected to the relay-switched USB-A output.**



**Prefer autonomous hardware configuration that allows the hub to enumerate without RP2040 intervention. If an EEPROM or SMBus configuration is necessary, ensure that the hub can initialize even with a completely blank RP2040.**



**Do not create a circular startup dependency in which the RP2040 requires the hub to enumerate before it can configure the hub.**



**USB 2.0 full-speed operation at 12 Mbps is the minimum required performance.**



**High-speed operation at 480 Mbps is desirable but is not mandatory if conventional mechanical relay contacts prevent reliable operation.**



**Investigate whether the chosen hub can be configured to prevent high-speed negotiation. Do not assume that such a configuration is supported. If it is unsupported and high-speed operation through the relay path cannot be validated, propose an appropriate alternative hub or documented architectural solution.**



**## 7. Mechanical USB disconnect circuitry**



**Use three conventional, non-latching, 5 V DPDT mechanical signal relays for the USB disconnect function.**



**Use the normally closed contacts for the USB signal paths.**



**The DUT shall be connected when relay coils are deenergized and disconnected when they are energized.**



**This default behavior is intentional because:**



**- The DUT will normally remain connected.**

**- Continuous relay power consumption should be minimized.**

**- Relay heating during current measurements should be minimized.**

**- Loss of controller power should normally restore the physical USB connection.**



**Assign the relays as follows:**



**| Relay | Pole 1 | Pole 2 |**

**|---|---|---|**

**| K1 | DUT ground | DUT cable shield |**

**| K2 | DUT VBUS | Auxiliary position feedback |**

**| K3 | DUT D+ | DUT D− |**



**All three relays must be independently controllable by the RP2040.**



**Use the same relay part number for all onboard relays if practical.**



**The preferred relay is the Panasonic TQ2-5V or an equivalent surface-mount variant.**



**Verify:**



**- DC contact current rating.**

**- Contact resistance.**

**- Minimum recommended switching load.**

**- Capacitive load and inrush suitability.**

**- Coil voltage and current.**

**- Contact bounce and switching times.**

**- Contact-to-contact and coil-to-contact insulation.**

**- Suitability for USB differential signaling.**



**A headline resistive contact rating alone is insufficient to establish suitability for switching USB-powered capacitive loads.**



**The relay circuitry is intended for low-voltage functional isolation, not safety-critical isolation.**



**## 8. Relay sequencing**



**The firmware shall be capable of implementing the following sequencing.**



**When connecting the DUT:**



**1. Close GND and shield contacts.**

**2. Wait for contacts to settle.**

**3. Close VBUS contact and enable downstream port power as appropriate.**

**4. Wait for power and contacts to settle.**

**5. Close D+ and D− contacts.**



**When disconnecting the DUT:**



**1. Open D+ and D− contacts.**

**2. Disable downstream power where appropriate and open VBUS.**

**3. Wait for contacts to settle.**

**4. Open GND and shield contacts.**



**Use an initial configurable settling interval of approximately 10–20 ms between stages, subject to the actual relay specifications.**



**Also support power-only operation in which ground and VBUS are connected but data lines are disconnected, subject to the available power budget and USB rules.**



**Preserve independent relay control for advanced testing.**



**## 9. Relay drivers**



**Use individual low-side N-channel MOSFET drivers for all onboard relay coils.**



**The preferred MOSFET is AO3400A or an equivalent logic-level device suitable for 3.3 V gate drive.**



**Each driver shall include:**



**- 100 Ω nominal series gate resistor.**

**- 10 kΩ nominal gate-to-ground pulldown resistor.**

**- Appropriately rated flyback diode across the relay coil.**

**- Relay coil connected to the controller's 5 V supply.**



**The flyback diode cathode shall face the positive coil supply.**



**All drivers shall default to OFF during MCU reset, boot and programming.**



**Because the onboard USB relays use NC contacts, a LOW GPIO shall correspond to connected contacts and a HIGH GPIO shall correspond to energized, disconnected contacts.**



**Provide appropriate bulk and local decoupling for relay switching transients without violating upstream USB inrush limits.**



**Keep relay coil return currents away from sensitive current measurement circuitry.**



**## 10. Fourth onboard auxiliary relay**



**Include a fourth mechanical DPDT relay, K4, intended primarily for switching an external DUT battery.**



**Use the same relay and driver circuit as the other onboard relays unless a different relay is required for the intended current.**



**Expose all six dry-contact connections through a screw terminal:**



**- NC1**

**- COM1**

**- NO1**

**- NC2**

**- COM2**

**- NO2**



**Prefer a compact 3.5 mm pitch screw terminal if practical.**



**All six contacts must remain electrically independent from the controller power supply, controller ground, USB ground, and other onboard signals.**



**Do not permanently connect any of these contacts to board power or ground.**



**This relay shall support applications including:**



**- Interrupting the positive battery lead.**

**- Interrupting both battery conductors.**

**- Shorting reset or enable pins.**

**- Simulating physical button presses.**

**- Switching an external stimulus.**

**- Selecting between external low-voltage circuits.**



**Provide a dedicated GPIO driver, status LED and manual control button for K4.**



**Clearly label the terminals with their COM, NC and NO functions.**



**The default deenergized position should allow a battery wired through the NC contact to remain connected.**



**Target low-voltage battery applications with currents up to approximately 1 A, subject to the actual relay switching and inrush ratings.**



**Do not design or advertise the auxiliary contacts for mains switching.**



**## 11. Current and power measurement**



**Use an INA228 digital current and power monitoring IC.**



**Measure only the current supplied to the external USB-A DUT port.**



**Do not include the current consumption of the following in the DUT current measurement:**



**- RP2040.**

**- USB hub controller.**

**- Relay coils.**

**- LEDs.**

**- Auxiliary drivers.**

**- Other controller circuitry.**



**Place the entire INA228 measurement circuit on the host-referenced side of the USB isolation relays.**



**The downstream VBUS power path should generally follow this arrangement:**



**5 V power source → protected USB port power switch → precision current shunt → K2 relay contact → USB-A VBUS.**



**Use a 50 mΩ precision current shunt with:**



**- 0.1% resistance tolerance or better.**

**- Temperature coefficient of 25 ppm/°C or better, if economical.**

**- Adequate power rating.**

**- Kelvin-connected sense traces.**

**- Preferably a dedicated four-terminal shunt footprint.**



**Connect the INA228 to the RP2040 through I²C.**



**Include:**



**- Appropriate I²C pull-up resistors.**

**- Supply decoupling.**

**- Configurable or documented I²C address.**

**- ALERT output connected to an RP2040 GPIO.**

**- Accessible test points for the shunt sense nodes.**

**- Optional differential input filtering footprints based on the manufacturer's recommendations.**



**The INA228 should support measurement of:**



**- Current.**

**- Upstream-of-relay DUT supply voltage.**

**- Power.**

**- Accumulated charge.**

**- Accumulated energy.**

**- INA228 die temperature.**



**Do not place voltage sensing circuitry downstream of the isolation relays if it would create an electrical path across the isolation boundary.**



**Account for current monitor input loading when calculating the zero-current offset. Avoid placing unnecessary loads downstream of the shunt but upstream of the relay.**



**## 12. Measurement performance targets**



**Use both INA228 differential measurement ranges.**



**With a 50 mΩ shunt:**



**| Parameter | Sensitive range | Extended range |**

**|---|---:|---:|**

**| Differential full scale | ±40.96 mV | ±163.84 mV |**

**| Current full scale | ±819.2 mA | ±3.2768 A |**

**| Nominal current quantization | 1.5625 µA | 6.25 µA |**



**The extended ADC range does not imply that the USB port, relay contacts or PCB can safely supply 3.2768 A.**



**The practical DUT current rating must be determined independently from the USB power architecture, relay ratings, protection circuitry and connector ratings.**



**Target the following measurement performance:**



**- Usable current resolution in the 10–100 µA range in precision mode.**

**- Absolute current accuracy better than approximately 0.5% for typical development board currents after appropriate calibration.**

**- Low thermal drift.**

**- Repeatable automatic zero-current calibration.**

**- Optional gain calibration against a known current.**

**- Bidirectional current reporting where supported.**



**These are design targets, not guaranteed specifications.**



**Provide three intended acquisition modes:**



**| Mode | Target rate |**

**|---|---:|**

**| Precision | Approximately 10 SPS with averaging |**

**| Logging | 100–500 SPS |**

**| Transient capture | Approximately 5,000 SPS or higher, where achievable |**



**The firmware should support current-only capture as well as combined current and voltage capture.**



**Verify actual conversion timing, I²C transfer overhead, noise, achievable sample rate, and RAM requirements before claiming performance.**



**Use the INA228 ALERT signal for conversion-ready notification if practical.**



**The instrument should be capable of measuring its zero-current reading while K2 is open and the measurement circuitry remains powered.**



**## 13. Power architecture**



**The board shall normally be powered from its single upstream USB-C connection.**



**Provide an optional external regulated 5 V power input for applications requiring additional DUT or relay current.**



**The external input may be implemented using a two-position screw terminal or another compact polarized connector.**



**Include appropriate:**



**- Reverse polarity protection.**

**- Reverse-current and backfeed protection.**

**- Power source selection.**

**- USB-compliant downstream port power switching.**

**- Overcurrent detection.**

**- Short-circuit protection.**

**- Input inrush management.**



**Never connect the external 5 V supply directly to the computer's USB VBUS in a way that permits backfeeding.**



**Use suitable power net names, such as:**



**- HOST\_VBUS**

**- EXT\_5V**

**- SYS\_5V**

**- SYS\_3V3**

**- DUT\_VBUS\_PROTECTED**

**- DUT\_VBUS\_SENSED**

**- DUT\_VBUS\_ISOLATED**



**The controller and hub must remain operational when the DUT is disconnected.**



**Provide enough regulator capacity for the RP2040, USB hub, INA228, LEDs and permitted expansion loads.**



**Analyze the regulator's power dissipation and thermal performance. Do not automatically select a small LDO if the combined 3.3 V load warrants a switching regulator.**



**Calculate a complete power budget including:**



**- USB hub current.**

**- RP2040 and flash current.**

**- INA228 current.**

**- Status LEDs.**

**- Four onboard relay coils.**

**- Four potential external relay coils.**

**- DUT current.**



**The normally closed relays reduce typical consumption because their coils are not energized during normal DUT operation.**



**Support ordinary USB 2.0 USB-A host connections without assuming access to more than the standard negotiated current.**



**A standard bus-powered USB 2.0 hub has additional downstream power limitations. Do not treat the difference between 500 mA and internal consumption as an automatically compliant downstream port allocation.**



**If supporting higher-power DUTs using the optional external supply, ensure that the hub's self-powered configuration, local power detection and downstream port management are consistent with the actual power architecture.**



**Consider a hardware-selected self-powered mode if automatic switching would add excessive complexity.**



**Do not promise 500 mA downstream availability in bus-powered mode unless the implemented architecture legitimately supports it.**



**## 14. Physical controls**



**Provide three user-accessible momentary pushbuttons, in addition to BOOTSEL and hardware reset.**



**### Button 1: USB TOGGLE**



**- Short press: toggle between connected and isolated states.**

**- Long press: force the commanded isolated state.**



**### Button 2: DUT RESET**



**- Short press: disconnect USB for approximately two seconds, then reconnect.**

**- Long press: disconnect USB for approximately five seconds, then reconnect.**



**### Button 3: AUX TOGGLE**



**- Short press: toggle K4.**

**- Long press: optional timed auxiliary relay cycle.**



**Connect buttons to RP2040 GPIO pins using suitable pull-ups or pull-downs.**



**Use firmware debouncing.**



**Ensure buttons remain usable without any host-side application running.**



**## 15. Indicators**



**Provide the following LEDs:**



**- POWER: controller powered.**

**- USB CONNECTED: USB relays commanded closed.**

**- USB ISOLATED: USB relays commanded open.**

**- AUX: K4 coil energized.**



**Use modest LED currents, preferably approximately 1–2 mA where suitable.**



**The LEDs must not imply that electrical isolation has been independently verified.**



**Use unambiguous silkscreen labels.**



**The AUX LED should indicate relay coil state rather than assume the user's external circuit is wired through either NO or NC contacts.**



**## 16. Relay position feedback**



**Use the spare pole of K2 as an optional auxiliary relay position-feedback contact.**



**Keep this feedback circuit entirely within the host-referenced electrical domain.**



**Connect the feedback contact to an RP2040 GPIO using a suitable pull-up or pull-down arrangement.**



**Verify that the feedback contact's operating voltage and current are appropriate for the selected relay's low-level switching characteristics.**



**No optocoupler or isolated power supply is required.**



**This contact provides indirect confirmation of K2 mechanical movement only. It does not verify:**



**- Actual VBUS contact continuity.**

**- Operation of K1 or K3.**

**- Absence of welded contacts.**

**- Complete electrical isolation.**



**Firmware should distinguish commanded relay state from available feedback observations.**



**## 17. General-purpose GPIO expansion**



**Provide a 2.54 mm expansion header exposing at least:**



**- Controller GND.**

**- Controller 3.3 V.**

**- UART TX.**

**- UART RX.**

**- I²C SDA.**

**- I²C SCL.**

**- Two additional general-purpose GPIO pins.**



**Additional GPIO pins are desirable if available.**



**Use RP2040 GPIO assignments compatible with the appropriate hardware peripherals.**



**The I²C expansion interface may share the INA228 bus if practical, but consider external bus faults, capacitance, pull-up loading and address conflicts.**



**All GPIO signals shall use 3.3 V logic.**



**Clearly label that the GPIO pins are not 5 V tolerant.**



**Label the header HOST REFERENCED so users understand that connecting its ground to the DUT may defeat USB isolation.**



**## 18. External relay driver expansion**



**Provide four additional low-side MOSFET outputs for driving external 5 V relay coils.**



**Use four additional AO3400A drivers with gate resistors, pulldowns and flyback protection.**



**Expose a connector with:**



**- SYS\_5V**

**- Controller GND**

**- AUX1 open-drain output**

**- AUX2 open-drain output**

**- AUX3 open-drain output**

**- AUX4 open-drain output**



**Each output should be capable of driving a typical small 5 V relay coil directly.**



**Target approximately 100 mA capability per channel electrically, subject to thermal design and total available power. Do not imply that all four channels can necessarily source this load from upstream USB power simultaneously.**



**Clearly specify individual and aggregate current limits.**



**The flyback protection should be designed for coils powered from the board's own SYS\_5V supply.**



**Do not connect externally powered higher-voltage coils to these outputs unless the protection circuit explicitly supports them.**



**All external relay drivers must default to OFF at power-up.**



**Consider optional series protection or ESD protection appropriate for externally accessible connections.**



**Use the onboard K4 relay separately from these four additional outputs.**



**There shall therefore be eight total independently controllable relay drivers:**



**- K1, K2, K3 and K4.**

**- AUX1, AUX2, AUX3 and AUX4.**



**## 19. Isolation boundary and grounding**



**Maintaining genuine functional galvanic disconnection of the DUT is a primary requirement.**



**Create distinct PCB nets and layout regions for:**



**- Host/controller ground.**

**- Isolated downstream USB ground.**

**- Isolated downstream USB shield.**

**- Isolated downstream USB VBUS.**

**- Isolated downstream USB data lines.**

**- Floating auxiliary relay contacts.**



**When K1, K2 and K3 are energized and open, there must be no intentional conductive connection between any DUT USB conductor and the host/controller domain.**



**Check for unintended isolation bypasses through:**



**- Shared copper pours.**

**- Internal ground planes.**

**- Connector mounting tabs.**

**- Connector shields.**

**- ESD protection devices.**

**- Test points.**

**- Status LEDs.**

**- Voltage sensing circuits.**

**- Mounting holes.**

**- Enclosure hardware.**

**- Expansion circuitry.**



**Keep all PCB copper layers appropriately separated at the isolation boundary.**



**If ESD protection is placed on the DUT side, reference it only to the DUT-side electrical domain.**



**Do not bridge the isolation boundary with capacitors or bleed resistors unless explicitly justified and approved.**



**Minimize parasitic capacitive coupling between host and isolated DUT copper regions.**



**The auxiliary relay contact region must also remain floating.**



**The design must acknowledge that NC relays reconnect when coil power is lost. The DUT may become grounded unexpectedly following controller reset, power loss or USB suspend.**



**This is acceptable for the intended application but must be documented.**



**## 20. Firmware architecture**



**If firmware generation is supported, create initial RP2040 firmware compatible with the Arduino-Pico environment or Pico SDK.**



**Implement USB CDC serial communications with a simple, documented ASCII command protocol.**



**Use newline-terminated commands.**



**The firmware shall support the following functions:**



**| Command | Function |**

**|---|---|**

**| ID? | Return unique device identifier |**

**| VERSION? | Return firmware version |**

**| STATUS | Report commanded states and available feedback |**

**| CONNECT | Connect all USB conductors |**

**| DISCONNECT | Open all USB conductors |**

**| TOGGLE | Toggle USB connection |**

**| ISOLATE 5000 | Isolate for 5,000 ms and then reconnect |**

**| RESET 2000 | Power-cycle USB for 2,000 ms |**

**| POWERONLY | Connect USB power without USB data |**

**| BAT CONNECT | Deenergize K4 for NC battery connection |**

**| BAT DISCONNECT | Energize K4 for NC battery disconnection |**

**| BAT RESET 2000 | Interrupt battery connection for 2,000 ms |**

**| HARDRESET 2000 | Interrupt USB and battery, then restore previous states |**

**| K4 ON | Energize K4 |**

**| K4 OFF | Deenergize K4 |**

**| AUX1 ON | Energize external driver 1 |**

**| AUX1 OFF | Deenergize external driver 1 |**

**| AUX1 PULSE 500 | Energize external driver 1 for 500 ms |**

**| READ I | Read current in amperes |**

**| READ V | Read bus voltage in volts |**

**| READ P | Read power in watts |**

**| READ TEMP | Read INA228 temperature |**

**| ENERGY? | Read accumulated energy |**

**| CHARGE? | Read accumulated charge |**

**| ZERO | Perform zero-current calibration |**

**| STREAM 100 | Stream measurements at 100 SPS |**

**| STOP | Stop measurement streaming |**

**| CAPTURE 5000 2 | Capture two seconds of data at 5,000 SPS |**



**Implement equivalent commands for AUX2, AUX3 and AUX4.**



**Implement configurable acquisition rates, ADC range selection, conversion timing and averaging.**



**Support optional automatic acquisition triggering when the DUT is connected or disconnected.**



**Use a non-blocking state machine for relay sequencing and timed operations.**



**Timed operations must complete autonomously without requiring the host computer to issue a reconnect command.**



**Support asynchronous serial notifications when:**



**- A physical button is pressed.**

**- A relay state changes.**

**- An isolation interval completes.**

**- A timed reset completes.**

**- A measurement capture completes.**

**- An overcurrent or other detectable fault occurs.**



**Use a watchdog timer and report MCU reset events where practical.**



**Store calibration coefficients in flash with integrity checking.**



**Avoid unnecessary flash writes.**



**At startup, all relay coils and auxiliary drivers should be deenergized. Account for USB enumeration, configuration, suspend and available power before permitting relay activation.**



**The firmware should report faults rather than silently claiming that commands succeeded.**



**## 21. Data acquisition and buffering**



**Use RP2040 RAM to support buffered transient capture.**



**Prefer compact binary sample storage with conversion to engineering units during retrieval.**



**Provide timestamps or a documented fixed sample interval.**



**A sample containing a 32-bit timestamp, 32-bit current reading and 32-bit voltage reading requires approximately 12 bytes.**



**A 5,000 SPS two-second capture therefore requires approximately 120 KB of RAM before overhead.**



**Ensure that memory allocation leaves sufficient room for USB communications, firmware state, stack and other buffers.**



**Avoid silently overwriting samples.**



**Report missed conversions and buffer overruns.**



**Where practical, support CSV output for ordinary logging and binary transfer for high-speed captures.**



**## 22. PCB construction and layout**



**Design a four-layer PCB.**



**Preferred approximate stackup:**



**- Layer 1: components and signal routing.**

**- Layer 2: ground reference plane, partitioned at isolation boundaries.**

**- Layer 3: power distribution and secondary signals.**

**- Layer 4: signals and components if necessary.**



**Target a PCB size of approximately 70 × 50 mm. Slightly larger dimensions are acceptable if needed for proper relay placement, signal integrity, terminal accessibility or mounting.**



**Prefer assembly on one side to reduce manufacturing cost.**



**Provide four mounting holes, nominally sized for M3 hardware.**



**Keep mounting hardware from electrically bridging isolated regions.**



**PCB layout requirements:**



**- Route USB data as nominal 90 Ω differential pairs using the manufacturer's actual stackup.**

**- Keep USB traces short and appropriately length-matched.**

**- Maintain suitable reference planes wherever electrically permitted.**

**- Avoid routing USB differential pairs through unnecessary vias or stubs.**

**- Keep relay contact signal paths short.**

**- Avoid unnecessary routing beneath isolation barriers.**

**- Separate relay coil currents from current measurement circuitry.**

**- Use true Kelvin routing for the precision shunt.**

**- Keep INA228 sense traces short and symmetrical.**

**- Minimize thermal gradients around the current shunt.**

**- Place decoupling capacitors close to their associated IC pins.**

**- Place USB ESD protection close to exposed connectors.**

**- Provide appropriate thermal and ground vias beneath exposed IC pads.**



**Do not sacrifice isolation integrity merely to maintain an uninterrupted ground plane.**



**The USB signal path through the mechanical contacts is expected to be the most uncertain signal-integrity feature. Identify and document any routing compromises.**



**## 23. Test points and manufacturing diagnostics**



**Provide accessible, clearly labeled test points for:**



**- HOST\_VBUS.**

**- SYS\_5V.**

**- SYS\_3V3.**

**- Controller GND.**

**- Isolated DUT GND.**

**- DUT VBUS.**

**- Both current shunt Kelvin sense nodes.**

**- I²C SDA and SCL.**

**- INA228 ALERT.**

**- SWDIO.**

**- SWCLK.**

**- RP2040 RUN.**

**- Optional UART TX and RX.**

**- Relay driver signals where practical.**



**Ensure that USB data test points do not create significant signal stubs.**



**Provide a practical initial bring-up procedure for assembled boards.**



**The board should be testable even if the RP2040 flash is completely blank.**



**## 24. Manufacturing requirements**



**Optimize the board for JLCPCB or comparable low-cost automated assembly services.**



**Prefer common and basic-library components where technically appropriate.**



**Minimize unnecessary unique component types.**



**Use consistent passive package sizes, preferably 0603 for general-purpose resistors and capacitors, with smaller packages where required by IC layout.**



**Do not substitute lower-quality shunt resistors, unsuitable USB connectors or inappropriate mechanical relays solely to reduce assembly cost.**



**Identify through-hole components requiring special assembly or manual soldering.**



**Target an assembled prototype cost of approximately $30–40 per board in a five-unit order, excluding shipping and development labor.**



**Lower cost is desirable, but correctness takes priority.**



**Provide a costed BOM with verified sourcing information when available.**



**## 25. Verification and acceptance tests**



**Provide a test plan covering at least the following.**



**### USB functionality**



**- Host connection using USB-A to USB-C cable.**

**- Host connection using USB-C to USB-C cable.**

**- Both USB-C connector orientations.**

**- Hub enumeration.**

**- RP2040 CDC enumeration.**

**- RP2040 BOOTSEL programming through the hub.**

**- DUT enumeration.**

**- Repeated DUT disconnect and reconnect cycles.**

**- Full-speed USB communication reliability.**

**- High-speed USB operation only if explicitly supported and tested.**

**- USB suspend and resume.**

**- Recovery from host or MCU reset.**



**### Isolation functionality**



**With all USB relay contacts commanded open:**



**- Verify that DUT GND is not conductively connected to host GND.**

**- Verify that the DUT shield is disconnected from host shield and ground.**

**- Verify that VBUS, D+ and D− are disconnected.**

**- Verify that no protection circuitry or other PCB connections bypass the relays.**

**- Test the expected NC reconnection behavior during controller reset and power loss.**



**Use appropriate low-voltage resistance and leakage tests. Do not perform hazardous-voltage isolation testing unless the design has been separately evaluated for it.**



**### Power functionality**



**- Measure idle controller consumption.**

**- Measure consumption with all onboard relays energized.**

**- Verify upstream current limits.**

**- Verify DUT overcurrent protection.**

**- Verify external 5 V supply operation.**

**- Verify absence of backfeeding into host VBUS.**

**- Verify startup inrush.**

**- Verify regulator and relay temperatures.**

**- Test permissible combinations of auxiliary relay loads.**



**### Current measurement**



**Test at representative currents such as:**



**- 0 µA.**

**- 100 µA.**

**- 1 mA.**

**- 10 mA.**

**- 50 mA.**

**- 100 mA.**

**- 250 mA.**

**- 500 mA, if supported by the power architecture.**



**Measure zero offset, repeatability, gain accuracy, noise, temperature drift and burden voltage.**



**Verify that controller and relay coil current is excluded from DUT measurements.**



**Verify sustained acquisition rates and report any dropped samples.**



**### Auxiliary relay and GPIO**



**- Verify K4 COM, NC and NO terminal assignments.**

**- Verify electrical separation of all K4 contacts from controller ground.**

**- Verify manual and serial control.**

**- Verify all four external relay outputs.**

**- Verify flyback protection.**

**- Verify default GPIO states.**

**- Verify expansion UART and I²C communication.**



**## 26. Required design deliverables**



**Produce the following deliverables to the extent supported by your design environment:**



**1. Complete KiCad schematic.**

**2. Routed four-layer PCB.**

**3. KiCad project files.**

**4. Bill of materials with manufacturer part numbers.**

**5. LCSC and JLCPCB part identifiers where verified.**

**6. Component placement and rotation files.**

**7. Gerber and drill files.**

**8. RP2040 GPIO assignment table.**

**9. Power budget calculations.**

**10. Current measurement error budget.**

**11. Explanation of USB hub configuration and port power management.**

**12. Explanation of isolation boundaries.**

**13. Firmware source code or a firmware implementation specification.**

**14. Serial protocol documentation.**

**15. Initial bring-up instructions.**

**16. Manufacturing and acceptance test plan.**

**17. Estimated manufacturing cost.**

**18. List of unresolved technical risks.**



**Organize the schematic into clearly labeled functional sections or hierarchical sheets:**



**- USB-C host interface.**

**- USB hub.**

**- RP2040 controller.**

**- Power management.**

**- USB relay bank.**

**- INA228 measurement circuitry.**

**- Auxiliary relay.**

**- External relay drivers.**

**- Buttons and indicators.**

**- Expansion and debug interfaces.**



**## 27. Reference documentation**



**Consult the latest manufacturer documentation for all major components.**



**Primary references:**



**- Raspberry Pi RP2040 documentation: https://pip.raspberrypi.com/categories/814-rp2040**

**- Raspberry Pi RP2040 hardware design guide: https://datasheets.raspberrypi.com/rp2040/hardware-design-with-rp2040.pdf**

**- Raspberry Pi minimal KiCad reference design: https://datasheets.raspberrypi.com/rp2040/MinimalKiCAD.zip**

**- Microchip USB2512B: https://www.microchip.com/en-us/product/USB2512B**

**- Microchip USB2512B hardware design checklist: https://ww1.microchip.com/downloads/aemDocuments/documents/UNG/ProductDocuments/DesignChecklist/USB2512B-Hardware-Design-Checklist-00004539.pdf**

**- Texas Instruments INA228: https://www.ti.com/product/INA228**

**- INA228 datasheet: https://www.ti.com/lit/ds/symlink/ina228.pdf**



**Consult the exact datasheet for the selected Panasonic relay, QSPI flash, regulators, USB protection devices and power switches.**



**Use official reference designs rather than guessing component values or IC pin functions.**



**## 28. Final design instructions**



**Treat this document as the overall system specification.**



**Before finalizing the design:**



**- Verify every major IC pin assignment against its datasheet.**

**- Verify component footprints against mechanical drawings.**

**- Verify all supply voltages.**

**- Verify relay contact and coil connections.**

**- Verify flyback diode polarity.**

**- Verify USB-C CC connections.**

**- Verify USB hub startup and configuration.**

**- Verify downstream USB power compliance.**

**- Verify RP2040 bootloader accessibility.**

**- Verify the complete isolation boundary on every PCB layer.**

**- Run schematic ERC and PCB DRC.**

**- Resolve errors rather than suppressing them without justification.**

**- Review signal integrity, thermal behavior and power budgets.**



**Do not silently omit requested functionality.**



**If a requirement cannot be implemented reliably with the preferred components, explain the problem and propose the simplest technically sound alternative.**



**Explicitly identify any assumptions, deviations, unverified specifications or remaining engineering risks.**



**Do not represent an untested design as experimentally verified.**



**The desired outcome is a manufacturable, reusable laboratory instrumentation PCB that is simple enough for economical production and reliable enough for repeated automated hardware testing.**

