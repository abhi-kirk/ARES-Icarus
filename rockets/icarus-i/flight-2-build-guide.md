# Icarus-I Flight 2: Avionics & Blue Raven 2 Build Guide

Working guide for **Icarus-I Flight 2** — adding a passive **Featherweight Blue Raven 2** telemetry logger inside a **LOC Precision 3.90" Electronics Bay** on the existing L1-certified LOC IV airframe.

> [!important] Passive-logging configuration only
> Flight 2 keeps **motor-eject single deployment** on an H motor. All four pyro screw terminals (`Apo`, `Main`, `3rd`, `4th`) on the Blue Raven 2 stay **empty and unwired** so the altimeter has zero control or deployment authority.

---

## Where prep stands

- **On hand (photographed 2026-12-21):** Featherweight **Blue Raven 2** (standard form factor, sticker `3326`, board rev `7/24/2025`) and the **Power Starter Kit** (1S 150 mAh LiPo, Dual Battery USB Charger, Featherweight Magnetic Switch + magnets, mounting hardware, Quick Start & Default Output cards). Photos are in [`photos/03-flight2-avionics/`](photos/03-flight2-avionics/).
- **Waiting on delivery:** **LOC Precision 3.90" Electronics Bay**.
- **Right now (Phase A):** You can charge the LiPo, wire and test the Blue Raven 2 + Magnetic Switch on the bench, pair the **Featherweight UI** phone app, run simulated flight tests, and verify `.xlsx` telemetry export before the electronics bay arrives.

---

## Roadmap at a glance

```mermaid
flowchart TD
    A1["A1 · Bench<br/>Check kit bag + charge 1S LiPo<br/>Install Featherweight UI app"] --> A2["A2 · Bench<br/>Verify pigtail polarity<br/>Solder magnetic switch harness"]
    A2 --> A3["A3 · Bench<br/>First power-up via magnet<br/>BLE pair, firmware & live sensors"]
    A3 --> A4["A4 · Bench<br/>Run built-in simulated flight<br/>Export .xlsx & test Python parser"]
    A4 -. wait for LOC 3.90 bay .-> B1["B1 · Bay arrives<br/>Dry-fit & assemble bay + U-bolts"]
    B1 --> B2["B2 · Sled build<br/>Mount Raven, mag switch, strapped LiPo"]
    B2 --> B3["B3 · Airframe integration<br/>Swap L1 coupler, drill vent holes,<br/>move harness onto bay U-bolt"]
    B3 --> B4["B4 · Preflight gate<br/>Closed-bay magnet/BLE check,<br/>weigh + CG + OpenRocket sim"]

    style A1 fill:#1e3a5f,color:#fff
    style A2 fill:#1e3a5f,color:#fff
    style A3 fill:#1e3a5f,color:#fff
    style A4 fill:#1e3a5f,color:#fff
    style B1 fill:#4b5563,color:#fff
    style B2 fill:#4b5563,color:#fff
    style B3 fill:#4b5563,color:#fff
    style B4 fill:#4b5563,color:#fff
```

---

## Avionics parts on hand (2026-12-21 unboxing)

| Item | Photo | Details observed on the bench |
|---|---|---|
| **Blue Raven 2** | [`01-blue-raven-2-board-3326.jpg`](photos/03-flight2-avionics/01-blue-raven-2-board-3326.jpg) | Standard form factor, S/N label `3326`, silkscreen `7/24/2025`, `PB Supercapacitors 5V 0.1F`, micro-USB port, 6-pin green screw terminal (`+In`, `Gnd`, `Apo`, `Main`, `3rd`, `4th`), 2 corner mounting holes. |
| **Magnetic Switch + Magnets** | [`02-magnetic-switch-and-magnet.jpg`](photos/03-flight2-avionics/02-magnetic-switch-and-magnet.jpg) | Featherweight Magnetic Switch (`05/2823`, marked `Mag <->`), solder pads (`+In`, `Out`, `Gnd`, `Gnd`), plus cylindrical rare-earth magnet(s). |
| **Mounting Hardware** | [`03-mounting-hardware-screws-nuts-standoffs.jpg`](photos/03-flight2-avionics/03-mounting-hardware-screws-nuts-standoffs.jpg) | 2× pan-head machine screws, 2× hex nuts, 2× white nylon standoffs/spacers. |
| **1S LiPo Battery** | [`04-eflite-1s-150mah-lipo-battery.jpg`](photos/03-flight2-avionics/04-eflite-1s-150mah-lipo-battery.jpg) | E-flite 1S 3.7 V 150 mAh 25C (`EFLB1501S25`, 0.5 Wh, 3C max charge rate), white 2-pin JST-PH 2.0 plug with black protective cap. |
| **Dual Battery USB Charger** | [`05-dual-battery-usb-charger.jpg`](photos/03-flight2-avionics/05-dual-battery-usb-charger.jpg) | Red Featherweight charger PCB, micro-USB input, 2 white battery headers (`J1` JST-PH 2.0 matching the E-flite pack + smaller 2-pin header), `LED1` and `LED2`. |
| **Default Output Program Card** | [`06-default-output-program-card.jpg`](photos/03-flight2-avionics/06-default-output-program-card.jpg) | Factory program reference (Updated March 2023). |
| **Quick Start Guide Card** | [`07-quick-start-guide-wiring-and-template.jpg`](photos/03-flight2-avionics/07-quick-start-guide-wiring-and-template.jpg) | Wiring schematic + 1:1 mounting template (`1.15" × 0.5"` hole centers). |

### Check the bag & bench before Phase A wiring

The 7 photos above cover the core modules, but check the packaging or your bench for these supporting items:

1. **Battery mating pigtail (2-pin JST-PH 2.0 female with red/black wires):** Featherweight's Power Starter Kit normally includes a battery connector with leads. Confirm whether it is in the bag before cutting/soldering anything.
2. **Micro-USB cable:** Needed to power the red Dual Battery Charger from a USB port or 5 V wall adapter (not pictured).
3. **Soldering supplies & hookup wire:** The Magnetic Switch has flat solder pads (no screw terminals), so you will need a soldering iron, rosin-core solder, `22–24 AWG` stranded hookup wire (red/black), and heat-shrink tubing.
4. **Small flat-head jeweler's screwdriver:** Fits the Blue Raven 2's green screw terminals.
5. **Multimeter (recommended):** For verifying battery voltage and double-checking pigtail polarity before first power-up.

---

## Phase A: Bench setup & testing (do this before the bay arrives)

### Session A1: Charge the 1S LiPo & install the phone app

1. **Keep the black cap on the LiPo plug** whenever it is not connected to the charger or harness. Never let exposed battery pins or bare leads touch.
2. **Charge the 150 mAh LiPo using the red charger board (`05`):**
   - Plug a micro-USB cable into the red Featherweight Dual Battery Charger and connect it to a standard 5 V USB port.
   - Remove the black cap from the E-flite `1S 150 mAh` battery (`04`) and plug it gently into the matching larger 2-pin header (`J1`) on the charger (keyed — do not force it into the smaller 2-pin port).
   - Check the status LED for that port:
     - **Orange:** USB power active, no battery detected.
     - **Red:** Charging.
     - **Green:** Fully charged (~4.20 V).
   - Unplug the battery once green and put the black protective cap back on until Session A2/A3. Never leave a LiPo charging unattended.
3. **Install the `Featherweight UI` app** on your phone (iOS App Store or Google Play).
   - **Important:** Do **not** try to pair the Blue Raven 2 in your phone's system Bluetooth settings menu. All discovery and connection happen inside the **Featherweight UI** app directly.

---

### Session A2: Wire the Magnetic Switch & battery harness

> [!warning] Verify battery pigtail polarity before applying power
> Third-party 2-pin JST-PH pigtails do not all follow the same color convention (`red = +`, `black = -`). Before powering anything up, test-fit the unpowered pigtail next to the E-flite battery plug and confirm **red meets red (`+`)** and **black meets black (`-`)**. Reversed polarity can permanently damage the Magnetic Switch or the Blue Raven 2.

#### How the Blue Raven 2 & Magnetic Switch connect

The Blue Raven 2 (`01`) expects DC power on `+In` and `Gnd`. Although the Quick Start card lists a `3.6V–16V` hardware tolerance, Featherweight strongly recommends running a **1S LiPo (`3.0–4.2 V`)** because it keeps stored energy low and eliminates the risk of damaging the board if an accidental short happens during handling.

The Featherweight Magnetic Switch (`02`) is a **high-side electronic switch**: it interrupts the **positive (`+`)** wire while sharing a common **ground (`-`)**.

```
   ┌───────────────────┐          ┌───────────────────────┐          ┌────────────────────┐
   │  1S 3.7V LiPo     │  Red (+) │  Magnetic Switch      │  Red (+) │  Blue Raven 2      │
   │  (150 mAh, JST)   ├─────────►│  +In             Out  ├─────────►│  +In               │
   │                   │          │                       │          │                    │
   │                   │ Blk (-)  │                       │ Blk (-)  │                    │
   │                   ├─────────►│  Gnd             Gnd  ├─────────►│  Gnd               │
   └───────────────────┘          └───────────────────────┘          │                    │
                                                                     │  Apo   (EMPTY)     │
                                                                     │  Main  (EMPTY)     │
                                                                     │  3rd   (EMPTY)     │
                                                                     │  4th   (EMPTY)     │
                                                                     └────────────────────┘
```

1. **Keep wires reasonable for bench testing, with slack for the future sled:** Leave ~4–6 inches of wire between the JST pigtail, the Magnetic Switch, and the Blue Raven 2 screw terminals so you can rearrange them cleanly when the LOC 3.90" sled arrives (you can trim to final length in Phase B).
2. **Solder to the Magnetic Switch (`02`):**
   - Solder the **battery pigtail `+` (red)** wire to the pad labeled **`+In`**.
   - Solder a **red wire** from the pad labeled **`Out`** (this will go to Blue Raven `+In`).
   - Solder the **battery pigtail `-` (black)** wire to one **`Gnd`** pad, and solder a **black wire** from the other **`Gnd`** pad (both `Gnd` pads are tied together internally, giving a clean landing for the negative lead going to Blue Raven `Gnd`).
   - Inspect solder joints under good light to confirm **zero solder bridges** between `+In`, `Out`, and `Gnd`, then insulate exposed solder joints with heat-shrink or electrical tape for bench handling.
3. **Land the switched leads in the Blue Raven 2 screw terminals (`01`):**
   - With the **LiPo unplugged**, loosen the `+In` and `Gnd` screws on the green terminal block.
   - Insert the **`Out` (red)** wire into **`+In`** and tighten snugly (tug gently to verify mechanical retention; no bare wire strands straying outside the block).
   - Insert the **`Gnd` (black)** wire into **`Gnd`** and tighten snugly.
   - Leave **`Apo`**, **`Main`**, **`3rd`**, and **`4th`** completely empty.

> [!tip] Quick bench check without soldering yet
> If you don't have your soldering iron handy today and just want to see the Blue Raven 2 power up and talk to the app, you can temporarily land the checked **battery pigtail `+` (red)** directly into `+In` and **`-` (black)** directly into `Gnd` — just wrap any bare joints and unplug the JST connector to turn the board off. Solder the Magnetic Switch inline before flight prep.

---

### Session A3: First power-up, magnet control & live sensor check

1. **Connect the charged 1S LiPo** to your JST pigtail (double-checking polarity one last time).
   - The Magnetic Switch defaults off (or remembers state depending on power cycle).
2. **Toggle power with the silver magnet (`02`):**
   - Bring one end of the cylindrical magnet within ~1 inch of the Magnetic Switch near the **`Mag <->`** arrow and hold it there for ~1–2 seconds.
   - If the Blue Raven LEDs do not light up, **flip the magnet 180°** (the Hall sensor responds to magnetic field direction) and hold again.
   - Unlike legacy beep-only altimeters, the Blue Raven relies on status LEDs (blinking blue when waiting/advertising Bluetooth) and the phone app rather than long beep sequences.
3. **Connect in `Featherweight UI`:**
   - Enable Bluetooth on your phone, open **Featherweight UI**, and select your Blue Raven 2 (`3326` / discovered device).
   - **Firmware check:** If the app offers an Over-The-Air (OTA) firmware update, run it now with the battery freshly charged and the phone next to the board. Do not walk away or turn off the board mid-update. *(If an OTA update ever gets interrupted and the board appears unresponsive, look for a device named `STM_OTA` in the app's device list to re-flash it.)*
4. **Inspect the live telemetry / Go-For-Launch view:**
   - **Battery voltage:** Should read ~3.8–4.2 V.
   - **Pyro continuity (`Apo`, `Main`, `3rd`, `4th`):** All four should show **no continuity / open** (expected with empty terminals).
   - **Barometer:** Reads local ambient pressure / ~0 ft AGL baseline.
   - **IMU & Attitude Quaternion:** Gently tilt, pitch, and roll the Blue Raven 2 in your hand. Confirm the live acceleration vector (~1 g total) and attitude/orientation readout track your hand motions smoothly with no dropouts.

---

### Session A4: Run the simulated flight & test `.xlsx` export

1. **Review the Default Output Program (`06`) in the app:**
   - Out of the box, the card lists:
     - `Apogee`: baro + gyro + accel fault-tolerant apogee
     - `Main`: altitude `< 700 ft AGL` after apogee
     - `3rd`: accel-based apogee + 2 s (backup apogee)
     - `4th`: backup main `< 480 ft`
   - Because all four terminals are physically empty for Flight 2, **nothing can fire** regardless of output logic. Keep the default logic (or inspect how events are configured) so you also learn how the Blue Raven triggers its event markers in the log!
2. **Run a simulated flight / ground test in `Featherweight UI`:**
   - Use the app's built-in **simulated flight** feature to exercise the full flight state machine (liftoff detection, burnout, apogee, main, landing) on the bench without touching pyros.
3. **Download & export the log:**
   - Download the recorded test flight over Bluetooth in **Featherweight UI**.
   - Export/share the file as **`.xlsx`** to your Mac.
   - Confirm you can load the `.xlsx` sheets in Python (`.venv`) and inspect the **500 Hz IMU / attitude quaternion** and **50 Hz nav/baro** columns so your `Icarus` flight-reconstruction scripts are ready before launch day.
4. **Power down:** Toggle the Magnetic Switch **off** with the magnet (verify LEDs go dark and Bluetooth disconnects), then unplug the 1S LiPo and put the black protective cap back on for storage.

---

## Phase B: Electronics bay build & airframe integration (once LOC 3.90" bay arrives)

> [!note] Placeholder dimensions until the bay is on the bench
> Exact sled clearances, coupler length, switch band width, and final mass/CG will be measured and filled in here as soon as the LOC 3.90" Electronics Bay arrives.

### Session B1: Inspect, dry-fit & assemble the LOC 3.90" bay

1. **Inventory & dry-fit the bay kit:** Check the 3.90" coupler tube, switch band, stepped bulkheads, sled, threaded rods (`1/4"-20`), nuts, washers, and U-bolts. Confirm the bay coupler slides cleanly into both the existing `Icarus-I` 11" payload tube and the 23" booster tube.
2. **U-bolts & hardware:** Install the **U-bolts** on the exterior faces of the forward and aft bay bulkheads with lock washers / threadlocker (or epoxy on interior nuts once dry-fit is confirmed) so vibration cannot back them off.
3. **Seal exposed cardboard ends** on the new bay coupler/switch band with thin CA if unsealed (just as in Session 1/8 of [`build-guide.md`](build-guide.md)), keeping CA off the outer sliding surfaces.

### Session B2: Sled layout & mounting

1. **Trace the `1.15" × 0.5"` mounting template** (`07`) onto the avionics sled, centered clear of the `1/4"-20` threaded rods and bulkheads.
2. **Mount the Blue Raven 2:** Drill the two mounting holes and install the board using the supplied **2× screws, 2× nuts, and 2× white nylon standoffs** (`03`) so the underside components and solder joints clear the sled surface. Do **not** overtighten and flex the PCB.
   - Any orientation works (`07`: *"Mount any orientation"*), though keeping a clear, consistent board axis aligned with the rocket's longitudinal axis makes interpreting raw IMU body axes effortless in post-flight analysis.
3. **Mount the Magnetic Switch:** Secure the switch near the inside edge of the sled so its `Mag <->` face sits close to the switch band wall, making it easy to arm/disarm from outside the 4" cardboard airframe.
4. **Secure the 1S LiPo:** Strap or zip-tie the 150 mAh LiPo firmly to the sled (with foam padding if needed) and add strain relief to the JST-PH connector so ~10+ g boost shock and ejection jolts cannot unplug the battery.

### Session B3: Airframe swap, vent holes & harness transfer

1. **Remove the L1 coupler from the 11" payload tube:** Pop out the 3 reusable `5 mm × 6.5 mm` nylon push rivets installed in [`build-guide.md` Session 8](build-guide.md#session-8-payload-bay) and set the old coupler/bulkhead aside.
2. **Install the avionics bay into the payload tube:** Retain the payload-to-bay joint cleanly (reusing the 3 nylon push rivets or dedicated bay screws), while keeping the **aft (booster-to-bay) joint as an un-riveted friction fit** so motor ejection separates the booster cleanly as in Flight 1.
3. **Move the recovery harness:** Open the payload `CEC-3` quick link ([`recovery.md`](recovery.md)) and transfer the red nylon harness from the old L1 bulkhead eyebolt onto the **aft U-bolt** of the new electronics bay.
4. **Drill barometric static vent holes:**
   - Mark **3 or 4 evenly spaced positions** around the circumference of the switch band (centered well away from tube steps/joints).
   - Drill clean, burr-free holes (typically `3/32"` to `1/8"`, sized per bay volume and Featherweight guidelines) and clear any cardboard fuzz inside so ambient air pressure equalizes smoothly without turbulent noise.

### Session B4: Closed-bay test, weigh-in & Flight-2 preflight sim

1. **Closed-bay bench verification:**
   - Seal the bay, verify the magnet toggles the Blue Raven 2 **through the cardboard airframe**, and verify **Featherweight UI** connects over Bluetooth from several feet away.
   - Confirm all 4 pyro terminals remain unwired (`Open` / no continuity) and battery voltage is `> 4.0 V`.
2. **Weigh & measure CG:**
   - Pack `Icarus-I` completely (new bay, Blue Raven 2, battery, 8 ft Kevlar, 15 ft nylon, `FRB-M` blanket, 42" chute, motor out).
   - Measure total packed dry mass (g) and CG (inches from nose tip).
3. **Run OpenRocket / `rockets/sim` preflight:**
   - Update the mass and CG in the model, select the Flight-2 H motor (e.g., AeroTech H100W-14A), and check all four Flight-1 gates:
     - Stability margin: **1.0–2.0 calibers**
     - Rail exit velocity (6 ft rail): **> 45 ft/s**
     - Descent rate (42" chute): **15–20 ft/s**
     - Optimum delay: sets the exact **UDDT** notch (2 s increments) to drill on launch day.
