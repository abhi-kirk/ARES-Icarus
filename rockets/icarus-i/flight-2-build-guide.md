# Icarus-I Flight 2: Avionics & Blue Raven 2 Build Guide

Working guide for **Icarus-I Flight 2** — adding a passive **Featherweight Blue Raven 2** telemetry logger inside a **LOC Precision 3.90" Electronics Bay** on the existing L1-certified LOC IV airframe.

> [!important] Passive-logging configuration only
> Flight 2 keeps **motor-eject single deployment** on an H motor. All four pyro screw terminals (`Apo`, `Main`, `3rd`, `4th`) on the Blue Raven 2 stay **empty and unwired** so the altimeter has zero control or deployment authority.

---

## Where prep stands

- **Avionics on hand (2026-12-21, [`photos/03-flight2-avionics/`](photos/03-flight2-avionics/)):** Featherweight **Blue Raven 2** (standard form factor, S/N `3326`, board rev `7/24/2025`) and **Power Starter Kit**. **Track A status (2026-12-24):** `1S 150 mAh` LiPo charged (`4.178 V`, polarity confirmed), `Featherweight UI` installed; currently on **Session A2** (soldering the Magnetic Switch on the flat `Mag <->` side).
- **Electronics bay on hand (2026-12-21, [`photos/04-flight2-ebay/`](photos/04-flight2-ebay/)):** **LOC Precision 3.90" Electronics Bay (`EB-390`)**. **Track B status (2026-12-25):** `B1a`, `B1b`, and `B1c` complete (Stiffy epoxied `6.5 mm` recessed inside `20.3 cm` coupler; `24.8 mm` switch band epoxied at `89.1 mm` marks; U-bolt/permanent nuts locked; sled blinkies epoxied); **`5 mm × 8.5 mm`** nylon push rivets ordered. Remaining bay prep before `B2`/`B3`: slide-check sled on rods once cured, plug the 5th small hole on both `EB-390` plates, and mask/paint the switch band.
- **Parallel workflow:** **Track A (Avionics bench)** and **Track B (Bay assembly)** run independently in parallel and merge at **Session B2 (mounting the tested electronics onto the finished sled)**.

---

## Roadmap at a glance

```mermaid
flowchart TD
    subgraph TrackA["Track A · Avionics Bench (parallel)"]
        A1["A1 · Done<br/>Charge 1S LiPo (4.178 V)<br/>Install Featherweight UI & check polarity"] --> A2["A2 · Next<br/>Solder Magnetic Switch (Mag side)<br/>Land wires in Raven (+In, Gnd)"]
        A2 --> A3["A3 · Bench<br/>Magnet ON/OFF test & BLE pair<br/>OTA firmware, accel cal & live sensors"]
        A3 --> A4["A4 · Bench<br/>Run simulated flight<br/>Export .xlsx & verify Python parser"]
    end

    subgraph TrackB["Track B · Electronics Bay Build (parallel)"]
        B0["B1a · Done<br/>Remove L1 coupler, dry-fit bay<br/>Epoxy Stiffy in coupler (6.5 mm recess)"] --> B1["B1b · Done<br/>Epoxy 24.8 mm switch band (89.1 mm marks)<br/>Bolt U-bolts, rods & lock U-bolt nuts"]
        B1 --> B1C["B1c · Done<br/>Align sled + 4 blinkies on rods<br/>Epoxy blinkies to sled (not rods)"]
        B1C -. wait for 5x8.5 mm rivets .-> B1R["Rivets · Ordered<br/>5 mm x 8.5 mm push rivets arrive"]
    end

    A4 --> B2["B2 · Merge: Sled Build<br/>Mount tested Raven, mag switch & strapped LiPo"]
    B1C --> B2
    B1R --> B3["B3 · Airframe Integration<br/>Fasten bay in payload (5x8.5 mm rivets)<br/>Drill static vents & move harness to aft U-bolt"]
    B2 --> B3
    B3 --> B4["B4 · Preflight Gate<br/>Closed-bay magnet/BLE check,<br/>weigh + CG + OpenRocket sim"]

    style A1 fill:#4b5563,color:#fff
    style B0 fill:#4b5563,color:#fff
    style A2 fill:#1d4ed8,color:#fff
    style B1 fill:#4b5563,color:#fff
    style A3 fill:#1e3a5f,color:#fff
    style A4 fill:#1e3a5f,color:#fff
    style B1C fill:#4b5563,color:#fff
    style B1R fill:#7c2d12,color:#fff
    style B2 fill:#1e3a5f,color:#fff
    style B3 fill:#1e3a5f,color:#fff
    style B4 fill:#1e3a5f,color:#fff
```

---

## Avionics parts on hand (2026-12-21 unboxing)

| Item | Photo | Details observed on the bench |
|---|---|---|
| **Blue Raven 2** | [`01-blue-raven-2-board-3326.jpg`](photos/03-flight2-avionics/01-blue-raven-2-board-3326.jpg) | Standard form factor, S/N label `3326`, silkscreen `7/24/2025`, `PB Supercapacitors 5V 0.1F`, micro-USB port, 6-pin green screw terminal (`+In`, `Gnd`, `Apo`, `Main`, `3rd`, `4th`), 2 corner mounting holes. |
| **Magnetic Switch + Magnets** | [`02-magnetic-switch-and-magnet.jpg`](photos/03-flight2-avionics/02-magnetic-switch-and-magnet.jpg) | Featherweight Magnetic Switch (`05/2823`, marked `Mag <->`), solder pads (`+In`, `Out`, `Gnd`, `Gnd`), plus cylindrical rare-earth magnet(s). |
| **Mounting Hardware** | [`03-mounting-hardware-screws-nuts-standoffs.jpg`](photos/03-flight2-avionics/03-mounting-hardware-screws-nuts-standoffs.jpg) | 2× pan-head machine screws, 2× hex nuts, 2× white nylon standoffs/spacers. |
| **1S LiPo Battery + Pigtail** | [`04-eflite-1s-150mah-lipo-battery.jpg`](photos/03-flight2-avionics/04-eflite-1s-150mah-lipo-battery.jpg) | E-flite 1S 3.7 V 150 mAh 25C (`EFLB1501S25`, 0.5 Wh, 3C max charge rate), leadless stick pack with a permanent black tab-guard end-cap and exposed white 2-pin Ultra Micro (`JST-PH 1.25 mm`) plug — **plus** the red/black mating pigtail coiled alongside it in the bag. |
| **Dual Battery USB Charger** | [`05-dual-battery-usb-charger.jpg`](photos/03-flight2-avionics/05-dual-battery-usb-charger.jpg) | Red Featherweight charger PCB, micro-USB input, 2 white battery headers (larger 2.0 mm `JP3` under `LED1` + smaller 1.25 mm `J1` under `LED2` matching the E-flite pack), `LED1` and `LED2`. |
| **Default Output Program Card** | [`06-default-output-program-card.jpg`](photos/03-flight2-avionics/06-default-output-program-card.jpg) | Factory program reference (Updated March 2023). |
| **Quick Start Guide Card** | [`07-quick-start-guide-wiring-and-template.jpg`](photos/03-flight2-avionics/07-quick-start-guide-wiring-and-template.jpg) | Wiring schematic + 1:1 mounting template (`1.15" × 0.5"` hole centers). |

### Check the bag & bench before Phase A wiring

The 7 photos above cover the core modules, but check the packaging or your bench for these supporting items:

1. **Battery mating pigtail (2-pin `JST-PH 1.25 mm` female with red/black wires):** Already present in the `04` battery bag (coiled beneath the pack). Verify polarity against the charger/battery before soldering.
2. **Micro-USB cable:** Needed to power the red Dual Battery Charger from a USB port or 5 V wall adapter (not pictured).
3. **Soldering supplies & hookup wire:** The Magnetic Switch has flat solder pads (no screw terminals), so you will need a soldering iron, rosin-core solder, `22–24 AWG` stranded hookup wire (red/black), and heat-shrink tubing.
4. **Small flat-head jeweler's screwdriver:** Fits the Blue Raven 2's green screw terminals.
5. **Multimeter (recommended):** For verifying battery voltage and double-checking pigtail polarity before first power-up.

---

## Electronics bay parts on hand (2026-12-21 unboxing)

| Item | Photo | Details observed on the bench |
|---|---|---|
| **Tubes & Switch Band** | [`01-tubes-coupler-stiffy-switchband.jpg`](photos/04-flight2-ebay/01-tubes-coupler-stiffy-switchband.jpg) | 1× 3.90" coupler tube, 1× Stiffy internal stiffener tube, 1× narrow switch-band ring. |
| **Sled & Bulkhead Plates** | [`02-sled-and-eb390-bulkheads.jpg`](photos/04-flight2-ebay/02-sled-and-eb390-bulkheads.jpg) | 1× laser-cut plywood sled (`LOC`, 4 rectangular blinky slot pairs + semicircular notch) and 2× flat plywood bulkhead plates (`EB-390`), each pre-drilled with 4 large holes (2× U-bolt, 2× threaded rod) plus 1 small edge pass-through hole. |
| **Threaded Rods** | [`03-threaded-rods-pair.jpg`](photos/04-flight2-ebay/03-threaded-rods-pair.jpg) | 2× `1/4"-20` steel threaded rods. |
| **Hardware Bag** | [`04-hardware-bag-ubolts-blinkies-nuts.jpg`](photos/04-flight2-ebay/04-hardware-bag-ubolts-blinkies-nuts.jpg) | Sealed bag with 4× wooden blinky connector plates, 2× `1/4"-20` U-bolts, 2× steel U-bolt backing plates, standard nuts, lock nuts, wing nuts, and washers (LOC parts list specifies `12×` standard nuts, `2×` lock nuts, `2×` wing nuts, `8×` washers — count when opening). |

---

## Phase A: Bench setup & testing (do this in parallel or before sled install)

### Session A1: Charge the 1S LiPo & install the phone app

1. **Leave the black end-cap on the LiPo permanently.** That black plastic piece is the protective housing over the LiPo pouch tabs; the white 2-pin plug sticking out of it is already open and ready to plug in. Never pull on the pouch or pry off the black housing, and never let the exposed contacts touch metal.
2. **Charge the 150 mAh LiPo using the red charger board (`05`):**
   - Plug a micro-USB cable into the red Featherweight Dual Battery Charger and connect it to a standard 5 V USB port (`LED1` and `LED2` glow **Orange**).
   - Gently seat the white 2-pin plug on the end of the E-flite `1S 150 mAh` battery (`04`) into the matching smaller 2-pin header (`J1`, on the right under `LED2` — `+` red/positive side on the left, `-` black/negative side on the right). It is keyed; do not force it into the larger left-hand header (`JP3`).
   - Check the status LED for that port (`LED2`):
     - **Orange:** USB power active, no battery detected.
     - **Red:** Charging.
     - **Green:** Fully charged (~4.20 V).
   - Unplug the battery cleanly by gripping the plastic housing (not the pouch) once green. Never leave a LiPo charging unattended.
3. **Install the `Featherweight UI` app** on your phone (iOS App Store or Google Play).
   - **Important:** Do **not** try to pair the Blue Raven 2 in your phone's system Bluetooth settings menu. All discovery and connection happen inside the **Featherweight UI** app directly.
   - **Stick with the stock E-flite 1S 150 mAh pack (`04`):** Do not substitute a protected tracker LiPo — protection circuits can shut off under load and drop power mid-flight.

---

### Session A2: Wire the Magnetic Switch & battery harness

> [!warning] Verify battery pigtail polarity before applying power
> Third-party 2-pin `JST-PH 1.25 mm` pigtails do not all follow the same color convention (`red = +`, `black = -`). Before powering anything up, test-fit the unpowered pigtail next to the E-flite battery plug and confirm **red meets red (`+`)** and **black meets black (`-`)**. Reversed polarity can permanently damage the Magnetic Switch or the Blue Raven 2.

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
   - **Solder every switch and battery lead — never use mounting screws as conductors.** The `05/2823` Magnetic Switch remembers its state for only **~2 seconds** during a power interrupt; a momentary disconnect at ejection resets the switch and drops the flight log.
2. **Solder to the flat `Mag <->` side of the Magnetic Switch (`02`):**
   - Solder on the flat `Mag <->` back side (no SMD chips nearby, leaving the component / `ON` LED face clean). Do not fill the big center mounting holes—lay the pre-tinned wire ends **flat onto the gold pads** near the outer edges, well clear of the blue circuit area.
   - Solder the **battery pigtail `+` (red)** wire to **`+In`**.
   - Solder an **output red wire** to **`Out`** *(will go to Blue Raven `+In`)*.
   - Ground options: either solder **both black wires** side-by-side onto the **large `Gnd` pad**, *or* put the battery `-` wire on the large `Gnd` pad and the output `-` wire on the smaller `Gnd` pad on the `Mag <->` side.
   - Inspect both sides under good light to confirm **zero solder bridges** between `+In`, `Out`, and `Gnd` (and verify with a multimeter: `Gnd`↔`Gnd` continuous, Red↔Black open), then insulate exposed wire strands.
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
   - The `05/2823` switch defaults **off**, senses pole orientation, and has about **~1.75 in** range with the supplied magnet. One orientation turns it **ON**; flipping the magnet 180° turns it **OFF**.
   - Hold one end of the cylindrical magnet near the **`Mag <->`** arrow for ~1–2 seconds. Once you see which face turns power **ON** (watch both the switch's own blue LED and the Raven LEDs), **mark the ON face** with tape or marker so you never accidentally disarm it on the pad.
   - Unlike legacy beep-only altimeters, the Blue Raven relies on status LEDs (blinking blue when waiting/advertising Bluetooth) and the phone app rather than long beep sequences.
3. **Connect in `Featherweight UI`:**
   - Open **Featherweight UI** **before** powering on the Blue Raven 2, and keep other phones away until connected — the **first phone to connect owns the link** until the next power cycle.
   - Select your Blue Raven 2 (`3326` / discovered device). After power-off, wait **~10 seconds** for reset before reconnecting. If the app shows **`Unauthorized`**, power-cycle and reconnect.
   - **Firmware check:** If the app offers an Over-The-Air (OTA) firmware update, run it now with the battery freshly charged and the phone next to the board. Do not walk away or turn off the board mid-update. *(If an OTA update ever gets interrupted and the board appears unresponsive, look for a device named `STM_OTA` in the app's device list to re-flash it.)*
4. **Calibrate accel & inspect the live telemetry / Go-For-Launch view:**
   - Run the app's **accelerometer calibration** once on a level surface, then recheck live sensors.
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
   - Use the app's built-in **simulated flight** feature to exercise the full flight state machine (liftoff detection, burnout, apogee, main, landing) on the bench without touching pyros. *(A vacuum-chamber test will not trigger the flight log because flight detect uses accel and gyro.)*
3. **Download & export all files before running another sim:**
   - **Two-flight flash limit:** Onboard flash holds only **two flights**. Download **summary, low-rate, high-rate, and deploy-settings** workbooks completely before starting another sim or powering off. (High-rate downloads over BLE can take **10+ minutes**.)
   - Export/share the **`.xlsx`** files to your Mac. High-rate (`500 Hz`) and low-rate (`50 Hz`) rows align on the **`Sync`** column. Check Excel timestamps against the actual flight/test clock — earlier app builds could stamp download time instead of flight time.
   - Confirm you can load the `.xlsx` sheets with `rockets/sim/.venv/bin/python -m hprsim.compare` (see [`rockets/sim/README.md`](../sim/README.md)) so column names and `Sync` alignment are verified before launch day.
4. **Power down & verify gyro reset:** After the sim, power-cycle the Raven, wait ~10 seconds for prelaunch mode, and confirm **gyros return green** with the board still (gyros can sit red after a sim until reset). Then toggle the Magnetic Switch **off** with the marked OFF face (verify both LEDs go dark and Bluetooth disconnects), unplug the 1S LiPo by its plastic housing, and store the pack safely away from conductive metal.

---

## Phase B: Electronics bay build & airframe integration

> [!note] Measured bay dimensions (2026-12-23)
> - **Coupler:** `20.3 cm` (`203 mm`) long, `1.0 mm` wall
> - **Stiffy:** `19.0 cm` (`190 mm`) long, `3.0 mm` wall → centered with **`6.5 mm` (`0.65 cm`)** equal recess at both ends
> - **Switch band:** `100 mm` OD, `1.3 mm` wall, **`24.8 mm`** axial length → centered with **`89.1 mm` (`8.91 cm`)** exposed shoulder on each end
> - **Sled:** `18.8 cm` long × `8.1 cm` wide
> - **Payload-to-bay rivet stack:** `1.5 mm` (payload) + `1.0 mm` (coupler) + `3.0 mm` (Stiffy) = **`5.5 mm`** total wall thickness (use **`5 mm × 8.5 mm`** nylon push rivets, `8.5 mm` under-head shank; the L1 `6.5 mm` rivets are too short)
> - Still to log once assembled: total bay dry mass.

### Session B1: Inspect, dry-fit & assemble the LOC 3.90" bay

1. **Inventory & dry-fit the bay kit:** Open the hardware bag and verify counts against the LOC 3.90" sheet (`1×` coupler tube, `1×` Stiffy tube, `1×` switch band, `2×` `EB-390` bulkhead plates, `1×` sled, `4×` wooden blinky connector plates, `2×` `1/4"-20` threaded rods, `2×` U-bolts, `2×` U-bolt backing plates, `8×` washers, `12×` standard nuts, `2×` lock nuts, `2×` wing nuts).
   - **Dry-fit in `Icarus-I` (Done 2026-12-23):** Coupler slides cleanly in both the 11" payload tube and 23" booster tube; `EB-390` bulkhead edges were sanded lightly for a clean fit. The L1 `5 mm × 6.5 mm` rivets are too short for the `5.5 mm` stack (`1.5 + 1.0 + 3.0 mm`); **`5 mm × 8.5 mm`** rivets are ordered.
   - **Stiffy Tube & Coupler (LOC Step 1 — Epoxied 2026-12-23):** Centered the `19.0 cm` Stiffy inside the `20.3 cm` coupler with **`6.5 mm`** equal recess at both ends (`EB-390` plates seat against the recessed Stiffy ends — **do not epoxy the bulkhead plates into the coupler**).
   - **Switch Band (`B1b`, LOC Step 5 — overnight cure):** Mark **`89.1 mm` (`8.91 cm`)** in from both ends of the `203 mm` coupler, then epoxy the `24.8 mm` switch band dead-center between those marks—keeping epoxy completely off the `89.1 mm` sliding shoulders. *(Skip optional LOC Step 5B outer-coupler epoxy unless the aft shoulder wears later; sealing only the cut cardboard ends with thin CA preserves the dry-fitted slide.)*
   - **Paint the exposed switch band (after cure, using bench cans):** Mask both `89.1 mm` sliding coupler shoulders completely with ScotchBlue `2090` tape and stuff paper inside the coupler so zero paint hits the sliding surfaces or interior. Prime/paint the `24.8 mm` switch band outdoors with your 3M OV respirator—either matching the tubes (`filler primer` → `260737` flat white → `342568` fluorescent red-orange) or as a gloss black accent (`filler primer` → `7779830` gloss black). Drill/deburr the static vent holes after paint dries.
2. **U-bolts, threaded rods & plugged holes (`B1b`, mechanical — no cure wait):**
   - **U-bolts (LOC Step 2):** Fit each U-bolt through the matching U-bolt hole pair on each `EB-390` plate with a **washer + standard nut on the outside** and the **steel U-bolt backing plate + two standard nuts on the inside**.
   - **Threaded rods (LOC Step 3):** Secure the two `1/4"-20` rods through the remaining two large holes (matched to the sled blinky spacing) on the permanent bulkhead using **washers + lock nuts on the outside** and **washers + standard nuts on the inside**; use **washers + standard nuts inside** and **washers + wing nuts outside** on the removable bulkhead so the bay opens easily on the field.
3. **Sled blinkies & nut lock (`B1c` — overnight cure):**
   - **Sled & blinkies (LOC Step 4):** Test-fit the `4×` wooden blinky connector plates into the laser-cut square slots on the sled (sand lightly if tight), slide the sled onto the two assembled threaded rods to keep the blinkies aligned, then epoxy the blinkies onto the sled (and add a dab of epoxy on the permanent bulkhead's U-bolt & rod nuts). **Do not epoxy the sled onto the threaded rods** — the sled must slide off for electronics access.
4. **Seal all gas leak paths (`B1b`/`B1c`, critical for passive Flight 2):**
   - **Plug the extra pre-drilled pass-through hole on both `EB-390` bulkheads:** Each `EB-390` plate has a small 5th hole near the edge intended for dual-deploy e-match wires. Because Flight 2 uses motor-eject only, leave that hole sealed gas-tight (e.g., removable RTV silicone, or a small `#4`/`#6` machine screw + nut + washer if you want to reopen it cleanly for dual-deploy Flight 3+).
   - Also verify the U-bolt and threaded-rod nuts/washers seal cleanly against the plywood faces so black-powder ejection gases cannot enter the bay, contaminate the Blue Raven 2, or spike the baro log.
5. **Seal exposed cardboard ends** on the coupler, Stiffy, and switch band with thin CA if unsealed (keeping CA off the outer sliding surfaces).

### Session B2: Sled layout & mounting

1. **Trace the `1.15" × 0.5"` mounting template** (`07`) onto the avionics sled, centered clear of the `1/4"-20` threaded rods and bulkheads.
2. **Mount the Blue Raven 2:** Drill the two mounting holes and install the board using the supplied **2× screws, 2× nuts, and 2× white nylon standoffs** (`03`) so the underside components and solder joints clear the sled surface. Do **not** overtighten and flex the PCB.
   - Any orientation works (`07`: *"Mount any orientation"*), though keeping a clear, consistent board axis aligned with the rocket's longitudinal axis makes interpreting raw IMU body axes effortless in post-flight analysis.
3. **Mount the Magnetic Switch:** Secure the switch near the inside edge of the sled so its `Mag <->` face sits close to the switch band wall, making it easy to arm/disarm from outside the 4" cardboard airframe.
4. **Secure the 1S LiPo & strain-relief the harness:** Strap or zip-tie the 150 mAh LiPo firmly to the sled (with foam padding if needed) and strain-relieve both the JST-PH connector and the Magnetic Switch solder joints so ~10+ g boost shock and ejection jolts cannot interrupt power or reset the switch. Do a gentle tug test and confirm the Raven stays powered.

### Session B3: Airframe swap, vent holes & harness transfer

1. **Remove the L1 coupler from the 11" payload tube (Done 2026-12-23):** Popped out the 3 reusable `5 mm × 6.5 mm` nylon push rivets installed in [`build-guide.md` Session 8](build-guide.md#session-8-payload-bay) and set the old L1 coupler/bulkhead aside intact as a bare-flight spare.
2. **Install the avionics bay into the payload tube:** Drill/align the bay shoulder to match the existing payload holes and fasten with the **`5 mm × 8.5 mm`** nylon push rivets (`8.5 mm` under-head shank for the `5.5 mm` wall stack), while keeping the **aft (booster-to-bay) joint as an un-riveted friction fit** so motor ejection separates the booster cleanly as in Flight 1.
3. **Move the recovery harness:** Open the payload `CEC-3` quick link ([`recovery.md`](recovery.md)) and transfer the red nylon harness from the old L1 bulkhead eyebolt onto the **aft U-bolt** of the new electronics bay.
4. **Drill barometric static vent holes:**
   - **Measure the sealed bay ID and length** after the Stiffy and bulkheads are seated, then size the static ports from that measured volume rather than guessing. (Reference: Vern Knowles' chart for a `3.9" ID × 8"` compartment calls for **3× `5/32"`** or **4× `1/8"`** holes — do **not** drop down to 2 holes or `3/32"`.)
   - Drill **3 or 4 evenly spaced, burr-free holes** on the straight vertical switch band wall, away from the nose-cone/tube joints and **not** clocked on the same line as bay screws. Clear any cardboard fuzz inside so ambient pressure equalizes cleanly.

### Session B4: Closed-bay test, weigh-in & Flight-2 preflight sim

1. **Closed-bay bench verification:**
   - Seal the bay, verify the marked **ON face** of the magnet turns the Blue Raven 2 **ON** (walk away and confirm it stays on) and the flipped **OFF face** turns it **OFF** through the painted cardboard.
   - Verify **Featherweight UI** connects over Bluetooth from several feet away (open the app first, keep other phones clear).
   - Confirm all 4 pyro terminals remain unwired (`Open` / no continuity), gyros are green, and battery voltage is `> 4.0 V`.
2. **Launch-morning checks (winter Snow Ranch):**
   - **Cold-soak battery rule:** Keep the 1S 150 mAh pack warm until going to the rail, then recheck voltage in the app after any pad hold (a cold pack's open-circuit voltage can look fine and still sag under load).
   - **Humidity check on aft joint:** Confirm the un-riveted booster-to-bay friction fit still pulls apart smoothly by hand while holding the rocket's weight (cardboard swells with humidity).
   - Record **launch-day ambient temperature** for baro-altitude correction during post-flight comparison.
3. **Weigh & measure CG:**
   - Pack `Icarus-I` completely (new bay, Blue Raven 2, battery, 8 ft Kevlar, 15 ft nylon, `FRB-M` blanket, 42" chute, motor out).
   - Measure total packed dry mass (g) and CG (inches from nose tip).
4. **Run OpenRocket / `rockets/sim` preflight:**
   - Update the mass, CG, painted surface finish, rounded fin edges, and add the **two 1010 rail buttons** (missing from `pk-48-loc-iv.rkt`). Select the Flight-2 H motor (e.g., AeroTech H100W-14A), and check all four Flight-1 gates:
     - Stability margin: **1.0–2.0 calibers**
     - Rail exit velocity (6 ft rail): **> 45 ft/s**
     - Descent rate (42" chute): **15–20 ft/s**
     - Optimum delay: sets the exact **UDDT** notch (2 s increments) to drill on launch day.

> [!important] Post-flight checklist (do not power off early)
> 1. Leave the Blue Raven 2 **powered ON** after recovery until you download **summary, low-rate, high-rate, and deploy-settings** `.xlsx` files completely (flash holds only 2 flights; HR BLE download can take 10+ minutes).
> 2. Open the bay and inspect the sled for **black-powder soot** and check the baro trace for an **ejection pressure spike** before planning dual-deploy Flight 3.
