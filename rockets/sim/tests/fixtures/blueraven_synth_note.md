# Blue Raven synthetic fixture note

This folder holds notes for the importer tests. The tests themselves build `.csv` files and a minimal `.xlsx` in a temporary directory. Nothing here is a real Featherweight download.

## What a real export looks like

A Blue Raven 2 flight produces three data sets: a summary, a low-rate log at about 50 Hz, and a high-rate log at about 500 Hz. The phone app usually shares those as separate `.xlsx` files. Low-rate and high-rate rows line up on a `Sync` column, a millisecond counter that rolls over every 250 ms. High-rate logs carry gyro, body-axis accel, and attitude, and they typically have no altitude. Altitude, `Velocity_Up`, battery, baro pressure, and the `Liftoff` flag live on the low-rate log.

`Flight_Time_(s)` is the flight clock. Public notes say it is near zero at liftoff detect and negative on the pad. The `Year` / `Month` / `Day` / `Time` cells are wall clock. Some app builds have written download time into those cells, and some summary files have carried a firmware date, so the importer never uses wall clock as `t_s`. A `Time` column whose values look like `HH:MM:SS` is rejected.

`Sync` is read and stored when it is present. Merging a low-rate file with a high-rate file on `Sync` is left unimplemented until a real Phase A `.xlsx` from the board on the bench can be opened and the actual headers checked.

## Column aliases

Headers are matched case-insensitively after whitespace is collapsed. The first alias group that hits wins. Two headers in the same group fail as ambiguous. Required fields are `t_s` and `alt_m`. If either cannot be chosen, the error lists the discovered headers and sheet names.

Documented Blue Raven names (from the Featherweight manual and public parsers, still unverified against this board's Phase A export):

| Canonical | Preferred headers | Unit handling |
| --- | --- | --- |
| `t_s` | `Flight_Time_(s)` | seconds |
| `alt_m` | `Baro_Altitude_AGL_(feet)` | feet to meters |
| `vel_mps` | `Velocity_Up` | Featherweight documents ft/s even though the header has no unit |
| `accel_g` | `Axial Accel (Gs)` | g, already axial when that column exists |
| `press_pa` | `Baro_Press_(atm)` | atmospheres to pascals |
| `batt_v` | `Batt_Volts` | volts |
| `event` | `Liftoff` (0/1 flag) | first 1 is treated as liftoff |
| `sync` | `Sync` | kept, not used to merge |

Handoff and homemade names also accepted, at a lower rank: `time`, `t`, `Time (s)`, `t_s`, `Baro_Press_Alt_(ft)`, `Altitude (ft)`, `Alt_ft`, `AGL (ft)`, `Baro Alt (m)`, `alt_m`, `Vel_Z`, `Vertical Velocity`, `vel_mps`, `fps`, `Accel_X`, `A_axial`, `g`.

`Accel_X` is a sensor axis. The Blue Raven can be mounted in any orientation, so using `Accel_X` as axial acceleration is an assumption and is flagged in the parse warnings. Pass `--accel-col` when another axis is the rocket axis. `--time-col`, `--alt-col`, `--vel-col`, and `--t0` override the automatic choices.

If an altitude or velocity header does not name feet or meters, the reader infers the unit from the peak value and records that guess in `warnings`.

## Liftoff `t0`

1. `--t0` if given (`t0_source` = `override`)
2. Else an event or `Liftoff` flag (`event`)
3. Else the first sustained acceleration above 2.0 g for at least 0.1 s (`accel`)
4. Else the first altitude rise of more than 3 m above the early baseline (`alt`)

If none of those works, the reader fails and asks for `--t0`. After `t0` is chosen, `t_s` is shifted so liftoff is zero, and altitude is shifted by the median of the pre-liftoff samples when those samples exist.

## Verify against the first real Phase A file

When the Session A4 simulated-flight `.xlsx` is on disk, open the header row of the summary, low-rate, and high-rate files and check every name in the table above. Add any new spelling to the alias table. Confirm `Velocity_Up` is still ft/s, confirm which accel column is axial for the mounted board, and only then implement `Sync` merging.
