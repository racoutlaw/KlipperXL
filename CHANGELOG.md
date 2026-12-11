## 2026-12-10

### FIXED: homing stopped with "No trigger on stepper_x after full movement"

- It happened only when three things came together: the head was near the
  front of the printer, Klipper did not know where it was (after a restart,
  for example), and no tool was on it. Homing again usually worked, which made
  it look random
- Homing first moves the head toward the front, to get clear of the docks.
  Already near the front, it hit the frame there and then rubbed along it on
  the way to the right edge. That read as the right edge, so it backed up -
  into the left frame - and then found nothing where the edge should be
- Now, when that first move hits the front, the head backs off 10 mm before it
  goes right. This is stock Prusa's own step (in their firmware since at least
  6.10.3); ours was taken from 6.4.0, which did not have it

**Tested** on the printer with KlipperXL-Plus, which has the same step: from
the front-left corner it failed 2 of 2 before and 0 of 12 after, from three
places along the front. For KlipperXL the same change was run in Python
against the real `puppy_bootloader.py` with only the hardware faked. Not run
on a KlipperXL install

**To update** (in your KlipperXL folder, after `git pull`):

```
cp klippy/puppy_bootloader.py ~/klipper/klippy/extras/
sudo systemctl restart klipper
```

Files: `klippy/puppy_bootloader.py`

---

## 2026-11-27

### ADDED: calibrate the filament sensors before your first print

- The filament sensors are analog. Every one reads a different raw value, so
  each machine has to learn its own. Nothing in the guide said to do it, and a
  sensor reading against the wrong references reports "No filament loaded" on a
  first print, or pauses for runout with the filament plainly there
- New **section 10.9** of the installation guide walks both sets in one pass -
  side sensors (these are what pause a print for runout, and what autoload
  watches) and tool sensors (these confirm a load or unload finished). Empty
  every tool and record, load every tool and record, then check with
  `SHOW_FILAMENT_SENSORS`
- The commands were always there and always worked. Nothing told you to run
  them: `CALIBRATE_SIDE_SENSOR` / `_STEP2`, `CALIBRATE_FILAMENT_SENSOR` /
  `_STEP2`, `SHOW_FILAMENT_SENSORS`, `SHOW_SIDE_SENSORS`. They are in the Quick
  Reference now as well
- `config/variables.cfg` ships with my machine's calibration in it. Running
  section 10.9 replaces it with yours. If you want to know whether you are
  still on mine, run `SHOW_FILAMENT_SENSORS` - a `cal=` pair you never set is
  mine

Reported by **Teaching Tech** (@teachingtechYT), who hit it on a fresh install
and told me about it.

**No code or config changed** - the guide and this changelog only. Nothing to
copy to your Pi, nothing to restart.

Files: `docs/INSTALLATION_GUIDE.md`

---

## 2026-10-24

Three changes brought over from KlipperXL-Plus, where they run on the printer.

### CHANGED: a load asks which filament, as stock does

- A load (`FILAMENT_LOAD` / `LOAD_FILAMENT`) or an autoload stops once the
  gears have the filament and asks its type in a Mainsail pop-up: PLA 215,
  PETG 230, ASA 260, PC 275, PVB 215, ABS 255, HIPS 220, PP 240, FLEX 240,
  PA 285 °C - stock Prusa's temperatures - or Cancel, which takes the filament
  back out of the gears. Then it heats to that and loads and purges as before
- Before, everything loaded at 200 °C unless you typed a temperature, so ABS
  or PETG went in too cold
- A tool already heating, or `LOAD_FILAMENT TEMP=t`, is not asked
- Each tool remembers its type (in `variables.cfg`) and its unload heats for
  it. `FILAMENT_UNLOAD` on a tool whose type is not known asks the same
  question before anything moves. `UNLOAD_FILAMENT` from `M600` or a script
  still falls back to 200 °C
- No pop-up on your screen? The console shows the answer as a command:
  `XL_FILAMENT_TYPE TOOL=n TYPE=ABS` (or `TEMP=250`, or `CANCEL=1`)

### FIXED: the Load / Unload buttons fell back to T0

- With no TOOL they used T0, so a tool number typed into the TEMP box by
  mistake loaded or unloaded T0
- Now no TOOL means the tool on the carriage; with none picked they refuse
  and ask for TOOL. The buttons have no TEMP box any more

### FIXED: the lock alignment could drive the carriage into the left frame

- Homing X and Y with no tool on bumps the right edge twice (as stock), then
  goes back to the left. Stock goes back at 400 mm/s, trusting the bump. On
  KlipperXL-Plus (same mainboard motion) the two hits once tripped near the
  front-left corner instead of at the edge, and that run drove the carriage
  into the left frame
- The way back is now made at homing speed, stopping at the frame and
  measuring the width (378-379 mm on KlipperXL-Plus); a short one stops with
  an error instead. A full home with no tool on takes about 6 s longer

**Tested** with Python against the real `puppy_bootloader.py` and
`filament_macros.cfg`, only the hardware faked: 47 of 47 - the question and
each answer, Cancel, the unload cases, `M600`'s unload unchanged, the
buttons' TOOL handling, and the alignment with a real and a false bump. The
same changes run on KlipperXL-Plus on the printer. Not run on a KlipperXL
install

**To update** (in your KlipperXL folder, after `git pull`):

```
cp klippy/puppy_bootloader.py ~/klipper/klippy/extras/
cp config/filament_macros.cfg ~/printer_data/config/
sudo systemctl restart klipper
```

Files: `klippy/puppy_bootloader.py`, `config/filament_macros.cfg`,
`README.md`

## 2026-10-20

Five fixes from a code review of `klippy/`. Each one changes only the case
that was wrong; normal use behaves as before.

### FIXED: a failed tool offset calibration left every tool offset at zero

- `CALIBRATE_TOOL_OFFSETS` zeroes all tool offsets before it probes the pin.
  If it then stopped on an error - a failed pick, the wrong tool on the
  carriage, a rejected pin touch - the offsets stayed at zero, and the next
  prints ran with no tool offsets, without any error, until a restart
- Now the offsets in use before the run are put back, and the picked tool's
  offset is sent again. A run that finishes - with or without `DRY_RUN=1` -
  is unchanged

### FIXED: a failed dock calibration check blocked tool changes until a restart

- When a pick/park check cycle of `DOCK_CALIBRATE` failed, the dock position
  was reverted and the calibration ended - but a leftover flag still marked
  it as running, so `TOOL_PICK`, `TOOL_PARK` and `DOCK_CALIBRATE` refused
  until Klipper was restarted
- Now the flag is cleared with the rest of the calibration. A passing check
  is unchanged

### FIXED: `M190` waited forever if the bed stopped answering

- The 10 minute heating timeout was only checked after a good bed reading, so
  a bed that stopped answering kept `M190` waiting with no end
- Now it stops after the same 10 minutes with
  `Bed heating timeout (bed not answering)`. A bed that drops out for a moment
  still recovers as before

### FIXED: `LOAD_FILAMENT` / `UNLOAD_FILAMENT` for T0 ran T0 in its dock

- After a boot with an empty carriage KlipperXL sets the active tool to 0
  (for MODBUS commands) while no tool is picked. `LOAD_FILAMENT TOOL=0` and
  `UNLOAD_FILAMENT TOOL=0` (or either with no `TOOL=`) then skipped the pick
  and ran T0's extruder in its dock
- Now they pick T0 first, as they already did for T1-T4. Filament autoload
  (pushing filament into a tool) is unchanged

### FIXED: `SAVE_TOOL_Z_OFFSET TOOL=n` without `Z=` saved the wrong value

- Without `Z=` the value is read from the live Z offset, which belongs to the
  picked tool. With T0 picked, `SAVE_TOOL_Z_OFFSET TOOL=3` stored T0's offset
  plus T3's calibrated Z as T3's offset (in a test T3 went from 0.010 to 0.250)
- Now that is refused with `T3 is not the active tool - give Z= to set its
  offset`, and nothing is stored. The babystep save (no `TOOL=`), `TOOL=` for
  the picked tool, and the documented `SAVE_TOOL_Z_OFFSET TOOL= Z=` are
  unchanged

**Tested** with Klipper's own Python against the real modules, only the
hardware faked: every one of the cases above fails on the previous code and
passes now, and the cases meant to stay the same (babystep save, a normal bed
heat-up, loading with the tool already picked, a passing dock check, an error
before the calibration zeroes anything) behave as before - 24 of 24. Not run
on a KlipperXL install

**To update** (in your KlipperXL folder, after `git pull`):

```
cp klippy/puppy_bootloader.py klippy/tool_offsets.py ~/klipper/klippy/extras/
sudo systemctl restart klipper
```

Files: `klippy/puppy_bootloader.py`, `klippy/tool_offsets.py`

## 2026-10-10

### FIXED: Z alignment could drive the carriage into the right frame

- `PRUSA_Z_LEVEL` lowered the bed first with `SET_KINEMATIC_POSITION Z=0`.
  That Klipper command also marks X and Y as homed - right after a Klipper
  restart that means X=0, Y=0, wherever the carriage really is
- The `G28 X Y` that follows then handed X=0 Y=0 to the right-edge lock bump
  (2026-10-08) as the real position, and the bump's fast move to the front
  right corner drove the carriage into the right frame: it skipped steps until
  the move ended. The move is planned as if from X=0, so it is harmless from
  the far left, about half of it grinds from the middle, and nearly all of it
  from the right-hand docks
- Step 1 now lowers the bed with `FORCE_MOVE` on the Z motor (the same 10 mm),
  which leaves the homed state of every axis alone. The lock bump then sees X/Y
  as not homed and takes its stall-detecting route, as a plain `G28` does after
  a restart. Works on every Klipper version
- Tested on the owner's XL with the same macro and lock bump in KlipperXL-Plus
  (his XL runs KlipperXL-Plus now): carriage parked at T4's dock, Klipper
  restarted, Z alignment - the bump took the slow route, the two right-edge
  hits agreed within 0.000 mm, the Z motors aligned. Not run on a KlipperXL
  install

**To update:**

1. In **your own** `printer.cfg`, in `[gcode_macro PRUSA_Z_LEVEL]`, replace
   the two step 1 lines `SET_KINEMATIC_POSITION Z=0` and
   `G1 Z10 F{RAM_SPEED * 60}` with
   `FORCE_MOVE STEPPER=stepper_z DISTANCE=10 VELOCITY={RAM_SPEED}` - copy it
   (with its comment) from `config/printer.cfg`. Do not copy the shipped file
   over yours
2. `RESTART` in the console (a config change only)

Files: `config/printer.cfg` (`PRUSA_Z_LEVEL` step 1)

### FIXED: tool offset calibration could save a wrong offset from one bad touch

- The pin probing only *warned* - and then used the result anyway - when a
  touch triggered before the nozzle had moved 0.1 mm, when five tries at one
  spot never gave two agreeing touches (it used their average), or when a
  tool's final points were more than 0.2 mm off their circle
- Found on the owner's XL with the same probing code in KlipperXL-Plus: one
  tool triggered early three times at one spot (0.04 mm each, agreeing with
  each other), its centre moved 1.4 mm and a 1.55 mm offset was saved
- Now as stock Prusa (`G425.cpp`): a touch that moved less than 0.1 mm is no
  touch and is probed again; agreeing touches more than 3 mm from where the
  pin should be, no agreement in five tries, or a final deviation over
  0.2 mm stop the calibration with the reason - **nothing is saved**, and the
  nozzle is lifted clear of the pin first
- Tested in KlipperXL-Plus: the checks stopped two bad runs with the reason
  and saved nothing, and passed a clean run (every final deviation
  0.016-0.031 mm). Not run on a KlipperXL install
- `klippy/puppy_bootloader.py`. To update:
  `cp klippy/puppy_bootloader.py ~/klipper/klippy/extras/`, then
  `sudo systemctl restart klipper`

### CHANGED: tool offset calibration cleans the nozzles at 140 °C, not 100 °C

- At 100 °C (2026-10-08) plastic stuck on the nozzle tips would not come off
  with the brush - and a tip with plastic on it touches the pin through it, so
  that tool's offset comes out wrong
- Tested on the owner's XL with the same cleaning step in KlipperXL-Plus: at
  140 °C the stuck plastic came off
- Only the default changed: `CLEAN_TEMP=` still takes any temperature
  (`CALIBRATE_TOOL_OFFSETS CLEAN_TEMP=100` for the 10/08 behaviour)
- `klippy/puppy_bootloader.py` — one line. To update:
  `cp klippy/puppy_bootloader.py ~/klipper/klippy/extras/`, then
  `sudo systemctl restart klipper` - or keep your module and run
  `CALIBRATE_TOOL_OFFSETS CLEAN_TEMP=140`

## 2026-10-08

### ADDED: homing bumps the right edge first, as stock does, to align the tool locks

- Stock Prusa firmware does this before every X+Y home with no tool on the
  carriage (`G28.cpp`, `PrusaToolChanger::align_locks()`): it moves clear of the
  docks, runs to the front right corner, homes against the **right** edge, then
  goes to the far left and homes normally. Hitting the right edge lines the
  carriage's locking plates back up
- Without it, a lock left part-closed — after a crash, for example — makes
  the next pick miss: the carriage reaches the dock but never couples the tool
- Klipper's `G28` only homes X toward one side, which is why this was missing.
  Underneath it is Klipper's own homing move, which works in either direction:
  the new `XL_ALIGN_LOCKS` command uses it to the right on the same X stall
  endstop, and `[homing_override]` runs it right after the stall setup
- Stock's sequence and numbers (Prusa-Firmware-Buddy 6.4.0): 3 mm left, hit the
  right edge at 52 mm/s, back 20 mm, hit it again; the two hits must agree
  within 1 mm or it repeats (up to 10 times); 2 mm off the edge, to the far left
  at 400 mm/s, then 3 mm further left before the normal Y and X homing
- Skipped when a tool is on the carriage (stock: it would throw the tool) —
  checked from the tracked tool state and from each dock's Hall sensors
- Tested on the owner's XL: the two right-edge hits agreed within 0.012 mm
  (homing from unknown) and 0.000 mm (already homed). With the carriage lock
  pushed closed by hand, the bump opened it and the next pick coupled the
  tool. With a tool on the carriage it skipped the bump and homed normally

**To update:**

1. `cp klippy/puppy_bootloader.py ~/klipper/klippy/extras/`
2. In **your own** `printer.cfg`, in `[homing_override]`, add the
   `XL_ALIGN_LOCKS ...` line (with its comment) right after `G4 P1000` — copy
   it from `config/printer.cfg`. Do not copy the shipped file over yours
3. `sudo systemctl restart klipper` — a console `RESTART` does not reload
   Python modules, and `[homing_override]` would then call an unknown command

Files: `klippy/puppy_bootloader.py` (`XL_ALIGN_LOCKS`), `config/printer.cfg`
(one line in `[homing_override]`)

### CHANGED: tool offset calibration cleans the nozzles at 100 °C, not 200 °C

- `CALIBRATE_TOOL_OFFSETS` heats every nozzle for the cleaning step, then cools
  them to 70 °C for the pin. At the old 200 °C default, nozzles with filament
  loaded oozed while they sat hot waiting for their turn to be cleaned
- Tested on the owner's XL: at 100 °C they did not ooze, and the cool-down to
  70 °C is shorter
- Only the default changed: `CLEAN_TEMP=` still takes any temperature
  (`CALIBRATE_TOOL_OFFSETS CLEAN_TEMP=200` for the old behaviour)
- `klippy/puppy_bootloader.py` — one line

## 2026-09-26

### FIXED: Klipper updates always failed, and the reason was hidden on purpose

Every KlipperXL install reached a state where Moonraker could never update Klipper.
Clicking update produced this, on repeat, then gave up:

```
error: Your local changes to the following files would be overwritten by merge:
        src/Makefile
Aborting.  Updating ac2a7f8b..ce7002be
Error updating klipper: Git Command 'pull --progress' failed
```

**Why it happened.** KlipperXL adds two C files to Klipper's MCU build, and Klipper
has no hook for out-of-tree sources. The only way in is to add one line each to two
files that belong to Klipper:

```
src/stm32/Makefile   src-$(CONFIG_MACH_STM32F4) += modbus_stm32f4.c
src/Makefile         src-$(CONFIG_WANT_NEOPIXEL) += neopixel_spi.c
```

The installer made those edits **permanently**. `git pull` compares real file content,
so from then on every Klipper update refused to apply.

**Why nobody could see it.** `fix_klipper_dirty.sh` marked both files
`assume-unchanged`, which tells git to stop checking them. That silenced the symptom
and left the cause: `git status` said clean, `git diff` showed nothing, and Moonraker
reported `is_dirty: False, is_valid: True, warnings: []` — while the files really were
modified the whole time. `git merge` ignores that flag and reads the bytes, so the
update still failed. The only place the truth ever surfaced was the error above.

**Why it was worse than a failed update.** When a pull fails this way Moonraker treats
the repo as diverged and falls back to `git reset --hard`, which does *not* honour
`assume-unchanged` either. That would silently delete the MODBUS build line. The next
firmware build would then succeed, flash fine, and produce a board unable to talk to
any Dwarf — with nothing in any log explaining why.

**The fix: stop editing those files at rest.** New `scripts/build_klipperxl.sh` adds
the two lines, builds, and puts the files back — including when the build fails or is
interrupted (the revert runs from a shell trap). The repo is clean between builds, so
Klipper updates apply like any stock install.

```bash
bash ~/KlipperXL/scripts/build_klipperxl.sh clean
bash ~/KlipperXL/scripts/build_klipperxl.sh -j4
```

> ⚠️ **This is automatic ONLY through the script.** A bare `make -j4` no longer picks
> up the MODBUS source. It will build, succeed, and produce firmware with no Dwarf
> communication at all. Always build with `build_klipperxl.sh`. The script verifies
> `out/src/modbus_stm32f4.o` exists afterwards and refuses to report success without it.

**Your own files were never at risk, and nothing about them changed.** Every KlipperXL
module (`puppy_bootloader.py`, `modbus_stm32f4.c`, `neopixel_spi.c`, the rest) is a file
git has never tracked. `git pull` walks past untracked files, and even `git reset --hard`
leaves them alone. Only the two Klipper-owned Makefiles were ever the problem.

- `scripts/build_klipperxl.sh` — **new.** Patch, build, verify, restore.
- `scripts/INSTALL_ON_PI.sh` — no longer patches the Makefiles permanently; builds
  through the helper. The two patch steps are gone, so the run is now 6 steps, and the
  header list no longer counts the prerequisites check as a numbered step (it was off
  by one against the `[n/8]` labels).
- `scripts/fix_klipper_dirty.sh` — **stops setting `assume-unchanged`, and now clears**
  **it** on upgrade, restoring both Makefiles to pristine. It still maintains the
  `.git/info/exclude` list, which is genuinely useful: it keeps Moonraker quiet about
  KlipperXL's untracked sources *and* protects them from `git clean -d -f`, which skips
  ignored files. Two newer modules that post-dated the list are now included
  (`dwarf_pa_tuner.py`, `tool_pa.py`), along with build backups.

**Upgrading an existing install:** re-run `bash ~/KlipperXL/scripts/fix_klipper_dirty.sh`
once. It clears the old flags and restores the Makefiles. After that, Klipper updates
work — but rebuild and reflash firmware after a Klipper update, and use the helper.

### ADDED: nozzle light control (`NOZZLE_LEDS`)

Each Dwarf has a "cheese" LED lighting the nozzle. KlipperXL has always driven them —
they come on with the picked tool and go dark when it docks — but there was no way to
turn them off. The command that used to do it, `DWARF_LED`, lived in `modbus_master.py`,
which was retired when the MODBUS monolith took over. The automatic behaviour was
inherited; the control was not.

```
NOZZLE_LEDS [STATE=ON|OFF|ALWAYS] [TOOL=<n>]
```

| STATE | Effect |
|---|---|
| `ON` | lit when picked, dark when docked — stock behaviour, the default |
| `OFF` | dark always |
| `ALWAYS` | lit always, even parked in the dock |

With no `TOOL` it applies to every **booted** Dwarf, so it is correct on an XL with
fewer than five tools, and the setting is remembered — a Dwarf that boots later inherits
it. With `TOOL=<n>` it changes that one tool and leaves the machine-wide setting alone.

Worth knowing about the hardware: each Dwarf holds **one** register (`0xE004`) packing
**two** brightnesses as `(selected_pwm << 8) | not_selected_pwm`, and switches between
them itself off its `is_selected` coil. So this sets a *policy*, not an on/off state —
the tool does its own switching as it is picked and parked. That is why one command
covers all five without any per-toolchange work.

Not persistent: a Klipper restart re-applies the default (`ON`).

- `config/light_macros.cfg` — **new.** `NOZZLE_LIGHTS_ON` / `_OFF` / `_ALWAYS` wrappers,
  because Mainsail only draws buttons for `[gcode_macro]` sections and `NOZZLE_LEDS` is
  a Python-registered command. Put them in a Mainsail macro group (Settings → Macros →
  Macrogroups) to get a Lights panel of their own.
- `config/printer.cfg` — includes `light_macros.cfg`; removed a duplicate
  `[gcode_macro STALLGUARD_Z_ALIGN]` (the same alias was defined twice).

---

## 2026-09-24

### FIXED: buttons on the display could wreck a running print

Touching `PA TUNE`, `LOADCELL TEST` and several other controls **while a print was
running** started the routine immediately. Nothing checked whether the machine was busy.

The worst case, hit on a real machine: `PA_TUNE` **homes Z before picking the tool**
(`homing_override` couples T0 for the loadcell probe). Mid-print that drives to bed
centre and probes down **onto the part**, re-datuming Z off the top of the print. The
job then resumes from the correct gcode position at a completely wrong Z and extrudes
into thin air. It cost an 88-minute print.

`LOADCELL_TEST` fails differently and just as badly: it is a bare passthrough to
`LOADCELL_PROBE`, which with no arguments probes straight down from wherever the nozzle
happens to be. Mid-print that is a 255 C nozzle driven into the part - or past it, into
the sheet.

- Added a shared `_ASSERT_NOT_PRINTING` macro in `config/printer.cfg`, called as the
  **first line** of every macro that homes, probes, calibrates or swaps tools:
  `CALIBRATE_PA`, `CALIBRATE_PA_FINE`, `CALIBRATE_INPUT_SHAPER`, `CALIBRATE_TOOLS`,
  `TEST_RESONANCES_X`, `TEST_RESONANCES_Y`, `LOADCELL_TEST`, `DOCK_CAL`, `PRUSA_Z_LEVEL`,
  `PARK_TOOL`, `STALLGUARD_Z_ALIGN`
- `paused` is refused as well as `printing`. Pausing does not take the part off the bed
- `_PA_TUNE_RUN` also carries its own guard with a message naming the Z-probe hazard

**Guard the command, not the button.** The first attempt guarded only `_PA_TUNE_RUN`,
the wrapper behind the `PA TUNE` buttons. `CALIBRATE_PA` is reachable on its own, and
one click ran straight past the guard and started a sweep on a live print. The refusal
now sits on the command that does the damage, so every caller inherits it.

**What is deliberately NOT guarded**, because these must move during a print and
guarding them breaks every job: `START_PRINT`, `END_PRINT`, `CANCEL_PRINT`, `PAUSE`,
`RESUME`, `_MELT_RETRACT_ON_CANCEL`, `_PARK_IF_TOOL_PICKED`, `_TOOLHEAD_PARK_PAUSE_CANCEL`,
`_CLIENT_EXTRUDE`, `_CLIENT_LINEAR_MOVE` and the timelapse macros. `START_PRINT` in
particular homes **and** probes while `print_stats` already reads `printing`.

The guard is also **not** in `loadcell_probe.py`. `BED_MESH_CALIBRATE` legitimately
calls the probe during `START_PRINT`, so a module-level refusal would break meshing on
every print. The user-facing macro is the correct level: the primitive has a valid
mid-print job, the button does not.

Naming is not a reliable filter, either. Eight of the eleven carry `TEST` or `CALIBRATE`
in the name - but `PARK_TOOL`, `PRUSA_Z_LEVEL` and `DOCK_CAL` do not, and `PARK_TOOL` is
a single innocuous-looking button that ejects the toolhead you are printing with.

### FIXED: a fan problem could cancel the print

`cmd_M106` raised on a failed MODBUS fan write, and a raise aborts the running job.
Seen live: the MCU repeated one MODBUS response nine times over four seconds, the query
returned `None`, and the print died with `buffer_time` already drained to zero.

Stock Prusa structurally cannot do this. `hwio_XLBuddy.cpp:398` calls
`Fans::print(active_extruder).set_pwm(ulValue)` and throws the returned bool away, as
does every other caller of `CFanCtl3Wire::set_pwm()`. No stock path lets a fan write
cancel a job.

There were **two** raises in that path, not one - the `dwarf not in booted_dwarfs` check
killed a print just as dead if a Dwarf dropped off the bus. Both are handled:

- **bare `M106`** - the only form a slicer emits, so the only one that can appear
  mid-print - warns and returns. The print continues
- **explicit `M106 T<n>` / `P<n>`** still raises. That form is hand- or macro-written,
  so a bad tool number is an authoring error worth surfacing, not swallowing
- warnings are **edge-triggered** via the new `_fan_warn_once()`: one line when it
  fails, one `fan write recovered` when it comes back, silence in between. PrusaSlicer
  emits 200+ `M106` per print, so warning on every failure would flood the console over
  the same RS485 bus that is already struggling

A missed fan update costs cooling on one layer. Killing the job costs the whole part.

---

## 2026-09-08

### FIXED: cancelling a print never emptied the melt zone

- `END_PRINT` pulls `E-20` and records it, so the next print on that tool gets it
  back. **Cancelling did neither** — it retracted 1 mm and parked. A cancelled
  print stops and parks exactly like a finished one, so it leaves the same 20 mm
  of void behind, and the next print on that tool paid for it
- The mechanism to do it already existed and had **never run**.
  `_CLIENT_VARIABLE` sets `user_cancel_macro: "_MELT_RETRACT_ON_CANCEL"`, but
  that hook only fires from **Mainsail's** `CANCEL_PRINT` — and
  `config/macros/print_macros.cfg` is included *after* `mainsail.cfg` and defines
  its own `CANCEL_PRINT`, which replaces Mainsail's outright. The hook was never
  consulted, so the macro behind it was dead code
- `CANCEL_PRINT` now calls `_MELT_RETRACT_ON_CANCEL` explicitly, **before** the
  heaters are turned off. The guard inside it checks actual nozzle temperature,
  and a nozzle below `min_extrude_temp` cannot retract at all — so ordering here
  is load-bearing
- The old 1 mm retract is removed. The melt retract already pulls 20 mm and books
  exactly 20; another 1 mm would put the filament 21 mm back while only 20 was
  recorded, leaving the next print 1 mm short — the same class of bug the
  melt-zone recovery exists to fix, just smaller

---

## 2026-09-05

### FIXED: the part cooling fan never turned off on a parked tool

- A tool parked mid-print kept its part cooling fan running for the **rest of the
  print, and after it**. On a five-tool job that meant four fans blowing into
  their docks for hours
- The fan speed lives in each Dwarf's own register (`0xE002`). Nothing on the
  Klipper side ever cleared it, so once a tool was parked at speed it stayed
  there until something else happened to address that tool
- The root cause was that this firmware had five fan registers and **no concept
  of "the print fan"**. Slicers only ever emit a bare `M106 S<x>` because they
  assume a single fan — one real five-tool file here contained **699 `M106` and
  zero `M107`** across 45 toolchanges. A bare `M106` was routed to whichever tool
  happened to be active, and the value was then stranded on that tool forever
- Stock Prusa does not work this way. `hwio_XLBuddy.cpp` routes the machine's one
  fan value to whichever tool is picked:

  ```cpp
  case MARLIN_PIN(FAN):
      Fans::print(active_extruder).set_pwm(ulValue);
  ```

  and `toolchanger.cpp` clears the outgoing tool on every change:

  ```cpp
  // Disable print fan on old dwarf, fan on new dwarf will be enabled by marlin
  Fans::print(old_dwarf->dwarf_index()).set_pwm(0);
  ```

- That model is now ported. There is one print fan speed; parking a tool zeroes
  its fan, picking a tool applies the stored speed. Marlin re-applies its value
  continuously through `active_extruder`; Klipper has no such loop, so it is
  written once at pick time
- `M106 T<n>` / `P<n>` still addresses one tool directly and deliberately does
  **not** disturb the print fan value, so a later toolchange will not carry it
  around. That is Prusa's rule too — `toolchanger.cpp` notes it uses the fanctl
  interface directly "without modifing marlin's value"
- Per-tool fans also gained a **selftest latch**, mirroring
  `CFanCtl3Wire::selftest_mode`: while a tool is latched, ordinary fan writes are
  ignored and the pre-latch speed is restored on release. This is what lets the
  tool-offset cooldown run fans on *parked* tools without a toolchange stomping
  them

### FIXED: END_PRINT left the bed hot on an XL with fewer than five tools

- `END_PRINT` and `CANCEL_PRINT` each carried five hardcoded lines:

  ```
  SET_DWARF_TEMP DWARF=1 TEMP=0
  ... through DWARF=5
  ```

- `cmd_SET_DWARF_TEMP` was the **only** Dwarf-addressing command in the module
  without a `booted_dwarfs` check — it validated the range 1-5 and then wrote.
  Every other such command guards on `if dwarf not in self.booted_dwarfs`
- On a two- or three-tool XL, the first absent Dwarf spent about a second in
  MODBUS retries, returned `False`, and raised. **A raised error aborts the rest
  of the macro**, which was confirmed by test: sending `M118 STEP-1` /
  `SET_DWARF_TEMP DWARF=9` / `M118 STEP-3` echoes `STEP-1`, reports the error,
  and never prints `STEP-3`
- So on a partial XL, `END_PRINT` died before reaching `CLEAR_BED_AREA`,
  `M140 S0`, `M84 X Y E` and `_status_complete`. **The bed stayed at print
  temperature with nothing on screen to say so.** `CANCEL_PRINT` survived only by
  luck — its `M140 S0` sits above the Dwarf block
- Replaced with `DISABLE_ALL_HOTENDS`, which iterates the Dwarfs that actually
  booted and is best-effort: a failure on one warns and the sweep continues. A
  shutdown path must never abort part way. This mirrors Marlin's
  `Temperature::disable_heaters()`, which does `HOTEND_LOOP() setTargetHotend(0, e)`
  — iterating the hotends that exist, never a hardcoded count
- `cmd_SET_DWARF_TEMP` also gained the missing `booted_dwarfs` guard
- **Order note for anyone editing `END_PRINT`:** `CLEAR_BED_AREA` must stay
  *before* `M140 S0`. `cmd_M140` only resets `bed_global_target` in its
  "no area set" branch; with an area still set it takes the adaptive branch and
  leaves the target at e.g. 60, and `CLEAR_BED_AREA` then re-heats all 16
  bedlets. Swapping them leaves the bed on

### FIXED: M106 could not parse a fractional fan speed, and it killed prints

- `cmd_M106` read its speed with `gcmd.get_int('S', 255)`. PrusaSlicer emits
  fractional fan speeds — `M106 S127.5` is 50% — and `get_int` raises
  `unable to parse 127.5`, **which aborts the running print**
- OrcaSlicer only ever emitted integers, which is why this went unnoticed. One
  PrusaSlicer file here contained 217 `M106` lines with values `S127.5`,
  `S224.4`, `S229.5`, `S252.45` and `S255`
- Now uses `get_float`, clamped and rounded — which is what Klipper's own fan
  `M106` does

### FIXED: a bare M106 with no tool picked spun T0

- On startup with nothing on the carriage, `active_tool` is set to `0`
  ("default to T0 for MODBUS commands"), so it is **never negative** in the
  parked state and the old `if fan < 0: return` guard could never fire. A bare
  `M106` typed at the console with an empty carriage spun T0's fan
- Stock gives "no tool" its own dummy extruder slot —
  `MARLIN_NO_TOOL_PICKED = EXTRUDERS - 1` in `toolchanger_utils.h` — so
  `Fans::print(active_extruder)` lands on a fan object that discards the write
- Now the bare form stores the print fan speed and writes nothing while no tool
  is picked. The stored value is applied on the next pick, which is the same end
  state Marlin reaches by re-applying `fan_speed[0]` continuously

### ADDED: M142 is accepted instead of erroring

- PrusaSlicer's XL start and end gcode emit `M142 S36` (heatbreak cooling
  target), which raised `Unknown command` twice per print
- It is now accepted and logged, and **explicitly documented as not acted on**.
  The Dwarf regulates its own heatbreak fan and exposes no writable register for
  it — the only writable Dwarf registers this module has are `0xE000` (nozzle
  target) and `0xE002` (print fan); `heatbreak_temp` is read-only
- Deliberately logged rather than silently swallowed. `M302` was a no-op stub
  whose callers assumed it worked, and that cost a night of debugging

---

## 2026-08-27

### FIXED: the first perimeters of a print ran dry

- `END_PRINT` pulls `E-20` to empty the melt zone while the nozzle is still hot.
  That is correct and deliberate — but it leaves **20 mm of void** above the
  nozzle, and nothing gave it back
- The prime line only returns about **13 mm** at these bead widths (7.48 mm on
  the fat pass, 5.61 mm on the clean pass). The remaining ~7 mm was paid for by
  **the part itself**: the first perimeters extruded into void and plastic
  arrived late
- The deep retract is now **recorded per tool** in `save_variables`
  (`melt_retract_t0` … `melt_retract_t4`), and the next `START_PRINT` on that
  tool gives back exactly what was taken, then clears the flag
- The refill happens at the start of the prime line with the nozzle lifted, so
  anything that does emerge lands at the head of the sacrificial purge line
  rather than on the part, and the fat pass immediately drags away from it
- Flags are per tool and survive restarts and power-off. They are cleared by that
  tool's own `START_PRINT` recovery, by `LOAD_FILAMENT`, by `UNLOAD_FILAMENT`, or
  by autoload — so a second print, a manual load, or a fresh spool never
  double-charges it

---

## 2026-08-20

### ADDED: single-tool prints home Z with the tool that is actually printing

- Previously every print homed Z on T0 regardless of which tool was printing.
  For a single-tool job on T3 that meant heating T0, picking it, probing with it,
  parking it, then picking T3 — and accepting T0's nozzle length as the datum
- `START_PRINT` now takes a `TOOLS` parameter (how many tools the job uses). When
  `TOOLS=1`, the printing nozzle establishes Z=0 itself: no T0 heat-and-swap, and
  no reliance on the stored tool-offset to translate between them
- When `TOOLS` is absent — any file sliced before this change — it defaults to 0
  and the multi-tool path runs exactly as before
- The datum choice reaches `[homing_override]` through a macro variable rather
  than a `G28` parameter, because **`G28` cannot take `KEY=VALUE`**. It is a
  standard gcode command, so Klipper parses it with `args_r` and `PROBE_TOOL=3`
  arrives as the literal string `'=3'`, which `|int` turns into 0. Only extended
  commands get `KEY=VALUE` handling
- The variable is one-shot: the override resets it after homing, so any other
  `G28` — manual, or the internal ones inside `puppy_bootloader.py` — still homes
  on T0 as it always did

### FIXED: START_PRINT could leave the wrong tool on the bed

- Step 8 used to be `{% if TOOL != 0 %} T{TOOL} {% endif %}` — it assumed homing
  had left T0 picked
- A macro template is rendered *before* it runs, so the macro cannot observe
  which tool homing actually left on the carriage. It can only assume, and
  assuming is what put T0 on the bed for a T3 job
- The pick is now unconditional. Picking an already-picked tool short-circuits
  inside `puppy_bootloader` (it re-applies offsets and returns), so it costs
  nothing when the assumption would have been right

### CHANGED: homing acceleration now matches stock

- Klipper was homing at the printer's `max_accel`. Stock Prusa uses a dedicated
  `XY_HOMING_ACCELERATION` of **1250** (`Configuration_XL_adv.h:1340`, under
  `IMPROVE_HOMING_RELIABILITY`)
- `[homing_override]` now sets 1250 for the XY homing moves and restores the
  configured `max_accel` afterwards. `XY_HOMING_JERK 8` already matched
  `square_corner_velocity: 8`

### ADDED: filament load / unload buttons in Mainsail

- `LOAD_FILAMENT` and `UNLOAD_FILAMENT` are registered in Python and have always
  worked, but Mainsail and Fluidd only list `[gcode_macro]` sections in their
  Macros panel — so a Python-registered command is invisible there no matter how
  well it works
- New `config/filament_macros.cfg` adds `FILAMENT_LOAD`, `FILAMENT_UNLOAD` and
  `FILAMENT_SENSORS` as thin wrappers with a parameter form
- They are deliberately **not** named `LOAD_FILAMENT` / `UNLOAD_FILAMENT`:
  Klipper refuses to start if a `[gcode_macro]` claims a command name that is
  already registered, so a same-name wrapper would break the printer at config
  load
- `TOOL` defaults to 0 rather than "whatever is picked" — right for a console
  command, wrong for a button, since clicking it should never load filament into
  a tool you did not mean

## Upgrading to 2026-09-08 from an earlier version

> ### No firmware rebuild is needed
>
> Unlike the 2026-08-16 release, everything here is Python and config. Your
> XLBuddy firmware is untouched.

### 1. Copy the Python modules

```bash
cp klippy/puppy_bootloader.py ~/klipper/klippy/extras/
cp klippy/tool_offsets.py     ~/klipper/klippy/extras/
```

### 2. Copy the new config file

```bash
cp config/filament_macros.cfg ~/printer_data/config/
```

and add the include to your `printer.cfg`, next to the others:

```ini
[include filament_macros.cfg]
```

### 3. Merge the macro changes into your own printer.cfg

> ⚠ **Do not copy `config/printer.cfg` over your own.** Yours holds your MCU
> serial, your measured input shaper and Z offsets, and the `SAVE_CONFIG` block
> with your bed mesh and per-tool values. Copying the shipped file over it
> destroys all of that.

Merge these three changes by hand:

- **`END_PRINT` and `CANCEL_PRINT`** — replace the five hardcoded
  `SET_DWARF_TEMP DWARF=1..5 TEMP=0` lines with a single `DISABLE_ALL_HOTENDS`.
  In `END_PRINT`, keep `CLEAR_BED_AREA` **before** `M140 S0`
- **`CANCEL_PRINT` melt retract** — add `_MELT_RETRACT_ON_CANCEL` as the first
  thing the macro does, above `M104 S0`, and delete the old `G1 E-1 F648`. Both
  details matter: the retract needs a hot nozzle, and leaving the 1 mm in place
  pulls more than gets recorded
- **`START_PRINT` / `END_PRINT` melt-zone recovery** — the `melt_retract_t<n>`
  save/restore blocks. These need `[save_variables]`, which this config has
  already shipped for some time
- **Single-tool Z datum** — the `[gcode_macro _KXL_Z_DATUM]` container, the
  `PROBE_TOOL` / `SINGLE_MODE` lines in `[homing_override]`, and the `TOOLS`
  parameter in `START_PRINT`

Diffing the shipped `config/printer.cfg` against yours is the quickest way to
see them in context.

### 4. Restart Klipper properly

```bash
sudo systemctl restart klipper
```

> ⚠ A `RESTART` or `FIRMWARE_RESTART` from the console **does not reload Python
> modules**. If you only do that, `DISABLE_ALL_HOTENDS` will come back as an
> unknown command and `END_PRINT` will fail. It has to be the service restart.

### 5. If your slicer should use the single-tool Z datum

Add `TOOLS=` to your start gcode so `START_PRINT` knows how many tools the job
uses. In OrcaSlicer:

```
TOOLS={(is_extruder_used[0]?1:0)+(is_extruder_used[1]?1:0)+(is_extruder_used[2]?1:0)+(is_extruder_used[3]?1:0)+(is_extruder_used[4]?1:0)}
```

Leaving it out is safe — `TOOLS` defaults to 0 and the original multi-tool
homing path runs, exactly as before.

---

## 2026-08-16

### FIXED: prime line massively over-extruded, causing skipped steps

- `START_PRINT` step 10 extruded a **hardcoded `E15` / `E30`** regardless of how long the prime line actually was, and derived that length from the *part's* bounding box. A small part therefore received the same amount of filament as a large one, crammed into a much shorter line
- Compounding it, the shipped OrcaSlicer profiles set `use_relative_e_distances = 1` (as does Prusa's own slicer), but those `E15` / `E30` values were written for **absolute** E, where they would have meant "15, then 15 more". In relative mode the second pass extruded the full **30**, not 15 — so a prime line got **45 mm of filament, not 30**
- Real example from a 20.2 mm tall part: 45 mm of filament (108 mm³) into a 20 mm line produced beads roughly **6 mm and 12 mm wide** from a 0.4 mm nozzle, spaced 0.4 mm apart. The second pass landed inside the first, the nozzle plowed through its own deposit, and **the extruder skipped steps**. Correct for that geometry is about 2.2 mm of filament
- Extrusion is now computed from the actual line length, the line is clamped to the **bed** rather than the part, spacing matches the bead width, and `M83` is stated explicitly so the block is correct regardless of what mode the slicer left set

### FIXED: acceleration silently capped at 1800

- `[printer] max_accel` was **1800**, so every slicer request above it was clamped with no warning — a profile asking for 5000 got 1800. This is most of why prints ran slower than stock
- Stock Prusa XL uses 2500–4000 for print moves and 5000 for travel, against a 7000 hardware ceiling
- Now **4000**, matching stock's highest print acceleration. `max_velocity: 400` and `square_corner_velocity: 8.0` already matched stock and are unchanged

### FIXED: a clean install could not start Klipper at all

`config/printer.cfg` shipped with two includes enabled that nothing installs:

```ini
[include led_effects.cfg]   # in the repo, but the install script never copied it
[include timelapse.cfg]     # not in the repo at all
```

- Klipper refuses to start on an include it cannot find, so a fresh install stopped
  dead on the first one — before ever reaching a working printer
- `led_effects.cfg` is in the repo but `INSTALL_ON_PI.sh` never deployed it, and it
  needs the third-party `klipper-led_effect` plugin on top of that
- `timelapse.cfg` is generated by `moonraker-timelapse`, a separate KIAUH component
  that the guide never mentioned installing
- The install script only *printed* "Comment out `[include led_effects.cfg]` if not
  using side LED strips" — advice that was backwards, since the file is absent either
  way, and it said nothing about timelapse
- Both includes now ship **commented out**, each with a pointer to the guide section
  that enables it. The script's note says the same thing
- New guide section **8.3** documents installing `moonraker-timelapse`; **8.1** now
  ends with the step that uncomments the LED include

Neither is auto-installed on purpose. Cloning someone else's repo during install is
the dependency this project deliberately avoids — the same reasoning that vendored
the Pressure Advance analyser instead of fetching it.

### FIXED: input shaping shipped disabled

- `[input_shaper]` was declared but every value inside it was **commented out**, so a fresh install had the section present and doing nothing. The stock Prusa XL defaults were sitting right there as comments
- They are now **active**: `mzv 35.8` on X, `mzv 35.4` on Y
- Verified against Prusa's own source rather than assumed — `lib/Marlin/Marlin/src/feature/input_shaper/input_shaper_config.hpp`, the `PRINTER_IS_PRUSA_XL()` branch of `axis_x_default` / `axis_y_default`. Buddy is a multi-printer firmware and the other models in that file differ (CoreOne 60.0/48.0, MINI 118.2/32.8), so these are the XL's own numbers and not a shared fallback. Prusa's `damping_ratio` of 0.1 is already Klipper's default
- **This is why `max_accel` can go to 4000.** Stock runs that acceleration with shaping on; raising one without the other would be copying half the machine. Run `CALIBRATE_INPUT_SHAPER` to measure your own — `SAVE_CONFIG` overrides these with your values
- New Installation Guide section **10.9** walks through `CALIBRATE_INPUT_SHAPER` using the Dwarf accelerometers — no extra hardware needed, since `[resonance_tester]` and the accelerometer module were already configured. Pressure Advance moved to 10.10

### FIXED: extruder over-extrusion guard was disabled

- `max_extrude_cross_section` was **50.0**, which never trips. That is why the prime-line bug above produced skipped steps instead of an error
- Now **4.0** — still permissive enough for legitimate wide first-layer and purge moves, but it will catch a real mistake

### FIXED: the install script pointed at the DFU recovery path, not the normal one

Found by walking the installer and the guide side by side. `scripts/INSTALL_ON_PI.sh` and `docs/INSTALLATION_GUIDE.md` disagreed about how to flash, and the script's version was the destructive one:

- The script told users to build with **"No bootloader"**, while the guide correctly specifies **`128KiB with STM32 bootloader (0x08020200)`**. That offset is what places Klipper *after* Prusa's bootloader so the bootloader survives
- The script then finished by telling users to `dfu-util ... -s 0x08000000` — the **bootloader region**. Following it overwrites Prusa's bootloader, so USB `.bbf` flashing stops working until the bootloader is restored (section 12.5, using the shipped `firmware/recovery/bootloader-xl-2.5.0.bin`). That is documented as an advanced recovery method, and the script was handing it out as the default
- The script also never produced a `.bbf`, so there was nothing to flash by the documented method even if you wanted to

Now the script builds at `0x08020200`, packages `klipper.bbf` with `pack_fw.py` automatically, and its closing instructions are the USB-drive flash from section 6. DFU is referenced only as the fallback, with its different build offset and its consequence stated.

- The README's Safety Notes also still claimed "The XLBuddy **requires** DFU mode (physical jumper) for firmware flashing", left over from before USB `.bbf` flashing became the documented method. Corrected to state the USB path and to frame DFU as recovery-only

### README now states the one irreversible prerequisite up front

- Installing KlipperXL requires **breaking the appendix / safety seal on the XLBuddy**, which is a permanent physical modification to the mainboard. The Installation Guide has always documented this in section 1 — but the README, which is what most people read first, never mentioned it anywhere
- Hardware Requirements now lists it (and the FAT32 USB drive), with a callout stating plainly that it cannot be undone, and that everything else about KlipperXL is reversible by flashing stock firmware back. That distinction is the part worth knowing before you start rather than halfway through

### FIXED: installer robustness and accuracy

- **`set -e` could abort the whole install partway.** `python3 -m venv` fails on Raspberry Pi OS Lite (no `python3-venv` by default), which killed the script *after* configs were deployed but *before* the Makefile patch and firmware build. PA setup is now non-fatal and prints a recovery path
- **The script told users to add config sections that it had already installed.** The deployed `printer.cfg` contains the PA includes and sections; following the on-screen instruction created duplicates, which Klipper rejects at startup
- `rm -rf ~/pa_analysis` now moves the old directory to `~/pa_analysis.old` instead of deleting it
- The guide's manual install omitted `strobe_test.py`, which the script copies — anyone installing by hand silently lost the LED stroboscope module. Both lists now match exactly

### FIXED: shipped printer.cfg no longer carries one machine's calibration

- The `SAVE_CONFIG` autosave block was being published with the config, which meant every install started with **another machine's `[input_shaper]` values** (`mzv 45.2` / `mzv 23.0`) already applied. The `[input_shaper]` section directly above it says "Will be calibrated with SHAPER_CALIBRATE" — the autosave block was silently overriding exactly that
- It also shipped `dock_pos_t0`–`t4`, which are not load-bearing (`_load_dock_positions()` falls back to the same built-in Prusa defaults) but do set `dock_positions_calibrated = True` — so a fresh printer claimed its docks were calibrated when they never had been
- The block is now stripped. Klipper recreates it on your first `SAVE_CONFIG`, containing your own values

### Automatic PER-TOOL Pressure Advance tuning

- **Every tool now measures, stores and uses its own Pressure Advance value.** This is not a single PA setting shared across the toolhead group — all five tools are calibrated independently and the correct value is applied automatically on each tool change
- New `PA_TUNE_T0` … `PA_TUNE_T4` macros run the whole job unattended for one tool: home → pick tool → heat → sweep K → analyse → apply. About 6 minutes per tool
- Uses the Dwarf's own loadcell as a back-pressure sensor. No test prints, no squinting at corner artefacts
- **Why per-tool matters:** measured on a 5-tool XL with the *same spool, same nozzle size, same temperature*, only the tool changed — T0 `0.0367`, T1 `0.0552`, T2 `0.0647`. A **77% spread** between lowest and highest. A single shared PA value is wrong for most of the tools on the machine. Extruder gear wear, PTFE liner friction and heatbreak tolerance all land on this one parameter, and on a five-tool machine they differ per tool
- Upstream PrusaPATuner states multi-tool machines are not handled; per-tool measurement, storage and recall is what KlipperXL adds

### MCU-side loadcell streaming (`src/modbus_stm32f4.c`)

- The XLBuddy now streams Dwarf loadcell records to the host as they arrive, instead of answering one host query at a time
- **Required, not an optimisation.** Host-side polling works at idle but fails under extrusion: Klipper's MCU query timeout fires whenever a Dwarf misses a read, and the capture stalls
- Measured on the same hardware over a 12-minute run — host polling @20 ms: **110 Hz with 5 stalls**; MCU streaming: **300 Hz with zero gaps**
- A firmware built from before this release cannot do automatic PA tuning

### New modules and configs

- `klippy/dwarf_pa_tuner.py` — loadcell recorder, sweep capture, `ANALYZE_PA`. Runs the analyser as a background subprocess so it can never block Klipper's reactor
- `klippy/tool_pa.py` — per-tool K storage and auto-recall. Wraps `T0`–`T4` via `register_command(name, None)` and calls the previous handler first, so it needs **zero edits to `puppy_bootloader.py`**
- `config/pa_tuner.cfg` — `CALIBRATE_PA` sweep, ported from a real PrusaPATuner run on a stock XL and verified line by line against that G-code. `CALIBRATE_PA_FINE` for a 0.002 grid
- `config/pa_menu.cfg` — the five per-tool buttons
- `pa_analysis/` — the analyser, in its own virtualenv (numpy + scipy). scipy is deliberately kept out of `klippy-env`, which drives the printer
- New commands: `GET_TOOL_PA`, `SET_TOOL_PA`, `SAVE_TOOL_PA`, `APPLY_TOOL_PA`, `CALIBRATE_PA`, `CALIBRATE_PA_FINE`, `ANALYZE_PA`, `START_PA_RECORDING`, `STOP_PA_RECORDING`

### Third-party code: CNC Kitchen's analyser, vendored

- `pa_analysis/prusa_pa_tuner/` is **Stefan Hermann's (CNC Kitchen)** [PrusaPATuner](https://github.com/CNCKitchen/PrusaPATuner) analysis library, included **unmodified** under **AGPL-3.0-or-later**. The mathematics that turns a pressure trace into an optimal K is his work; KlipperXL does not claim it
- Vendored rather than downloaded at install time so KlipperXL stays buildable if the upstream repository is ever renamed, made private or removed. A firmware project that cannot be rebuilt from its own sources is not reproducible
- Runs as a detached subprocess, never imported into the Klipper process — which also keeps the AGPL and GPL components cleanly separated
- Full attribution, provenance and licence explanation in `pa_analysis/prusa_pa_tuner/NOTICE`

### Behaviour notes

- **Nothing is persisted automatically.** The measured K goes live in memory immediately, so the tool is already using it and can be print-tested before you commit; the console then reminds you to run `SAVE_CONFIG`. Pass `SAVECONFIG=1` for a fully hands-off run
- A never-tuned tool reports `--`, not `0.0000`, and is left alone on a tool change. `0.0` is a legitimate PA value, so printing it for an unmeasured tool would be misleading
- `G28` runs **before** the tool pick. `[homing_override]` couples T0 for the Z probe, so picking a tool first would silently switch back to T0 and record T0's loadcell while saving the result as another tool's K
- The sweep homes and parks **cold**, then heats. A failure mid-macro must not leave a hot nozzle behind
- Default K range is `0.02`–`0.12`. The earlier `0.02`–`0.07` did not contain the optimum for PLA on these tools, and when the optimum falls outside the swept window the estimators extrapolate and disagree
- Each run writes a timestamped CSV (`/tmp/pa_recording_T<n>_<timestamp>.csv`) so previous runs stay re-analysable
- Documentation: [`docs/PRESSURE_ADVANCE.md`](docs/PRESSURE_ADVANCE.md)

## Upgrading to 2026-08-16 from an earlier version

> ### ⚠ THIS RELEASE REQUIRES A FIRMWARE REBUILD AND RE-FLASH
>
> Automatic Pressure Advance depends on **MCU-side loadcell streaming**, which is a
> change to `src/modbus_stm32f4.c`. Copying the Python modules alone will **not**
> work — `ANALYZE_PA` will capture nothing, because the firmware on your XLBuddy
> cannot stream loadcell records. This is the first release where updating means
> more than dropping in Python files.
>
> Everything else in this release works without reflashing. Only PA needs it.

### 1. Rebuild and re-flash the MCU firmware

```bash
cp src/modbus_stm32f4.c ~/klipper/src/
cd ~/klipper && make clean && make -j4
```

Then package and flash by the normal USB route — see
[Installation Guide section 6.5](docs/INSTALLATION_GUIDE.md#65-future-firmware-updates).
Confirm your build offset is still **`128KiB with STM32 bootloader (0x08020200)`**.

### 2. Copy the new Python modules

```bash
cp klippy/dwarf_pa_tuner.py ~/klipper/klippy/extras/
cp klippy/tool_pa.py        ~/klipper/klippy/extras/
```

### 3. Copy the new config files

```bash
cp config/pa_tuner.cfg       ~/printer_data/config/
cp config/pa_menu.cfg        ~/printer_data/config/
```

### 4. Set up the analyser and its virtualenv

```bash
cp -r pa_analysis ~/pa_analysis
python3 -m venv ~/pa_analysis_env          # sudo apt install python3-venv if this fails
~/pa_analysis_env/bin/pip install -r ~/pa_analysis/requirements.txt
```

### 5. Edit your existing `printer.cfg` — do NOT overwrite it

Replacing it wholesale loses your calibration. Add these by hand:

```ini
[include pa_tuner.cfg]
[include pa_menu.cfg]
```

and, **above** the `#*# <---- SAVE_CONFIG ---->` marker:

```ini
[dwarf_pa_tuner]
[tool_pa]
```

### 6. Replace your `START_PRINT` prime line

The prime line in earlier versions extrudes a fixed `E15` / `E30` regardless of
line length, and those values were written for absolute E while the slicer runs
relative — so it can push **45 mm of filament into a 20 mm line** and skip steps.
Copy the whole `# Step 10: Prime line` block from the new `config/printer.cfg`
over your existing one.

### 7. `max_extrude_cross_section: 50.0` → `4.0`

**This reverses the instruction in the previous release**, which told you to raise
it to 50.0 "to accommodate slicer-emitted purge moves ... would otherwise error
mid-print on the first prime line". That diagnosis was backwards. The moves
tripping the guard were not the slicer's — they were `START_PRINT`'s own prime
line extruding up to 45 mm of filament into a 20 mm move (step 6). The guard was
correctly reporting a real bug, and raising the limit silenced the messenger.

**Measured, not assumed.** Six real sliced files were scanned — about 414,000
extruding moves across Benchy, multi-tool panels and a tolerance test:

| File | Peak cross-section |
|---|---|
| 3DBenchy | **0.501 mm²** |
| Mini Bob | 0.252 mm² |
| magnetic panel (28 / 24) | 0.163 / 0.156 mm² |
| tolerance test | 0.124 mm² |

Klipper's own default for a 0.4 nozzle is **0.64 mm²**. Real slicer output never
even reached that, let alone needed 50.0. **4.0 leaves roughly 8× headroom over
the worst move any of these files contains** — ample for wide first layers, prime
towers and purge moves, while still catching a fault like the prime-line bug
instead of grinding through it.

**Do step 6 before step 7**, or your first print will error out instead of just
extruding badly.

### 8. `max_accel: 1800` → `4000` (optional, recommended)

1800 silently capped every slicer request above it — a profile asking for 5000 got
1800 with no warning. Stock Prusa XL runs 2500–4000 for print moves against a 7000
hardware ceiling.

**Do step 9 with it, not after it.** Stock runs 4000 with input shaping active, and
raising acceleration on an unshaped machine is how you get ringing.

### 9. Turn input shaping on (do this with step 8)

Check your `printer.cfg` for a `#*# [input_shaper]` block below the SAVE_CONFIG
marker. If it has `shaper_freq_x` / `shaper_freq_y` values, you have already
calibrated and there is nothing to do — those win over anything in this step.

If it is empty, or your `[input_shaper]` section is all commented out, put stock's
factory values in above the marker:

```ini
[input_shaper]
shaper_type_x: mzv
shaper_freq_x: 35.8
shaper_type_y: mzv
shaper_freq_y: 35.4
```

Then measure your own with `CALIBRATE_INPUT_SHAPER` followed by `SAVE_CONFIG`.

### 10. Restart and tune

```bash
sudo systemctl restart klipper
```

Then, per tool: `PA_TUNE_T0` … `PA_TUNE_T4`, followed by `SAVE_CONFIG`.
Each tool stores its own value — see [docs/PRESSURE_ADVANCE.md](docs/PRESSURE_ADVANCE.md).

---

## 2026-05-30

### Loadcell mesh-probe reliability fixes
- Fixed intermittent first-mesh-point probe failure ("Probe triggered prior to movement" with sample_count=0)
- Three host-side fixes in `puppy_bootloader.py`, all addressing asymmetry between Z-home and bed-mesh probe paths:
  - `run_probe`: added `toolhead.wait_moves()` before tare so the loadcell samples a settled toolhead instead of mid-deceleration
  - `multi_probe_begin`: post-coil-on settle 0.2s → 1.0s so the loadcell FIFO refills with steady-state samples before tare
  - `LoadcellEndstop.home_wait`: disarm via `probe_stop_cmd` instead of re-arming with `oid=0xff` — preserves MCU diagnostic state (count/load/min/max) for failure capture instead of wiping it
- Root cause confirmed by 3-agent code read: trsync framework and MCU loadcell module are both clean; bug was host-side Z-home/mesh path asymmetry
- Multiple clean bed-mesh runs validated post-deploy

### Loadcell probe DIAG instrumentation
- Added `DIAG probe-start` (X/Y/Z/threshold/multi-mode) and `DIAG probe-FAIL` (MCU count/load/min/max/errors + endpos) logging in `run_probe`
- Added `DIAG home_wait NO-HIT` log for non-trigger trsync results
- Provides actionable data in `klippy.log` when probe failures recur

### Anti-ooze: END_PRINT auto-retract + cancel-path retract
- `END_PRINT` macro now does a hot-guarded `G1 E-20 F1800` deep retract to empty the melt zone while the nozzle is still at print temp
- Hot path emits `RESPOND MSG="END_PRINT: deep retract E-20 (nozzle XXXC)"` so users see the action fire; skip path (nozzle below `min_extrude_temp`) emits a corresponding skip message
- New `_MELT_RETRACT_ON_CANCEL` macro mirrors the same retract on print cancel
- `_CLIENT_VARIABLE` macro registers `_MELT_RETRACT_ON_CANCEL` as Fluidd's `user_cancel_macro` hook so cancel-from-pause fires the retract
- Reduces dock-ooze residue and lowers refill-on-next-print burden

### Babystep capture via SAVE_TOOL_Z_OFFSET wrapper
- New `[gcode_macro SET_GCODE_OFFSET]` wraps Klipper's stock `SET_GCODE_OFFSET`
- On a babystep `Z_ADJUST`, calls `SAVE_TOOL_Z_OFFSET` to stage the active tool's `tN_z_offset` immediately
- Stage survives print complete / cancel / soft-error; lost only on hard klippy shutdown (then `SAVE_CONFIG` before risky prints)
- Toolchange and homing `Z_ADJUST` calls pass through untouched

### max_extrude_cross_section bumped
- `5.0 → 50.0` (in `[extruder]`) to accommodate slicer-emitted purge moves that exceed the default 4×nozzle² limit (would otherwise error mid-print on the first prime line)
- > ⚠️ **Later found to be a misdiagnosis and reverted to `4.0` on 2026-08-16.** The offending moves were `START_PRINT`'s own prime line, not the slicer's. Measured slicer output peaks at 0.501 mm², below Klipper's own 0.64 default

---

## Upgrading from an earlier version

The install **procedure** itself has not changed (USB BBF flash, MCU build, Python module deploy are all the same). However existing users updating to this version need to take these steps:

### 1. Update Python modules
Re-run the install script's Python deploy step, OR manually copy:
```bash
cp klippy/puppy_bootloader.py /home/pi/klipper/klippy/extras/puppy_bootloader.py
sudo systemctl restart klipper
```

### 2. Copy the new macros into your existing `printer.cfg`
(Skip this step if you're replacing your `printer.cfg` wholesale with the new template — but back up your `SAVE_CONFIG` block first, it contains your calibration!)

From the new `config/printer.cfg`, copy these blocks into your local printer.cfg:
- **`[gcode_macro SET_GCODE_OFFSET]`** — babystep capture (wraps Klipper's stock `SET_GCODE_OFFSET` and stages `tN_z_offset` on `Z_ADJUST`)
- **`[gcode_macro _CLIENT_VARIABLE]`** — Fluidd cancel-macro hook (registers the cancel-retract)
- **`[gcode_macro _MELT_RETRACT_ON_CANCEL]`** — cancel-path deep retract
- **`[gcode_macro END_PRINT]`** — REPLACE your existing END_PRINT block with the new version (adds hot-guarded deep retract + RESPOND messages)

### 3. Bump `max_extrude_cross_section`
> ⚠️ **SUPERSEDED by the 2026-08-16 release — do not follow this step.** Set
> `4.0`, not `50.0`. The reasoning below turned out to be wrong: the moves
> tripping the guard were `START_PRINT`'s own over-extruding prime line, not the
> slicer's. See [step 7 of the 2026-08-16 upgrade notes](#upgrading-to-2026-08-16-from-an-earlier-version).
> Kept here as a record of what this release said at the time.

In your `[extruder]` block, change `max_extrude_cross_section: 5.0` → `max_extrude_cross_section: 50.0`.
Required if your slicer emits purge moves wider than 4× nozzle area (most modern slicers do for prime lines). No reason not to update.

### 4. Restart klipper
```bash
sudo systemctl restart klipper
```
Or `RESTART` from the gcode console. Verify klippy comes back to "Ready" state with no config errors.

---

## Troubleshooting recipe: occasional hard X/Y home tap → missed tool pick

If you see your X or Y axis occasionally do a "hard tap" at homing (sometimes skipping a step), and that misalignment causes a downstream tool-pick failure ("Tool not detected as picked after wiggle"), the following values were validated on the developer's XL as a starting point you can try:

- `[tmc2130 stepper_x]` and `[tmc2130 stepper_y]`:
  - `homing_speed: 55` (default is 52)
  - `second_homing_speed: 55` (default is 52)
  - `driver_SGT: 0` (default is 1)
- `[homing_override]` macro: change `{% set HOME_CUR = 0.750 %}` → `{% set HOME_CUR = 0.70 %}`

**Rationale:** Higher `homing_speed` puts TMC2130 StallGuard back inside its velocity window where the trigger is more decisive. Lower `HOME_CUR` softens the impact at trip.

**These values are per-printer.** StallGuard sensitivity depends on mechanical variance between XLs (belt tension, frame stiffness, motor batch tolerances, even dock magnet strength). The above is a known-good starting point — your printer's sweet spot may differ. If `0.70` is too low and you start missing home detection entirely, step up by 0.02 at a time. If `55` mm/s feels too fast and causes overshoot, try 54. Do not adopt these values unless you're already experiencing the hard-tap problem.

---

# Changelog

All notable changes to KlipperXL are documented here.

---

## 2026-04-20

### LED Stroboscope for belt tension / VFA visualization
- New `[strobe_test]` module + MCU-side `neopixel_spi.c` — strobes the side LED strip white channel at configurable frequency using TIM13 autonomous timer (no host involvement during strobe)
- New commands:
  - `STROBE_START FREQ=75` — default 75 Hz, 14% duty
  - `STROBE_START FREQ=90 DUTY=35` — custom frequency (0-255 Hz) and duty (0-255)
  - `STROBE_STOP` — stop strobe
- Prusa reference range: 60-130 Hz, 13.7% duty (35/255) — matches stock XL belt tension tool
- Implementation detail: WS2812 data pin (PG14) is shared with SPI6 display. MCU atomically switches pin AF mode → GPIO output and back via PE9 mux, avoiding SPI race conditions
- Config:
  ```
  [strobe_test]
  data_pin: PG14
  mux_pin: PE9
  ```
- New files: `klippy/extras/strobe_test.py`, `src/neopixel_spi.c`; `src/Makefile` adds `neopixel_spi.c` alongside `neopixel.c`
- Requires MCU firmware rebuild + flash (bundled in this release)
- Added helper macros `STROBE_BELT` / `STROBE_OFF` in `print_macros.cfg` — button-friendly wrappers that stop running LED effects on strobe start and restore `effect_idle` on strobe stop
- MCU-side fix: `command_neopixel_spi_strobe` with freq=0 now restores PG14 to GPIO output mode (MODER=01) and sets the PE9 mux HIGH after the final OFF frame, so the standard Klipper neopixel driver can drive the LED strip immediately after strobe stops (previously required a FIRMWARE_RESTART to recover the LEDs)
- Install script (`INSTALL_ON_PI.sh`) now deploys both files and patches `src/Makefile` to build `neopixel_spi.c` automatically

---

## 2026-04-17

### Install guide start G-code fix
- Added `TOOL=[initial_extruder]` to the OrcaSlicer Machine Start G-code example (Section 9.2)
- Without this parameter, `START_PRINT` always defaulted to `TOOL=0` regardless of which tool the slicer assigned — caused prints to use T0 even when another tool was selected
- The `KlipperXL.json` and `KlipperXL_profile.ini` profiles already included `TOOL=[initial_extruder]` — only the manually-pasted install guide line was missing it

### Time Lapse G-code section added
- New "Time Lapse G-code" subsection under 9.3 with `TIMELAPSE_TAKE_FRAME` — pairs with moonraker-timelapse installs

### Between Objects G-code heading clarified
- Heading now notes that OrcaSlicer labels this field "Printing by object G-code" and it is only emitted when Print Sequence = By Object

---

## 2026-04-15

### PCA9557 commands renamed to IOEXP (fixes [#11](https://github.com/racoutlaw/KlipperXL/issues/11))
- Renamed `PCA9557_RELEASE_DWARFS`, `PCA9557_RESET_DWARFS`, `PCA9557_STATUS`, and `PCA9557_SET_PIN` to `IOEXP_*` counterparts
- Klipper's gcode parser strips digits from command names, so `PCA9557_STATUS` was being dispatched as unknown command `PCA9557` and was never callable from the console
- Added `ENCLOSURE_FAN_POWER_ON` / `ENCLOSURE_FAN_POWER_OFF` user-facing commands that toggle PCA9557 pin 6 (12V rail to the enclosure fan header) without requiring users to know pin numbers
- Replaced cached-output-state `_set_pin()` with read-modify-write on the hardware register — the PCA9557 is shared with modbus_stm32f4.c firmware and puppy_bootloader, so cached state could go stale and a naive write could clobber Dwarf reset pins

### Dead modbus I2C scaffolding removed (fixes [#16](https://github.com/racoutlaw/KlipperXL/issues/16))
- Removed 144 lines of unused bit-banged I2C code from `src/modbus_stm32f4.c` — had been triggering `-Wunused-function` warnings since the initial KlipperXL commit
- Functions removed: `i2c_delay`, `i2c_sda_high/low/read`, `i2c_scl_high/low`, `i2c_init`, `i2c_start`, `i2c_stop`, `i2c_write_byte`, `pca9557_write`, `pca9557_release_all`, `pca9557_reset_all`, `pca9557_raw_write`
- Replaced during initial development by hardware I2C (`hw_i2c_init`, `hw_i2c_write`) — old functions were never called
- Verified zero warnings after cleanup; resulting `klipper.bin` is functionally equivalent (removed code was never executed)

---

## 2026-04-14

### Force-flash button sequence documented
- Section 6.2 now explains how to trigger the Prusa bootloader's firmware-update menu: press the selector knob on power-up, or reset + double-press the knob to force the update menu
- Credit @Ro3Deee ([#13](https://github.com/racoutlaw/KlipperXL/issues/13)) for pointing out that some users couldn't get the bootloader to see `klipper.bbf` without the button sequence

### USB BBF is now the default flash method
- Restructured `INSTALLATION_GUIDE.md` to make USB drive flashing the primary path (Section 6)
- DFU flashing moved to Section 12 as an advanced / recovery-only method
- Rationale: USB BBF requires no opening the printer, no BOOT0 jumper, preserves the Prusa bootloader, and future updates are drag-and-drop to a USB stick
- Section 3.4 now instructs users to set bootloader offset to **128KiB with STM32 bootloader (0x08020200)** by default
- New Section 3.6: packaging the firmware as `.bbf` with `pack_fw.py`
- Section 1 (Prerequisites) now lists the FAT32 USB drive and broken-appendix requirement up front
- Troubleshooting updated with USB BBF-first error guidance
- Thanks to @Ro3Deee for raising the issue

---

## 2026-04-05

### Build & Install Fixes
- Fixed missing `build-essential` dependency that caused "cpp: No such file or directory" error during firmware build
- Install script now checks for `cpp` before building and tells you exactly what to install
- Fixed install script path bug that couldn't find source files when run from the scripts directory
- Guide now uses `git clone` instead of referencing a tarball package that was never published
- Guide uses `make menuconfig` instead of a pre-built .config file that was incompatible with current Klipper versions (caused "Multiple definitions for command 'identify'" error)
- All commands now run directly on the Pi — no separate build computer needed
- Added `tool_offsets.py` to the Python module deployment (was missing)
- Fixed section order: Python modules and config files deploy before MCU flash so you can prep the Pi without the printer connected
- Added note that KIAUH already clones Klipper (no duplicate clone step)
- Added section for fixing config includes (Mainsail vs Fluidd, LED effects)

### Side LED Strip Fix
- Corrected LED configuration from `chain_count: 1` / `color_order: RGBW` to `chain_count: 2` / `color_order: GRB`
- Prusa XL uses two daisy-chained WS2812 drivers per strip: Driver 1 handles RGB color, Driver 2 handles white on its green channel
- Confirmed from Prusa firmware source code

### USB Drive Firmware Flashing (New)
- Added advanced guide for flashing KlipperXL via USB drive instead of DFU
- Preserves the Prusa bootloader — no BOOT0 jumper needed for future updates
- Klipper compiled at 0x08020200 offset, packaged as .bbf using Prusa's pack_fw.py tool
- Bootloader progress bar stops at ~50% when Klipper takes over (normal — Klipper doesn't drive the display, just restart the Klipper service)
- Requires broken appendix (safety seal) to bypass signature verification
- Included pack_fw.py in the repo for packaging

### Recovery & Stock Restore
- Complete recovery instructions for both flash methods
- With bootloader preserved: just put stock Prusa .bbf on USB drive and power cycle
- Without bootloader: DFU flash bootloader first, then stock firmware via USB
- Included bootloader-xl-2.5.0.bin and verified stock XL_firmware_6.4.0.bbf in the recovery directory
- Emergency DFU noboot recovery option as last resort

### Dirty State Fix
- Added `tool_offsets.py` to the git exclude list so Klipper update manager stays clean

All changes tested with a complete fresh install from SD card flash through DWARF_STATUS confirmation.
