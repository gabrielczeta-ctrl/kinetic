KINETIC BETA 1.0 - physical combat & locomotion for Morrowind
=============================================================

Bodies and weapons are physical: you swing the weapon with the mouse, blows
land where they hit and push what they hit, bodies stumble, step, fall and
get up. NPCs fight by the same rules.

KINETIC is a modified OpenMW (free software, GPL-3.0). It is not an official
OpenMW release and is not endorsed by the OpenMW project. It contains no
Morrowind game data: you need your own copy of the game.

Requirements
- Windows 10/11, 64-bit.
- Morrowind (GOTY recommended): the "Data Files" folder with Morrowind.esm.
  Tribunal and Bloodmoon are used when present.

Start
- Already play OpenMW? Run KINETIC.cmd (keeps saves and settings separate in
  config\ and userdata\) or run openmw.exe directly (exact normal OpenMW: uses
  Documents\My Games\OpenMW\ for mods, settings, and saves).
- First time without OpenMW? Run KINETIC.cmd. It finds your Morrowind "Data Files"
  folder automatically (or asks once and remembers it in morrowind-data.txt).
- Saves: KINETIC is built on a newer OpenMW (0.52 development) than the
  current release (0.51). Saves from 0.51 load in KINETIC; saves made in
  KINETIC do not load in 0.51. Using KINETIC.cmd keeps 0.52 saves in userdata\
  so they never mix with your 0.50/0.51 saves.

Controls
- Left click: attack (a full physical swing). Hold the left button and move
  the mouse: the swing winds up from the way you moved and steers the
  weapon; a fast stroke is a committed swing. While the button is held the
  mouse never turns the view. Keep holding and drag away again to chain the
  next cut at once (chop, hack, slash).
- Moving into a cut winds it up faster and puts your weight behind it: a
  running or jumping blow pushes harder and cuts deeper.
- Spear and staff: with a spear, hold the button to bring the point forward
  (a click thrusts cleanly; drag to sweep or chop). A quarterstaff clicks
  into fast two-handed chops/sweeps that control range and drain fatigue.
- Right button: hold = guard (the block steers to meet the blade), tap =
  parry (a short flick picks its side), double click = shove. With a shield
  the shield arm blocks (bolts and arrows too) and the double click is a
  shield bash.
- Left Alt with A, D or S: a side-step. Tapped twice, or while running
  forward: a roll (it costs twice the fatigue).
- Hold X: the left button kicks with the left leg, the right button with the
  right. A foe a step away is stepped up to; out of breath the kick is weak.
- Bare fists: left button = left fist, right button = right fist. Both
  together: hold = guard, tap = parry, tap twice = shove.
- Footwork: a cut, a punch or a parry with a direction held takes a short step
  that way. Skilled opponents do it too.
- Jump: tap E for a normal jump at your full Acrobatics or Jump-spell height;
  hold Ctrl + E for a controlled small hop.
- Magic: a bolt leaves the casting hand toward the crosshair and pushes
  what it hits. A touch spell arms your palm for two seconds: touch the
  target with it. A hard blow while you wind up spoils the cast.
- Combos: a cut that winds up where the last one ended comes faster and
  cheaper; a click right after a parry you won is a quick riposte. Daggers
  thrust almost as fast as you can click.
- Bare fists: the left button is your left hand, the right button your right
  hand. Tap for a jab or a straight; hold, drag and let go for a power punch
  from the way you dragged. Hold C or the middle button for a tight forearm
  guard, and tap it right before impact to palm-parry blades or creature lunges.
- The brass diamond at the centre is your aim; its bar refills when you can
  attack again.
- Your weapon skill, Strength, Agility and fatigue decide how steady the blade
  is, how hard a blow lands and how well you keep your feet, as in vanilla.
  A staggering blow can knock a body down by Morrowind's own knockdown odds
  (Options: Knockdowns - Vanilla, Rare or Off). A heavy blow to someone almost
  out of fatigue can knock them out at any setting.

The arena
- Run KINETIC-Arena.cmd to jump straight into the Velothi Colosseum Duel Arena
  with the F8 command menu open (switch stages between the Colosseum, Proving
  Ground, Vivec Temple Plaza under Baar Dau, Shrine of Azura, Ghostgate, Tel
  Vos, Dagoth Ur Rim, Bal Fell Ruins, and Dagon Fel Ridge; pick fighters,
  races, factions, creatures, loadouts, magic rules, and live tuning).
- The arena launcher never touches your normal saves (the Arena addon is kept
  opt-in so ordinary playthrough saves stay completely clean; set
  OPENMW_KINETIC_AUTO_ARENA=1 if you also want the Options > Scripts > KINETIC
  Duel Arena travel button inside a regular playthrough).

Mods
- Mods work identically to normal OpenMW: KINETIC reads your standard
  Documents\My Games\OpenMW\openmw.cfg natively, with full support for
  unlimited mods, data=, data-local=, fallback-archive=, content=,
  groundcover=, fallback=, encoding=, and chained config= folders.
- openmw-launcher.exe in this folder is OpenMW's own launcher: add mod folders
  under Data Files > Data Directories, tick their files, press Launch KINETIC.
  It uses the same saves and settings as KINETIC.cmd (userdata\ and config\).
  Its KINETIC page starts the Duel Arena and opens the log and the saves.
- OpenMW Launcher, Mod Organizer 2 (MO2), MOMW/umo, and Portmod all work
  out of the box. You can point MO2 or OpenMW Launcher straight at KINETIC's
  openmw.exe: KINETIC's ragdoll physics, settings, and scripts activate
  automatically with no launcher wrapper or environment variables needed.
- Want a separate KINETIC-only mod list without editing your normal OpenMW
  setup? Create config\openmw.cfg inside this folder (put "replace=config" or
  "replace=content" at the top to ignore Documents\My Games\OpenMW\openmw.cfg).
- Mods that replace melee attack/block/combat AI or physics may conflict with
  KINETIC; Mercy: Combat AI Overhaul is supported automatically for melee.

Options
- In game: Options > Scripts > KINETIC. Changes apply at the next start.
- Everything else: ragdoll\ragdoll.cfg (one "NAME = value" per line). The
  options page wins over that file; an environment variable wins over both.

- Stable camera (Options > Scripts > KINETIC): a view that glides with you
  instead of shaking with the body. Try it if you get motion sick.

What is included in Beta 1.0
- Full physical locomotion: leg-driven walking, high-speed sprinting, stair
  climbing & descent, athletic uphill running, free-hand steep cliff scrambling,
  physical swimming & shore wading, hurdle jumps, dodges, and Agility/Acrobatics-
  scaled combat rolls.
- Physical melee & ranged combat: 1H/2H blades, greatswords, heavy battleaxes &
  warhammers, spears & staves, grounded free-look boxing/claws, blade binds,
  active parries, shield bashes, shoves, kicks, arrow/bolt impacts, localized
  cuts/stabs/blunt bruises & armor dents, and spell knockback across humanoids
  and Morrowind/Tribunal/Bloodmoon creatures.
- Custom creature & Tamriel Rebuilt / Project Tamriel support: ships with a
  data-driven creature combat profile loader (`ragdoll\creatures\tamriel_data.cfg`
  plus `_custom_template.cfg.example` and VFS mod overrides).
- Lean logging by default: config\openmw.log records discrete combat and fall
  events cleanly without high-frequency ticker bloat (enable "Verbose physics
  telemetry" in Options > Scripts > KINETIC for deep physics diagnostics).

Licences: LICENSE.txt (GPL-3.0), THIRD-PARTY-NOTICES.txt. Source: SOURCE.txt.
