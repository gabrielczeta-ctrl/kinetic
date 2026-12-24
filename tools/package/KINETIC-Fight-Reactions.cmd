@echo off
setlocal EnableExtensions
rem KINETIC fight with the new hit-reaction rules on: the same start as
rem KINETIC-Fight.cmd. These rules are built but off by default (11-25) until
rem they have been judged on the bench's frame strips and in play.
rem   RXN2_ARMS_TIER=1: no hands-to-face on a light head blow (it needs a
rem   stagger); a stagger's arms-out follows the steps taken: the arm away from
rem   the fall from the first step, the other arm only from a second step.
rem   RXN2_POISE_DEBT=1,0.5: a blow landing during a reaction does not restart its
rem   stagger. It adds to a debt, and enough debt raises the reaction one
rem   level (a flinch becomes a stagger, a stagger gets more steps, a stagger
rem   out of steps goes down). 0.5 is the debt's decay a second, as the engine's
rem   default (both fields given: "1" alone logged a tuning warning).
rem   REACTION_V2_TUNE=,0.275: the reflex trunk fold at half (0.55 is the
rem   default), so a light body blow folds him forward less.
rem   RXN2_PELVIS_HOLD=1.2: while a hit has weakened the hold on the body, the
rem   motor that keeps the pelvis level gets up to twice its limit, so a solid
rem   body blow no longer tips the pelvis and throws the hips back; the chest
rem   goes back with the blow instead.
rem   RXN2_STEP_NEED=20,60: a stagger's first step is as before; a second or
rem   later step is not taken while the balance point is within 20 units of
rem   the feet and the body is slower than 60 units a second, and the stagger
rem   then ends as balanced.
rem   RXN2_GUARD_FLING=0.8: a blocked blow flings the struck arm (the shield
rem   arm) only a fifth as far as a body hit, so it no longer swings out.
rem   RXN2_GUARD_PUSH=0.5,0.5: a held block pushes the body half as hard; a
rem   beaten guard is pushed half-way round toward the defender's right.
rem   RXN2_GUARD_TIER=2,1: a beaten guard reacts as hard as the push was (a
rem   light one is a flinch and one step, not a full stagger); a held block
rem   takes at most one step.
rem   RXN2_NO_STUMBLE_WALK=1: while a stagger steps his feet, the game no
rem   longer also walks him in the push direction (the walk clip and capsule).
rem   SOFT_ROOT_ARM_FORCE_TO_CHEST=1: the balance force no longer lifts the
rem   arms; calm NPCs' arms hang instead of sticking out in a "T".
rem Guard movement (11-25 video review, docs/ragdoll/GUARD-MOVEMENT-SWITCHES.md):
rem   DUEL_PATH_NEAR=200,1.5,1.0,64,0.5: within 200 units, with room to step at the
rem   target, a guard no longer turns away to follow a long navmesh detour; a
rem   path it does take is kept 1.5 s and a new detour waits 1 s after the duel
rem   resumes, and a height or blocked path starts only 64 units past the
rem   96-unit near line and once the height difference has lasted 0.5 s (a
rem   kerb for a moment no longer counts; it flipped duel/path every second).
rem   RXN2_HOLD_CAPSULE=1,0,0,1: while a fighting NPC's stagger steps its
rem   feet the AI does not move it and its capsule follows the stepping feet;
rem   the stagger's arms spread by how hard the blow was. (Its gap and flinch
rem   fields stay 0: in testing they made guards give up and fall.)
rem   LEGS_LEAD_COMBAT=1,0.6,280,60,30,1,1.5: a fighting NPC's legs lead (the feet
rem   push the body; the capsule follows) through a touch, at a run, over
rem   kerbs and paving bob, on slopes to 30 degrees and while its balance
rem   reads "bracing" (the slope taken under the gentler foot), so it walks
rem   instead of gliding; not in the 1.5 s after a stagger, while it settles.
rem   COMBAT_GROUNDING=1,0.3,-200,24: a fighting NPC's kerb or canal-edge drop
rem   is no ledge jump (no leap pose) unless it falls 0.3 s faster than 200
rem   u/s; with the capsule on the ground and no foot down, the feet reach
rem   down 24 units and the body is not held up.
rem Magic (11-26, docs/ragdoll/MAGIC-DESIGN.md, the five answers of 11-25):
rem   SPELL_BLOW=120: a harmful spell that lands is a blow. Fire pushes, frost
rem   half as hard, shock barely but slackens the arms and head for a moment,
rem   damage/drain/poison a small fold. Fire and frost at most a stagger,
rem   shock and harm at most a flinch; an area burst pushes out from its
rem   centre, weaker toward its edge.
rem   SPELL_HAND=1: a bolt leaves the casting hand toward the point under the
rem   crosshair; a hand knocked off its pose throws the aim.
rem   SPELL_SPOIL=2: a blow that needs more than about one step, or a fall,
rem   during the cast's wind-up spoils it (failure sound; the magicka is gone).
rem   SPELL_DOWN=1: no casting while falling, lying or getting up.
rem   SPELL_TOUCH=20: a touch spell lands only if a palm comes within 20 units
rem   of the target's body at the release.
rem   SPELL_SHIELD=1: a bolt that passes a raised shield bursts on it: a push
rem   on the shield arm (at most a flinch); the spell's effects still land.
rem The game's log is kept: after the game exits config\openmw.log is copied
rem to config\logs\openmw_YYYYMMDD_HHMMSS.log (the next start overwrites it).
rem This launcher is for looking at them; a play value belongs in the engine's
rem play defaults, not here.
set "OPENMW_RAGDOLL_RXN2_STEP_NEED=20,60"
set "OPENMW_RAGDOLL_RXN2_PELVIS_HOLD=1.2"
set "OPENMW_RAGDOLL_RXN2_ARMS_TIER=1"
set "OPENMW_RAGDOLL_RXN2_POISE_DEBT=1,0.5"
set "OPENMW_RAGDOLL_REACTION_V2_TUNE=,0.275"
set "OPENMW_RAGDOLL_RXN2_GUARD_FLING=0.8"
set "OPENMW_RAGDOLL_RXN2_GUARD_PUSH=0.5,0.5"
set "OPENMW_RAGDOLL_RXN2_GUARD_TIER=2,1"
set "OPENMW_RAGDOLL_RXN2_NO_STUMBLE_WALK=1"
set "OPENMW_RAGDOLL_SOFT_ROOT_ARM_FORCE_TO_CHEST=1"
set "OPENMW_RAGDOLL_DUEL_PATH_NEAR=200,1.5,1.0,64,0.5"
set "OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE=1,0,0,1"
set "OPENMW_RAGDOLL_LEGS_LEAD_COMBAT=1,0.6,280,60,30,1,1.5"
set "OPENMW_RAGDOLL_COMBAT_GROUNDING=1,0.3,-200,24"
set "OPENMW_RAGDOLL_SPELL_BLOW=120"
set "OPENMW_RAGDOLL_SPELL_HAND=1"
set "OPENMW_RAGDOLL_SPELL_SPOIL=2"
set "OPENMW_RAGDOLL_SPELL_DOWN=1"
set "OPENMW_RAGDOLL_SPELL_TOUCH=20"
set "OPENMW_RAGDOLL_SPELL_SHIELD=1"
call "%~dp0KINETIC-Fight.cmd" %*
set "KINETIC_EXIT=%ERRORLEVEL%"
if exist "%~dp0config\openmw.log" (
    if not exist "%~dp0config\logs" mkdir "%~dp0config\logs"
    for /f %%t in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd_HHmmss"') do copy /y "%~dp0config\openmw.log" "%~dp0config\logs\openmw_%%t.log" >nul
)
exit /b %KINETIC_EXIT%
