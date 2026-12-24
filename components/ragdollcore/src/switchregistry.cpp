#include <ragdollcore/switchregistry.hpp>

#include <ragdollcore/playdefaults.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        // Sorted by name. Add a switch here when new code first reads it.
        constexpr SwitchSpec sSwitches[] = {
            // Duel aggression (user 11-07 after the level-matched Skaal duel - 23
            // attacks in 105 s, 5 landed, 4 of 23 chained: "make them chain
            // attacks, step out less and also if the player is charging at them
            // make them be able to attack while walking back, or try to attack
            // when staggered"). DuelPressSettings, dueltactics.hpp.
            { "OPENMW_RAGDOLL_ARMABS_TRACE", SwitchKind::Debug, SwitchArea::Reaction, "", 0.0f, 1.0f,
                "set: once a second for every powered actor, each arm's absolute elevation above the horizontal "
                "(physics, motor target, render) and its owner, shield, stagger plan (RAGDOLL_ARMABS); never "
                "changes behaviour",
                "" },
            { "OPENMW_RAGDOLL_ARM_SELF_NOCOLLIDE", SwitchKind::Debug, SwitchArea::Reaction, "0", 0.0f, 2.0f,
                "test only (round 4 shield arm): 1 = an arm body (upper arm, forearm, hand, shield) collides with "
                "none of its actor's other bodies; 2 = nor with the actor's own capsule; 0 = as today",
                "" },
            { "OPENMW_RAGDOLL_ASK_SLEW", SwitchKind::Experiment, SwitchArea::Legs, "0,0", 0.0f, 5000.0f,
                "NPC, player (u/s^2): the asked horizontal velocity that drives the legs' push, the root lead and "
                "the gait changes at most this fast; a stun or stagger still zeroes it at once. Council of 18 Dec "
                "('the body is carried ahead and the steps catch up'): the AI's request jumps at once and the "
                "push follows it at 20/s up to 1.45 g. 0 = no limit, as before",
                "the user's eye; SHIELD-03 and THREAT-01: catch steps with no blow, falls, blows landed, closing in" },
            // The stepping council of 17 December (a blow was answered with 5-7 small quick catch steps,
            // often by one foot): BAL3_ALT_FOOT, BAL3_SETTLE and BAL3_STEP_SHAPE (balancecontroller.hpp).
            { "OPENMW_RAGDOLL_BAL3_ALT_FOOT", SwitchKind::Experiment, SwitchArea::Legs, "0.7,0,20", 0.0f, 40.0f,
                "seconds, load share, gather width (u): from stage 3 a foot whose capture step would land crossed is barred while "
                "the other foot's would not, whatever the cost (an enemy stepped its left foot three times "
                "running, log steps 45-47). With this, when the uncrossed foot landed the last step less than "
                "`seconds` ago or carries more than `load share` of the weight, the crossed foot is not barred "
                "and lands on its own side (no crossover); after a step of the uncrossed foot the next is the "
                "other foot's unless it does not touch the ground, its path is blocked or its own-side landing "
                "is under 8 u away or ends less than 6 u nearer the fall than the foot stands (18 Dec: without "
                "that it stepped away from the fall; the load share is 0 = off by default, measured: on, one "
                "foot repeated 3-4 times); when the turn is refused for its gain or its length the foot is tried once "
                "more as a gathering step: `gather width` on its own side of the other foot, without the "
                "asked-movement lead, 12 u or more, kept while it swings (duel film of 18 Dec, 0:38: the loaded foot hopped; "
                "gather width 0 = off; 20 since the tester measured 16 leaving twice as many landings under 14 u apart) (RAGDOLL_BAL3 event=step: step_crossed=, wrong_side=, alt=, alt_refused= "
                "1 near foot neither stepped nor loaded, 2 crossed, 3 blocked, 4 too short, 5 no nearer the "
                "fall, alt_gain=, gather=, gate=, disturbed=); 0 = the bar as before",
                "the user's verdict in play (falls and crossed-leg stalls must not rise); "
                "RagdollCoreBalanceController" },
            { "OPENMW_RAGDOLL_BAL3_EPISODE_GATE", SwitchKind::Experiment, SwitchArea::Legs, "60,0.4,1", 0.0f, 400.0f,
                "asked speed (u/s), quiet seconds, push: for 3 s after a blow of dv 25 or more an NPC's own "
                "walking push passed the slow-shove gate as a shove, and the leg push is held while any "
                "balance reaction runs (film of 20 Dec 14:06, 0:59-1:03: an enemy asking 260 u/s made 30-100 "
                "on eleven catch steps; 21.6 s of 73.8 s in a reaction, about half begun by no blow). With "
                "`asked` above 0, an NPC asking that speed or more, `quiet` seconds after the blow, is no "
                "longer counted as disturbed by the episode alone (hit stun, a stagger plan and a body "
                "faster than asked still count; the severe-lean gate is untouched); push 1 = such an NPC's "
                "leg push stays on in a reaction no blow began (RAGDOLL_BAL3 event=step: gate=, "
                "disturbed=episode_waived); on since 20 Dec after ten short runs (enemy catch steps a minute, off "
                "to on: SHIELD-03 84 to 73, slow-shove steps 12 to 5; CHAOS-04 50 to 32; CHAOS-02 33 to 54; enemy "
                "falls 7 to 1); asked 0 = as before",
                "falls and catch steps on SHIELD-03, THREAT-01, CHAOS-02, CHAOS-04 (six runs each way); the "
                "user's eye on enemies walking after a blow; RagdollCoreBalanceController" },
            // Balance V3 stage 7, the player's step numbers (build\overnight\balance-v3\STAGE7-PLAN.md).
            { "OPENMW_RAGDOLL_BAL3_PLAYER_TUNE", SwitchKind::Tunable, SwitchArea::Legs, "", 0.0f, 400.0f,
                "at OPENMW_RAGDOLL_BALANCE_V3>=7, the player's copy of OPENMW_RAGDOLL_BAL3_TUNE (same fields, plus "
                "24 min_reaction, 25 idle_repair); empty fields keep the player's defaults: reaction_max 1.5, "
                "end_hold 0.1, settle_speed 30 (past his request), repair_gap 3, repair_delay 0.5, swing 0.22-0.35, "
                "idle_repair 0.5 (no balance or repair step at rest until he has been idle that long), "
                "min_reaction 0.3 (asking to move, a reaction with no capture step ends then), the rest as BAL3_TUNE's "
                "defaults",
                "his own movement: getting hit while walking and while standing" },
            { "OPENMW_RAGDOLL_BAL3_RELEASE_BRAKE", SwitchKind::Tunable, SwitchArea::Legs, "1200", 0.0f, 5000.0f,
                "u/s^2: the asked velocity taken out of the capture point shrinks no faster than this when "
                "the keys (or an NPC's AI) let go; the keys' own ramp is about 0.2 s, a 520 u/s body needs "
                "twice that; and the give-up clock (cannot capture -> fall) runs only after that. Turns and "
                "reversals at speed pass at once. 0 = as before. Found by the "
                "CHAOS-04 test: the player fell upright (bal3_cannot_capture, up 0.99) after letting go at a sprint",
                "CHAOS-04: player falls with cause bal3_cannot_capture; THREAT-01 falls" },
            { "OPENMW_RAGDOLL_BAL3_SETTLE", SwitchKind::Experiment, SwitchArea::Legs, "0.20,-16,100", -100.0f, 400.0f,
                "seconds, margin (u), speed (u/s): the settle beat - within `seconds` of the last landing a new "
                "catch or repair step of the balance controller starts only when the capture margin is under "
                "`margin` (negative = outside the feet), the centre of mass is faster than `speed`, the "
                "controller cannot capture, or a new stagger began since that landing (before: any step 0.03 s "
                "after a landing; that floor stays); and the small-step filter widens from a body under 18 u/s, "
                "a step under 10 u and a margin above -10 u to 35, 30 and -14 (RAGDOLL_BAL3 event=step: "
                "settle_held= physics steps the beat held a wanted step back since the landing); 0 = as before",
                "the user's verdict in play (falls, refalls and long leans must not rise); "
                "RagdollCoreBalanceController" },
            { "OPENMW_RAGDOLL_BAL3_STEP_SHAPE", SwitchKind::Experiment, SwitchArea::Legs, "64,38,48,0.34,0.55", 0.0f,
                200.0f,
                "along, across, from centre of mass (u), swing (s), freeze (swing phase; the limits an ellipse, the "
                "centre of mass taken where it will be at touchdown; 18 Dec, six runs of BITE-01 each: 64 along took "
                "117 steps for 48 blows, 56 took 150 like before, falls 15, 17 and 21 before): the first catch step "
                "after a blow may land up to `along` u from the other foot along the push but `across` u across "
                "it and `from centre of mass` u from the weight (before: 52 u any way, 44 u), swings for at "
                "least `swing` s (the quick-step tuning cut it to 0.16-0.27), and its re-aimed landing passes "
                "the same limits and stops moving once the swing is `freeze` through; every other controller "
                "step's re-aimed landing passes the take-off limits too, 52 u from the other foot and 44 u from "
                "the centre of mass (before: a re-aim had only its slew limit and 34 of 77 landings ended "
                "wider than 52 u) (RAGDOLL_BAL3 event=step: shaped=, limited=); 0 = as before",
                "the user's verdict in play (fewer catch steps per blow without wide splits or more falls); "
                "RagdollCoreBalanceController" },
            // Balance V3's step rule (balancecontroller.hpp): the capture margin, the landing's overshoot,
            // the stance widths, the reach and the costs that pick the foot. Read from stage 1.
            { "OPENMW_RAGDOLL_BAL3_TUNE", SwitchKind::Tunable, SwitchArea::Legs, "", 0.0f, 400.0f,
                "Balance V3 step choice: margin,overshoot,min_width,width,fight_width,reach[,swing_min,swing_max,"
                "path_clear,blocked_cost,loaded_cost,cross_cost,repair_delay,repair_speed] (u, s, u/s; empty "
                "fields keep 5,6,18,24,38,75,0.25,0.4,1.2,60,25,40,0.3,20); only with OPENMW_RAGDOLL_BALANCE_V3>=1; "
                "fields 26-28 (stage 3, 27 Nov, KNEEL.md): give_up_steps,give_up_hold,npc_asked = 1,0.6,1 - cannot "
                "capture gives up only after that many of the reaction's steps landed or after holding that many s "
                "(0 = at once, as before); npc_asked 1 = an NPC's capture point and settle are taken relative to "
                "what its AI asks (0 = its whole velocity, as before); fields 29-42 (movement fixes, 27 Nov, "
                "docs\\ragdoll\\MOVEMENT-TARGET.html): knee_rise,lift_cost,asked_lead,asked_end,max_stance,"
                "still_speed,reaim_remaining,asked_release,give_up_min_hold,feet_hold,trail_lift,back_max,side_max,"
                "npc_run_max,flat_sag_from,flat_sag_full,rest_margin,clip_hold,settle_alternate,gait_alternate,calm_stride = 0.8,2,1,1,50,20,1,0.3,0.15,2,0,130,120,260,6,20,5,0,1,1,0 - a catch rises no quicker than "
                "knee_rise s; a step's cost adds the capture point's distance outside the foot left standing; a "
                "body asked to move lands where it will be and (NPCs too) ends its reaction once it moves as asked; "
                "a stance wider than max_stance u is gathered in (a still one instead of a capture step); re-aims "
                "look over the swing left; a released request fades over asked_release s; giving up after a landed "
                "step needs give_up_min_hold s; planted feet are held at their plant (grip); a foot trail_lift u "
                "behind the weight steps through; from stage 4 a powered NPC is asked at most back_max backwards, "
                "side_max sideways and npc_run_max u/s, and a fighting NPC gets the root's lift back as its pelvis "
                "sags flat_sag_from-flat_sag_full u (on flat ground too); at rest and still a capture step needs the weight "
                "rest_margin u further out; a walk-clip leg is held while the clip's foot moves under clip_hold u/s; "
                "standing settle steps and walking overrun lifts alternate the feet (settle_alternate, gait_alternate); a "
                "calm NPC drawn as the game's animation walks at its own speed (calm_stride); "
                "0 in any field = as before",
                "" },
            // Balance V3 stage 6 (balancecontroller.hpp, root-causes.md part 2 section 6).
            { "OPENMW_RAGDOLL_BAL6_TUNE", SwitchKind::Tunable, SwitchArea::Legs, "", 0.0f, 400.0f,
                "at OPENMW_RAGDOLL_BALANCE_V3>=6, a fighting NPC's stance and footwork: blade_width,blade_length,"
                "blade_slack,shuffle_max,shuffle_look,shuffle_min_step,shuffle_max_step,fight_crouch,fight_knee,"
                "root_ramp (u, u/s, s, degrees; empty fields keep 26,30,12,75,0.35,6,35,4,22,0.5): the bladed stance "
                "(left foot blade_length ahead, blade_width across) that the stance repair and Footfall's settle aim "
                "at, step-and-drag under shuffle_max u/s, the knees bent, and the root's lead ramped to 0 over "
                "root_ramp s while the legs carry the body",
                "the Arena: walking up to fight, the stance between exchanges, lunges" },
            // Balance V3 stage 7, the player's capsule (build\overnight\balance-v3\STAGE7-PLAN.md).
            { "OPENMW_RAGDOLL_BAL7_CAPSULE", SwitchKind::Experiment, SwitchArea::Legs, "1", 0.0f, 2.0f,
                "at OPENMW_RAGDOLL_BALANCE_V3>=7, the player's capsule: 0 = as today (the movement solver moves it "
                "from his keys); 1 = it follows his body (stage 4) while a balance reaction runs or the "
                "controller's step is in the air, then hands back where he stands; 2 = always, as the NPCs' "
                "(starts and stops become the legs' work)",
                "the user's feel of his own starts, stops and getting hit" },
            { "OPENMW_RAGDOLL_BAL7_LEAN_CAPTURE", SwitchKind::Experiment, SwitchArea::Legs, "0", 0.0f, 1.0f,
                "1 = the player's body may take the severe-lean catch step the NPCs take while moving (torso "
                "tilted past about 28 degrees or the ankles far out, and the weight well outside the feet); "
                "0 = never, as before (duel film of 18 Dec, 0:29: the player reversed at 318 u/s with a foot in "
                "the air and fell with no catch step) (RAGDOLL_BAL3 event=step gate=severe_lean)",
                "the user's feel of sprinting, turning and slopes: no step he did not ask for; the moving-player "
                "course" },
            // Balance V3 (26 Nov, build\overnight\bookmarks-1302\root-causes.md part 2): one balance
            // controller from the capture point and the support area, staged. Each stage includes the
            // ones before it; 0 = today's controller, untouched.
            { "OPENMW_RAGDOLL_BALANCE_V3", SwitchKind::Experiment, SwitchArea::Legs, "7", 0.0f, 7.0f,
                "stage of the balance controller: 1 = shadow (the controller estimates and chooses steps and only "
                "logs RAGDOLL_BAL3, plus the trace lines facing/feet/shield box); 2 = one owner per arm per step, "
                "the shield box kept from the rig build, a knockdown takes its catch step then goes down along the "
                "blow; 3 = reaction steps: for NPCs the controller takes every step after a blow and every balance "
                "step at rest (the stagger plan keeps only its posture and clock; STEP_NEED, recovery and give-up "
                "margins, PGC_STUMBLE, the standing/stage/stuck catches, poise debt and the guard step caps stand "
                "aside), landings re-aimed until 70% of the swing and landing on contact, a knockdown roll dips the "
                "reach for 0.5 s, no capture within 3 chained steps falls (RAGDOLL_BAL3 event=step/reaim/"
                "cannot_capture; BAL3_TUNE fields 15-22: chain_steps,reaim_until,settle_speed,end_hold,"
                "dip_strength,dip_time,reaction_max,repair_gap,knockdown_falls = 3,0.7,20,0.2,0.5,0.5,4,1.5,1; a "
                "decided fall gets no upright push until it is recovered (2.5 s at most) and no topple rehold "
                "before 4 s for a knockdown); OPENMW_RAGDOLL_BALANCE_V3_SKIP=3,4 reads those stages as off when a "
                "higher one is set (bench one stage alone); 4-7 = capsule "
                "follows the body, push from the impulse, stance and footwork, the player (a stage above "
                "balancev3.hpp sBalanceV3Built reads as that one); stages stopped on their bench harm lines "
                "(sBalanceV3Stopped: 5 and 6, 27 Nov) read as off unless named in OPENMW_RAGDOLL_BALANCE_V3_TRY "
                "(e.g. 6, to judge the fighting stance by eye); 0 = as today",
                "the user's verdict on each stage in the Arena" },
            // Balance V3 stage 7, the player's capsule follow numbers (capsulefollow.hpp).
            { "OPENMW_RAGDOLL_BODY_RAM", SwitchKind::Tunable, SwitchArea::Reaction, "420,700", 0.0f, 3000.0f,
                "trigger, knock (closing speed, u/s): a body that runs or is thrown into a standing fighter at "
                "`trigger` or more, centres within 62 u, is a blow to the chest (no wound) that staggers it and "
                "carries the whole body along, the rammer taking 0.3 of it back; at `knock` (x1.25 into a raised "
                "guard) the struck fighter goes down (RAGDOLL_RAM); not during a roll, not twice within 0.8 s, "
                "never a fall just after a get-up; 0 = no rule (before: the limbs met as raw contacts and the "
                "root hold cancelled the push)",
                "the user's play decides (12-17: 'being projected into a ragdoll with enough speed pushes it "
                "hard'); RagdollCoreShovePath" },
            { "OPENMW_RAGDOLL_CAPSULE4_PLAYER", SwitchKind::Tunable, SwitchArea::Legs, "", 0.0f, 1000.0f,
                "at OPENMW_RAGDOLL_BALANCE_V3>=7, the player's copy of OPENMW_RAGDOLL_CAPSULE4 (com_weight,"
                "support_reach,follow_cap,smoothing,root_lead,rest_deadband; empty fields keep 0.9,45,400,0,16,2)",
                "" },
            { "OPENMW_RAGDOLL_FIGHT_STANCE", SwitchKind::Tunable, SwitchArea::Legs, "0,0.11,4,22,7.5,28", 0.0f, 90.0f,
                "the commanded fighting stance while standing or shuffling (fades out from 80-115 u/s): the trunk's "
                "forward lean for a fighting NPC (rad) and for the armed player, the NPC's crouch floor (u) and "
                "knee floor (degrees), the player's crouch and knee. 16-18 Dec: 0.16,0.11,10,36,7.5,28 (the look of "
                "those days; set it to get it back). Before 16 Dec: 0.12, 0, 9.5, 34, 4.5, 18. "
                "Council of 18 Dec: with the NPC lean off and the floors at BAL3_TUNE's own 4 and 22, shield-duel "
                "catch steps fell 247 to 158 and 218 to 175, hard-lean steps 44 to 15 and 38 to 9, hips under "
                "56 u 37% to 12%; no change in a moving fight; the player's values were left alone",
                "the user's eye (12-18: crouched body, held leans); SHIELD-03: catch steps with no blow, falls" },
            { "OPENMW_RAGDOLL_FIST_STEP_STEADY", SwitchKind::Tunable, SwitchArea::Weapon, "1", 0.0f, 1.0f,
                "1 = a punch never lunges (K2_FIST_STEP) while its thrower is staggering or stunned from a blow, "
                "and a lunge under way stops when one begins (RAGDOLL_FIST_STEP_HELD). R3 Fists 11-25: in FIST-09 "
                "(04:08) the player, just shoved by the dummy (a flinch), lunged 40 u at a foe 92 u off and fell "
                "(cause=catch). 0 = as before (RagdollCore::fistLungeGap)",
                "FistControlTest; FIST-09's falls; the user's play decides" },
            { "OPENMW_RAGDOLL_FIST_THROUGH", SwitchKind::Tunable, SwitchArea::Weapon, "0.35", 0.0f, 1.0f,
                "share: a left hook or uppercut aims through its line's end, along its last direction, by this share "
                "of its chord, and returns from there (punched through the target). R3 Fists 11-25 (user 11-24: hand "
                "to hand \"a 4/10\"): FIST-13's hooks covered 40-70% of their strike, the hand lagging its command. "
                "Straights, body shots, the wind-up and the guard are untouched; the right fist's hooks run on the "
                "cut wheel and are not changed. RAGDOLL_FIST_PATH per left punch (commanded and physical strike "
                "path). 0 = the line's own end, as before (RagdollCore::fistLinePunchPose)",
                "FistControlTest; FIST-12's left swings; the user's play decides" },
            { "OPENMW_RAGDOLL_FOOTFALL_SIDE_WALK", SwitchKind::Tunable, SwitchArea::Legs, "200,60,76", 0.0f, 200.0f,
                "from,over,travel (22 Dec, refined): from `from` u/s off-axis (smoothly blended over `over` u/s) "
                "fast jog/run strafes transition into speed-scaled crossover strides while walking speeds keep crisp "
                "uncrossed step-and-gather / diagonal strides; straight sideways one cycle covers at most `travel` u "
                "so feet stay under upright hips; 0,0,0 = legacy crossover at 200..260 u/s",
                "the user's verdict in play; RagdollCoreStrideSim.offAxisWalkingKeepsFeetUnderTheHips" },
            { "OPENMW_RAGDOLL_FOOTWORK", SwitchKind::Tunable, SwitchArea::Legs, "1,1", 0.0f, 2.0f,
                "player,enemies (22 Dec, footwork.hpp): the size of the short step that goes with a cut, a punch or "
                "a parry (the player's with a direction held; an enemy's by its skill, Agility, Speed, level, "
                "fatigue and load), the hips' turn at the foe and the second foot's pivot in a side-step "
                "(RAGDOLL_FIGHT_STEP); 0 = none",
                "the user's verdict in play; RagdollCoreFootwork" },
            { "OPENMW_RAGDOLL_FULL_PHYSICAL", SwitchKind::Experiment, SwitchArea::Legs, "1", 0.0f, 1.0f,
                "1 = full physical locomotion prototype: body-led capsule (BAL7_CAPSULE=2) and Newton's-3rd-law "
                "ground-routed leg propulsion for both player and NPCs with zero external pelvis tow while feet "
                "are planted, downward stance-press traction, and lean-into-acceleration; 0 = hybrid Stage 4/7",
                "the Arena F8 menu live toggle and motion_metrics stance drift" },
            { "OPENMW_RAGDOLL_K2_AI_BACK_CUT", SwitchKind::Tunable, SwitchArea::Ai, "0.3,0.9", 0.0f, 1.0f,
                "chance at attack skill 0, at 100: a duelling NPC backing away from a charge (its backpedal, or its "
                "step-out with the foe closing faster than 180 u/s) strikes as the foe comes into reach, leading it by "
                "its strike's time, and keeps walking back through the attack - before, only a fighter with nerve over "
                "0.6 cut a charge off, standing; decided once per charge or step-out; 0,0 = off",
                "settled 2026-11-23: a dial on the options page" },
            { "OPENMW_RAGDOLL_K2_AI_PRESS", SwitchKind::Tunable, SwitchArea::Ai, "0.2,0.6,3", 0.0f, 6.0f,
                "chance at attack skill 0, at 100, attacks in a row: a duelling NPC whose attack is over with the foe "
                "still in reach (+30 u) attacks again at once instead of stepping out, up to that many attacks (fatigue "
                "0.4 and up); the vanilla attack delay is skipped; attacks 1 = off (one attack, then the step-out)",
                "settled 2026-11-23: a dial on the options page" },
            { "OPENMW_RAGDOLL_K2_AI_STAGGER_CUT", SwitchKind::Tunable, SwitchArea::Ai, "0.1,0.6,0.15", 0.0f, 2.0f,
                "chance at attack skill 0, at 100, delay s: a staggered duelling NPC with the foe in reach (+20 u) swings "
                "back after the delay - the reaction's hold on its weapon arm (no new attack while a stagger has it) "
                "lets go for that attack; decided once per stagger; 0,0 = off",
                "settled 2026-11-23: a dial on the options page" },
            { "OPENMW_RAGDOLL_K2_AI_STEP_OUT", SwitchKind::Tunable, SwitchArea::Ai, "0.8", 0.0f, 3.0f,
                "seconds a duelling NPC backs off after its last strike (twice that at most, until it is back at its "
                "hold distance); 0 = the tactics' own 0.6",
                "settled 2026-11-23: a dial on the options page" },
            { "OPENMW_RAGDOLL_K2_ARM_FADE", SwitchKind::Tunable, SwitchArea::Hud, "9,30", 0.0f, 80.0f,
                "first person, units from the wrist: the own arm is solid within the first and takes the body's near fade from "
                "the second on, so forearm and upper arm fade as one instead of ending at the elbow; 0 = each part by itself, as before",
                "" },
            { "OPENMW_RAGDOLL_K2_ARM_LEASH", SwitchKind::Tunable, SwitchArea::Weapon, "0.42,1.0,0.28,1", 0.0f, 4.0f,
                "free, full (blade lengths), floor (share of pace), wind-ups: the player's swing route waits for the arm - "
                "full pace while the real tip is within `free` blade lengths of the commanded tip, down to `floor` "
                "of the pace at `full`, so the real blade follows the planned path through the crosshair instead "
                "of going straight to the cut's end (RAGDOLL_K2_SIGHT; AIM-05, steel longsword, first person, the "
                "backhand click: the real tip wound up 51 degrees left and crossed the middle 20 degrees high at "
                "0 - 103 left, 22 high at 0.6,1.2,0.25 - 109 left, 7 high, as fast, at 0.3,0.8,0.1 - at "
                "0.2,0.5,0.05 half as fast and a dragged stroke stopped short); 0 = the route runs on its clock "
                "(before; play 12-20 with 0: 31 of 37 level cuts missed the crosshair, a left-to-right cut's blade "
                "turned behind the player). Wind-ups: 2 = every wind-up waits (before; play 12-20, \"janky as "
                "hell\": the wait held a hand-over's wind-up at its start while its blend ran out by the clock, and "
                "the blade stood up over the head), 1 = a wind-up from the guard waits, a hand-over's does not, "
                "0 = the wait is the cut's only (AIM-05 12-20, a click's forehand: the real tip began the cut 53 "
                "degrees right at 0, 126 at 1; the backhand 14 left and 104)",
                "the user's play decides; AIM-05, WheelPlannerTest" },
            { "OPENMW_RAGDOLL_K2_ARM_STRAIN", SwitchKind::Tunable, SwitchArea::Weapon, "0.5,1.5,0.2,0.6,0", 0.0f,
                10.0f,
                "per clash, hold s, recover/s, weaken, you: every clash a fighter parries strains its weapon arm by "
                "per clash x the clash's ratio (0.3-1.8), held that long, then eased off; the strained arm is weaker "
                "by weaken x strain (its drive, its guard in the clash table, its return from a knock) and at full "
                "strain it is spent - the guard drops and stays down until the strain is back to half (user 11-07: "
                "\"can we make it so they lose strength in the arm? a couple of clashes should open up their "
                "guard\"); you = the player's share (0 = NPCs only); per clash 0 = off (RagdollCore::ArmStrain)",
                "settled 2026-11-23: a dial on the options page" },
            { "OPENMW_RAGDOLL_K2_BALANCE_SIGIL", SwitchKind::Experiment, SwitchArea::Hud, "0", 0.0f, 1.0f,
                "1 = the balance sigil at the bottom of the screen (user 11-12): a bronze triangle of the three senses "
                "(eye, labyrinth, boot) around the stance seen from above - a moon per foot filled by the weight it "
                "carries, a sun at the centre of mass, a spear to the capture point's star, red once it leaves the "
                "feet (ragdollcore balanceSigil). 0 = no sigil: off since 11-17 after five days in the hub (user: "
                "\"we need to remove the balance graphic triangle from onscreen\"); its options left the KINETIC "
                "page with it. Unit-tested; drawn in the HUD-02 case's screenshots (640x480, one run)",
                "off by the user's play (11-17); kept, not deleted (user: \"Keep it off\")" },
            { "OPENMW_RAGDOLL_K2_BLOW_TRACE", SwitchKind::Debug, SwitchArea::Reaction, "", 0.0f, 1.0f,
                "set: for 3 s after a blow, the struck actor's capsule, pelvis, root target and asked speed "
                "(RAGDOLL_BLOW_TRACK); never changes behaviour",
                "" },
            { "OPENMW_RAGDOLL_K2_CLICK_LEASH", SwitchKind::Tunable, SwitchArea::Weapon, "0.5,1.2,0.4,110", 0.0f, 170.0f,
                "free, full (blade lengths), floor (share of pace), lead (degrees): K2_ARM_LEASH and "
                "K2_SWING_FLOW's lead for a click's swing (user 12-21: \"feels too heavy now it's bordering on "
                "unresponsive\"). AIM-05 first person, steps from a click's start to the blade at the crosshair: "
                "steel longsword 24 with the strokes' values, 16 with these; iron war axe 16 and 12; the aim as near. "
                "Held strokes keep K2_ARM_LEASH: with these a level cut missed by 23 degrees (AIM-07); "
                "0 = a click waits as a stroke does (before)",
                "the user's play decides; AIM-05, WheelPlannerTest" },
            { "OPENMW_RAGDOLL_K2_DEATH_CALM", SwitchKind::Tunable, SwitchArea::Lifecycle, "1", 0.0f, 1.0f,
                "1 = a death adds no push of its own: the body keeps the motion it had, sinks to a knee with the dying clip and "
                "then topples and goes limp; only a serious head, neck or spine wound drops it at once. 0 = the pushes as before",
                "" },
            { "OPENMW_RAGDOLL_K2_EARLY_RUN", SwitchKind::Tunable, SwitchArea::Legs, "1", 0.0f, 1.0f,
                "1 = a body asked to move before it has stood still once takes its standing height from its own skeleton; "
                "0 = it waits for a quiet stand, as before (a run begun inside the first second stayed on its toes)",
                "" },
            { "OPENMW_RAGDOLL_K2_FAST_RUN", SwitchKind::Tunable, SwitchArea::Legs, "620,760", 0.0f, 3000.0f,
                "from, full u/s: fades Footfall's high-speed shaping (cadence, push-off duty and hip-relative swing) "
                "in over this speed band so very fast runs (~750-790 u/s) keep planted feet and centred legs while "
                "360-600 u/s runs stay untouched; 0 = off (only OPENMW_RAGDOLL_FOOTFALL_HIGH_SPEED or speeds past "
                "sHipRelativeRunSpeed)",
                "" },
            { "OPENMW_RAGDOLL_K2_FAST_SPRINT", SwitchKind::Experiment, SwitchArea::Legs, "1", 0.0f, 1.0f,
                "1 = grounded sprinter gait above K2_FAST_RUN's band (620..760 u/s up to ~1350 u/s): short "
                "non-sliding ground stance (<= 90/speed, no pin glide, planted step-hold and sole friction kept), "
                "2.9-3.5 steps/leg/s cadence rising with speed then longer flights (45-60% both feet off), heel-up "
                "high-knee paw-back swing, 4-8 u flight bounce and steady 12-22 deg trunk lean; 0 = previous "
                "K2_FAST_RUN hip-relative glide shaping",
                "beta fast-run film verification" },
            { "OPENMW_RAGDOLL_K2_FAST_SPRINT_TOP", SwitchKind::Tunable, SwitchArea::Legs, "1010", 0.0f, 3000.0f,
                "the fastest asked speed (u/s) K2_FAST_SPRINT's gait takes; above it K2_FAST_RUN's hip-relative glide "
                "runs as before (the sprint fell round bends at 1,109 u/s on 12-17, never at 745-980)",
                "a sprint that holds at 1,109 u/s" },
            { "OPENMW_RAGDOLL_K2_FIGHT_NIGHT", SwitchKind::Experiment, SwitchArea::Weapon, "1", 0.0f, 1.0f,
                "1 = FIST-05, Fight Night's punch control (user 11-07: \"something like fight night fistfighting\"): "
                "with bare fists the player's press is a flick - its release throws the punch its direction picks, "
                "either hand (up-left the jab, up-right the cross, sideways the hook from the other side, down-left "
                "and down-right the uppercuts, down the body shot; crouched, straights go to the body), its length "
                "the power (a haymaker winds up 2.5x, strikes 25% quicker, costs 3x the fatigue); a press without a "
                "drag throws the next straight of the jab-cross alternation. The left fist runs the right's lines "
                "mirrored (fistcontrol). 0 = K2_FISTS' steered drags",
                "the user's play decides" },
            { "OPENMW_RAGDOLL_K2_FIRM_RISE", SwitchKind::Experiment, SwitchArea::Root, "1", 0.0f, 1.0f,
                "1 = no hill pelvis allowance during GettingUp/BlendBack/Fallen unless the torso is up, topple clocks "
                "stay zero while recovery owns the body, and three failed get-ups within 1.5 s with no new blow "
                "rescue the actor to the last firm standing spot (RAGDOLL_RESCUE); 0 = as before",
                "beta awning film verification" },
            { "OPENMW_RAGDOLL_K2_FIST_DRIVE", SwitchKind::Experiment, SwitchArea::Weapon, "9.5,24", 0.0f, 60.0f,
                "Hz, g: a punching fist's drive - the spring that carries the hand to its commanded place, and "
                "its acceleration cap - for as long as the punch lasts (the right fist's wind-up and strike on the "
                "wheel, the left's whole punch, which has no drive and goes on the free arm's motors). The hands' "
                "drive is 4 Hz and 12 g (HSC_DRIVE_HZ, WEAPON_DRIVE_ACCEL). Built on the guess that the fists "
                "trailed their command (landed fists at a median 198 u/s in the user's 11-16 session, a real punch "
                "525-650): not shown. FIST-07, one run each, the hands' top speed in a tap at 10,24 against off: "
                "left straight 380 / 461 u/s, right straight 519 / 527, right at a strafe 553 / 703, a charged "
                "right 614 / 565. The fists already peak at a real punch's speed; what lands slowly is where on "
                "its way the fist meets the body. 0 = the hands' drive (off)",
                "not kept as a default; remove unless a contact-speed measure shows a gain" },
            { "OPENMW_RAGDOLL_K2_FIST_EASE", SwitchKind::Experiment, SwitchArea::Weapon, "0.16", 0.0f, 1.0f,
                "seconds: the left fist goes from where its punch left it to where it is held over this long, as "
                "the right fist's hold eases in on the wheel (0.12 s). The user's 11-17 play (\"after doing the "
                "attack the arms swing and fly around\"): with the button still down the left fist's command "
                "stepped 18-19 u in one tick at the end of every wound left hook, uppercut and backfist (the "
                "punch returns to its line's guard, the held place lies about the left shoulder), 4-5 u for the "
                "right. 0 = at once",
                "FistControlTest (the ease); FIST-12 (the left swings' path after the strike and settle time); the "
                "user's play decides. Off (0) from 11-17: built after the hub's 15:10 engine, never played; "
                "on at 0.12 from 11-25 (R3 Fists: FIST-12 at HEAD, the left fist ran 80-121 u after its strike "
                "against 42-60 u out and settled in 0.6-1.0 s, the right's 0.35-0.45 s)" },
            { "OPENMW_RAGDOLL_K2_FIST_STANCE", SwitchKind::Experiment, SwitchArea::Weapon, "-24,0.80,0.70", -90.0f, 90.0f,
                "degrees, share, share: the player's fists keep a fighting stance on the move (user 11-16: \"when "
                "moving, the whole body moves right and sometimes the chest grabs an angle or the hips fall a bit, "
                "can we actually make a firmer stance? maybe even keep some sort of southpaw or orthodox\"). The "
                "shoulders' line stood 41 degrees left-shoulder-forward in the standing clip and 8 +-15 in the "
                "moving ones (their 11-17 session), so the stance was lost with the first step. With the fists up "
                "the chest's target is turned so the shoulders' line stays the first value from square to the view "
                "(negative = the left shoulder forward, orthodox; the guard's hand places are the left lead's) by "
                "the second value's share (the body's own line trims what is left, 3/s), and the clip's side tilt of "
                "that line is taken out by the third's. "
                "Punches turn the chest from there. 0,0,0 = off",
                "FIST-10 (the shoulders' line still, running and strafing, its spread); the user's play decides" },
            { "OPENMW_RAGDOLL_K2_FIST_STEER", SwitchKind::Experiment, SwitchArea::Weapon, "5,260,90,1", 0.0f, 2000.0f,
                "mode, counts, swing counts, release: the bare fists' control. "
                "5 = spammable single-button brawling (default): LMB clicks auto-alternate Left/Right through the active "
                "unarmed stance's 4-hit combo at vanilla attack speed; hold LMB + drag to wind up heavy directional hooks, "
                "uppercuts, overhands, or backfists (release or swing back to throw); RMB is Guard / Timed Palm Parry / "
                "Double-Click Shove (identical to weapons); G cycles unarmed stances (Boxing, Brawler, Monk, Beast Claws). "
                "4 = FIST-12 (two-button fists: LMB right, RMB left, both guard). "
                "work with clicks but make the charging the same as the other weapons, but each direction is a "
                "different hit style\"): a click is mode 3's tap; a held button gives the mouse to that fist and "
                "winds it up the way the mouse goes - the punch whose wind-up lies that way, `counts` of travel to "
                "the full charge, shown on the weapons' wind-up reticle - and letting go throws it as hard as it "
                "was drawn. Time alone charges nothing. The swing (user 11-16: \"charge the fist and then swing it "
                "hard to the other direction\"): a wound fist is also thrown with the button still down by a stroke "
                "back against its draw, `swing counts` of travel within 0.1 s (the weapons' cut: 150 counts at 2,500 "
                "counts/s; a wound fist's draw may be 90); the hand winds up again once that punch is done, and "
                "slower travel back only lessens the draw, and it winds again only with the mouse at rest (the stroke's "
                "follow-through wound the opposite punch: the user's 11-17 strokes ran 1,300-2,700 counts). Release 0 "
                "(user 11-17: \"fist to fist works like any other weapon ... windup and move the mouse quickly to the "
                "other side to deliver the punch\"): letting go of a wound fist throws nothing, as a weapon's "
                "wind-up; 1 = letting go throws it too. Swing counts 0 = letting go only. "
                "3 = FIST-09, the crosshair picks the punch (user 11-16 on mode 2: \"its still really hard to aim and "
                "the movement keys choosing the attack.. I'm not so sure about it I think we need more control\"): "
                "taps and charged holds as mode 2, the mouse the view's, the punch by where the crosshair is on the "
                "foe - a tap the straight (low: the body shot), a charged punch the hook at the head, the straight "
                "at the chest, the uppercut low; and K2_FIST_STEP's step in. "
                "2 = FIST-07, the feet pick the punch (user 11-16 on mode 1: \"better than before but still pretty "
                "bad\", \"I kinda want to not use the weapon swinging style\"; research/FISTS-02): the mouse "
                "stays the view's. A tap throws the punch the movement keys pick - none the straight at the "
                "crosshair, a strafe that hand's hook, back the uppercut, forward the long straight - and a held "
                "button winds the same punch up over 0.6 s (the fist shown going out along its wind-up) for letting "
                "go to throw it harder (the full wind-up strikes 25% quicker, costs 3x the fatigue). "
                "1 = FIST-06, the steered fists (user 11-12: \"when I click and hold with fists nothing happens\"): "
                "held, the fist follows the mouse out along the wind-up that lies that way, `counts` of travel to "
                "the full wind-up, and the view is held; let go, it is thrown from there. "
                "0 = FIST-05's flicks (K2_FIGHT_NIGHT)",
                "the user's play decides; FistSteerTest (mode 4: no game case yet), FIST-06 (mode 1), FIST-07 (mode 2)" },
            { "OPENMW_RAGDOLL_K2_FIST_STEP", SwitchKind::Experiment, SwitchArea::Weapon, "28,42", 0.0f, 100.0f,
                "units, units: with K2_FIST_STEER 3 a punch thrown at a foe out of reach lunges at it - through the "
                "wind-up and the strike the hips go forward by the gap between the chests' distance and the second "
                "value, at most the first (either hand; the wheel's own step-in is 14 u and the right hand's only), "
                "and come back in the recovery; for a foe up to 20 u beyond that and within 35 degrees of the "
                "crosshair. And the foe assist (the punch's line turned onto a foe within 20-35 degrees of the "
                "crosshair) takes a foe that far instead of 40 u. The user's 11-16 fist sessions: punches were thrown "
                "with the foe a median 70-76 u off (a fist reaches about 40), 11-14% landed. 28 from 11-25 (R3 Fists, "
                "FIST-09 trials 1-6: 4 of 11 lunges of 35 u or more ended in the player's fall within 1 s, none of "
                "about 35 of 30 u or less; it was 40). 0 = off",
                "FIST-09's landing lines (taps at 50, 65 and 80 u, the step on and off); the user's play decides" },
            { "OPENMW_RAGDOLL_K2_FIST_WOUND", SwitchKind::Experiment, SwitchArea::Weapon, "0.18,0,0", 0.0f, 20.0f,
                "strike s, wind share, uppercut raise u: a hook or an uppercut thrown from a held fist (FIST-13; the "
                "user's 11-17 play: their strikes were commanded at 750-900 u/s over 0.10-0.12 s, the hand peaked at "
                "200-460 u/s and covered 40-70% of the strike, the right uppercut 9.5-12 u of 24-27). The strike takes "
                "at least `strike s` (never quicker than it was), the wind-up to the chamber `wind share` of a quick "
                "punch's (it was half: 0.07 s), and the uppercut's wind-up place is `raise` u above its -4 (read once, "
                "when the fist lines are made; nothing measured asks for it). Straights and body shots keep their "
                "times. Each value 0 = as it was",
                "FIST-12's swing lines (ahead, from_rest, path_out, settle) for the own-side and down swings, three "
                "runs each way; the user's play decides. Off (0,0,0) from 11-17: never run in the game; tried "
                "on at 0.18,1,0 on 11-25 (R3 Fists trial 2): the left hooks' path out fell from 42-60 u to 7-12 and "
                "FIST-12 failed (the next wind-up's draw lost), so off again. On at 0.18,0,0 from 11-25 05:05 (R3 "
                "Fists trials 8-10, with FIST_THROUGH 0.35; Research hooks.md: the cut's clock was shorter than a "
                "12 g arm covers): the left hook's physical strike path 35 u -> 47-50, the uppercut's 42 -> 43-49; "
                "FIST-12 passed 2 of 2 (the wind share left at its half)" },
            { "OPENMW_RAGDOLL_K2_GAIT_CAP", SwitchKind::Experiment, SwitchArea::Root, "0,0", 0.0f, 5000.0f,
                "speed u/s, player: a physical body moves (its capsule and its movement clip) no faster than "
                "`speed` on foot (user 11-06, fast charges: the level-50 guard's capsule ran ~680 u/s and the "
                "root towed the body by the hips). PLAY-01 sprint (Speed and Athletics 100, 542 u/s) x3 each, "
                "off / 400 / 350 / 290: the legs carry 0-0.13 / 0-0.31 / 0.15-0.35 / 0.45-0.51 of the weight "
                "running, airborne 0.28-0.42 / 0.28-0.42 / 0.28-0.37 / 0.17-0.22, step length spread 35-55 / "
                "15-16 / 6-13 / 7-19%; player 1 caps the player too, 0 NPCs only; 0 = off. Off from "
                "play-2026-11-16-4 (user 11-16: \"can we uncap the npcs\"; it was 290,0 from 11-06)",
                "phase 2: until Stride's sprint gait carries Morrowind's speeds" },
            { "OPENMW_RAGDOLL_K2_GETUP_REACT", SwitchKind::Experiment, SwitchArea::Ai, "1", 0.0f, 1.0f,
                "1 = enemy NPCs attacked while in the last part of getting up (feet under them) or up to 1.2 s after "
                "standing decide once per fall (shared with the get-up shove) to roll away, strike back with one "
                "ordinary attack, or take the hit, by threat rank (~15% weak, ~45% middle, ~75% strong, ~85% L50) "
                "and agility/weight/fatigue; 0 = as before",
                "beta-final: getup reaction tests, bridge edge test, THREAT-01, and user's eye" },
            { "OPENMW_RAGDOLL_K2_HAFT_GRIP", SwitchKind::Experiment, SwitchArea::Weapon, "0,60,8", 0.0f, 400.0f,
                "share, units/s, minimum units: on a spear or staff under hand control the support hand's point "
                "slides along the haft that share of the way from the authored grip to the point nearest the "
                "support shoulder (within the arm's reach, never nearer the weapon hand than `minimum`) (user "
                "11-06: \"a left hand that slides along the haft\"; it stayed ~22 u behind the right hand and was "
                "carried over the right forearm); share 0 = the authored grip. Off since 11-07: until then the "
                "grip rejudge snapped every slid unit back (it never slid past 1 u) and re-seated the anchor each "
                "step - the steel spear's chop ran at 39% of its kind's; slid for real (the rejudge now leaves it "
                "alone) the steel spear still chopped at 53%, the hands tracked worse (spears' hand p50 3.0-4.5 "
                "against 2.5-3.0) and two variants were flagged; off, none (VARIANT-01, 2 rounds)",
                "the user's play decides" },
            { "OPENMW_RAGDOLL_K2_HAFT_PIVOT", SwitchKind::Experiment, SwitchArea::Weapon, "0", 0.0f, 1.0f,
                "share: a spear or staff held in both hands turns about the point between the hands - the weapon "
                "hand moves so that point stays where the guard's turn would put it (user 11-06: \"turning around "
                "the point between the hands\"; the wheel turned it about the weapon hand), where K2_WEAPON runs "
                "the wheel; 0 = about the weapon hand. Off since 11-06 night: it doubled the weapon hand's distance "
                "from its goal (steel spear FLOW-01 hand p50 8.5-9.6 on, 3.2-4.4 off; play 27 u; user: \"can't "
                "hold it properly\"); the staff gained nothing (2.7 either way)",
                "the user's play decides" },
            { "OPENMW_RAGDOLL_K2_HELD_NOT_GROUND", SwitchKind::Experiment, SwitchArea::Reaction, "1", 0.0f, 1.0f,
                "1 = a contact of the body's own weapon or shield, or with another fighter's, never counts as "
                "ground: every contact with an upward normal fed the support estimate, so blades pressed together "
                "at chest height put the \"ground\" above the pelvis, the pelvis height read 0 and a fighter who "
                "slowed under 20 u/s was judged lying (Bracing -> Fallen, root let go, motors off). 11-16 play, "
                "7 of the player's 7 falls: upright (chest 78-103 u up in six), weapon contacts 86-135 u up on "
                "every step before the change, no decided fall logged, 4.5-6.4 s to stand again. "
                "RAGDOLL_FALLEN_FROM_FEET logs what the ground was read from; 0 = every contact counts. Off until the "
                "balance and duel suites have run with it on (contacts feed the support estimate: high risk)",
                "the suites, then the user's play" },
            { "OPENMW_RAGDOLL_K2_JUMP_CHARGE", SwitchKind::Experiment, SwitchArea::Root, "1", 0.0f, 2.0f,
                "1 = normal Jump (E) leaps immediately at full Acrobatics/Jump-spell height while Ctrl+Jump performs "
                "an immediate controlled low-Acrobatics small hop (ragdollcore jumpcharge, persisting committed hop "
                "height across >60 fps non-physics frames until handleJump consumes it); 0 = vanilla jump only",
                "the user's play decides; JumpChargeTest" },
            { "OPENMW_RAGDOLL_K2_LOCKOUT", SwitchKind::Experiment, SwitchArea::Weapon, "0.35", 0.0f, 1.0f,
                "share of every attack/guard lockout - a clash's knockaway (0.4 s), broken guard and disarm "
                "(0.55 s), the bearings after a hit, and K2_CLASH_OPEN's open guard: 1 = as before, 0 = none "
                "(user 11-05: \"lets get rid of the lockout timers just for a test\"; the struck arm's real "
                "knock still has to come back)",
                "the user's play decides: kept at 0, or back to 1 and deleted" },
            { "OPENMW_RAGDOLL_K2_LODGE", SwitchKind::Experiment, SwitchArea::Weapon, "1,1,1", 0.0f, 1.0f,
                "stab, chop, pass (each 1 or 0): what a paid blow's weapon does in the body (ragdollcore lodge). "
                "Stab: a point goes in 0.6 u a point of damage (2-20 u) and is pinned on its own line for up to "
                "1.5 s - the body slides along the blade, not sideways, until it is drawn out. Chop: an edge "
                "that bites square-on (closing faster than it slides) lodges 1.5-7 u deep for up to 0.5 s. Pass: "
                "a drawn cut or a cleave goes through the body for 0.2 s and drags the part along the stroke "
                "(half the blade's sliding momentum, 900 kg u/s at most). The weapon goes through the body while "
                "held and until it is out; forces only, no joint (user 11-16: \"stab weapons physically enter "
                "the body ... pin the tip ... an equivalent for slashing\"); 0,0,0 = hit-stop and press as before. "
                "On in the hub from play-2026-11-16-10 at the user's word (\"pls add stab and pin\"), EXPERIMENTAL: the "
                "pin lets go in 0.05-0.15 s and lodged thrusts pay about half (LODGE-01); no suites run",
                "LODGE-01, LODGE-02 and the user's play decide" },
            { "OPENMW_RAGDOLL_K2_LODGE_STEADY", SwitchKind::Tunable, SwitchArea::Weapon, "1", 0.0f, 1.0f,
                "1 = cap the lodge pin's sideways pull, friction and depth stop by the true effective mass felt at "
                "the contact point (both bodies: inverse mass plus lever inertia) so a light blade struck off-centre "
                "does not overshoot and buzz; 0 = linear reduced mass with mArmMass as before",
                "" },
            { "OPENMW_RAGDOLL_K2_MIDDLE_PARRY", SwitchKind::Experiment, SwitchArea::Weapon, "0", 0.0f, 2.0f,
                "what the middle mouse button does: 0 = nothing (kept for the left-hand spell, SPELL-01; user "
                "11-10: \"middle mouse: cast spell\", after a day with the guard on it: \"tapping the middle mouse "
                "button is crazy lol needs a lot of force\"); 1 = it guards and parries as the right one does "
                "(hold = guard, its zone by the mouse; a tap = the timed parry), without the shove; 2 = it kicks. "
                "The kick is its own action at every value (A_PhysicalKick, X by default, in the controls menu)",
                "the user's play decides" },
            { "OPENMW_RAGDOLL_K2_MOVE_ACCEL", SwitchKind::Experiment, SwitchArea::Root, "2800,2800", 0.0f, 20000.0f,
                "low, high u/s^2: how fast a held body's capsule may change its horizontal velocity, read from the "
                "actor's Speed (low at 0, high at 100) instead of active-body.cfg's capsule_acceleration (1400 for "
                "everyone); starts, stops and reversals quicken together (user 11-12: \"a bit less "
                "friction/inertia\", \"it takes so long for the player to start running\"; at 1400 the capsule "
                "reached 90% of a run 0.17-0.2 s after the key, the pelvis 0.28-0.43 s). PLAY-01 start stop, zigzag, "
                "reversal, run straight, run turn 180, run fast turn 4 at 2800,2800 against off, x3: the capsule at "
                "90% of a run in 0.08 s (0.15), stopped in 0.08 s (0.15-0.17); the body at 90% in 0.27-0.30 s "
                "either way (its horizontal hold sets that, not this bound) and stopped in 0.18-0.20 s (0.22); no "
                "fall, end lean alike; 0 = off",
                "the user's play; the body's own start lag is the hold's" },
            { "OPENMW_RAGDOLL_K2_NPC_TURN_EASE", SwitchKind::Tunable, SwitchArea::Ai, "0.08", 0.0f, 5.0f,
                "seconds: frame-rate-independent exponential ease on melee yaw turning for powered ragdoll NPCs "
                "(combatTurnStep in AiCombat::rotateActorOnAxis, 0.05 deg dead zone, same angular limit as "
                "smoothTurn), replacing the 3 deg snap clicks; 0 = smoothTurn as before",
                "" },
            { "OPENMW_RAGDOLL_K2_PALM_PARRY", SwitchKind::Experiment, SwitchArea::Weapon, "1,0.22,1,12,30,0.9,1", 0.0f, 80.0f,
                "on, reaction s at no skill, longest palm out s at full skill, cover u, knock u, opening s, the "
                "reaction's factor in a wrong zone (1.5 as first built; 1 from 11-17, the user: \"its hard to parry... "
                "needs to be easier\" - a tap's flick picks a zone every time and 13 of their 34 palms waited the "
                "1.5x) (FIST-08; user "
                "11-16: \"I'm not sure if the blocking is working ... 'parrying' would be something like throwing a "
                "palm in that direction and that causing weapons to be deflected\"): the player's bare-handed guard "
                "(both buttons) against a weapon - the hands wait open where the guard zone puts them, the hand on "
                "an incoming stroke's side throws its palm at the foe's weapon (half way from its hand to its striking "
                "part) after the reaction time, and for the time it is out a blade that meets that arm or lands "
                "within `cover` of the palm is deflected: knocked aside, the cut ended, the foe open, vanilla block "
                "fatigue paid, a share of the blow still taken at low skill; a blow before or after it, or away "
                "from it, lands (under 200 u/s onto the raised hands it is still stopped). Hand-to-hand + Agility/5 + Luck/10 by fatigue (vanilla's block term) sets the "
                "times and shares; the zone the blow comes in halves the reaction (ragdollcore palmparry; "
                "RAGDOLL_PALM_PARRY; design docs/ragdoll/designs/FIST-08-palm-parry.md). FIST-08 (a longsword on the "
                "bare-fisted player, 30 s a phase, six runs): 1-5 blows a run deflected by a palm, 15 and 121 health "
                "lost against 175-319 with the hands down and 0-263 under the old guard; "
                "on 0 (the default until FIST-08 passes several runs) = the old guard (a blow within GUARD_COVER of a "
                "bare hand is blocked whole)",
                "FIST-08 passing several runs, then the user's play" },
            { "OPENMW_RAGDOLL_K2_PALM_TAP", SwitchKind::Experiment, SwitchArea::Weapon, "0.45,0.3,0.8", 0.0f, 2.0f,
                "window s, shove s, carry s (user 11-17: \"I'm not able to parry pls check why\", then \"Yes, tap parries\"): "
                "with bare fists a tap of both buttons (down under 0.2 s) is a timed palm parry - the guard stays up "
                "for `window` s from the press, the zone keeping the mouse through it as K2_TAP_PARRY_AIM does - and "
                "the shove is both buttons pressed again inside `shove` s of the last press (the weapons' double "
                "click). Both held is the guard as before; a single button pressed in the window ends it. The "
                "player's session of 11-17: 52 presses of both, median 0.127 s, 45 under 0.2 s - 21 shoved, 24 did "
                "nothing, the guard was down for 22 of the 24 blows that landed and up 28-30 ms for the other two, "
                "and all 8 palms thrown were taken back when the buttons came up 17-251 ms later (the foe's wind-up "
                "is 0.31 s, its cut lands 0.33-0.96 s after the wind-up begins). Carry (user 11-17 on the first tap "
                "build: \"damn its hard to parry... needs to be easier\"; 22 parries tried, 2 deflected, 5 stopped on "
                "the hands, 8 lost to the window ending 12-100 ms before the blade, 5 to the second tap's shove or "
                "a button of the pair let go and pressed again, 2 late): a tapped guard stays up to `carry` s past "
                "its window while it reads a blow or its palm is out; with a carry set a press of both while a "
                "blow is read is never the shove, and a button of the guard pressed again while the other is still "
                "down is both again; carry 0 = none of the three. Not measured in the game yet "
                "(FIST-08's tap phase); window 0 = a tap of both shoves as before (mousemanager.cpp; ragdollcore "
                "palmTapLeft, palmTapShoves)",
                "FIST-08's tap phase, then the user's play" },
            { "OPENMW_RAGDOLL_K2_POINT_AIM", SwitchKind::Experiment, SwitchArea::Weapon, "0,1800,500", 0.0f, 100000.0f,
                "cone deg, mouse counts a radian, flick counts in 0.2 s. Off in play from 11-16 (user bookmark: "
                "\"remove the 'click and aim' from the spear, it is currently making winding up back the spear for a "
                "thrust harder as I need to move my mouse down more than I'd like\"; that session's wind-ups all began "
                "as flicks of 500-650 counts, and slower down-drags of 687 and 769 counts stayed in the point guard "
                "and wound nothing; SPEAR-02, slow down-drags of 480, 600 and 900 counts, iron and steel spear, off / "
                "on, 1 run: the thrust winds from the drag's first step, the point drawn back 22-36 u, the cut "
                "reaching 21-28 u past the guard / nothing wound, drawn back 0, 8-10 u), was 25,1800,500. Off, a "
                "click on the thrust line is the haft's thrust (K2_HAFT_THRUST). On: the player's spear (not a staff), the "
                "attack button held, is carried point-forward and the mouse moves the point - the rear hand stays, "
                "the shaft turns about it toward the aim's point (the crosshair's, a near foe's) offset by the "
                "mouse, within the cone, following it over 0.05 s; the release thrusts straight down the shaft "
                "(drawn back, then driven out, K2_POINT_POSE). A drag of the flick's net travel within 0.2 s, or "
                "pushed 300 counts past the cone's edge, winds up a swing on the wheel as before; a press let go "
                "within 0.2 s without a drag is the click it was (on the thrust line: this thrust, at the aim). "
                "User 11-12: \"holding click lets you control/aim the tip\"; the mouse moved the weapon hand's "
                "target among the wheel's lines, never the point. The command is trimmed until the real point is "
                "where it was asked (the held weapon settled 8 u right of it). First built with a speed rule for "
                "the swing (3200 counts/s) and 20,1200: in the user's 11-12 session the mouse's counts came in "
                "bursts (peaks of 4,000-38,000 counts/s on moves of 60-400 counts) and 26 of 29 presses left the "
                "point guard; the swings' drags were 600-2,400 counts, the aimed ones under 400 (\"needs better "
                "control for aiming\"). POINT-01 with the first build (1 run): the held point 0.04 rad off the "
                "middle, a 0.2 rad drag moves it 0.18-0.20 either way. First value 0 = off: a held drag winds up "
                "on the wheel",
                "the user's play decides" },
            { "OPENMW_RAGDOLL_K2_POINT_LEAD", SwitchKind::Experiment, SwitchArea::Weapon, "0.3,0.6", 0.0f, 1.0f,
                "lead, tip start: while a spear's attack is a thrust (the wheel's thrust line; an NPC spear's every "
                "attack), its contact in the tip zone (from that share of grip-to-tip out) is a puncture when the "
                "motion runs along the shaft toward the point at least `lead` of the speed, whatever the contact "
                "normal says (user 11-11: spears \"unsatisfying\"; the 11-09 spear session: 46 of 64 thrusts landed, "
                "36 of the 40 thrust hits read as shaft bruises and paid the 2-5 band at 0.6, 4.6 a hit against 24 "
                "for the four punctures and 25-36 for a claymore's; SPEAR-01: every thrust's contact normal lay "
                "across the shaft, the paid contact 0.63-0.98 of the way out moving 0.51-0.89 along it); 0 = the "
                "normal must face the point and the zone starts at 0.85",
                "SPEAR-01 and the user's play decide" },
            { "OPENMW_RAGDOLL_K2_PUNCH_MASS", SwitchKind::Tunable, SwitchArea::Weapon, "3.2,0.75,0.45", 0.0f, 8.0f,
                "kg, low-control share, press: the mass a landed punch carries into the struck part - the fist with "
                "the forearm and shoulder behind it (about 2.9 kg on Olympic boxers, Walilko et al. 2005), that kg "
                "at full control (Hand-to-hand, Agility, fatigue) and the share of it at none, never less than the "
                "fist's 1 kg; press 1 = the body riding the punch (a step in) adds to it as K2_BLOW_PRESS does for "
                "weapons. R3 Fists 11-25 (user 11-24: hand to hand \"a 4/10\"): FIST-09 at HEAD priced every punch "
                "at 1 kg, 5 of 9 landed punches left the dummy at tier=absorb (body dv 3.7-10 u/s) and a head punch "
                "moved the head 110 u/s (a straight punch moves a head ~280). Trial 2 (2.6,0.7,1): absorbs 1 of 6, "
                "flinches 3; the two punches thrown with K2_FIST_STEP's lunge rode the body press to 5.6-7.4 kg, "
                "moved the head 840-1010 u/s and knocked the dummy down, so press is off. RAGDOLL_PUNCH_MASS per "
                "landed punch. "
                "kg 0 = the fist alone, as before (RagdollCore::punchCarriedMass)",
                "FistControlTest; FIST-09's RXN2_BLOW tiers; the user's play decides" },
            { "OPENMW_RAGDOLL_K2_REVERSE_CUT", SwitchKind::Tunable, SwitchArea::Weapon, "700,0.28,42", 0.0f, 10000.0f,
                "speed counts/s, share, degrees: a player weapon stroke straight back through the middle from a "
                "stance at least 60 counts out starts a snap cut from where the blade is once raw drag back reaches "
                "max(40, share x min(r0, stanceRadius)) counts at speed or faster within degrees of straight back; "
                "slower re-aims as before; speed 0 = off (WheelPlanner)",
                "" },
            { "OPENMW_RAGDOLL_K2_ROOT_FIELD", SwitchKind::Experiment, SwitchArea::Root, "0,0", 0.0f, 5000.0f,
                "from, full u/s asked: the whole-body drive - at a run the soft root's horizontal pull acts on "
                "every part but a grounded foot by mass, like a field, instead of on the upper body that towed "
                "the legs through the hips; the same force, only where it acts; the share rises from 0 at `from` "
                "to 1 at `full` (user 11-07: an answer to fast charges without K2_GAIT_CAP); 0 = off",
                "phase 2: A/B against K2_GAIT_CAP, then the user's play" },
            { "OPENMW_RAGDOLL_K2_ROOT_TRACE", SwitchKind::Debug, SwitchArea::Root, "", 0.0f, 1.0f,
                "set: the root's strength terms (RAGDOLL_K2_ROOT) for the player every 0.5 s; never changes "
                "behaviour",
                "" },
            { "OPENMW_RAGDOLL_K2_STABLE_CAMERA", SwitchKind::Tunable, SwitchArea::Hud, "0", 0.0f, 1.0f,
                "1 = the player's camera rides the character, not the moving body: steps, blows, kicks and rolls no longer "
                "shake or turn the view, real falls are followed slowly; 0 = the eye follows the body",
                "" },
            { "OPENMW_RAGDOLL_K2_STANCE_STEADY", SwitchKind::Tunable, SwitchArea::Weapon, "0.35", 0.0f, 5.0f,
                "seconds: low-pass time constant on horizontal speed for the armed battle stance clip and "
                "shoulder-turn fades, with eased allowance (0.15 s down, 0.35 s up) across stagger and hit-stun "
                "for player and NPCs; 0 = instant speed and hard on/off as before (StanceFade)",
                "" },
            { "OPENMW_RAGDOLL_K2_STRAY_SHOTS", SwitchKind::Tunable, SwitchArea::Weapon, "1", 0.0f, 1.0f,
                "1 = an arrow, bolt or thrown weapon rolls Morrowind's hit chance as it leaves: a failed roll flies past "
                "the one aimed at, and whatever touches a body does damage. 0 = the roll on contact, as before (a failed "
                "one touched without harm)",
                "" },
            { "OPENMW_RAGDOLL_K2_STRIDE_GRIP", SwitchKind::Experiment, SwitchArea::Legs, "1", 0.0f, 1.0f,
                "the legs-lead stance force's grip cap from the planted feet's contacts only (phase 2, MOVE-01 4.5): "
                "it took the lowest friction over both feet, so a swinging foot brushing the floor (its 0.05 grip, "
                "friction ~0.09) capped the planted foot's push as on ice (StrideSim sprint: the push when planted "
                "54 -> 281 u/s^2); 0 = the lowest over both feet",
                "phase 2: A/B in the game, then the user's play" },
            { "OPENMW_RAGDOLL_K2_STRIDE_LEAD_FIRST", SwitchKind::Experiment, SwitchArea::Legs, "0,25", 0.0f, 100.0f,
                "sideways share, spread units: Stride's lead foot (phase 2, MOVE-01 4.7) - moving mostly sideways "
                "with both feet down, a lift due to the trailing foot goes to the foot on the side of travel, unless "
                "it already stands `spread` further along (the game's walking strafe: the trailing foot stepped first, "
                "held by the no-cross guard, and the lead foot's late 89 u step dragged while the pelvis fell to "
                "31-42); 0 = off",
                "phase 2: A/B in the game, then the user's play" },
            { "OPENMW_RAGDOLL_K2_STRIDE_SWING", SwitchKind::Experiment, SwitchArea::Legs, "0.92", 0.0f, 1.5f,
                "share of the leg's length: Stride's swing (phase 2, MOVE-01 4.4) - the walking swing spring "
                "(PGC's, OPENMW_RAGDOLL_PGC third knob) pulls each foot to a landing held inside that share of the "
                "leg's reach from the hip where the hip will be at touchdown (StrideSim 11-06: pulled past its "
                "reach a strafing foot hung at full stretch and the stance knee buckled); 0 = the spring unclamped",
                "phase 2: A/B in the game, then the user's play" },
            { "OPENMW_RAGDOLL_K2_SWING_FLOW", SwitchKind::Experiment, SwitchArea::Weapon, "0.58,1,92", 0.0f, 170.0f,
                "place, straight, lead (degrees): how the player's cut hands over to the next and how far its "
                "route may lead the blade (play 12-20, OpenMW 2026-12-20 12-28-06.mp4). Place: a held stroke "
                "runs on into the next wind-up, or flicks away to one, once the cut's place has reached this "
                "(all 33 hand-overs of that session were held run-ons begun 7 to 12 steps into the cut by the "
                "mouse's travel alone; a click has waited for the place since 12-18), and a finished held cut "
                "does not return while its route waits for the blade; 0 = by the mouse. Straight: 1 = a chain's "
                "wind-up goes straight from where the blade is to its chamber, 0 = by the wind-up's half-way "
                "key. Lead: with K2_ARM_LEASH on, a cut's route stands still while the real blade is more than "
                "this behind the commanded one and the aim's plane holds until the real blade is through, so "
                "the blade's nearest way is the route's; 0 = the leash's floor only. AIM-07 12-20 (held strokes "
                "of 7,000 counts, the play's): with 0,0,0 each cut ended 7 steps in at u 1.35 to 1.6; with "
                "this, 12 to 15 steps in at u 1.9, all 37 level cuts within 4 degrees of the crosshair at 60 "
                "and at 120 fps. Place 0.78 -> 0.6 (user 12-21, \"too heavy\"): with strokes 9 steps long, 0.78 "
                "dropped one of four and held a cut 33 steps; 0.6 cuts all four, still within 5 degrees. A stroke back while the run-on waits starts the hand-over at once; a hand-over "
                "to the same cut's chamber still goes by the half-way key (straight, its tip went behind the "
                "eye and 50 units under it)",
                "the user's play decides; WheelPlannerTest" },
            { "OPENMW_RAGDOLL_K2_SWING_WIDE", SwitchKind::Experiment, SwitchArea::Weapon, "2", 0.0f, 3.0f,
                "the player's hand goes this much wider through a swing (play 12-20, \"arms/elbows stuck so close "
                "to the chest\": in a level cut the hand travelled 0.45 m and the tip 2 m; a forehand's wind-up "
                "held the hand 9 units from its own shoulder). Sideways from a point a little to the weapon's "
                "side the hand is taken 0.6 further out on that side and 0.25 across the body at 1, half that "
                "two-handed; in full on level cuts, none on chops and thrusts; never further from the shoulder than "
                "the line had it or 0.95 of the arm (AIM-07 third person 12-20, the real hand's sideways travel "
                "in a level cut, longsword right-to-left / left-to-right: 43 / 25 units at 0, 51 / 32 at 1, "
                "56 / 38 at 2; claymore 32 / 15, 37 / 19, 41 / 23; the blade within 0.6 degrees of the crosshair "
                "at each); 0 = the lines as written",
                "the user's eye decides" },
            { "OPENMW_RAGDOLL_K2_TARGET_LOCK", SwitchKind::Experiment, SwitchArea::Hud, "1", 0.0f, 1.0f,
                "1 = A_PhysicalTarget (default V) locks onto a target, turns the view smoothly to its chest with "
                "free-mouse look-away and flick switching, and curves side-steps around it; 0 = the key does nothing "
                "and side-steps stay straight",
                "beta-final: the user's verdict" },
            { "OPENMW_RAGDOLL_K2_THREAT", SwitchKind::Experiment, SwitchArea::Ai, "1", 0.0f, 1.0f,
                "1 = high-level skilled melee enemies (threatRank) gate attacks on balance and contact reach with "
                "aim lead, resist glancing-blow interrupts during wind-up and cut, vary full opening wind-ups vs "
                "quick cuts, guard repeated sides sooner, answer won parries, and go round raised guards; 0 = as before",
                "beta-final: DUEL-T01 film and the user's play" },
            { "OPENMW_RAGDOLL_K2_WEAPON_PACE", SwitchKind::Tunable, SwitchArea::Weapon, "2.8,1.5", 0.5f, 3.0f,
                "player, NPCs: the weapon's response - x the attack speed (wind-up, cut and return times, the "
                "route's speed and acceleration) and x the hand drive's spring frequencies (their caps x its "
                "square), where K2_WEAPON runs the wheel (user 11-04: weapons \"50% more responsive\", drag "
                "faster; user 12-04: +25%, 1.5 -> 1.875; user 12-15: ~1.5x faster swings, 1.875,1 -> 2.8,1.5); "
                "1 = play-2026-11-04-3",
                "" },
            // Balance V3 stage 3 (docs\ragdoll\RECOVERY-DESIGN.md S3-3), next to OPENMW_RAGDOLL_BALANCE_V3.
            { "OPENMW_RAGDOLL_KNOCKDOWN_TIP", SwitchKind::Tunable, SwitchArea::Legs, "80", 0.0f, 400.0f,
                "u/s: at OPENMW_RAGDOLL_BALANCE_V3>=3, a knockdown's slump (and a cannot-capture fall) adds this "
                "speed to the spine, neck and head along the fall, so an upright body goes over along the blow "
                "instead of crumpling onto its knees; 0 = no tip",
                "the knockdown cells (standing-neck-front-kd) and the user's eye" },
            { "OPENMW_RAGDOLL_MOTION_RECORD", SwitchKind::Debug, SwitchArea::Pipeline, "", 0.0f, 1.0f,
                "a .csv path, or a folder (1 = the working folder) that gets motion_YYYYMMDD_HHMMSS.csv: every "
                "physics step, one row per body - pelvis, head, centre of mass, both feet with their contact, "
                "the shins, the capsule, the speed asked, the reaction state - for the movement scorecard "
                "(docs\\ragdoll\\MOVEMENT-TARGET.html, tools\\body\\analysis\\motion_metrics.py); never "
                "changes behaviour",
                "" },
            { "OPENMW_RAGDOLL_NPC_BODIES", SwitchKind::Tunable, SwitchArea::Lifecycle, "10,2000", 0.0f, 8000.0f,
                "count, radius: at most this many NPC bodies at once (the player's own not counted), given to "
                "NPCs within the radius (units) nearest first and released past 1.75x it, the farthest first when "
                "the count is lowered (ragdollcore npcpopulation; options page slider, live; user 11-04: raise the "
                "old fixed 10 / 2000); 0 = no NPC bodies",
                "" },
            { "OPENMW_RAGDOLL_NPC_FISTS", SwitchKind::Tunable, SwitchArea::Weapon, "1,1", 0.0f, 1.0f,
                "jab, step (each 1 or 0): an unarmed NPC throws FIST-02's jab-cross alternation (a click after 1 s "
                "with no punch is the left jab, the next the wheel's right punch, and so on) and lunges at a foe "
                "out of reach as K2_FIST_STEP does for the player (up to its first value, to its chests' distance). "
                "R3 Fists 11-25 (user 11-24: hand to hand \"a 4/10\"): unarmed NPCs threw every punch with the right "
                "hand and never stepped in (the jab and the lunge were the player's only). RAGDOLL_FIST_JAB and "
                "RAGDOLL_FIST_STEP name the actor. 0,0 = the player's only, as before (RagdollCore::takeJabTurn, "
                "fistJabAllowed, fistStepAllowed)",
                "FistControlTest; DUEL-A03's RAGDOLL_FIST_JAB lines; the user's play decides" },
            { "OPENMW_RAGDOLL_NPC_LEG_DRIVE", SwitchKind::Experiment, SwitchArea::Legs, "0,0", 0.0f, 100.0f,
                "friction share (g), damping (1/s): in full physical mode an NPC's leg push (the force on pelvis "
                "and trunk toward the asked velocity, stride.cpp) uses these in place of the mode's floors 1.45 "
                "and 20; 0 = the floors, as before. Council of 18 Dec, with OPENMW_RAGDOLL_PUSH_TAPER",
                "the user's eye; SHIELD-03 and THREAT-01: catch steps with no blow, falls, closing in" },
            { "OPENMW_RAGDOLL_PUSH_TAPER", SwitchKind::Experiment, SwitchArea::Legs, "24,44,0.55,0", 0.0f, 100.0f,
                "start (u), end (u), floor (share), player (0 or 1): in full physical mode an NPC's leg push "
                "eases off while its weight already leads its planted feet along the push, whole up to `start`, "
                "down to `floor` of its cap from `end` (stride.cpp, recoverycontrol.cpp); player 1 = the player's "
                "push tapers too. The default is the behaviour before the switch",
                "the user's eye; SHIELD-03 and THREAT-01: catch steps with no blow, falls, closing in" },
            { "OPENMW_RAGDOLL_ROLL_RUN_OUT", SwitchKind::Tunable, SwitchArea::Legs, "1,0,0.85", 0.0f, 1.0f,
                "on, from (share of the rise), keep (share of the entry speed): a roll that comes up while its "
                "actor asks to move runs out of it: the asked velocity counts again from `from` of the rise "
                "(before: zero for the whole rise), the roll's end starts no flinch (before: the body "
                "carried past its feet began one, whose posture held the asked velocity at zero for 0.7 s: "
                "142 u/s at the end of the roll, 16 u/s 0.1 s later), and a dodge roll keeps `keep` of its "
                "entry speed (ACRO_ROLL's keep, 0.28-0.45, for the rest). Without movement asked, as before",
                "ROLL-01 run out: speed 0.3 s and 0.6 s after the roll's end; ROLL-01 cases: rolls ended on the feet" },
            { "OPENMW_RAGDOLL_SHIELD_CLIPS", SwitchKind::Tunable, SwitchArea::Reaction, "1", 0.0f, 1.0f,
                "1: a blow blocked on a shield (flinch or more, or a beaten guard) plays a shield clip on the "
                "trunk by its line and force: shieldheldhigh/mid/low, shieldbracemid/high/left/right, "
                "shieldbeaten (RAGDOLL_SHIELD_CLIP); 0 = before (blocked blows played no clip but shieldblockhit "
                "under a raised guard)",
                "the user's eye (12-17: 'make animations with kimodo for getting hit in the shield')" },
            { "OPENMW_RAGDOLL_SHOULDER_STEP_TRACE", SwitchKind::Debug, SwitchArea::Reaction, "", 0.0f, 1.0f,
                "set: each fixed step, each shoulder's swing at loop start, after the arm layer, before and after "
                "Jolt's step and as integrated (RAGDOLL_SHOULDER_STEP); a 150-step ring printed when an arm sticks "
                "at its cone; never changes behaviour",
                "" },
            { "OPENMW_RAGDOLL_SOFT_ROOT_ARM_FORCE_TO_CHEST", SwitchKind::Tunable, SwitchArea::Reaction, "1", 0.0f, 1.0f,
                "1: the arms', weapon's and shield's share of the soft-root (balance) force acts on the chest; "
                "on the arms it is an upward field that lifts a hanging arm to its cone edge (\"T\" arms); 0 = as today",
                "round 4 shoulder: stuck arm samples over three Seyda Neen fights each" },
            // Magic on the body (docs/ragdoll/MAGIC-DESIGN.md, agreed 11-25:
            // before, a fireball cost health and moved nothing; a bolt left
            // the chest; a blow never stopped a cast). spellblow.hpp.
            { "OPENMW_RAGDOLL_SPELL_AI", SwitchKind::Experiment, SwitchArea::Reaction, "1", 0.0f, 1.0f,
                "1 = powered NPC ranged spellcasters keep casting distance (~260-420 u), backpedal cleanly when "
                "rushed by a melee foe (escaping laterally when backed into a wall/cliff), and weave smoothly "
                "between casts instead of standing frozen like turrets; 0 = vanilla ranged combat movement",
                "the user's play decides; SpellBlowTest" },
            { "OPENMW_RAGDOLL_SPELL_BLOW", SwitchKind::Tunable, SwitchArea::Reaction, "1200,30000", 0.0f, 50000.0f,
                "speed per point, most speed: a harmful spell that lands is a blow (kind magic) whose approach speed "
                "(u/s, 1 kg) is the landed magnitude x its family's share x this; capped by family (fire and frost a "
                "stagger, shock and harm a flinch); an area burst falls off to its edge (RAGDOLL_SPELL_BLOW); "
                "0 = a spell moves nothing (before)",
                "the user's play decides (MAGIC-DESIGN.md section 5, question 1)" },
            { "OPENMW_RAGDOLL_SPELL_BLOW_GIVE", SwitchKind::Tunable, SwitchArea::Reaction, "220,60", 0.0f, 1000.0f,
                "shock, frost: the whole-body give a landed spell adds, as a part speed change (u/s) - shock slackens "
                "the body for a moment, frost a little; 0 = none",
                "the user's play decides" },
            { "OPENMW_RAGDOLL_SPELL_BLOW_SHARE", SwitchKind::Tunable, SwitchArea::Reaction, "1,0.5,0.15,0.08", 0.0f,
                4.0f, "fire, frost, shock, harm (damage/drain/absorb health, poison): each family's share of "
                "SPELL_BLOW's push",
                "the user's play decides" },
            { "OPENMW_RAGDOLL_SPELL_DOWN", SwitchKind::Tunable, SwitchArea::Reaction, "1", 0.0f, 1.0f,
                "1 = a falling, lying or rising body cannot start a cast (the player too; NPCs already could not); "
                "0 = as before",
                "the user's play decides (question 2)" },
            { "OPENMW_RAGDOLL_SPELL_HAND", SwitchKind::Tunable, SwitchArea::Reaction, "1", 0.0f, 90.0f,
                "aim gain, arm length u, most throw deg, dead band u: a bolt leaves the casting hand (the one further along the "
                "aim) toward the point under the view, and the hand's error from its pose beyond the dead band (30 u: "
                "an unhit hand trails its cast pose by 20-24 u) throws the aim as an arm "
                "turned at the shoulder (RAGDOLL_SPELL_LAUNCH); 0 = the bolt leaves the chest (before)",
                "the user's play decides" },
            { "OPENMW_RAGDOLL_SPELL_SHIELD", SwitchKind::Tunable, SwitchArea::Reaction, "1", 0.0f, 200.0f,
                "on, shield radius u, look back u: a bolt whose last stretch of flight passed a guarding body's "
                "shield bursts on it - the push goes into the shield arm, at most a flinch; Morrowind's effects "
                "still apply in full; 0 = as before",
                "the user's play decides (question 3)" },
            { "OPENMW_RAGDOLL_SPELL_SPOIL", SwitchKind::Tunable, SwitchArea::Reaction, "2", 0.0f, 10.0f,
                "balance severity (1 = one step): a blow at least this hard, or a fall, during a cast's wind-up "
                "spoils it; the magicka spent at the click is lost (RAGDOLL_SPELL_SPOILED); 0 = a blow never stops a "
                "cast (before)",
                "the user's play decides (question 2)" },
            { "OPENMW_RAGDOLL_SPELL_TOUCH", SwitchKind::Tunable, SwitchArea::Reaction, "36", 0.0f, 100.0f,
                "reach u: a touch spell lands on an actor only if a palm is within this of its body at the release; "
                "a miss bursts an area touch spell at the palm (RAGDOLL_SPELL_TOUCH); 0 = Morrowind's reach check "
                "(before)",
                "the user's play decides (question 4)" },
            { "OPENMW_RAGDOLL_TARGET_LOCK_STRENGTH", SwitchKind::Tunable, SwitchArea::Hud, "1.5", 0.5f, 3.0f,
                "how hard the target lock (OPENMW_RAGDOLL_K2_TARGET_LOCK) holds the view: the view turns to the "
                "target this much faster (spring 12 and 7 rad/s, caps 400 and 180 deg/s, times it), the mouse "
                "looks away this much less far (25 and 20 deg, over it) and the view comes back this much sooner "
                "(0.35 s, over it). 1 = the lock as it was before 12-18",
                "the user's verdict (12-18: 'make the lockon like 50% stronger')" },
            { "OPENMW_RAGDOLL_TELEMETRY", SwitchKind::Debug, SwitchArea::Pipeline, "0", 0.0f, 1.0f,
                "1 = verbose periodic physics telemetry tickers (BAL3 tick/change, CAPSULE4 routine, LEGS6, "
                "SWING_VOICE non-whoosh, BUILD_WATCH); 0 = Release 1.0 quiet mode keeping all discrete combat, "
                "fall, and video-review events",
                "" },
            { "OPENMW_RAGDOLL_TEST_BAUMGARTE", SwitchKind::Debug, SwitchArea::Reaction, "", 0.0f, 1.0f,
                "test only (round 4 shoulder): Jolt's position-correction fraction, all constraints; unset = 0.2",
                "" },
            { "OPENMW_RAGDOLL_TEST_CLAVICLE_LOCK", SwitchKind::Debug, SwitchArea::Reaction, "0", 0.0f, 1.0f,
                "test only (round 4 shoulder): 1 = both clavicle joints locked (cone and twist 0); 0 = as today",
                "" },
        };

        bool parseField(std::string_view text, float& value)
        {
            while (!text.empty() && text.front() == ' ')
                text.remove_prefix(1);
            while (!text.empty() && text.back() == ' ')
                text.remove_suffix(1);
            if (text.empty())
                return false;
            const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
            return result.ec == std::errc() && result.ptr == text.data() + text.size() && std::isfinite(value);
        }
    }

    std::span<const SwitchSpec> switchRegistry()
    {
        return sSwitches;
    }

    const SwitchSpec* findSwitch(std::string_view name)
    {
        const auto found = std::lower_bound(std::begin(sSwitches), std::end(sSwitches), name,
            [](const SwitchSpec& spec, std::string_view key) { return spec.mName < key; });
        return found != std::end(sSwitches) && found->mName == name ? &*found : nullptr;
    }

    std::vector<std::string> checkSwitchRegistry()
    {
        std::vector<std::string> problems;
        std::size_t tunables = 0;
        for (std::size_t i = 0; i < std::size(sSwitches); ++i)
        {
            const SwitchSpec& spec = sSwitches[i];
            const std::string name(spec.mName);
            if (!spec.mName.starts_with("OPENMW_RAGDOLL_") && !spec.mName.starts_with("OPENMW_KINETIC_"))
                problems.push_back(name + ": not an OPENMW_RAGDOLL_ or OPENMW_KINETIC_ switch");
            if (i > 0 && !(sSwitches[i - 1].mName < spec.mName))
                problems.push_back(name + ": not sorted, or a duplicate");
            if (spec.mReason.empty())
                problems.push_back(name + ": no reason");
            if (spec.mKind == SwitchKind::Experiment && spec.mExpires.empty())
                problems.push_back(name + ": an experiment with no expiry");
            if (spec.mKind == SwitchKind::Tunable)
                ++tunables;
            if (!(spec.mMin <= spec.mMax))
                problems.push_back(name + ": empty range");
            std::string_view rest = spec.mDefault;
            while (!rest.empty())
            {
                const std::size_t comma = rest.find(',');
                const std::string_view field = rest.substr(0, comma);
                float value = 0.0f;
                if (!parseField(field, value))
                    problems.push_back(name + ": default field '" + std::string(field) + "' is not a number");
                else if (value < spec.mMin || value > spec.mMax)
                    problems.push_back(name + ": default field '" + std::string(field) + "' out of range");
                if (comma == std::string_view::npos)
                    break;
                rest.remove_prefix(comma + 1);
            }
            for (const PlayDefault& play : playDefaults())
                if (play.mName == spec.mName)
                    problems.push_back(name + ": also in playDefaults()");
        }
        if (tunables > sTunableBudget)
            problems.push_back(std::to_string(tunables) + " tunables, over the budget of "
                + std::to_string(sTunableBudget));
        return problems;
    }

    std::string_view switchAreaName(SwitchArea area)
    {
        switch (area)
        {
            case SwitchArea::Pipeline:
                return "pipeline";
            case SwitchArea::Weapon:
                return "weapon";
            case SwitchArea::Legs:
                return "legs";
            case SwitchArea::Upright:
                return "upright";
            case SwitchArea::Reaction:
                return "reaction";
            case SwitchArea::Root:
                return "root";
            case SwitchArea::Lifecycle:
                return "lifecycle";
            case SwitchArea::Ai:
                return "ai";
            case SwitchArea::Hud:
                return "hud";
        }
        return "unknown";
    }
}
