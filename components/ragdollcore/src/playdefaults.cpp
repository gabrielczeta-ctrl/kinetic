#include <ragdollcore/playdefaults.hpp>

namespace RagdollCore
{
    namespace
    {
        // KINETIC-1 as played (frozen 2026-11-02: tag kinetic-1, the
        // playthrough's ragdoll.cfg); sorted by name. Change a play value here,
        // not in a launcher.
        constexpr PlayDefault sPlayDefaults[] = {
            // ACRO-01: weighty, readable shoulder roll angular speed (4.8..6.0 rad/s)
            // and natural athletic get-up pace without frantic high-RPM spinning.
            { "OPENMW_RAGDOLL_ACRO_ROLL", "1,4.8,6.0,0.28,0.18,0.42,0.80,1.08,0.15,0,0.28,0.45,1,1" },

            { "OPENMW_RAGDOLL_AI_AIM", "0.45,1,30,0.3" },
            { "OPENMW_RAGDOLL_AI_LINES", "0.2,0.8" },
            { "OPENMW_RAGDOLL_AI_READ", "50,10,0.6" },
            { "OPENMW_RAGDOLL_AI_RIPOSTE", "0.6,0.3,0.9,0.5" },
            { "OPENMW_RAGDOLL_AI_STAMINA", "0.35,0.25" },
            { "OPENMW_RAGDOLL_AI_THREAT", "1" },

            { "OPENMW_RAGDOLL_BEARINGS_STUMBLE", "0.75" },

            { "OPENMW_RAGDOLL_BODY_LEADS", "1,1,0" },

            { "OPENMW_RAGDOLL_CAMERA_KICK", "1.5" },

            { "OPENMW_RAGDOLL_CAPSULE_STRIKE", "250" },

            { "OPENMW_RAGDOLL_CATCH_ON_HIT", "1" },

            { "OPENMW_RAGDOLL_CLASH_ARM", "0.5" },
            { "OPENMW_RAGDOLL_CLASH_SLIDE", "1,4,0.15,150,1" },
            { "OPENMW_RAGDOLL_CLASH_V2", "1" },
            { "OPENMW_RAGDOLL_CLASH_WEIGHT", "1.35,2.2,2.5" },

            { "OPENMW_RAGDOLL_COMBAT_GROUNDING", "1,0.3,-200,24" },

            { "OPENMW_RAGDOLL_CONNECT", "2,40,0.55,2,1" },

            { "OPENMW_RAGDOLL_CONTACT_OUTCOME", "1" },

            { "OPENMW_RAGDOLL_CORPSE_LOAD_POSE", "1" },

            { "OPENMW_RAGDOLL_CRAWL_DOWN", "50,260,0.4,1.0,0.3" },

            { "OPENMW_RAGDOLL_CREATURE_BIPEDS", "1" },

            { "OPENMW_RAGDOLL_CROWD", "1" },

            { "OPENMW_RAGDOLL_CUT_INTENT", "1" },

            { "OPENMW_RAGDOLL_DATA_FILES", "1" },

            { "OPENMW_RAGDOLL_DEATH_CARRY_TRUE_CAP", "1" },
            // A body killed on its feet runs active neuromuscular collapse (0.07 s instant
            // limp on catastrophic headshots/executions, up to ~0.92 s decaying agony/tonic
            // collapse on vital blows) before transitioning to passive corpse settling.
            { "OPENMW_RAGDOLL_DEATH_PHYSICAL", "1,1.35,6000" },

            // The dodge (Left Alt), and a dodge roll at a run (responsive burst).
            { "OPENMW_RAGDOLL_DODGE", "1,65,25,0.18,0.28,240" },
            { "OPENMW_RAGDOLL_DROP_ROLL", "600,80,1100,3,0.38,0.3,55,30,2.2,1,0.86,0.85,0.92,380,150" },

            { "OPENMW_RAGDOLL_DUEL_COMPOSED", "1.0,0.3,0.7" },
            // As played: every arena session to the 0.3 recording (11-30 22:26)
            // ran the launchers' value, which hid the 120,1.6,0.6,28,0.25 here.
            { "OPENMW_RAGDOLL_DUEL_PATH_NEAR", "260,0.85,1.5,64,0.5" },
            { "OPENMW_RAGDOLL_DUEL_WEAPON_REACH", "0.5" },

            { "OPENMW_RAGDOLL_EDGE_TEETER", "45,8,0.3,1.3,2.2" },

            // Faster settle into Fallen (0.8 s under 80 u/s) + full-direction
            // fall protection with wall/step ray probes (FALL_CATCH2).
            { "OPENMW_RAGDOLL_FALLING_TIMEOUT", "0.8,80" },

            { "OPENMW_RAGDOLL_FALL_CATCH2", "1,1,200,0.4,0.3,90,1" },
            { "OPENMW_RAGDOLL_FALL_GRAB", "0.4" },
            // Engage protective arm bracing immediately on root release/shove
            // rather than waiting ~0.4 s for Falling mode.
            { "OPENMW_RAGDOLL_FALL_PROTECT", "3" },

            { "OPENMW_RAGDOLL_FEET_LEASH", "18,0.08,0.6" },

            { "OPENMW_RAGDOLL_FEINT", "4,0.25" },

            { "OPENMW_RAGDOLL_FIST_ALTERNATE", "1,0.12,0.05,0.2" },
            { "OPENMW_RAGDOLL_FIST_GUARD", "1" },
            { "OPENMW_RAGDOLL_FIST_POWER", "24,6" },

            { "OPENMW_RAGDOLL_FLOOR_UNDERSIDE", "1" },

            { "OPENMW_RAGDOLL_FOOTFALL", "1" },
            { "OPENMW_RAGDOLL_FOOTFALL_ARMED_STANCE_KNEE", "0.8" },
            // Natural walking/running hip crouch & vertical stride bob (trimmed so
            // full-speed sprinting keeps grounded alternating footstrikes).
            { "OPENMW_RAGDOLL_FOOTFALL_CROUCH", "3.0,4.5,1.8" },
            // CROUCH-01: sneaking crouches on the knees (on 11-06, user;
            // known: a foot sank through the floor in about 1 case in 12).
            { "OPENMW_RAGDOLL_FOOTFALL_CROUCH_LEGS", "1,40,0,1" },
            // Footstrike hip dip and knee-spring compliance during walk/run.
            { "OPENMW_RAGDOLL_FOOTFALL_CUSHION", "2.5,0.16,0.22" },
            { "OPENMW_RAGDOLL_FOOTFALL_FF", "0.75" },

            { "OPENMW_RAGDOLL_FOOTFALL_FOOT_LEVEL", "1" },
            // Keep sprint swing legs controlled instead of whipping shins to hip height.
            { "OPENMW_RAGDOLL_FOOTFALL_RUN_SWING_DAMPING", "0.75" },
            { "OPENMW_RAGDOLL_FOOTFALL_RUN_SWING_STIFFNESS", "1.35" },
            // WALK-02 slopes + PGC-03 C9b stair-stepping gait (tread lock,
            // step-down planar finish, earlier nosing release 0.65 so walking
            // down stairs drops onto the lower tread before phase 1.0, trail
            // lift 0.82 so the upper foot doesn't drag 40 u behind, stair probe).
            { "OPENMW_RAGDOLL_FOOTFALL_SLOPE", "0.7,25,2" },
            { "OPENMW_RAGDOLL_FOOTFALL_STAIR", "0.3,0.78,0.65,0.82,3,1" },
            { "OPENMW_RAGDOLL_FOOTFALL_STEP_UP", "0.55" },
            { "OPENMW_RAGDOLL_FOOTFALL_STOP_LEAD", "0" },
            { "OPENMW_RAGDOLL_FOOTFALL_TREAD_SNAP", "12" },
            { "OPENMW_RAGDOLL_FOOTFALL_TURN", "0.25,30" },

            { "OPENMW_RAGDOLL_FOOTFALL_WIDTH_BLEND", "1" },

            { "OPENMW_RAGDOLL_FP_CLEAR", "12" },
            // Wider 1st-person near-dissolve so cuirass/pauldrons smoothly dither
            // away instead of clipping across the camera during knockdown/bracing.
            { "OPENMW_RAGDOLL_FP_DISSOLVE", "11,22,0.85" },

            // Grounded get-up: plant a lead leg forward, ramp root support over
            // 0.88 s, and run the rise at 0.78x so hands/knees visibly push off
            // the floor without timing out into BlendBack refalls.
            { "OPENMW_RAGDOLL_GETUP_LUNGE", "0.62" },
            { "OPENMW_RAGDOLL_GETUP_RAMP", "0.22,0.88" },

            { "OPENMW_RAGDOLL_GETUP_SPEED", "0.78" },

            { "OPENMW_RAGDOLL_GLANCE_SHARE", "0.30" },

            { "OPENMW_RAGDOLL_GRIP_HALF", "0,0.55,0.8,0.5" },
            { "OPENMW_RAGDOLL_GRIP_MURDER", "0,0.65,0.85,0.8" },

            { "OPENMW_RAGDOLL_GUARD_BLOWS", "1" },
            { "OPENMW_RAGDOLL_GUARD_COVER", "20" },
            { "OPENMW_RAGDOLL_GUARD_HELD", "1" },
            { "OPENMW_RAGDOLL_GUARD_HIT_SOUND", "1" },
            { "OPENMW_RAGDOLL_GUARD_ZONES", "1" },

            { "OPENMW_RAGDOLL_HEAD_STABILIZE", "1" },

            { "OPENMW_RAGDOLL_HILT", "2" },

            { "OPENMW_RAGDOLL_HIT_REACT", "0,25,20,1.2,250" },
            { "OPENMW_RAGDOLL_HIT_SOUNDS", "1" },

            { "OPENMW_RAGDOLL_HSC", "3" },
            { "OPENMW_RAGDOLL_HSC_AIM_POINT", "1" },
            { "OPENMW_RAGDOLL_HSC_AIM_REACH", "35" },
            { "OPENMW_RAGDOLL_HSC_CATCH_UP", "40" },
            { "OPENMW_RAGDOLL_HSC_FOLLOW_TURN", "18,0.6" },
            { "OPENMW_RAGDOLL_HSC_LOW", "0.9,100,0.6,0.2" },
            { "OPENMW_RAGDOLL_HSC_LUNGE", "12,14,16" },
            { "OPENMW_RAGDOLL_HSC_NPC", "1" },
            { "OPENMW_RAGDOLL_HSC_STANCE_RADIUS", "300" },
            { "OPENMW_RAGDOLL_HSC_STEER", "1500" },
            { "OPENMW_RAGDOLL_HSC_THRUST_AIM", "1" },

            { "OPENMW_RAGDOLL_JUMP_POSE", "0.34,0.50,0.28,0.52" },

            // Off 11-17 for release 0.2 (user: "it is OP", "can we remove it" - 2 of
            // 3 landed kicks felled an unguarded foe for 10 fatigue). Back on
            // 2026-12-13 at the user's request (one of the "animations we're
            // missing"), tamed (KICK-02): a foe steady on its feet is shoved 120
            // u/s at most (the 13th value; it was thrown at 217-320) and never
            // felled - a kick fells only one already staggering, airborne, mid-kick,
            // caught in a stride at a run or spent; what a steady foe does not take
            // still recoils on the kicker. It costs 18 fatigue (x9, was x5) and none
            // to spare means no kick, the cooldown is 1.8 s (was 1.3), the kicker
            // stands planted on one leg for the 0.91 s (chamber 0.3 with the weight
            // shift, strike 0.16, recover 0.45; waits up to 0.6 s to slow under 90
            // u/s first), and a blow on it ends the kick and costs the fatigue
            // again. First value 0 = off, X does nothing; 13th 0 = the 11-17 kick.
            // 12-13, in game with the game's own root (KICK-01, a standing body 62 u
            // away): at strike 0.16 and drive 6 the foot stopped 52 u out and met
            // nothing; strike 0.19 with drive 10 lands it. The steady carry 120 moved
            // the kicked body 11 u, 220 moves it about 20 and it still keeps its feet.
            // Snappy martial front kick (108 u reach, 55 deg cone, 0.16 chamber / 0.16 strike / 0.28 recover,
            // 0.95 s cooldown, 5x fatigue, 12 Hz foot drive, 135 u/s steady carry balanced for SHOVE_CARRY,
            // 260 u/s plant speed so walking/strafing kicks fire reliably without no_plant aborts).
            { "OPENMW_RAGDOLL_KICK", "1,108,55,0.16,0.16,0.28,215,14,0.8,5,1.9,12,135,260,0.35" },

            { "OPENMW_RAGDOLL_LANDING_REACH", "0.25,0.15" },

            { "OPENMW_RAGDOLL_LEASE_COMPLIANCE", "1" },

            { "OPENMW_RAGDOLL_LEDGE_LANDING", "0.26" },

            { "OPENMW_RAGDOLL_LEGS_LEAD", "1,0,1.45,20" },
            // As played, like DUEL_PATH_NEAR: the launchers' 280 hid the 380 here.
            { "OPENMW_RAGDOLL_LEGS_LEAD_COMBAT", "1,0.6,280,60,30,1,1.5" },

            { "OPENMW_RAGDOLL_LEGS_LEAD_GRIP", "1.25,0.25,480" },

            { "OPENMW_RAGDOLL_LIMB_DAMAGE_TINT", "0" },

            { "OPENMW_RAGDOLL_MANTLE", "36,110,0.25,0.6,0.3" },

            { "OPENMW_RAGDOLL_NPC_PARITY", "1" },
            { "OPENMW_RAGDOLL_NPC_STEADY", "0.35" },
            { "OPENMW_RAGDOLL_NPC_STEADY_ROOT", "1" },

            { "OPENMW_RAGDOLL_PGC", "1,1,1,1" },
            { "OPENMW_RAGDOLL_PGC_BRACE", "1" },
            { "OPENMW_RAGDOLL_PGC_LANDING_RELATIVE", "1" },
            { "OPENMW_RAGDOLL_PGC_STUCK", "0.75,0.8,2.0" },
            { "OPENMW_RAGDOLL_PGC_STUMBLE", "20,40,70,110,20,2.5" },

            { "OPENMW_RAGDOLL_PINNED_FOOT_FRICTION", "3" },

            { "OPENMW_RAGDOLL_PINNED_FOOT_FRICTION_NPC", "2" },

            { "OPENMW_RAGDOLL_POWER_NPCS", "1" },
            { "OPENMW_RAGDOLL_POWER_PLAYER", "1" },

            // Crisp, weighted hit reactions without excessive shaking or
            // lingering wound-looks while charging.
            { "OPENMW_RAGDOLL_REACTION_EXTRAS", "0.45,0.20,0.28" },
            { "OPENMW_RAGDOLL_REACTION_V2_BALANCE", "22" },
            { "OPENMW_RAGDOLL_REACTION_V2_BEARINGS", "0.20,0.35,0.18,0.25,0.55,1.15" },
            { "OPENMW_RAGDOLL_REACTION_V2_COVER_HOLD", "0.5" },
            { "OPENMW_RAGDOLL_REACTION_V2_LEG", "0.3" },
            { "OPENMW_RAGDOLL_REACTION_V2_PUSH", "1.35,580" },
            { "OPENMW_RAGDOLL_REACTION_V2_TUNE", ",0.275" },
            { "OPENMW_RAGDOLL_REACTION_V2_VIS", "1.0" },

            { "OPENMW_RAGDOLL_RMB_GUARD", "1" },

            { "OPENMW_RAGDOLL_ROOT_WALK_SUPPORT", "0.6" },

            { "OPENMW_RAGDOLL_RUN_BOB", "0.3,5,250" },

            { "OPENMW_RAGDOLL_RXN2_ARMS_TIER", "1" },
            { "OPENMW_RAGDOLL_RXN2_GUARD_FLING", "0.8" },
            { "OPENMW_RAGDOLL_RXN2_GUARD_PUSH", "0.5,0.5" },
            { "OPENMW_RAGDOLL_RXN2_GUARD_TIER", "1,1" },
            { "OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE", "1,0,0,1" },
            { "OPENMW_RAGDOLL_RXN2_NO_STUMBLE_WALK", "1" },
            { "OPENMW_RAGDOLL_RXN2_PELVIS_HOLD", "1.2" },
            { "OPENMW_RAGDOLL_RXN2_POISE_DEBT", "1,0.5" },
            { "OPENMW_RAGDOLL_RXN2_STEP_NEED", "20,60" },

            { "OPENMW_RAGDOLL_SCOPED_RECOVERY", "1" },
            // Let real shoves and heavy blows carry the body into BAL3 stagger steps without
            // leaving dueling NPCs rootless on light sword taps (floor 0.12, active 28..75 u/s).
            { "OPENMW_RAGDOLL_SHOVE_CARRY", "0.12,28,75" },

            { "OPENMW_RAGDOLL_SLOPE_STANCE", "22,40,14,0.25,0.15,1.8" },

            { "OPENMW_RAGDOLL_SMART_LANDING", "650,0.06,22,0.5,25" },

            { "OPENMW_RAGDOLL_SOFT_ROOT", "1" },
            { "OPENMW_RAGDOLL_SOFT_ROOT_INERTIA", "0" },

            { "OPENMW_RAGDOLL_STAGGER_GRIP", "1" },
            { "OPENMW_RAGDOLL_STAGGER_PLAN", "1,25,70,110,160,0.22,0.26,0.7,0.3,1.1,0.35,45" },
            { "OPENMW_RAGDOLL_STAGGER_SETTLE", "2" },

            { "OPENMW_RAGDOLL_STAGGER_UPRIGHT_HOLD", "0.94,30" },

            { "OPENMW_RAGDOLL_STEP01", "1,1,1.4,0.9,1,12,0.9,55,6,1,0.7,15,0" },

            { "OPENMW_RAGDOLL_SUPPORT_REACH", "0.6,40,35,10" },

            { "OPENMW_RAGDOLL_SWING_VOICE", "1.8,0.7,4" },

            { "OPENMW_RAGDOLL_WEAPON_KNOCK", "0.4,0.15" },
            { "OPENMW_RAGDOLL_WEAPON_TORQUE", "0.6,0.25" },

            { "OPENMW_RAGDOLL_WOUND_FX", "4" },
        };
    }

    std::span<const PlayDefault> playDefaults()
    {
        return sPlayDefaults;
    }
}
