#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_BALANCECONTROLLER_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_BALANCECONTROLLER_H

// Balance V3 (26 Nov 2026, build\overnight\bookmarks-1302\root-causes.md part 2):
// one balance controller. Its whole view of balance is one number: the capture
// point (where the weight is heading: centre of mass + velocity / omega,
// omega = sqrt(g / height)) against the support area (the outline of the feet
// that touch the ground). Every step it may answer that with a step:
//   - whether: the capture point predicted at the earliest touchdown lies
//     outside the support by more than mMargin (below that, the weight shifts
//     within the feet: no step);
//   - which foot: the cheaper of the two by travel, a large cost when its
//     straight path passes through the planted foot, a cost for the loaded
//     foot (the one the weight is over), a cost for ending crossed;
//   - where: the capture point at touchdown plus a small overshoot, at least a
//     stance width from the other foot across the facing, at most the reach;
//   - when and how long: a swing time that grows with the distance;
//   - a stance repair: with no balance need, feet closer than mMinStanceWidth
//     or crossed for mRepairDelay -> one step back out to stance width;
//   - cannot capture: the needed step is longer than the reach -> mCannotCapture
//     (the caller's fall route).
// Stage 1 (OPENMW_RAGDOLL_BALANCE_V3=1) only logs what it would do
// (RAGDOLL_BAL3); later stages hand its choice to Footfall.
//
// Pure: no Jolt bodies or engine types.

#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>

#include <array>
#include <limits>
#include <string>

namespace RagdollCore
{
    struct BalanceV3Settings
    {
        float mMargin = 5.0f; // u: capture point this far outside the support -> a step
        float mOvershoot = 6.0f; // u: the landing goes this far past the capture point
        float mMinStanceWidth = 18.0f; // u: across the facing, between the feet centres
        float mStanceWidth = 24.0f; // u: the width a repair or a capture step restores
        float mFightStanceWidth = 38.0f; // u: the same while fighting
        float mReach = 75.0f; // u: the longest step from the stance foot (x strength)
        float mSwingMin = 0.25f; // s: the shortest swing
        float mSwingMax = 0.4f; // s: the swing for a step of mReach
        float mPathClear = 1.2f; // x foot half width x 2: a path closer than this to the planted foot is blocked
        float mBlockedCost = 60.0f; // u-equivalent cost of a blocked path
        float mLoadedCost = 25.0f; // cost of stepping the foot that carries all the weight
        float mCrossCost = 40.0f; // cost of a landing on the wrong side of the other foot
        float mRepairDelay = 0.3f; // s: a narrow or crossed stance held this long, slow, gets a repair step
        float mRepairSpeed = 20.0f; // u/s: the centre of mass slower than this for a repair
        // Stage 3 (the controller owns the reaction steps):
        float mChainSteps = 3.0f; // steps a stage-3 body may chain to catch the weight (BalanceV3Input::mCaptureSteps)
        float mReaimUntil = 0.7f; // share of a swing up to which its landing is re-aimed
        float mSettleSpeed = 20.0f; // u/s: the centre of mass slower than this ends a reaction
        float mEndHold = 0.2f; // s: no step wanted this long (and slow) ends a reaction
        float mDipStrength = 0.5f; // a knockdown roll's legs strength (x the reach) ...
        float mDipTime = 0.5f; // s: ... for this long
        float mReactionMax = 4.0f; // s: a reaction ends after this long whatever the margin
        float mRepairGap = 1.5f; // s: at rest, a repair at most this often (one may follow each reaction)
        // 1: a knockdown roll on an upright body still decides the fall once its
        // catch step has landed (stage 2's rule, the dice keep their falls);
        // 0: the roll only dips the reach and the body falls only if it then
        // cannot capture its weight (the design's end state).
        float mKnockdownFalls = 1.0f;
        // Stage 6 (stance and footwork; root-causes part 2 section 6, bookmarks
        // 0:18.7, 0:42, 1:25.9, 1:43.7: he stood square, feet close, and moved
        // in and out with walking steps). OPENMW_RAGDOLL_BAL6_TUNE.
        float mBladeWidth = 26.0f; // u: the fighting stance across the facing (feet centres)
        float mBladeLength = 30.0f; // u: the shield (left) foot this far ahead of the right along the facing
        float mBladeSlack = 12.0f; // u: a fighting stance this far off its shape (length, or width under) is repaired
        float mShuffleMax = 75.0f; // u/s: asked slower than this while fighting -> step-and-drag (above: the gait)
        float mShuffleLook = 0.35f; // s: the stance centre is placed this far ahead along the asked velocity
        float mShuffleMinStep = 10.0f; // u: a foot this close to its stance spot does not step
        float mShuffleMaxStep = 35.0f; // u: the longest footwork step
        float mFightCrouch = 4.0f; // u: the pelvis lower while fighting (Footfall's extra crouch)
        float mFightKnee = 22.0f; // degrees: the planted knees bent while fighting (Footfall's extra knee)
        float mRootRamp = 0.5f; // s: the root's lead ramps to 0 over this while the legs carry the body
        // Stage 7 (the player; STAGE7-PLAN.md section 2). BAL3_TUNE fields 24-25.
        // A reaction of a body asked to move ends once the capture point is
        // inside (margin >= 0) after its capture step landed, or after this
        // long with no capture step wanted (BalanceV3Reaction::step's
        // askedMargin; NPCs never pass one): a player holding forward is never
        // slow, so the stage-3 end held his gait clock for the whole 4 s.
        float mMinReaction = 0.3f;
        // s: a repair only after this long with no movement input (the
        // engine's rule; 0 = no wait, the NPCs). A repair is a step he did not
        // ask for, and under the camera it shows.
        float mIdleRepair = 0.0f;
        // Stage 3, the give-up (27 Nov, KNEEL.md: "cannot capture" gave up
        // 0.07 s after a blow, before any catch step had landed, and the guard
        // sank toward a knee that never reached the floor). BAL3_TUNE fields
        // 26-28. Cannot capture gives up only once this many of the
        // reaction's steps have landed and it still cannot capture, or once it
        // has held for mGiveUpHold with none landed (a body that cannot step).
        // 0 = at once, as before.
        float mGiveUpSteps = 1.0f;
        float mGiveUpHold = 0.6f; // s
        // 1: an NPC's capture point is taken relative to the velocity its AI
        // asks for, as the player's at stage 7 (a guard running at 150 u/s as
        // asked is not falling; in play guards logged cannot_capture while
        // running), and its reaction settles on its speed past the request.
        // 0 = its whole velocity, as before.
        float mNpcAsked = 1.0f;
        // Movement fixes (27 Nov, docs\ragdoll\MOVEMENT-TARGET.html), fields 29+.
        // 29 knee_rise (s): a knee or hand catch rises no quicker than this (people take 0.8 s or
        // more; a skilled guard's 0.4 s push up read as a pop). 0 = as before.
        float mKneeRise = 0.8f;
        // 30 lift_cost: a step also costs this x how far the predicted capture point lies outside
        // the foot left standing (lifting a loaded front foot leaves only the back foot, 50-60 u
        // behind the weight: guards stepped the same foot 6 times while the other dragged).
        float mLiftCost = 2.0f; // fight bench, pooled: 1 left 10.9% same-foot steps, 2 left 7.3% (people fighting 9%)
        // 31 asked_lead: a body asked to move lands its capture step where it will be at
        // touchdown (+ the asked velocity x the swing time x this); it overran every landing.
        float mAskedLead = 1.0f;
        // 32 asked_end: an NPC asked to move ends its reaction the player's way (caught, or
        // moving as asked after a landing); a dv 11 flinch held a walking guard for 4 s.
        float mAskedEnd = 1.0f;
        // 33 max_stance (u, between the foot centres): wider is a stance to repair (a reaction
        // ended in a 67 u lunge); the repair gathers the far foot back in.
        float mMaxStance = 50.0f;
        // 34 still_speed (u/s): a stance wider than max_stance and slower than this takes the
        // gather step instead of a capture step (a still guard 74 u wide stepped one foot 6x).
        float mStillSpeed = 20.0f;
        // 35 reaim_remaining: while a foot swings, the capture point is predicted over the swing
        // time left, not a whole minimum swing (the re-aim pushed each landing 18-20 u out).
        float mReaimRemaining = 1.0f;
        // 36 asked_release (s): a released request fades out of the capture point over this
        // (the player's 300 u/s run re-entered it in one step and he fell after one step).
        float mAskedRelease = 0.3f;
        // 37 give_up_min_hold (s): giving up after landed steps also needs the cannot-capture
        // to have held this long (all five player give-ups held the 2-step minimum, 0.033 s).
        float mGiveUpMinHold = 0.15f;
        // 38 feet_hold (grip): while Balance V3 owns the steps, a planted (Footfall-pinned, supported)
        // foot is held at its plant by STEP-01's 12 Hz spring, capped at grip x half the weight,
        // re-planted after an 8 u slip (friction alone gave under the root's tow). 0 = off.
        float mFeetHold = 2.0f; // arena bench: 0.9 left 11% of stances drifting > 4 u, 2 left 4% (people ~2%)
        // 39 trail_lift (u): a planted foot this far from the centre of mass and behind it along its
        // velocity is the one a capture step lifts, whatever the cost. 0 = off.
        float mTrailLift = 0.0f;
        // 40 back_max, 41 side_max (u/s): from stage 4 a powered NPC is asked no faster than this
        // backwards / sideways (the component along it; real fighters back off at ~150 u/s with
        // 70-80 u steps, ours scurried at 197 with 46 u steps). 0 = off.
        float mBackMax = 130.0f;
        float mSideMax = 120.0f;
        // 42 npc_run_max (u/s): from stage 4 a powered NPC runs no faster than this (the legs carry
        // about 230-260; a master's run asked 482). 0 = off.
        float mNpcRunMax = 260.0f;
        // 43 flat_sag_from, 44 flat_sag_full (u): from stage 4 a fighting NPC (no stun, no plan) gets
        // the soft root's lift back as its pelvis sags this far under its target, on flat ground too
        // (walking it is lifted at 0.18 of its weight; in the arena, with COMBAT_GROUNDING's air catch
        // held back, its knees folded: 25-38% of moving time low). full <= from = off.
        float mFlatSagFrom = 6.0f;
        float mFlatSagFull = 20.0f;
        // 45 rest_margin (u): at rest, nearly still (under still_speed) and no reaction, a capture
        // step needs the predicted capture this much further outside than margin (a lean is not a
        // loss: with the feet held an idle body crept forward one foot every 1-2 s). 0 = off.
        float mRestMargin = 5.0f;
        // 46 clip_hold (u/s): feet_hold for a leg the walk clip drives (no Footfall: town NPCs, guards
        // not fighting) while the clip's own foot moves slower than this over the ground (their
        // planted feet skated at 13-27% of the body's speed). 0 = only Footfall-pinned feet.
        float mClipHold = 0.0f; // off: no gain (a calm NPC is drawn as the game's animation)
        // 47 settle_alternate: at rest, Footfall's settle steps alternate the feet (the capped settle step
        // re-stepped the same foot every 0.45 s: 21% of a standing guard's steps). 0 = off.
        float mSettleAlternate = 1.0f;
        // 48 gait_alternate: walking, an overrun lift of the foot that just landed lifts the other foot
        // first (Footfall; half a fighting guard's gait lifts were overruns). 0 = off.
        float mGaitAlternate = 1.0f;
        // 49 calm_stride: a calm NPC (drawn as the game's animation) plays its walk at the game's own
        // speed, not the stride factor tuned to the physical body under it. Off: in four Seyda Neen
        // smokes the drawn walk's clip foot was still 8-9% of walking time with it, 14% without -
        // the stride matcher helps the drawn walk too. 1 = on.
        float mCalmStride = 0.0f;
        // Not BAL3_TUNE fields (17 Dec, the stepping council): set from their own switches by
        // applyBalanceV3StepSwitches() (balanceV3Settings(), balanceV3PlayerSettings()); a
        // BalanceV3Settings{} keeps the rules as they were before.
        // OPENMW_RAGDOLL_BAL3_SETTLE on: the small-step filter (a capture step is not taken by a
        // body on two uncrossed feet slower than fidget_speed whose step would travel less than
        // fidget_travel with the capture margin above fidget_margin) widens to 35, 30, -14.
        float mFidgetSpeed = 18.0f; // u/s
        float mFidgetTravel = 10.0f; // u
        float mFidgetMargin = -10.0f; // u
        // The widened filter holds only this long after a landing (review of 18 Dec: applied for
        // good it could leave a slow lean at margin -10..-14 with no step at all); afterwards the
        // filter is 18, 10, -10 again. 0 = the three values above always apply.
        float mFidgetWide = 0.0f; // s
        // OPENMW_RAGDOLL_BAL3_ALT_FOOT "seconds,load share": from stage 3 the foot whose capture
        // step would land crossed (the far foot) is barred while the other (the near foot) is not,
        // so the near foot stepped three times running. With this, when the near foot landed the
        // last step less than alt_foot_time ago or carries more than alt_foot_load of the weight,
        // the far foot is not barred and lands on its own side (no crossover); after a step of the
        // near foot it takes the next one unless it does not touch the ground, its path is blocked
        // or it has nowhere to go (alt_foot_min_step). alt_foot_time 0 = off.
        float mAltFootTime = 0.0f; // s
        float mAltFootLoad = 0.75f; // share of the weight (0-1)
        float mAltFootMinStep = 8.0f; // u: an own-side landing closer to the foot than this is no step
        // The far foot takes its turn only when its own-side landing ends this much nearer the
        // predicted capture point than the foot stands now (review of 18 Dec, log step 46: on a
        // narrow stance the own-side landing lay away from the fall, at margin -34).
        float mAltFootGain = 6.0f; // u
        // BAL3_ALT_FOOT third field, the gathering step (duel film of 18 Dec, 0:38: the loaded
        // foot hopped while the other stood; its own-side landing, pushed out to the fighting
        // width and led by the asked movement, lay away from the fall and failed the gain above).
        // When that landing is refused for its gain or its length, the far foot is tried once
        // more beside the near foot: this wide on its own side, without the asked-movement lead.
        // It keeps that aim while it swings. 0 = off.
        float mGatherWidth = 0.0f; // u
    };

    // Stage 3: whether "cannot capture" (held two physics steps by the
    // caller) gives up now: mGiveUpSteps of the reaction's steps landed, or it
    // has held mGiveUpHold (s).
    bool balanceV3GivesUp(const BalanceV3Settings& settings, int stepsLanded, float cannotTime);

    // Stage 7: the player's defaults (STAGE7-PLAN.md section 2 table): a 1.5 s
    // reaction at most, 0.1 s end hold, settle at 30 u/s past his request,
    // repairs every 3 s at most, 0.5 s delay and 0.5 s idle, 0.22-0.35 s swings,
    // a stance repaired under 15 u (his idle clip stands ~17 u).
    // Everything else as the NPCs'.
    BalanceV3Settings balanceV3PlayerDefaults();
    // OPENMW_RAGDOLL_BAL3_PLAYER_TUNE (BAL3_TUNE's fields) over those defaults,
    // with BAL6_TUNE's stage-6 fields.
    const BalanceV3Settings& balanceV3PlayerSettings();

    // OPENMW_RAGDOLL_BAL6_TUNE = "blade_width,blade_length,blade_slack,shuffle_max,
    // shuffle_look,shuffle_min_step,shuffle_max_step,fight_crouch,fight_knee,root_ramp"
    // into `settings`' stage-6 fields (empty, unreadable or negative fields keep them).
    void parseBalanceV6Settings(const char* text, BalanceV3Settings& settings);

    // OPENMW_RAGDOLL_BAL3_TUNE = "margin,overshoot,min_width,width,fight_width,reach"
    // and optionally on ",swing_min,swing_max,path_clear,blocked_cost,loaded_cost,
    // cross_cost,repair_delay,repair_speed,chain_steps,reaim_until,settle_speed,
    // end_hold,dip_strength,dip_time,reaction_max,repair_gap,knockdown_falls,min_reaction,idle_repair"
    // (the fields in the struct's order, the stage-6 ones left out).
    // Empty, unreadable or negative fields keep the defaults above (or
    // `base`'s); a swing_max below swing_min is raised to it.
    BalanceV3Settings parseBalanceV3Settings(const char* text);
    BalanceV3Settings parseBalanceV3Settings(const char* text, const BalanceV3Settings& base);
    const BalanceV3Settings& balanceV3Settings();

    // OPENMW_RAGDOLL_BAL3_SETTLE = "seconds,margin,speed" (17 Dec: a new catch step could start
    // 0.03 s after a landing and an enemy took 5-7 small quick steps after one blow). Within
    // `seconds` of the last landing a new catch or repair step starts only when the capture
    // margin is under `margin` (u, negative = outside the support), the centre of mass is faster
    // than `speed` (u/s), the controller cannot capture, or a new blow came since that landing.
    // seconds 0 = off (the 0.03 s floor alone, as before).
    struct BalanceV3Settle
    {
        float mSeconds = 0.0f;
        float mMargin = -16.0f;
        float mSpeed = 100.0f;
        bool on() const { return mSeconds > 0.0f; }
    };
    // Unset, empty or unreadable fields keep the values above (off).
    BalanceV3Settle parseBalanceV3Settle(const char* text);
    const BalanceV3Settle& balanceV3Settle();
    // True: the step waits (the settle beat holds it back).
    bool balanceV3SettleHolds(const BalanceV3Settle& settle, float sinceLanding, float margin, float comSpeed,
        bool cannotCapture, bool newBlow);

    // OPENMW_RAGDOLL_BAL3_EPISODE_GATE = "asked,quiet,push" (film of 20 Dec 14:06, 0:59-1:03: an
    // enemy asking 260 u/s made 30-100 on eleven catch steps; 21.6 s of 73.8 s in a balance
    // reaction, half of it begun by no blow). For 3 s after a blow of dv 25 or more (the scoped
    // episode) an NPC's own walking push passed the slow-shove gate as a shove, and the leg push
    // is held for the whole of any reaction.
    //   asked: at this asked speed (u/s) or more, once `quiet` seconds have passed since the
    //          episode's blow, the episode alone no longer counts the NPC as disturbed (hit stun,
    //          a stagger plan and a body faster than asked still do). 0 = off, as before.
    //   push:  1 = while the gate is on and the NPC asks `asked` or more, the leg push stays on
    //          in a reaction that no blow, knockdown or plan began. 0 = held, as before.
    struct BalanceV3EpisodeGate
    {
        float mAsked = 0.0f;
        float mQuiet = 0.4f;
        float mPush = 0.0f;
        bool on() const { return mAsked > 0.0f; }
    };
    // Unset, empty or unreadable fields keep the values above (off).
    BalanceV3EpisodeGate parseBalanceV3EpisodeGate(const char* text);
    const BalanceV3EpisodeGate& balanceV3EpisodeGate();
    // True: the scoped episode counts this NPC as disturbed for the slow-shove gate.
    bool balanceV3EpisodeDisturbs(const BalanceV3EpisodeGate& gate, bool episode, float askedSpeed,
        float sinceBlow);
    // True: the leg push stays on in this running reaction (it is the fighter's own, not a blow's).
    bool balanceV3EpisodePushOn(const BalanceV3EpisodeGate& gate, bool player, bool struck, float askedSpeed);

    // OPENMW_RAGDOLL_BAL3_STEP_SHAPE = "along,across,from_com,swing,freeze": the first catch step
    // after a blow may land up to `along` u from the other foot along the push and `across` u
    // across it, `from_com` u from the centre of mass, swings for at least `swing` s, and its
    // landing stops being re-aimed once the swing is `freeze` through; with it on, every other
    // controller step's re-aimed landing passes the take-off limits (52 u from the other foot,
    // 44 u from the centre of mass) too. along 0 = off (take-off limits only, as before).
    struct BalanceV3StepShape
    {
        float mAlong = 0.0f;
        float mAcross = 38.0f;
        float mFromCom = 48.0f;
        float mSwing = 0.34f;
        float mFreeze = 0.55f;
        bool on() const { return mAlong > 0.0f; }
    };
    BalanceV3StepShape parseBalanceV3StepShape(const char* text);
    const BalanceV3StepShape& balanceV3StepShape();

    // The take-off limits of a controller step's landing (u).
    inline constexpr float sBalanceV3StepApart = 52.0f; // from the other foot
    inline constexpr float sBalanceV3StepFromCom = 44.0f; // from the centre of mass

    // A controller step's landing kept within a stride (flat; `target`'s z is kept), for the
    // take-off and for every re-aim. `shape` null (or off, or no `push`): at most
    // sBalanceV3StepApart from the other foot, then at most sBalanceV3StepFromCom from the centre
    // of mass. With a shape and the push's direction (the first catch step after a blow): at most
    // mAlong from the other foot along the push (either way) and mAcross across it, then at most
    // mFromCom from the centre of mass. `limited`: the landing was moved.
    JPH::RVec3 balanceV3LimitLanding(JPH::RVec3Arg target, JPH::RVec3Arg otherFoot, JPH::RVec3Arg com,
        const BalanceV3StepShape* shape = nullptr, JPH::Vec3Arg push = JPH::Vec3::sZero(), bool* limited = nullptr);

    // OPENMW_RAGDOLL_BAL3_ALT_FOOT = "seconds,load share,gather width" into mAltFootTime,
    // mAltFootLoad, mGatherWidth (unset,
    // empty or unreadable fields keep `settings`' values).
    void parseBalanceV3AltFoot(const char* text, BalanceV3Settings& settings);
    // The switches above that live in the settings: BAL3_SETTLE on widens the small-step filter,
    // BAL3_ALT_FOOT sets the other foot's turn.
    void applyBalanceV3StepSwitches(BalanceV3Settings& settings);

    struct BalanceV3Foot
    {
        JPH::RVec3 mPosition = JPH::RVec3::sZero(); // the foot body's centre (the ankle)
        bool mContact = false; // touching the ground now
        bool mSwinging = false; // in a commanded swing
        float mPhase = 0.0f; // swinging: how far through its swing (0-1; Footfall's phase)
    };

    struct BalanceV3Input
    {
        JPH::RVec3 mCom = JPH::RVec3::sZero(); // whole-body centre of mass
        JPH::Vec3 mComVelocity = JPH::Vec3::sZero();
        float mComHeight = 77.0f; // above the ground under it (u)
        float mGravity = 627.2f; // u/s^2
        std::array<BalanceV3Foot, 2> mFeet{}; // 0 = left, 1 = right
        JPH::Vec3 mFacing = JPH::Vec3::sAxisY(); // horizontal unit
        JPH::Vec3 mDesiredVelocity = JPH::Vec3::sZero(); // what the actor asks for (horizontal)
        float mFootHalfLength = 8.0f; // u, along the facing
        float mFootHalfWidth = 4.0f; // u, across it
        float mStrength = 1.0f; // 0-1: the legs' strength (scales the reach)
        bool mFighting = false; // a drawn weapon near an opponent: the wider stance
        // Steps the body may chain to catch the weight. 1 (stages 1-2): a
        // capture point past one step's reach cannot be captured. More (stage
        // 3, mChainSteps): a step clamped at the reach is still a capture step
        // while the rest lies within what the next steps can catch.
        int mCaptureSteps = 1;
        // Stage 6: the fighting stance is bladed (shield foot forward: the
        // left, 0), mBladeWidth across and mBladeLength along the facing; the
        // stance repair aims at it and a narrow-or-off-shape stance is repaired.
        bool mBladed = false;
        // Stage 6: step-and-drag (the asked velocity under mShuffleMax while
        // bladed): the capture point is taken relative to the asked velocity
        // (a body moving as asked is not falling) and, with no capture need,
        // the feet step to the stance spots around a centre placed ahead.
        bool mFootwork = false;
        // Stage 6: the capture point is taken relative to the asked velocity
        // whenever the actor asks to move (mFootwork implies it), so a
        // reaction caught mid-walk ends once the body moves as asked.
        bool mAskedMotion = false;
    };

    struct BalanceV3Estimate
    {
        bool mValid = false; // false: no foot on the ground (airborne)
        float mOmega = 0.0f; // 1/s
        JPH::RVec3 mCapture = JPH::RVec3::sZero(); // capture point, on the ground plane (z of the feet)
        float mMargin = 0.0f; // u: signed distance capture -> support edge, positive inside
        JPH::RVec3 mPredictedCapture = JPH::RVec3::sZero(); // at the earliest touchdown (now + mSwingMin)
        float mPredictedMargin = 0.0f;
        int mSupportFeet = 0; // feet in contact
        float mStanceWidth = 0.0f; // u: right foot -> left foot across the facing (negative = crossed)
        float mStanceLength = 0.0f; // u: left foot ahead of the right along the facing
        bool mCrossed = false;
        float mLoad[2] = { 0.5f, 0.5f }; // share of the weight over each foot (0-1, sum 1)
    };

    enum class BalanceV3Reason : unsigned char
    {
        None, // balanced: weight shifts within the feet
        Capture, // the capture point leaves the support: a step
        Repair, // narrow or crossed stance, slow: a step back to width
        Swinging, // a foot is in the air already (its landing may be re-aimed)
        CannotCapture, // no reachable step catches it: the fall route
        Airborne, // no foot on the ground
        Footwork, // stage 6: a step-and-drag step toward the stance spot ahead
    };
    const char* balanceV3ReasonName(BalanceV3Reason reason);

    struct BalanceV3Choice
    {
        BalanceV3Reason mReason = BalanceV3Reason::None;
        bool mStep = false; // a step is wanted now
        int mFoot = -1; // 0 = left, 1 = right
        JPH::RVec3 mTarget = JPH::RVec3::sZero(); // the landing (ankle), z of the stance foot
        float mSwingTime = 0.0f; // s
        float mCost[2] = { 0.0f, 0.0f }; // per foot (the lower one was chosen)
        bool mPathBlocked[2] = { false, false };
        bool mCannotCapture = false;
        // Swinging: the swing is early enough (phase < mReaimUntil) for its
        // landing to be re-aimed at mTarget.
        bool mReaim = false;
        // A capture step clamped at the reach that leaves the rest of the
        // weight to the next steps (mCaptureSteps > 1), and how far past
        // the reach the capture point lies (u).
        bool mChained = false;
        float mBeyond = 0.0f;
        // A capture need on both feet (the RAGDOLL_BAL3 step line): each foot's capture step as
        // first worked out landed crossed / was clamped at the reach; the foot was barred as the
        // wrong-side (crossed) one; and the far foot BAL3_ALT_FOOT gave its turn (-1 = none).
        bool mStepCrossed[2] = { false, false };
        bool mStepClamped[2] = { false, false };
        bool mWrongSide[2] = { false, false };
        int mAltFoot = -1;
        // Why BAL3_ALT_FOOT did not give the far foot its turn: 0 no crossed far foot (or off),
        // 1 the near foot neither just stepped nor carries the weight, 2 its own-side landing is
        // crossed, 3 its path is blocked, 4 the step is too short, 5 it ends no nearer the fall;
        // the gain worked out (u, 4 and 5 only), and whether the step chosen is a gathering step.
        int mAltRefused = 0;
        float mAltGain = 0.0f;
        bool mGathered = false;
    };

    // The farthest the capture point may lie past one step's reach for
    // `steps` steps in all to still catch it (u): each further step reaches
    // `reach` while the capture point runs away by e^(omega x swing) during
    // its swing, d(1) = 0, d(k) = (reach + d(k-1)) e^(-omega x swing).
    float balanceV3ChainBound(float reach, float omega, float swingTime, int steps);

    // Stage 6: a foot's spot in the bladed fighting stance around `centre`
    // (flat, z = centre's): the left (shield) foot half the length ahead and
    // half the width to the left, the right one the mirror behind.
    JPH::RVec3 balanceV3BladeSpot(
        const BalanceV3Settings& settings, JPH::RVec3Arg centre, JPH::Vec3Arg facing, int foot);

    // Stage 3: one reaction's clock (pure). A blow (or a step the controller
    // issues) starts it; it ends once the controller has wanted no step for
    // mEndHold with the centre of mass under mSettleSpeed, or after
    // mReactionMax. One stance repair may follow its end; at rest a repair at
    // most every mRepairGap. A knockdown roll dips the legs' strength (the
    // reach) to mDipStrength for mDipTime.
    class BalanceV3Reaction
    {
    public:
        explicit BalanceV3Reaction(const BalanceV3Settings& settings = balanceV3Settings());

        void start();
        void knockdown();
        // One physics step with the controller's reason and the centre of
        // mass speed; true when the reaction ended in this step.
        // Stage 7: `askedMargin` finite = the body is asked to move and this
        // is its capture margin (u), and comSpeed the speed past the request.
        // Then the reaction also ends as soon as nothing is wanted with the
        // margin >= 0, or the body moves as asked (comSpeed under
        // mSettleSpeed, no foot swinging), once a capture step has landed, or
        // after mMinReaction when none was taken (no end hold). NaN (NPCs):
        // today's rule.
        bool step(BalanceV3Reason reason, float comSpeed, float dt,
            float askedMargin = std::numeric_limits<float>::quiet_NaN());
        // Stage 7: the reaction's capture steps (issued, landed), for the
        // early end above.
        void captureIssued() { ++mIssued; }
        void captureLanded() { ++mLanded; }
        // Any controller step of this reaction landed (capture or cannot
        // capture's clamped step): the give-up's count.
        void stepLanded() { ++mStepsLanded; }
        int stepsLanded() const { return mStepsLanded; }
        bool running() const { return mRunning; }
        float age() const { return mAge; }
        float dipLeft() const { return mDipLeft; }
        // The legs' strength with the knockdown dip.
        float strength(float legs) const;
        bool repairAllowed() const;
        void repairTaken();
        void reset();

    private:
        BalanceV3Settings mSettings;
        bool mRunning = false;
        float mAge = 0.0f;
        float mQuiet = 0.0f;
        float mDipLeft = 0.0f;
        int mRepairBudget = 0;
        float mSinceRepair = 1e3f;
        int mIssued = 0;
        int mLanded = 0;
        int mStepsLanded = 0;
    };

    // One per powered body. update() each physics step: the estimate, then the
    // choice (with the repair delay's clock); nothing is driven by it.
    class BalanceController
    {
    public:
        explicit BalanceController(const BalanceV3Settings& settings = balanceV3Settings());

        BalanceV3Estimate estimate(const BalanceV3Input& input) const;
        // Stateless choice from one estimate (repair needs the clock: see update()).
        BalanceV3Choice choose(const BalanceV3Input& input, const BalanceV3Estimate& estimate, bool repairDue) const;
        // Estimate + choose, with the repair delay counted over calls.
        const BalanceV3Choice& update(const BalanceV3Input& input, float dt);
        void reset();

        const BalanceV3Estimate& lastEstimate() const { return mEstimate; }
        const BalanceV3Choice& lastChoice() const { return mChoice; }
        const BalanceV3Settings& settings() const { return mSettings; }

    private:
        BalanceV3Settings mSettings;
        BalanceV3Estimate mEstimate;
        BalanceV3Choice mChoice;
        float mNarrowTime = 0.0f;
        int mLastCaptureFoot = -1;
        int mRepeatCaptureCount = 0;
        float mSinceCaptureEnd = 10.0f;
        std::array<bool, 2> mWasSwinging{ false, false };
        int mGatherSwing = -1; // the foot in the air on a gathering step
    };

    // "margin=.. pmargin=.. width=.. crossed=.. load=l,r want=<reason> foot=.. target=x,y swing=.. cost=a,b
    // blocked=a,b" for the RAGDOLL_BAL3 line.
    std::string describeBalanceV3(const BalanceV3Estimate& estimate, const BalanceV3Choice& choice);
}

#endif
