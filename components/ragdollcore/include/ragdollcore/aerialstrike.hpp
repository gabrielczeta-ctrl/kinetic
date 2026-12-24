#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_AERIALSTRIKE_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_AERIALSTRIKE_HPP

#include <ragdollcore/kickpath.hpp>

#include <array>

// AERIAL-01 (user 2026-12-13: "more agile/acrobatic aerial attacks", one of
// the "animations we're missing"): what the legs and the trunk do while a
// blow is thrown in a jump, as shapes that can be tested without the engine.
// A strike in the air: the knees tuck and the trunk coils away from the cut
// in the wind-up, and in the cut the body snaps open - the trunk turns into
// the cut, the hips a moment ahead, and the legs move against it. A cut that
// comes down on the way down is the plunge: arched back, then folded forward
// over legs that trail. The kick in the air is the flying kick: one leg
// driven at the aim, the other tucked, the trunk leaning back.
// Everything here lets go before the touchdown (AerialFade), so the landing
// is the jump's own.
//
// Pure: no Jolt or engine types. Lengths in one unit (the caller's), times
// in seconds, angles in radians. Points are KickPoints: from the leg's own
// hip joint in the actor's frame - forward along its facing, side to its
// right, up.

namespace RagdollCore
{
    // When the shapes let go of the body.
    struct AerialFade
    {
        // Nothing of the shape is left from this long before the predicted
        // touchdown (the landing reach's window: the feet are the landing's).
        float mClear = 0.25f;
        // The shape fades over this long before that.
        float mSpan = 0.15f;
        // The shape comes in over this much air time after the take-off.
        float mAirIn = 0.1f;
    };

    // 1 high in the air, 0 from AerialFade::mClear before the touchdown.
    // A time below 0 is no touchdown in sight: 1.
    float aerialTouchdownWeight(float timeToTouchdown, const AerialFade& fade);

    // The share of the full shape an Acrobatics skill (0..1) gets: half of
    // it with none, all of it at 1. Never nothing.
    float aerialSkillShare(float skill);

    // Where a cut goes, as the body reads it.
    struct AerialCut
    {
        // The cut's travel across the body: -1 to the left, 1 to the right,
        // 0 straight (a thrust, a straight chop).
        float mSide = 0.0f;
        // 0..1: a cut that comes down while the body falls (the plunge).
        float mPlunge = 0.0f;
    };
    // From the wheel's drag (the wind-up's direction: the cut travels the
    // other way, cutwheel.hpp AttackLine) and the body's vertical speed
    // (u/s, up positive): a cut wound up above comes down, and is a plunge
    // by how fast the body falls (none slower than 60 u/s, all from 260).
    AerialCut aerialCutFromDrag(float dragRight, float dragUp, float verticalSpeed);

    // The strike's hold on the body, 0..1: in over 0.1 s while a strike
    // winds up or cuts, out over 0.25 s after it.
    float stepAerialPresence(float presence, bool striking, float dt);

    enum class AerialStage
    {
        None, // no strike (the guard, the return to it)
        Wind,
        Cut,
    };

    // The strike's place as the body follows it. The planners' own places
    // jump - a chained attack goes from a finished cut to a new wind-up in
    // one step, a dragged wind-up changes its line - and the body cannot:
    // the wind-up's place moves at most 6 a second, the cut's rises at most
    // 12 a second and falls 5, the direction turns 6 a second. In a cut the
    // wind-up stays where it was; with no strike everything stays.
    struct AerialRoute
    {
        float mWind = 0.0f, mCut = 0.0f;
        AerialCut mDirection;
    };
    // `fresh`: nothing of an earlier strike is left on the body (the
    // presence was 0) - the route starts at this strike's own place.
    void stepAerialRoute(AerialRoute& route, AerialStage stage, float wind, float cut, const AerialCut& direction,
        bool fresh, float dt);

    struct AerialStrikeInput
    {
        bool mAirborne = false; // in a jump (not a knockdown, not a fall as a ragdoll)
        float mAirTime = 0.0f; // s since the take-off
        float mTimeToTouchdown = -1.0f; // s; < 0 none in sight
        float mPresence = 0.0f; // stepAerialPresence
        // The strike (an AerialRoute's): the wind-up's place, then the cut's
        // (the wind-up kept where it was when the cut began).
        float mWind = 0.0f, mCut = 0.0f;
        AerialCut mDirection;
        float mSkill = 0.0f; // Acrobatics, 0..1
        // x the shape: how heavy the strike is (a jab less than a cross),
        // times the switch's amount. 0..2; with the skill's share never
        // more than the full shape.
        float mAmount = 1.0f;
        float mLegLength = 1.0f; // hip joint to foot with the leg straight
        AerialFade mFade;
    };

    struct AerialLeg
    {
        KickPoint mFoot;
        // The way the knee bends, a unit vector in the forward/up plane.
        float mKneeForward = 1.0f, mKneeUp = 0.0f;
    };

    struct AerialStrikeSample
    {
        // 0..1: the share of this shape over the jump's own pose (the legs'
        // targets and the trunk's angles alike). 0 on the ground and from
        // AerialFade::mClear before the touchdown.
        float mWeight = 0.0f;
        std::array<AerialLeg, 2> mLegs; // left, right
        // The trunk over the pelvis, which keeps the actor's facing: the
        // turn (> 0 to the right, as the wheel's chest turn), the same for
        // the low spine (the hips lead the cut), and the pitch (> 0 forward,
        // < 0 arched back).
        float mTwist = 0.0f, mTwistLead = 0.0f, mPitch = 0.0f;
    };

    AerialStrikeSample aerialStrike(const AerialStrikeInput& input);

    // The flying kick: the kick key in the air.
    struct AerialKickInput
    {
        float mChamber = 0.12f, mStrike = 0.14f, mRecover = 0.26f;
        float mLegLength = 1.0f;
        KickPoint mStart; // the kicking foot when the kick began
        KickPoint mAim; // what the foot drives at (the target, or along the travel)
        float mSkill = 0.0f; // Acrobatics, 0..1
        bool mAirborne = true;
        float mTimeToTouchdown = -1.0f;
        AerialFade mFade;
    };

    struct AerialKickSample
    {
        KickPhase mPhase = KickPhase::Done;
        AerialLeg mKick; // the kicking leg
        // The other leg, tucked under the body: its foot from its own hip,
        // the side counted outward (away from the other leg).
        AerialLeg mTuck;
        // 0..1: each leg's share over the jump's own pose. The kicking leg
        // is the kick's from the start (its path begins where the foot is);
        // the other is drawn up through the chamber. Both are 0 from the
        // kick's end and from AerialFade::mClear before the touchdown.
        float mKickWeight = 0.0f, mTuckWeight = 0.0f;
        // The trunk's pitch with its weight in it: < 0 leaning back.
        float mPitch = 0.0f;
    };

    float aerialKickDuration(const AerialKickInput& input);
    // The path the kicking foot follows: RagdollCore::kickPath's chamber and
    // strike with no weight shift, drawn back to a bent leg under the hip.
    KickPathInput aerialKickPathInput(const AerialKickInput& input);
    // Whether the flight left is long enough for the chamber and the strike
    // before the shapes let go (or no touchdown is in sight).
    bool aerialKickHasTime(const AerialKickInput& input);
    // The flying kick's clock one step on. With `hold`, a kick that has not
    // landed keeps its leg out: the clock stops at the strike's end while
    // the body flies, so the foot stays where it struck until it meets the
    // target or the landing takes the legs back (the touchdown fade). A
    // kick that has landed, or a body no longer in the air, runs on into
    // the recover.
    float stepAerialKickTime(const AerialKickInput& input, float time, float dt, bool landed, bool hold);
    AerialKickSample aerialKick(const AerialKickInput& input, float time);
}

#endif
