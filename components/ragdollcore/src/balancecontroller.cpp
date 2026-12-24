#include <ragdollcore/balancecontroller.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace RagdollCore
{
    namespace
    {
        // Feet this far onto the wrong side of each other (across the facing)
        // count as crossed: a dead band so feet side by side in a line do not
        // flicker between crossed and not.
        constexpr float sCrossDeadBand = 2.0f;
        // The capture point's height floor: a body nearly on the ground still
        // gets a finite omega.
        constexpr float sMinHeight = 20.0f;
        // The repair clock's tolerance (0.1 s steps summed in float).
        constexpr float sClockSlack = 1e-4f;

        struct V2
        {
            float x = 0.0f;
            float y = 0.0f;
        };

        V2 operator+(V2 a, V2 b)
        {
            return { a.x + b.x, a.y + b.y };
        }
        V2 operator-(V2 a, V2 b)
        {
            return { a.x - b.x, a.y - b.y };
        }
        V2 operator*(V2 a, float s)
        {
            return { a.x * s, a.y * s };
        }
        float dot(V2 a, V2 b)
        {
            return a.x * b.x + a.y * b.y;
        }
        float cross(V2 a, V2 b)
        {
            return a.x * b.y - a.y * b.x;
        }
        float length(V2 a)
        {
            return std::sqrt(dot(a, a));
        }

        V2 flat(JPH::RVec3Arg v)
        {
            return { static_cast<float>(v.GetX()), static_cast<float>(v.GetY()) };
        }
        V2 flat(JPH::Vec3Arg v)
        {
            return { v.GetX(), v.GetY() };
        }
        JPH::RVec3 lift(V2 v, double z)
        {
            return JPH::RVec3(static_cast<JPH::Real>(v.x), static_cast<JPH::Real>(v.y), static_cast<JPH::Real>(z));
        }

        // The horizontal frame: the facing (forward) and its left (up x facing).
        struct Frame
        {
            V2 mForward{ 0.0f, 1.0f };
            V2 mLeft{ -1.0f, 0.0f };
            V2 mFoot[2];
        };

        Frame frameOf(const BalanceV3Input& input)
        {
            Frame frame;
            const V2 facing = flat(input.mFacing);
            if (const float l = length(facing); l > 1e-4f && std::isfinite(l))
                frame.mForward = facing * (1.0f / l);
            frame.mLeft = { -frame.mForward.y, frame.mForward.x };
            frame.mFoot[0] = flat(input.mFeet[0].mPosition);
            frame.mFoot[1] = flat(input.mFeet[1].mPosition);
            return frame;
        }

        // Andrew's monotone chain: the convex hull, counter-clockwise, no
        // collinear points.
        std::vector<V2> convexHull(std::vector<V2> points)
        {
            std::sort(points.begin(), points.end(),
                [](V2 a, V2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
            if (points.size() < 3)
                return points;
            std::vector<V2> hull(points.size() * 2);
            std::size_t k = 0;
            for (const V2& p : points)
            {
                while (k >= 2 && cross(hull[k - 1] - hull[k - 2], p - hull[k - 2]) <= 0.0f)
                    --k;
                hull[k++] = p;
            }
            for (std::size_t i = points.size() - 1, t = k + 1; i > 0; --i)
            {
                const V2& p = points[i - 1];
                while (k >= t && cross(hull[k - 1] - hull[k - 2], p - hull[k - 2]) <= 0.0f)
                    --k;
                hull[k++] = p;
            }
            hull.resize(k - 1);
            return hull;
        }

        V2 closestOnSegment(V2 p, V2 a, V2 b, float* along = nullptr)
        {
            const V2 ab = b - a;
            const float l2 = dot(ab, ab);
            const float t = l2 > 1e-8f ? std::clamp(dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
            if (along)
                *along = t;
            return a + ab * t;
        }

        // Signed distance from p to the hull's edge (positive inside) and the
        // hull point nearest p (p itself when inside).
        float signedDistance(const std::vector<V2>& hull, V2 p, V2& nearest)
        {
            nearest = p;
            if (hull.empty())
                return 0.0f;
            if (hull.size() == 1)
            {
                nearest = hull[0];
                return -length(p - hull[0]);
            }
            bool inside = hull.size() >= 3;
            float best = 1e30f;
            V2 bestPoint = hull[0];
            for (std::size_t i = 0; i < hull.size(); ++i)
            {
                const V2 a = hull[i];
                const V2 b = hull[(i + 1) % hull.size()];
                if (cross(b - a, p - a) < 0.0f)
                    inside = false;
                const V2 c = closestOnSegment(p, a, b);
                const float d = length(p - c);
                if (d < best)
                {
                    best = d;
                    bestPoint = c;
                }
            }
            if (inside)
                return best;
            nearest = bestPoint;
            return -best;
        }

        std::vector<V2> supportHull(const BalanceV3Input& input, const Frame& frame)
        {
            const float halfLength = std::max(0.5f, input.mFootHalfLength);
            const float halfWidth = std::max(0.5f, input.mFootHalfWidth);
            std::vector<V2> corners;
            for (std::size_t i = 0; i < 2; ++i)
            {
                if (!input.mFeet[i].mContact)
                    continue;
                for (const float a : { -halfLength, halfLength })
                    for (const float w : { -halfWidth, halfWidth })
                        corners.push_back(frame.mFoot[i] + frame.mForward * a + frame.mLeft * w);
            }
            return convexHull(std::move(corners));
        }

        float reachOf(const BalanceV3Input& input, const BalanceV3Settings& s)
        {
            const float strength = std::isfinite(input.mStrength) ? std::clamp(input.mStrength, 0.05f, 1.0f) : 1.0f;
            return std::max(1.0f, s.mReach * strength);
        }

        float aimedWidth(const BalanceV3Input& input, const BalanceV3Settings& s)
        {
            return std::max(s.mMinStanceWidth, input.mFighting ? s.mFightStanceWidth : s.mStanceWidth);
        }

        float swingTimeFor(float travel, float reach, const BalanceV3Settings& s)
        {
            const float t = std::clamp(travel / std::max(1.0f, reach), 0.0f, 1.0f);
            return s.mSwingMin + (s.mSwingMax - s.mSwingMin) * t;
        }

        // A straight path from a to b passes through the planted foot p when
        // a point inside the path (not an end: a foot leaving the other's side
        // is not blocked by it) comes closer than `clear`.
        bool pathBlocked(V2 a, V2 b, V2 p, float clear)
        {
            if (dot(b - a, b - a) < 1e-6f)
                return false;
            float t = 0.0f;
            const V2 c = closestOnSegment(p, a, b, &t);
            if (t <= 1e-3f || t >= 1.0f - 1e-3f)
                return false;
            return length(p - c) < clear;
        }

        struct Step
        {
            V2 mTarget;
            float mTravel = 0.0f;
            float mCost = 0.0f;
            bool mBlocked = false;
            bool mCrossed = false;
            bool mClamped = false;
            float mBeyond = 0.0f; // u: the wanted landing past the reach (clamped)
        };

        // The common tail of a step: crossed landing, blocked path, travel, cost.
        void scoreStep(Step& step, int foot, const Frame& frame, const BalanceV3Input& input,
            const BalanceV3Estimate& estimate, const BalanceV3Settings& s)
        {
            const V2 own = frame.mFoot[foot];
            const V2 other = frame.mFoot[1 - foot];
            const float side = foot == 0 ? 1.0f : -1.0f;
            step.mCrossed = dot(step.mTarget - other, frame.mLeft) * side < -sCrossDeadBand;
            const float clear = s.mPathClear * 2.0f * std::max(0.5f, input.mFootHalfWidth);
            step.mBlocked = pathBlocked(own, step.mTarget, other, clear);
            step.mTravel = length(step.mTarget - own);
            step.mCost = step.mTravel + (step.mBlocked ? s.mBlockedCost : 0.0f)
                + estimate.mLoad[foot] * s.mLoadedCost + (step.mCrossed ? s.mCrossCost : 0.0f);
            // BAL3_TUNE lift_cost: while this foot is up only the other holds the weight; the
            // further the predicted capture lies outside it, the worse the lift (people step the
            // trailing foot through, not the front foot again).
            if (s.mLiftCost > 0.0f && estimate.mValid)
            {
                const float footRadius = 2.0f * std::max(0.5f, input.mFootHalfWidth);
                const float outside = std::max(0.0f, length(flat(estimate.mPredictedCapture) - other) - footRadius);
                step.mCost += s.mLiftCost * outside;
            }
        }

        // The distance between the foot centres (flat).
        float feetApart(const BalanceV3Input& input)
        {
            return length(flat(input.mFeet[0].mPosition) - flat(input.mFeet[1].mPosition));
        }

        // BAL3_TUNE max_stance: a stance wider than this wants gathering in (not bladed: stage 6's
        // own shape rules cover a bladed stance).
        bool tooWide(const BalanceV3Input& input, const BalanceV3Settings& s)
        {
            return s.mMaxStance > 0.0f && !input.mBladed && feetApart(input) > s.mMaxStance;
        }

        // A capture step for `foot` around the other (stance) foot: the
        // predicted capture point plus the overshoot away from the stance foot
        // (he steps a little past it and stops, root-causes part 2 section 2
        // "Where"), at least the aimed width on its own side of the stance foot
        // unless the capture lies beyond the stance foot's far side (then a
        // crossover, at its cost), at most the reach from the stance foot.
        // `allowCrossover` false (a foot already in the air being re-aimed):
        // it lands on its own side whatever the capture point does; the next
        // step, by the other foot, takes the rest (bench s3-c
        // guard-chest-back-s3_solid: a swing re-aimed across the stance foot
        // landed 45 u crossed and the body never settled).
        Step captureStep(int foot, const Frame& frame, const BalanceV3Input& input, const BalanceV3Estimate& estimate,
            const BalanceV3Settings& s, bool allowCrossover = true, float gatherWidth = 0.0f)
        {
            // gatherWidth > 0, a gathering step: this wide on its own side instead of the aimed
            // width, and no asked-movement lead.
            Step step;
            const V2 stance = frame.mFoot[1 - foot];
            const V2 capture = flat(estimate.mPredictedCapture);
            V2 away = capture - stance;
            if (length(away) < 1e-3f)
                away = flat(input.mComVelocity);
            if (length(away) < 1e-3f)
                away = frame.mForward;
            away = away * (1.0f / length(away));
            step.mTarget = capture + away * s.mOvershoot;
            // BAL3_TUNE asked_lead: the capture point is taken relative to the asked motion, so
            // the landing goes where the moving body will be at touchdown.
            if (s.mAskedLead > 0.0f && input.mAskedMotion && !(gatherWidth > 0.0f))
            {
                const V2 desired = flat(input.mDesiredVelocity);
                if (std::isfinite(desired.x) && std::isfinite(desired.y))
                {
                    const float swing = swingTimeFor(length(step.mTarget - frame.mFoot[foot]), reachOf(input, s), s);
                    step.mTarget = step.mTarget + desired * (s.mAskedLead * swing);
                }
            }

            const float side = foot == 0 ? 1.0f : -1.0f;
            const float width = gatherWidth > 0.0f ? gatherWidth : aimedWidth(input, s);
            const float lateral = dot(step.mTarget - stance, frame.mLeft) * side;
            const float captureLateral = dot(capture - stance, frame.mLeft) * side;
            const bool crossover = allowCrossover && captureLateral < -std::max(0.5f, input.mFootHalfWidth);
            if (lateral < width && !crossover)
                step.mTarget = step.mTarget + frame.mLeft * (side * (width - lateral));
            else if (crossover && lateral < -26.0f)
                step.mTarget = step.mTarget + frame.mLeft * (side * (-26.0f - lateral));

            const float reach = reachOf(input, s);
            const V2 fromStance = step.mTarget - stance;
            if (const float d = length(fromStance); d > reach)
            {
                step.mTarget = stance + fromStance * (reach / d);
                step.mClamped = true;
                step.mBeyond = d - reach;
            }
            scoreStep(step, foot, frame, input, estimate, s);
            return step;
        }

        // Stage 6: the bladed spot of `foot` around `centre` (flat).
        V2 bladeSpot(const BalanceV3Settings& s, const Frame& frame, V2 centre, int foot)
        {
            const float sign = foot == 0 ? 1.0f : -1.0f;
            return centre + frame.mForward * (sign * 0.5f * s.mBladeLength) + frame.mLeft * (sign * 0.5f * s.mBladeWidth);
        }

        // A repair step for `foot`: back out to the aimed width on its own side
        // of the other foot, keeping its place along the facing (0:35.9, 1:19.7:
        // the feet come together or cross and nothing steps them apart).
        // Crossed feet: the foot goes to its own side of the centre of mass,
        // half the aimed width out, even if that leaves it narrow (the next
        // repair takes the other foot). Stepping it the whole width past the
        // other foot put both feet on one side of the weight (bench s3-a
        // guard-crossed: a 53 u repair, then capture steps that crossed again).
        Step repairStep(int foot, const Frame& frame, const BalanceV3Input& input, const BalanceV3Estimate& estimate,
            const BalanceV3Settings& s)
        {
            Step step;
            // Stage 6, fighting: the foot goes to its bladed spot around the
            // centre of mass (0:42: he stood square, feet close; a shield
            // fighter stands shield foot forward, 35-45 u between the feet).
            // Both spots lie on their own sides of the weight, so this also
            // undoes crossed feet.
            if (input.mBladed)
            {
                step.mTarget = bladeSpot(s, frame, flat(input.mCom), foot);
                scoreStep(step, foot, frame, input, estimate, s);
                return step;
            }
            const V2 own = frame.mFoot[foot];
            const V2 stance = frame.mFoot[1 - foot];
            // BAL3_TUNE max_stance: a wide stance (a lunge) gathers in - this foot goes to the
            // far side of the weight from the other, its distance from the other foot between
            // the aimed width and 0.8 x max_stance.
            if (tooWide(input, s) && !estimate.mCrossed)
            {
                V2 dir = flat(input.mCom) - stance;
                const float d = length(dir);
                if (d > 1e-3f)
                {
                    dir = dir * (1.0f / d);
                    const float hi = std::max(aimedWidth(input, s), 0.8f * s.mMaxStance);
                    step.mTarget = stance + dir * std::clamp(2.0f * d, aimedWidth(input, s), hi);
                    scoreStep(step, foot, frame, input, estimate, s);
                    return step;
                }
            }
            const float side = foot == 0 ? 1.0f : -1.0f;
            const float lateral = dot(own - stance, frame.mLeft) * side;
            float wanted = aimedWidth(input, s) - lateral; // across, toward its own side
            if (estimate.mCrossed)
            {
                const float fromCom = dot(own - flat(input.mCom), frame.mLeft) * side;
                wanted = 0.5f * aimedWidth(input, s) - fromCom;
            }
            step.mTarget = own + frame.mLeft * (side * wanted);
            scoreStep(step, foot, frame, input, estimate, s);
            return step;
        }

        void fill(BalanceV3Choice& choice, int foot, const Step& step, const BalanceV3Input& input,
            const BalanceV3Settings& s)
        {
            choice.mStep = true;
            choice.mFoot = foot;
            choice.mTarget = lift(step.mTarget, input.mFeet[static_cast<std::size_t>(1 - foot)].mPosition.GetZ());
            choice.mSwingTime = swingTimeFor(step.mTravel, reachOf(input, s), s);
        }

        bool narrowOrCrossed(const BalanceV3Estimate& estimate, const BalanceV3Settings& s)
        {
            return estimate.mStanceWidth < s.mMinStanceWidth || estimate.mCrossed;
        }

        // A stance that wants a repair: narrow or crossed; stage 6 bladed,
        // also a stance off its shape by more than the slack (square feet,
        // the wrong foot forward, too narrow across).
        bool stanceOff(const BalanceV3Input& input, const BalanceV3Estimate& estimate, const BalanceV3Settings& s)
        {
            if (narrowOrCrossed(estimate, s) || tooWide(input, s))
                return true;
            return input.mBladed
                && (std::abs(estimate.mStanceLength - s.mBladeLength) > s.mBladeSlack
                    || estimate.mStanceWidth < s.mBladeWidth - s.mBladeSlack);
        }

        // Stage 6, step-and-drag: the stance centre ahead of the centre of
        // mass by the asked velocity x mShuffleLook (at most a footwork
        // step); the foot that leads the motion steps to its bladed spot
        // there first, the other follows the same way; the spots keep the
        // stance, so the feet never pass, close or cross (0:18.7, 0:42: he
        // closed in with an ordinary alternating walk). No step when both are
        // within mShuffleMinStep, or the only step would cross or pass
        // through the other foot.
        bool footworkStep(const Frame& frame, const BalanceV3Input& input, const BalanceV3Estimate& estimate,
            const BalanceV3Settings& s, int lastFoot, int& footOut, Step& stepOut, float cost[2], bool blocked[2])
        {
            V2 desired = flat(input.mDesiredVelocity);
            if (!std::isfinite(desired.x) || !std::isfinite(desired.y))
                desired = {};
            const float speed = length(desired);
            V2 shift = desired * std::max(0.0f, s.mShuffleLook);
            if (const float l = length(shift); l > s.mShuffleMaxStep && l > 0.0f)
                shift = shift * (s.mShuffleMaxStep / l);
            const V2 com = flat(input.mCom);
            const V2 centre = com + shift;
            const V2 along = speed > 1e-3f ? desired * (1.0f / speed) : frame.mForward;
            const int front = dot(frame.mFoot[0] - com, along) >= dot(frame.mFoot[1] - com, along) ? 0 : 1;
            const float currentApart = feetApart(input);
            const float bladeApart = std::hypot(s.mBladeWidth, s.mBladeLength);
            // Lead with the front foot from a compact stance, then alternate /
            // drag the rear foot up once the lead foot just landed or the stance
            // has opened past the bladed shape (prevents 3-5x same-foot repeats
            // stretching stances into 65-79 u splits).
            const bool dragRearFirst = (lastFoot == front) || (currentApart > bladeApart + 8.0f);
            const int order[2] = { dragRearFirst ? (1 - front) : front, dragRearFirst ? front : (1 - front) };
            for (const int foot : order)
            {
                Step step;
                const V2 own = frame.mFoot[foot];
                V2 way = bladeSpot(s, frame, centre, foot) - own;
                const float error = length(way);
                if (error > s.mShuffleMaxStep && error > 0.0f)
                    way = way * (s.mShuffleMaxStep / error);
                step.mTarget = own + way;
                scoreStep(step, foot, frame, input, estimate, s);
                cost[foot] = step.mCost;
                blocked[foot] = step.mBlocked;
                if (error < s.mShuffleMinStep || step.mCrossed || step.mBlocked)
                    continue;
                const float nextApart = length(step.mTarget - frame.mFoot[1 - foot]);
                if (currentApart > bladeApart + 16.0f && nextApart > currentApart + 1.0f)
                    continue;
                footOut = foot;
                stepOut = step;
                return true;
            }
            return false;
        }
    }

    BalanceV3Settings parseBalanceV3Settings(const char* text)
    {
        return parseBalanceV3Settings(text, BalanceV3Settings{});
    }

    BalanceV3Settings parseBalanceV3Settings(const char* text, const BalanceV3Settings& base)
    {
        BalanceV3Settings settings = base;
        if (!text || !*text)
            return settings;
        float* const fields[] = { &settings.mMargin, &settings.mOvershoot, &settings.mMinStanceWidth,
            &settings.mStanceWidth, &settings.mFightStanceWidth, &settings.mReach, &settings.mSwingMin,
            &settings.mSwingMax, &settings.mPathClear, &settings.mBlockedCost, &settings.mLoadedCost,
            &settings.mCrossCost, &settings.mRepairDelay, &settings.mRepairSpeed, &settings.mChainSteps,
            &settings.mReaimUntil, &settings.mSettleSpeed, &settings.mEndHold, &settings.mDipStrength,
            &settings.mDipTime, &settings.mReactionMax, &settings.mRepairGap, &settings.mKnockdownFalls,
            &settings.mMinReaction, &settings.mIdleRepair, &settings.mGiveUpSteps, &settings.mGiveUpHold,
            &settings.mNpcAsked, &settings.mKneeRise, &settings.mLiftCost, &settings.mAskedLead,
            &settings.mAskedEnd, &settings.mMaxStance, &settings.mStillSpeed, &settings.mReaimRemaining,
            &settings.mAskedRelease, &settings.mGiveUpMinHold, &settings.mFeetHold, &settings.mTrailLift,
            &settings.mBackMax, &settings.mSideMax, &settings.mNpcRunMax, &settings.mFlatSagFrom,
            &settings.mFlatSagFull, &settings.mRestMargin, &settings.mClipHold,
            &settings.mSettleAlternate, &settings.mGaitAlternate, &settings.mCalmStride };
        const char* at = text;
        for (float* field : fields)
        {
            const char* end = at;
            while (*end && *end != ',')
                ++end;
            std::string piece(at, end);
            const auto first = piece.find_first_not_of(" \t");
            const auto last = piece.find_last_not_of(" \t");
            piece = first == std::string::npos ? std::string() : piece.substr(first, last - first + 1);
            if (!piece.empty())
            {
                char* stop = nullptr;
                const float value = std::strtof(piece.c_str(), &stop);
                // A bad number (or a negative one: every field is a distance,
                // a time or a cost) keeps the default.
                if (stop && *stop == '\0' && std::isfinite(value) && value >= 0.0f)
                    *field = value;
            }
            if (!*end)
                break;
            at = end + 1;
        }
        if (settings.mSwingMax < settings.mSwingMin)
            settings.mSwingMax = settings.mSwingMin;
        settings.mChainSteps = std::clamp(std::round(settings.mChainSteps), 1.0f, 8.0f);
        settings.mDipStrength = std::clamp(settings.mDipStrength, 0.05f, 1.0f);
        settings.mGiveUpSteps = std::clamp(std::round(settings.mGiveUpSteps), 0.0f, 8.0f);
        return settings;
    }

    bool balanceV3GivesUp(const BalanceV3Settings& settings, int stepsLanded, float cannotTime)
    {
        const int steps = static_cast<int>(settings.mGiveUpSteps);
        if (steps <= 0)
            return true;
        if (stepsLanded >= steps)
            return !(settings.mGiveUpMinHold > 0.0f)
                || (std::isfinite(cannotTime) && cannotTime + 1e-4f >= settings.mGiveUpMinHold);
        return std::isfinite(cannotTime) && cannotTime + 1e-4f >= settings.mGiveUpHold;
    }

    void parseBalanceV6Settings(const char* text, BalanceV3Settings& settings)
    {
        if (!text || !*text)
            return;
        float* const fields[] = { &settings.mBladeWidth, &settings.mBladeLength, &settings.mBladeSlack,
            &settings.mShuffleMax, &settings.mShuffleLook, &settings.mShuffleMinStep, &settings.mShuffleMaxStep,
            &settings.mFightCrouch, &settings.mFightKnee, &settings.mRootRamp };
        const char* at = text;
        for (float* field : fields)
        {
            const char* end = at;
            while (*end && *end != ',')
                ++end;
            std::string piece(at, end);
            const auto first = piece.find_first_not_of(" \t");
            const auto last = piece.find_last_not_of(" \t");
            piece = first == std::string::npos ? std::string() : piece.substr(first, last - first + 1);
            if (!piece.empty())
            {
                char* stop = nullptr;
                const float value = std::strtof(piece.c_str(), &stop);
                if (stop && *stop == '\0' && std::isfinite(value) && value >= 0.0f)
                    *field = value;
            }
            if (!*end)
                break;
            at = end + 1;
        }
        settings.mShuffleMaxStep = std::max(settings.mShuffleMaxStep, settings.mShuffleMinStep);
        settings.mFightCrouch = std::min(settings.mFightCrouch, 20.0f);
        settings.mFightKnee = std::min(settings.mFightKnee, 60.0f);
    }

    JPH::RVec3 balanceV3BladeSpot(
        const BalanceV3Settings& settings, JPH::RVec3Arg centre, JPH::Vec3Arg facing, int foot)
    {
        BalanceV3Input input;
        input.mFacing = facing;
        const Frame frame = frameOf(input);
        return lift(bladeSpot(settings, frame, flat(centre), foot == 0 ? 0 : 1), centre.GetZ());
    }

    float balanceV3ChainBound(float reach, float omega, float swingTime, int steps)
    {
        if (!(reach > 0.0f) || !(omega > 0.0f) || !std::isfinite(reach) || !std::isfinite(omega))
            return 0.0f;
        const float shrink = std::exp(-omega * std::max(0.0f, std::isfinite(swingTime) ? swingTime : 0.0f));
        float bound = 0.0f;
        for (int k = 1; k < steps; ++k)
            bound = (reach + bound) * shrink;
        return bound;
    }

    namespace
    {
        // "a,b,c" into `values`: a field that is not a finite number keeps its value (a lone
        // "0" switches a rule off without a word about the fields it leaves out).
        void readFields(const char* text, float* values, std::size_t count)
        {
            if (!text)
                return;
            const char* at = text;
            for (std::size_t i = 0; i < count; ++i)
            {
                char* end = nullptr;
                const float value = std::strtof(at, &end);
                if (end != at && std::isfinite(value))
                    values[i] = value;
                while (*at && *at != ',')
                    ++at;
                if (!*at)
                    break;
                ++at;
            }
        }
    }

    BalanceV3Settle parseBalanceV3Settle(const char* text)
    {
        BalanceV3Settle settle;
        float values[3] = { settle.mSeconds, settle.mMargin, settle.mSpeed };
        readFields(text, values, 3);
        settle.mSeconds = std::clamp(values[0], 0.0f, 2.0f);
        settle.mMargin = values[1];
        settle.mSpeed = std::max(0.0f, values[2]);
        return settle;
    }

    const BalanceV3Settle& balanceV3Settle()
    {
        static const auto settle_tuned
            = tuned([] { return parseBalanceV3Settle(tuningText("OPENMW_RAGDOLL_BAL3_SETTLE")); });
        return settle_tuned.get();
    }

    bool balanceV3SettleHolds(const BalanceV3Settle& settle, float sinceLanding, float margin, float comSpeed,
        bool cannotCapture, bool newBlow)
    {
        if (!settle.on() || !(sinceLanding < settle.mSeconds))
            return false;
        if (cannotCapture || newBlow)
            return false;
        // The body is really going (an unreadable number counts as going: no hold).
        if (!std::isfinite(margin) || margin < settle.mMargin)
            return false;
        if (!std::isfinite(comSpeed) || comSpeed > settle.mSpeed)
            return false;
        return true;
    }

    BalanceV3EpisodeGate parseBalanceV3EpisodeGate(const char* text)
    {
        BalanceV3EpisodeGate gate;
        float values[3] = { gate.mAsked, gate.mQuiet, gate.mPush };
        readFields(text, values, 3);
        gate.mAsked = std::isfinite(values[0]) ? std::clamp(values[0], 0.0f, 400.0f) : 0.0f;
        gate.mQuiet = std::isfinite(values[1]) ? std::clamp(values[1], 0.0f, 3.0f) : 0.4f;
        gate.mPush = std::isfinite(values[2]) && values[2] > 0.0f ? 1.0f : 0.0f;
        return gate;
    }

    const BalanceV3EpisodeGate& balanceV3EpisodeGate()
    {
        static const auto gate_tuned
            = tuned([] { return parseBalanceV3EpisodeGate(tuningText("OPENMW_RAGDOLL_BAL3_EPISODE_GATE")); });
        return gate_tuned.get();
    }

    bool balanceV3EpisodeDisturbs(const BalanceV3EpisodeGate& gate, bool episode, float askedSpeed, float sinceBlow)
    {
        if (!episode)
            return false;
        if (!gate.on())
            return true;
        // An unreadable number keeps the episode's word (as before).
        if (!std::isfinite(askedSpeed) || !std::isfinite(sinceBlow))
            return true;
        return !(askedSpeed >= gate.mAsked && sinceBlow > gate.mQuiet);
    }

    bool balanceV3EpisodePushOn(const BalanceV3EpisodeGate& gate, bool player, bool struck, float askedSpeed)
    {
        return gate.on() && gate.mPush > 0.0f && !player && !struck && std::isfinite(askedSpeed)
            && askedSpeed >= gate.mAsked;
    }

    BalanceV3StepShape parseBalanceV3StepShape(const char* text)
    {
        BalanceV3StepShape shape;
        float values[5] = { shape.mAlong, shape.mAcross, shape.mFromCom, shape.mSwing, shape.mFreeze };
        readFields(text, values, 5);
        shape.mAlong = std::clamp(values[0], 0.0f, 200.0f);
        shape.mAcross = std::clamp(values[1], 1.0f, 200.0f);
        shape.mFromCom = std::clamp(values[2], 1.0f, 200.0f);
        shape.mSwing = std::clamp(values[3], 0.0f, 1.0f);
        shape.mFreeze = std::clamp(values[4], 0.0f, 1.0f);
        return shape;
    }

    const BalanceV3StepShape& balanceV3StepShape()
    {
        static const auto shape_tuned
            = tuned([] { return parseBalanceV3StepShape(tuningText("OPENMW_RAGDOLL_BAL3_STEP_SHAPE")); });
        return shape_tuned.get();
    }

    JPH::RVec3 balanceV3LimitLanding(JPH::RVec3Arg target, JPH::RVec3Arg otherFoot, JPH::RVec3Arg com,
        const BalanceV3StepShape* shape, JPH::Vec3Arg push, bool* limited)
    {
        JPH::RVec3 landing = target;
        bool moved = false;
        JPH::Vec3 along(push.GetX(), push.GetY(), 0.0f);
        const bool shaped = shape && shape->on() && along.LengthSq() > 1e-6f;
        JPH::Vec3 fromOther(static_cast<float>(landing.GetX() - otherFoot.GetX()),
            static_cast<float>(landing.GetY() - otherFoot.GetY()), 0.0f);
        if (shaped)
        {
            along = along.Normalized();
            const JPH::Vec3 across(-along.GetY(), along.GetX(), 0.0f);
            const float a = fromOther.Dot(along);
            const float c = fromOther.Dot(across);
            // An ellipse, not a box (review of 18 Dec: the box's corner let a step reach 74 u).
            const float aShare = a / std::max(1.0f, shape->mAlong);
            const float cShare = c / std::max(1.0f, shape->mAcross);
            const float over = std::sqrt(aShare * aShare + cShare * cShare);
            if (over > 1.0f)
            {
                fromOther = (along * a + across * c) * (1.0f / over);
                landing.SetX(otherFoot.GetX() + fromOther.GetX());
                landing.SetY(otherFoot.GetY() + fromOther.GetY());
                moved = true;
            }
        }
        else if (const float apart = fromOther.Length(); apart > sBalanceV3StepApart)
        {
            fromOther *= sBalanceV3StepApart / apart;
            landing.SetX(otherFoot.GetX() + fromOther.GetX());
            landing.SetY(otherFoot.GetY() + fromOther.GetY());
            moved = true;
        }
        const float most = shaped ? shape->mFromCom : sBalanceV3StepFromCom;
        JPH::Vec3 fromCom(static_cast<float>(landing.GetX() - com.GetX()),
            static_cast<float>(landing.GetY() - com.GetY()), 0.0f);
        if (const float comDist = fromCom.Length(); comDist > most)
        {
            fromCom *= most / comDist;
            landing.SetX(com.GetX() + fromCom.GetX());
            landing.SetY(com.GetY() + fromCom.GetY());
            moved = true;
        }
        if (limited)
            *limited = moved;
        return landing;
    }

    void parseBalanceV3AltFoot(const char* text, BalanceV3Settings& settings)
    {
        float values[3] = { settings.mAltFootTime, settings.mAltFootLoad, settings.mGatherWidth };
        readFields(text, values, 3);
        settings.mAltFootTime = std::clamp(values[0], 0.0f, 10.0f);
        settings.mAltFootLoad = std::clamp(values[1], 0.0f, 1.0f);
        settings.mGatherWidth = std::clamp(values[2], 0.0f, 40.0f);
    }

    void applyBalanceV3StepSwitches(BalanceV3Settings& settings)
    {
        if (parseBalanceV3Settle(tuningText("OPENMW_RAGDOLL_BAL3_SETTLE")).on())
        {
            settings.mFidgetSpeed = 35.0f;
            settings.mFidgetTravel = 30.0f;
            settings.mFidgetMargin = -14.0f;
            settings.mFidgetWide = 0.6f;
        }
        parseBalanceV3AltFoot(tuningText("OPENMW_RAGDOLL_BAL3_ALT_FOOT"), settings);
    }

    const BalanceV3Settings& balanceV3Settings()
    {
        static const auto settings_tuned = tuned([] {
            BalanceV3Settings settings = parseBalanceV3Settings(tuningText("OPENMW_RAGDOLL_BAL3_TUNE"));
            parseBalanceV6Settings(tuningText("OPENMW_RAGDOLL_BAL6_TUNE"), settings);
            applyBalanceV3StepSwitches(settings);
            return settings;
        });
        return settings_tuned.get();
    }

    // Stage 7, the player's numbers (STAGE7-PLAN.md section 2): control comes
    // back sooner (1.5 s at most, 0.1 s hold, settle relative to his request
    // at 30 u/s), quicker catch steps, and few repairs under the camera.
    BalanceV3Settings balanceV3PlayerDefaults()
    {
        BalanceV3Settings s;
        s.mReactionMax = 1.5f;
        s.mEndHold = 0.1f;
        s.mSettleSpeed = 30.0f;
        s.mRepairGap = 3.0f;
        s.mRepairDelay = 0.5f;
        s.mSwingMin = 0.22f;
        s.mSwingMax = 0.35f;
        s.mIdleRepair = 0.5f;
        // His idle clip stands 16.6-17.1 u wide (walk-7b, every case's first
        // repair): 18 repaired every stop. His idle width - 2 (STAGE7-PLAN).
        s.mMinStanceWidth = 15.0f;
        return s;
    }

    const BalanceV3Settings& balanceV3PlayerSettings()
    {
        static const auto settings_tuned = tuned([] {
            BalanceV3Settings settings
                = parseBalanceV3Settings(tuningText("OPENMW_RAGDOLL_BAL3_PLAYER_TUNE"), balanceV3PlayerDefaults());
            parseBalanceV6Settings(tuningText("OPENMW_RAGDOLL_BAL6_TUNE"), settings);
            applyBalanceV3StepSwitches(settings);
            return settings;
        });
        return settings_tuned.get();
    }

    const char* balanceV3ReasonName(BalanceV3Reason reason)
    {
        switch (reason)
        {
            case BalanceV3Reason::None:
                return "none";
            case BalanceV3Reason::Capture:
                return "capture";
            case BalanceV3Reason::Repair:
                return "repair";
            case BalanceV3Reason::Swinging:
                return "swinging";
            case BalanceV3Reason::CannotCapture:
                return "cannot_capture";
            case BalanceV3Reason::Airborne:
                return "airborne";
            case BalanceV3Reason::Footwork:
                return "footwork";
        }
        return "unknown";
    }

    BalanceController::BalanceController(const BalanceV3Settings& settings)
        : mSettings(settings)
    {
    }

    BalanceV3Estimate BalanceController::estimate(const BalanceV3Input& input) const
    {
        BalanceV3Estimate e;
        const Frame frame = frameOf(input);

        // The stance's shape, from the feet whether they touch or not.
        const V2 apart = frame.mFoot[0] - frame.mFoot[1];
        e.mStanceWidth = dot(apart, frame.mLeft);
        e.mStanceLength = dot(apart, frame.mForward);
        e.mCrossed = e.mStanceWidth < -sCrossDeadBand;

        double groundZ = 0.0;
        for (const BalanceV3Foot& foot : input.mFeet)
            if (foot.mContact)
            {
                ++e.mSupportFeet;
                groundZ += static_cast<double>(foot.mPosition.GetZ());
            }
        const float gravity = std::isfinite(input.mGravity) ? std::max(1.0f, input.mGravity) : 627.2f;
        const float height = std::isfinite(input.mComHeight) ? std::max(sMinHeight, input.mComHeight) : 77.0f;
        e.mOmega = std::sqrt(gravity / height);
        if (e.mSupportFeet == 0)
            return e; // airborne: no support to measure against
        e.mValid = true;
        groundZ /= e.mSupportFeet;

        // The capture point: where the weight comes to rest over a point foot
        // (centre of mass + horizontal velocity / omega).
        const V2 com = flat(input.mCom);
        V2 velocity = flat(input.mComVelocity);
        if (!std::isfinite(velocity.x) || !std::isfinite(velocity.y))
            velocity = {};
        // Stage 6, step-and-drag: the weight carried along the asked
        // velocity is the motion asked for, not a fall (up to the asked
        // speed; a body lagging behind keeps its own velocity).
        if (input.mFootwork || input.mAskedMotion)
        {
            const V2 desired = flat(input.mDesiredVelocity);
            const float asked = length(desired);
            if (asked > 1e-3f && std::isfinite(asked))
            {
                const V2 along = desired * (1.0f / asked);
                velocity = velocity - along * std::clamp(dot(velocity, along), 0.0f, asked);
            }
        }
        const V2 capture = com + velocity * (1.0f / e.mOmega);
        e.mCapture = lift(capture, groundZ);

        const std::vector<V2> hull = supportHull(input, frame);
        V2 nearest;
        e.mMargin = signedDistance(hull, capture, nearest);

        // At the earliest touchdown the capture point has run away from the
        // centre of pressure (held at the support point nearest it):
        // p + (capture - p) e^(omega t). Inside the support it stays.
        // BAL3_TUNE reaim_remaining: a foot already swinging lands after the swing time left,
        // not a whole minimum swing (the full horizon each frame pushed re-aims 18-20 u out).
        float horizon = std::max(0.0f, mSettings.mSwingMin);
        if (mSettings.mReaimRemaining > 0.5f)
            for (const BalanceV3Foot& foot : input.mFeet)
                if (foot.mSwinging && std::isfinite(foot.mPhase))
                    horizon = std::min(horizon, std::max(0.0f, mSettings.mSwingMin) * std::clamp(1.0f - foot.mPhase, 0.0f, 1.0f));
        const float grow = std::exp(e.mOmega * horizon);
        const V2 predicted = nearest + (capture - nearest) * grow;
        e.mPredictedCapture = lift(predicted, groundZ);
        V2 unused;
        e.mPredictedMargin = signedDistance(hull, predicted, unused);

        // The weight's share over each foot: where the centre of mass lies
        // along the right -> left foot line (clamped), one foot = all of it.
        if (e.mSupportFeet == 1)
        {
            e.mLoad[0] = input.mFeet[0].mContact ? 1.0f : 0.0f;
            e.mLoad[1] = 1.0f - e.mLoad[0];
        }
        else if (const float l2 = dot(apart, apart); l2 > 1e-4f)
        {
            const float share = std::clamp(dot(com - frame.mFoot[1], apart) / l2, 0.0f, 1.0f);
            e.mLoad[0] = share;
            e.mLoad[1] = 1.0f - share;
        }
        return e;
    }

    BalanceV3Choice BalanceController::choose(
        const BalanceV3Input& input, const BalanceV3Estimate& estimate, bool repairDue) const
    {
        BalanceV3Choice choice;
        const BalanceV3Settings& s = mSettings;
        if (!estimate.mValid)
        {
            choice.mReason = BalanceV3Reason::Airborne;
            return choice;
        }
        const Frame frame = frameOf(input);
        const bool captureNeed = estimate.mPredictedMargin < -s.mMargin;
        // Stage 3: a step clamped at the reach still catches the weight when
        // the rest lies within what the next mCaptureSteps - 1 steps can
        // catch (a person takes two or three steps to stop a hard shove;
        // 0:26.6 was a 4-step stagger). Stages 1-2 pass 1: no chaining.
        const float chainBound
            = balanceV3ChainBound(reachOf(input, s), estimate.mOmega, s.mSwingMin, std::max(1, input.mCaptureSteps));
        const auto chainable = [&](const Step& step) { return step.mClamped && step.mBeyond <= chainBound; };

        // A foot already in the air: its landing is re-aimed at the capture
        // point (root-causes part 2 section 2: the landing follows the capture
        // point during the swing) until mReaimUntil of the swing: later, the
        // leg is already reaching down and a new aim only drags the foot.
        int swinging = -1;
        for (int i = 0; i < 2; ++i)
            if (input.mFeet[static_cast<std::size_t>(i)].mSwinging
                && (swinging < 0 || !input.mFeet[static_cast<std::size_t>(i)].mContact))
                swinging = i;
        if (swinging >= 0)
        {
            // A gathering step keeps its narrow aim while it swings.
            const bool gathering = swinging == mGatherSwing && s.mGatherWidth > 0.0f;
            const Step step = gathering ? captureStep(swinging, frame, input, estimate, s, false, s.mGatherWidth)
                                        : captureStep(swinging, frame, input, estimate, s, input.mCaptureSteps <= 1);
            choice.mGathered = gathering;
            choice.mReason = BalanceV3Reason::Swinging;
            choice.mCost[swinging] = step.mCost;
            choice.mPathBlocked[swinging] = step.mBlocked;
            choice.mCannotCapture = captureNeed && step.mClamped && !chainable(step);
            choice.mChained = captureNeed && chainable(step);
            choice.mBeyond = step.mBeyond;
            const float phase = input.mFeet[static_cast<std::size_t>(swinging)].mPhase;
            choice.mReaim = std::isfinite(phase) && phase < s.mReaimUntil;
            fill(choice, swinging, step, input, s);
            return choice;
        }

        // BAL3_TUNE still_speed: a near-still body on a stance wider than max_stance reads its
        // narrow support strip as a capture need; it gathers the far foot in instead (a still
        // guard 74 u wide stepped the same foot six times, each landing pushed back out).
        const V2 comFlat = flat(input.mCom);
        const auto fartherFoot = [&] {
            return length(frame.mFoot[0] - comFlat) > length(frame.mFoot[1] - comFlat) ? 0 : 1;
        };
        const float comSpeed = length(flat(input.mComVelocity));
        if (captureNeed && s.mStillSpeed > 0.0f && estimate.mSupportFeet == 2 && !estimate.mCrossed
            && tooWide(input, s) && std::isfinite(comSpeed) && comSpeed < s.mStillSpeed)
        {
            const int far = fartherFoot();
            const Step step = repairStep(far, frame, input, estimate, s);
            choice.mCost[far] = step.mCost;
            choice.mPathBlocked[far] = step.mBlocked;
            choice.mReason = BalanceV3Reason::Capture;
            fill(choice, far, step, input, s);
            return choice;
        }

        // The capture point at touchdown leaves the support: the cheaper foot
        // steps (travel, a path through the planted foot, the loaded foot, a
        // crossed landing; 0:16.9 and 0:26.6).
        if (captureNeed)
        {
            Step steps[2];
            int best = -1;
            int bestAny = -1;
            const bool bothContact = input.mFeet[0].mContact && input.mFeet[1].mContact;
            for (int i = 0; i < 2; ++i)
            {
                steps[i] = captureStep(i, frame, input, estimate, s);
                choice.mCost[i] = steps[i].mCost;
                choice.mPathBlocked[i] = steps[i].mBlocked;
                choice.mStepCrossed[i] = steps[i].mCrossed;
                choice.mStepClamped[i] = steps[i].mClamped;
            }
            // BAL3_ALT_FOOT (17 Dec, log steps 45-47: the left foot stepped three times running,
            // the right barred below as the wrong-side foot at the lower cost). When the near
            // (uncrossed) foot landed the last step a moment ago or carries the weight, the far
            // foot is worked out again without the crossover: it lands on its own side and is
            // barred no more. After a step of the near foot the turn is the far foot's (altTurn)
            // unless that step is blocked, goes nowhere or cannot be part of a catch.
            bool altTurn = false;
            if (s.mAltFootTime > 0.0f && input.mCaptureSteps > 1 && bothContact)
                for (int farFoot = 0; farFoot < 2; ++farFoot)
                {
                    const int nearFoot = 1 - farFoot;
                    if (!steps[farFoot].mCrossed || steps[nearFoot].mCrossed)
                        continue;
                    const bool nearStepped = mLastCaptureFoot == nearFoot && mSinceCaptureEnd < s.mAltFootTime;
                    const bool nearLoaded = s.mAltFootLoad > 0.0f && estimate.mLoad[nearFoot] > s.mAltFootLoad;
                    if (!nearStepped && !nearLoaded)
                    {
                        choice.mAltRefused = 1;
                        continue;
                    }
                    // Not when that landing is no nearer the fall than the foot is now: then the
                    // near foot repeats, which catches.
                    const V2 fall = flat(estimate.mPredictedCapture);
                    const auto refused = [&](const Step& step, float& gain) {
                        gain = 0.0f;
                        if (step.mCrossed)
                            return 2;
                        if (step.mBlocked)
                            return 3;
                        gain = length(fall - frame.mFoot[farFoot]) - length(fall - step.mTarget);
                        if (step.mTravel < s.mAltFootMinStep)
                            return 4;
                        return gain < s.mAltFootGain ? 5 : 0;
                    };
                    Step own = captureStep(farFoot, frame, input, estimate, s, false);
                    choice.mAltRefused = refused(own, choice.mAltGain);
                    // The gathering step: beside the near foot, no asked-movement lead.
                    if (choice.mAltRefused >= 4 && s.mGatherWidth > 0.0f && nearStepped)
                    {
                        const Step gather = captureStep(farFoot, frame, input, estimate, s, false, s.mGatherWidth);
                        float gain = 0.0f;
                        // A real step (12 u or more), not a shuffle of a few units.
                        if (refused(gather, gain) == 0 && gather.mTravel >= 12.0f)
                        {
                            own = gather;
                            choice.mAltRefused = 0;
                            choice.mAltGain = gain;
                            choice.mGathered = true;
                        }
                    }
                    if (choice.mAltRefused != 0)
                        continue;
                    steps[farFoot] = own;
                    choice.mCost[farFoot] = own.mCost;
                    choice.mPathBlocked[farFoot] = own.mBlocked;
                    choice.mAltFoot = farFoot;
                    altTurn = nearStepped && (!own.mClamped || chainable(own));
                }
            // Discourage repeating the exact same foot right after it landed when the
            // other foot can reach or chain to the capture point (breaks 3-6x single-leg
            // stagger/wobble loops on guards).
            if (bothContact && mLastCaptureFoot >= 0 && mSinceCaptureEnd < 1.0f
                && (!steps[1 - mLastCaptureFoot].mClamped || chainable(steps[1 - mLastCaptureFoot])))
            {
                const float repeatPenalty = 35.0f + 25.0f * static_cast<float>(std::min(3, mRepeatCaptureCount));
                steps[mLastCaptureFoot].mCost += repeatPenalty;
                choice.mCost[mLastCaptureFoot] = steps[mLastCaptureFoot].mCost;
            }
            const auto selectCost = [&](int i) {
                float c = steps[i].mCost;
                if (steps[i].mClamped)
                    c += 18.0f + 0.35f * steps[i].mBeyond;
                // Stage 3+ re-aim forbids mid-swing crossovers (input.mCaptureSteps > 1):
                // a crossed step chosen on takeoff would be snapped 50-80 u back across
                // the stance foot on re-aim 20 ms later, so always prefer the uncrossed
                // near-side foot whenever it can reach or chain.
                if (input.mCaptureSteps > 1 && bothContact && steps[i].mCrossed && !steps[1 - i].mCrossed)
                    c += 220.0f;
                return c;
            };
            for (int i = 0; i < 2; ++i)
            {
                // Only a foot whose other foot holds the ground can step.
                if (!input.mFeet[static_cast<std::size_t>(1 - i)].mContact)
                    continue;
                if (bestAny < 0 || selectCost(i) < selectCost(bestAny))
                    bestAny = i;
                // In Stage 3+ (mCaptureSteps > 1), a wrong-side crossed foot whose
                // lateral clamp artificially shrank its distance from the stance foot
                // must never claim canCatch over the uncrossed near-side foot.
                const bool wrongSideStage3
                    = input.mCaptureSteps > 1 && bothContact && steps[i].mCrossed && !steps[1 - i].mCrossed;
                choice.mWrongSide[i] = wrongSideStage3;
                const bool canCatch = (!steps[i].mClamped || chainable(steps[i])) && !wrongSideStage3;
                if (canCatch && (best < 0 || selectCost(i) < selectCost(best)))
                    best = i;
            }
            // BAL3_TUNE trail_lift: when one planted foot distinctly trails behind
            // the moving centre of mass along travel, step that trailing foot through
            // — never blindly forcing foot 1 when both feet trail, never overriding an
            // uncrossed step with a crossed/blocked wrong-side foot, and never looping
            // the foot that just landed.
            if (s.mTrailLift > 0.0f && bothContact)
            {
                const V2 velocity = flat(input.mComVelocity);
                const float velSpeed = length(velocity);
                if (velSpeed > 15.0f)
                {
                    const V2 velDir = velocity * (1.0f / velSpeed);
                    const float behind[2] = {
                        -dot(frame.mFoot[0] - comFlat, velDir),
                        -dot(frame.mFoot[1] - comFlat, velDir),
                    };
                    const int trailer = behind[1] > behind[0] ? 1 : 0;
                    const int lead = 1 - trailer;
                    const bool recentRepeat = mLastCaptureFoot == trailer && mSinceCaptureEnd < 0.5f
                        && (!steps[lead].mClamped || chainable(steps[lead])) && !steps[lead].mCrossed
                        && !steps[lead].mBlocked;
                    if (behind[trailer] > s.mTrailLift && behind[trailer] > behind[lead] + 10.0f
                        && !steps[trailer].mCrossed && !steps[trailer].mBlocked && !recentRepeat
                        && (!steps[trailer].mClamped || chainable(steps[trailer])))
                        best = trailer;
                }
            }
            // BAL3_ALT_FOOT: the near foot just stepped, so this step is the far foot's.
            if (altTurn)
                best = choice.mAltFoot;
            // Keep Stage 3+ takeoff targets consistent with mid-swing re-aim
            // (allowCrossover = false) so a launched foot never gets flung 50-80 u
            // across the stance foot 20 ms after liftoff.
            // (A gathering step is one only when its foot is the one chosen.)
            if (choice.mGathered && (best >= 0 ? best : bestAny) != choice.mAltFoot)
                choice.mGathered = false;
            if (input.mCaptureSteps > 1)
            {
                const int chosen = best >= 0 ? best : bestAny;
                if (chosen >= 0 && steps[chosen].mCrossed)
                {
                    steps[chosen] = captureStep(chosen, frame, input, estimate, s, false);
                    choice.mCost[chosen] = steps[chosen].mCost;
                }
            }
            // Suppress useless micro-stagger fidget hops in place when already nearly
            // still on both uncrossed feet and close to balanced (18 u/s, 10 u, -10 u;
            // BAL3_SETTLE on: 35, 30, -14).
            const bool wideFilter = !(s.mFidgetWide > 0.0f) || mSinceCaptureEnd < s.mFidgetWide;
            const float fidgetSpeed = wideFilter ? s.mFidgetSpeed : std::min(s.mFidgetSpeed, 18.0f);
            const float fidgetTravel = wideFilter ? s.mFidgetTravel : std::min(s.mFidgetTravel, 10.0f);
            const float fidgetMargin = wideFilter ? s.mFidgetMargin : std::max(s.mFidgetMargin, -10.0f);
            if (best >= 0 && bothContact && !estimate.mCrossed && std::isfinite(comSpeed)
                && comSpeed < fidgetSpeed && steps[best].mTravel < fidgetTravel
                && estimate.mMargin > fidgetMargin)
                return choice;
            if (best >= 0)
            {
                choice.mReason = BalanceV3Reason::Capture;
                choice.mChained = steps[best].mClamped;
                choice.mBeyond = steps[best].mBeyond;
                fill(choice, best, steps[best], input, s);
            }
            else if (bestAny >= 0 && chainable(steps[bestAny]))
            {
                // The first of a chain: as far as the leg reaches toward
                // the weight; the next step takes the rest.
                choice.mReason = BalanceV3Reason::Capture;
                choice.mChained = true;
                choice.mBeyond = steps[bestAny].mBeyond;
                fill(choice, bestAny, steps[bestAny], input, s);
            }
            else if (bestAny >= 0)
            {
                // No reachable step catches it: report the best clamped one
                // (the caller's catch step before the fall route).
                choice.mReason = BalanceV3Reason::CannotCapture;
                choice.mCannotCapture = true;
                choice.mBeyond = steps[bestAny].mBeyond;
                fill(choice, bestAny, steps[bestAny], input, s);
            }
            return choice;
        }

        // Stage 6, step-and-drag while fighting and asked to move slowly.
        if (input.mFootwork)
        {
            if (estimate.mSupportFeet == 2)
            {
                int foot = -1;
                Step step;
                const int lastFoot = mSinceCaptureEnd < 0.8f ? mLastCaptureFoot : -1;
                if (footworkStep(frame, input, estimate, s, lastFoot, foot, step, choice.mCost, choice.mPathBlocked))
                {
                    choice.mReason = BalanceV3Reason::Footwork;
                    fill(choice, foot, step, input, s);
                    choice.mSwingTime = s.mSwingMin;
                }
            }
            return choice;
        }

        // No balance need, but narrow or crossed and slow for the delay: one
        // step back out to stance width (0:35.9, 1:19.7). Stage 6 bladed: also
        // a stance off its shape, back to the bladed spots.
        if (repairDue && estimate.mSupportFeet == 2 && stanceOff(input, estimate, s))
        {
            Step steps[2] = { repairStep(0, frame, input, estimate, s), repairStep(1, frame, input, estimate, s) };
            for (int i = 0; i < 2; ++i)
            {
                choice.mCost[i] = steps[i].mCost;
                choice.mPathBlocked[i] = steps[i].mBlocked;
            }
            int best = steps[1].mCost < steps[0].mCost ? 1 : 0;
            // Bladed: the foot farther from its spot (the cheaper one is
            // usually already there), unless its path is blocked.
            if (input.mBladed)
            {
                best = steps[1].mTravel > steps[0].mTravel ? 1 : 0;
                if (steps[best].mBlocked && !steps[1 - best].mBlocked)
                    best = 1 - best;
            }
            // Too wide (BAL3_TUNE max_stance): the foot farther from the weight gathers in.
            else if (tooWide(input, s) && !estimate.mCrossed)
                best = fartherFoot();
            choice.mReason = BalanceV3Reason::Repair;
            fill(choice, best, steps[best], input, s);
        }
        return choice;
    }

    const BalanceV3Choice& BalanceController::update(const BalanceV3Input& input, float dt)
    {
        const float stepDt = std::isfinite(dt) ? std::max(0.0f, dt) : 0.0f;
        mSinceCaptureEnd = std::min(10.0f, mSinceCaptureEnd + stepDt);
        for (int i = 0; i < 2; ++i)
        {
            const bool swinging = input.mFeet[static_cast<std::size_t>(i)].mSwinging;
            // The last choice was a gathering step for this foot and it has lifted.
            if (!mWasSwinging[static_cast<std::size_t>(i)] && swinging && mChoice.mGathered && mChoice.mStep
                && mChoice.mFoot == i)
                mGatherSwing = i;
            if (mWasSwinging[static_cast<std::size_t>(i)] && !swinging)
            {
                if (mGatherSwing == i)
                    mGatherSwing = -1;
                if (mLastCaptureFoot == i && mSinceCaptureEnd < 1.1f)
                    ++mRepeatCaptureCount;
                else
                    mRepeatCaptureCount = 0;
                mLastCaptureFoot = i;
                mSinceCaptureEnd = 0.0f;
            }
            mWasSwinging[static_cast<std::size_t>(i)] = swinging;
        }
        mEstimate = estimate(input);
        const V2 velocity = flat(input.mComVelocity);
        const bool slow = std::isfinite(velocity.x) && std::isfinite(velocity.y) && length(velocity) < mSettings.mRepairSpeed;
        const bool narrow = mEstimate.mValid && mEstimate.mSupportFeet == 2 && !input.mFeet[0].mSwinging
            && !input.mFeet[1].mSwinging && !input.mFootwork && stanceOff(input, mEstimate, mSettings)
            && mEstimate.mPredictedMargin >= -mSettings.mMargin && slow;
        mNarrowTime = narrow ? mNarrowTime + stepDt : 0.0f;
        mChoice = choose(input, mEstimate, narrow && mNarrowTime >= mSettings.mRepairDelay - sClockSlack);
        return mChoice;
    }

    void BalanceController::reset()
    {
        mEstimate = BalanceV3Estimate{};
        mChoice = BalanceV3Choice{};
        mNarrowTime = 0.0f;
        mLastCaptureFoot = -1;
        mRepeatCaptureCount = 0;
        mSinceCaptureEnd = 10.0f;
        mWasSwinging = { false, false };
        mGatherSwing = -1;
    }

    BalanceV3Reaction::BalanceV3Reaction(const BalanceV3Settings& settings)
        : mSettings(settings)
    {
    }

    void BalanceV3Reaction::start()
    {
        if (!mRunning)
        {
            mAge = 0.0f;
            mIssued = 0;
            mLanded = 0;
            mStepsLanded = 0;
        }
        mRunning = true;
        mQuiet = 0.0f;
    }

    // Stage 3, the knockdown dice (root-causes part 2 section 2 "Falls"): a
    // "down" roll no longer decides a fall by itself; it weakens the legs, so
    // the reach shrinks and a marginal body cannot capture its weight.
    void BalanceV3Reaction::knockdown()
    {
        start();
        mDipLeft = std::max(mDipLeft, std::max(0.0f, mSettings.mDipTime));
    }

    bool BalanceV3Reaction::step(BalanceV3Reason reason, float comSpeed, float dt, float askedMargin)
    {
        const float d = std::isfinite(dt) ? std::max(0.0f, dt) : 0.0f;
        mDipLeft = std::max(0.0f, mDipLeft - d);
        mSinceRepair += d;
        if (!mRunning)
            return false;
        mAge += d;
        // Over once nothing is wanted (the weight shifts within the feet)
        // and the body has slowed, held for mEndHold: the plan's three end
        // rules (caught, speed < 10, STEP_NEED "balanced") read one margin
        // now (0:16.9, 1:21.9: plans ended 10-16 u outside and moving).
        const bool slow = std::isfinite(comSpeed) && comSpeed < mSettings.mSettleSpeed;
        mQuiet = reason == BalanceV3Reason::None && slow ? mQuiet + d : 0.0f;
        // Stage 7, asked to move (the player holding a key): the weight is
        // caught (margin >= 0, nothing wanted), or the body already moves as
        // asked (comSpeed is then the speed past the request: under
        // mSettleSpeed, no foot in the air), after the capture step landed or
        // with no step wanted for mMinReaction: the keys have the feet back
        // (STAGE7-PLAN.md risk 1, frozen feet while walking). The margin alone
        // was not enough: walking, the centre of mass rides ahead of the feet
        // between steps, so the margin stays negative (walk-7b, STAGGER-01
        // walk/approach light: 1.5 s of the controller's steps).
        const bool caught = askedMargin >= 0.0f && reason == BalanceV3Reason::None;
        // Never release a balance reaction early while still deeply outside support
        // (e.g. a 50-65 deg Matrix lean after a missed stagger step); normal walking
        // lead margins (~-10..-14 u) still hand back cleanly to Footfall.
        const bool severeOverrun = askedMargin < -16.0f || reason == BalanceV3Reason::CannotCapture;
        const bool movesAsAsked = slow && reason != BalanceV3Reason::Swinging && !severeOverrun;
        const bool caughtWhileAsked = std::isfinite(askedMargin) && (caught || movesAsAsked)
            && (mLanded > 0 || (mIssued == 0 && mAge + 1e-4f >= mSettings.mMinReaction));
        if (caughtWhileAsked || mQuiet + 1e-4f >= mSettings.mEndHold || mAge >= mSettings.mReactionMax)
        {
            mRunning = false;
            mQuiet = 0.0f;
            mRepairBudget = 2; // a stance repair may follow (two for crossed feet: one foot each)
            return true;
        }
        return false;
    }

    float BalanceV3Reaction::strength(float legs) const
    {
        const float base = std::isfinite(legs) ? std::clamp(legs, 0.0f, 1.0f) : 1.0f;
        return mDipLeft > 0.0f ? std::min(base, mSettings.mDipStrength) : base;
    }

    // A repair is a step at rest: not while the reaction runs (its steps are
    // capture steps), then one after its end, and otherwise at most every
    // mRepairGap (a leg that cannot reach its width does not re-step forever).
    bool BalanceV3Reaction::repairAllowed() const
    {
        return !mRunning && (mRepairBudget > 0 || mSinceRepair >= mSettings.mRepairGap);
    }

    void BalanceV3Reaction::repairTaken()
    {
        mRepairBudget = std::max(0, mRepairBudget - 1);
        mSinceRepair = 0.0f;
    }

    void BalanceV3Reaction::reset()
    {
        mRunning = false;
        mAge = 0.0f;
        mQuiet = 0.0f;
        mDipLeft = 0.0f;
        mRepairBudget = 0;
        mSinceRepair = 1e3f;
        mIssued = 0;
        mLanded = 0;
        mStepsLanded = 0;
    }

    std::string describeBalanceV3(const BalanceV3Estimate& estimate, const BalanceV3Choice& choice)
    {
        char text[384];
        std::snprintf(text, sizeof(text),
            "margin=%.1f pmargin=%.1f width=%.1f crossed=%d load=%.2f,%.2f want=%s foot=%d target=%.1f,%.1f "
            "swing=%.2f cost=%.1f,%.1f blocked=%d,%d chained=%d beyond=%.1f",
            estimate.mMargin, estimate.mPredictedMargin, estimate.mStanceWidth, estimate.mCrossed ? 1 : 0,
            estimate.mLoad[0], estimate.mLoad[1], balanceV3ReasonName(choice.mReason), choice.mFoot,
            static_cast<double>(choice.mTarget.GetX()), static_cast<double>(choice.mTarget.GetY()),
            choice.mSwingTime, choice.mCost[0], choice.mCost[1], choice.mPathBlocked[0] ? 1 : 0,
            choice.mPathBlocked[1] ? 1 : 0, choice.mChained ? 1 : 0, choice.mBeyond);
        return text;
    }
}
