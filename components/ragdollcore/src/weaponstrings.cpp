#include <ragdollcore/weaponstrings.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        constexpr float sPi = std::numbers::pi_v<float>;
        constexpr float sQ = 0.25f * sPi;
        // 8-way wheel angles:
        //   0*sQ (0 deg)   = R->L slash
        //   1*sQ (45 deg)  = High-Right diagonal chop
        //   2*sQ (90 deg)  = Overhead vertical chop
        //   3*sQ (135 deg) = High-Left diagonal chop
        //   4*sQ (180 deg) = L->R slash
        //   5*sQ (225 deg) = Low-Left rising slash
        //   6*sQ (270 deg) = Center thrust
        //   7*sQ (315 deg) = Low-Right rising slash

        constexpr std::array<WeaponString, 4> sSwordShieldStrings{ {
            { "shield_high_stab", 3, { {
                { 1.0f * sQ, 0.30f, 65.0f, "chop" },
                { 6.0f * sQ, 0.26f, 80.0f, "thrust" },
                { 4.0f * sQ, 0.28f, 55.0f, "slash" },
            } } },
            { "shield_probe_chop", 3, { {
                { 6.0f * sQ, 0.30f, 85.0f, "thrust" },
                { 3.0f * sQ, 0.28f, 60.0f, "chop" },
                { 0.0f * sQ, 0.28f, 55.0f, "slash" },
            } } },
            { "shield_cross_slash", 3, { {
                { 0.0f * sQ, 0.30f, 60.0f, "slash" },
                { 3.0f * sQ, 0.28f, 65.0f, "chop" },
                { 6.0f * sQ, 0.26f, 80.0f, "thrust" },
            } } },
            { "shield_overhead_break", 3, { {
                { 2.0f * sQ, 0.34f, 75.0f, "chop" },
                { 7.0f * sQ, 0.27f, 60.0f, "slash" },
                { 4.0f * sQ, 0.28f, 60.0f, "slash" },
            } } },
        } };

        constexpr std::array<WeaponString, 4> sOneHandBladeStrings{ {
            { "zornhau_flow", 3, { {
                { 1.0f * sQ, 0.28f, 70.0f, "chop" },
                { 5.0f * sQ, 0.24f, 65.0f, "slash" },
                { 6.0f * sQ, 0.25f, 85.0f, "thrust" },
            } } },
            { "duelist_lunge", 3, { {
                { 6.0f * sQ, 0.28f, 90.0f, "thrust" },
                { 0.0f * sQ, 0.25f, 65.0f, "slash" },
                { 3.0f * sQ, 0.26f, 70.0f, "chop" },
            } } },
            { "sweeping_flurry", 3, { {
                { 4.0f * sQ, 0.28f, 68.0f, "slash" },
                { 1.0f * sQ, 0.25f, 68.0f, "chop" },
                { 7.0f * sQ, 0.25f, 60.0f, "slash" },
            } } },
            { "crown_splitter", 3, { {
                { 2.0f * sQ, 0.31f, 75.0f, "chop" },
                { 0.0f * sQ, 0.25f, 62.0f, "slash" },
                { 6.0f * sQ, 0.25f, 82.0f, "thrust" },
            } } },
        } };

        constexpr std::array<WeaponString, 4> sBluntOneHandStrings{ {
            { "mace_skull_crush", 3, { {
                { 2.0f * sQ, 0.34f, 72.0f, "chop" },
                { 0.0f * sQ, 0.30f, 62.0f, "slash" },
                { 3.0f * sQ, 0.32f, 68.0f, "chop" },
            } } },
            { "mace_rib_breaker", 3, { {
                { 0.0f * sQ, 0.32f, 68.0f, "slash" },
                { 3.0f * sQ, 0.30f, 68.0f, "chop" },
                { 2.0f * sQ, 0.34f, 75.0f, "chop" },
            } } },
            { "mace_diagonal_beat", 3, { {
                { 1.0f * sQ, 0.32f, 70.0f, "chop" },
                { 4.0f * sQ, 0.30f, 64.0f, "slash" },
                { 1.0f * sQ, 0.32f, 70.0f, "chop" },
            } } },
            { "mace_kneecapper", 3, { {
                { 3.0f * sQ, 0.33f, 70.0f, "chop" },
                { 7.0f * sQ, 0.29f, 60.0f, "slash" },
                { 2.0f * sQ, 0.34f, 75.0f, "chop" },
            } } },
        } };

        constexpr std::array<WeaponString, 4> sGreatswordStrings{ {
            { "claymore_wrath_cleave", 3, { {
                { 1.0f * sQ, 0.42f, 95.0f, "chop" },
                { 5.0f * sQ, 0.34f, 80.0f, "slash" },
                { 2.0f * sQ, 0.40f, 95.0f, "chop" },
            } } },
            { "claymore_sweeping_arc", 3, { {
                { 0.0f * sQ, 0.40f, 90.0f, "slash" },
                { 4.0f * sQ, 0.35f, 85.0f, "slash" },
                { 6.0f * sQ, 0.36f, 105.0f, "thrust" },
            } } },
            { "claymore_boar_thrust", 3, { {
                { 6.0f * sQ, 0.40f, 110.0f, "thrust" },
                { 1.0f * sQ, 0.36f, 88.0f, "chop" },
                { 4.0f * sQ, 0.35f, 82.0f, "slash" },
            } } },
            { "claymore_executioner", 3, { {
                { 3.0f * sQ, 0.42f, 95.0f, "chop" },
                { 7.0f * sQ, 0.34f, 80.0f, "slash" },
                { 1.0f * sQ, 0.38f, 92.0f, "chop" },
            } } },
        } };

        constexpr std::array<WeaponString, 4> sHeavyAxeHammerStrings{ {
            { "executioner_overhead", 3, { {
                { 2.0f * sQ, 0.48f, 105.0f, "chop" },
                { 0.0f * sQ, 0.40f, 85.0f, "slash" },
                { 3.0f * sQ, 0.44f, 95.0f, "chop" },
            } } },
            { "reaver_cleave", 3, { {
                { 1.0f * sQ, 0.46f, 100.0f, "chop" },
                { 4.0f * sQ, 0.40f, 88.0f, "slash" },
                { 2.0f * sQ, 0.46f, 102.0f, "chop" },
            } } },
            { "warhammer_sunder", 3, { {
                { 3.0f * sQ, 0.46f, 100.0f, "chop" },
                { 0.0f * sQ, 0.40f, 85.0f, "slash" },
                { 6.0f * sQ, 0.34f, 75.0f, "thrust" },
            } } },
            { "wide_timber_fell", 3, { {
                { 0.0f * sQ, 0.45f, 95.0f, "slash" },
                { 3.0f * sQ, 0.42f, 92.0f, "chop" },
                { 2.0f * sQ, 0.48f, 105.0f, "chop" },
            } } },
        } };

        constexpr std::array<WeaponString, 4> sSpearStrings{ {
            { "viper_double_thrust", 3, { {
                { 6.0f * sQ, 0.32f, 95.0f, "thrust" },
                { 6.0f * sQ, 0.26f, 85.0f, "thrust" },
                { 0.0f * sQ, 0.32f, 65.0f, "slash" },
            } } },
            { "halberdier_sweep_pin", 3, { {
                { 6.0f * sQ, 0.32f, 95.0f, "thrust" },
                { 1.0f * sQ, 0.32f, 70.0f, "chop" },
                { 6.0f * sQ, 0.28f, 90.0f, "thrust" },
            } } },
            { "pike_keep_away", 3, { {
                { 6.0f * sQ, 0.30f, 80.0f, "thrust" },
                { 4.0f * sQ, 0.30f, 60.0f, "slash" },
                { 6.0f * sQ, 0.28f, 90.0f, "thrust" },
            } } },
            { "spear_high_low", 3, { {
                { 2.0f * sQ, 0.34f, 75.0f, "chop" },
                { 6.0f * sQ, 0.26f, 95.0f, "thrust" },
                { 6.0f * sQ, 0.26f, 85.0f, "thrust" },
            } } },
        } };

        constexpr std::array<WeaponString, 4> sShortBladeStrings{ {
            { "assassin_stitch", 3, { {
                { 6.0f * sQ, 0.18f, 85.0f, "thrust" },
                { 0.0f * sQ, 0.16f, 70.0f, "slash" },
                { 6.0f * sQ, 0.16f, 85.0f, "thrust" },
            } } },
            { "throat_seeker", 3, { {
                { 0.0f * sQ, 0.19f, 75.0f, "slash" },
                { 4.0f * sQ, 0.17f, 70.0f, "slash" },
                { 6.0f * sQ, 0.17f, 85.0f, "thrust" },
            } } },
            { "gut_flurry", 3, { {
                { 6.0f * sQ, 0.18f, 85.0f, "thrust" },
                { 6.0f * sQ, 0.15f, 78.0f, "thrust" },
                { 7.0f * sQ, 0.17f, 68.0f, "slash" },
            } } },
            { "backhand_rip", 3, { {
                { 4.0f * sQ, 0.19f, 75.0f, "slash" },
                { 6.0f * sQ, 0.16f, 82.0f, "thrust" },
                { 0.0f * sQ, 0.17f, 70.0f, "slash" },
            } } },
        } };

        const std::array<WeaponString, 4>& tableFor(WeaponArchetype archetype) noexcept
        {
            switch (archetype)
            {
                case WeaponArchetype::SwordAndShield:
                    return sSwordShieldStrings;
                case WeaponArchetype::OneHandBlade:
                    return sOneHandBladeStrings;
                case WeaponArchetype::BluntOneHand:
                    return sBluntOneHandStrings;
                case WeaponArchetype::Greatsword:
                    return sGreatswordStrings;
                case WeaponArchetype::HeavyAxeOrHammer:
                    return sHeavyAxeHammerStrings;
                case WeaponArchetype::SpearOrStaff:
                    return sSpearStrings;
                case WeaponArchetype::ShortBlade:
                case WeaponArchetype::Unarmed:
                    return sShortBladeStrings;
            }
            return sOneHandBladeStrings;
        }
    }

    std::string_view weaponArchetypeName(WeaponArchetype archetype) noexcept
    {
        switch (archetype)
        {
            case WeaponArchetype::SwordAndShield:
                return "sword_and_shield";
            case WeaponArchetype::OneHandBlade:
                return "one_hand_blade";
            case WeaponArchetype::BluntOneHand:
                return "blunt_one_hand";
            case WeaponArchetype::Greatsword:
                return "greatsword";
            case WeaponArchetype::HeavyAxeOrHammer:
                return "heavy_axe_or_hammer";
            case WeaponArchetype::SpearOrStaff:
                return "spear_or_staff";
            case WeaponArchetype::ShortBlade:
                return "short_blade";
            case WeaponArchetype::Unarmed:
                return "unarmed";
        }
        return "one_hand_blade";
    }

    WeaponArchetype classifyWeaponArchetype(const WeaponArchetypeTraits& traits) noexcept
    {
        if (traits.mUnarmed)
            return WeaponArchetype::Unarmed;
        if (traits.mShortBlade)
            return WeaponArchetype::ShortBlade;
        if (traits.mSpear)
            return WeaponArchetype::SpearOrStaff;
        if (traits.mHeavyAxeOrHammer)
            return WeaponArchetype::HeavyAxeOrHammer;
        if (traits.mTwoHanded)
            return WeaponArchetype::Greatsword;
        if (traits.mHasShield)
            return WeaponArchetype::SwordAndShield;
        if (traits.mBlunt)
            return WeaponArchetype::BluntOneHand;
        return WeaponArchetype::OneHandBlade;
    }

    namespace
    {
        std::uint32_t hashFighterKey(std::uint32_t key) noexcept
        {
            std::uint32_t h = key;
            h ^= h >> 16;
            h *= 0x7FEB352Du;
            h ^= h >> 15;
            h *= 0x846CA68Bu;
            h ^= h >> 16;
            return h;
        }

        std::uint32_t selectWeaponStringIndex(
            std::uint32_t fighterKey, std::uint32_t exchangeIndex, std::uint32_t count) noexcept
        {
            if (count == 0u)
                return 0u;
            const std::uint32_t h = hashFighterKey(fighterKey);
            if (count == 4u)
            {
                // Pick one of all 4! = 24 permutations of {0, 1, 2, 3}: every
                // 4-exchange cycle visits all four strings once, perm[3] != perm[0]
                // so no string ever comes twice running even across cycles, and
                // two fighters with the same weapon vary across 24 distinct orders.
                std::uint32_t rem = h % 24u;
                std::uint32_t pool[4] = { 0u, 1u, 2u, 3u };
                std::uint32_t perm[4] = {};
                for (std::uint32_t i = 0u; i < 4u; ++i)
                {
                    const std::uint32_t avail = 4u - i;
                    const std::uint32_t pick = rem % avail;
                    rem /= avail;
                    perm[i] = pool[pick];
                    for (std::uint32_t j = pick; j + 1u < avail; ++j)
                        pool[j] = pool[j + 1u];
                }
                return perm[exchangeIndex % 4u];
            }
            const std::uint32_t start = h % count;
            return (start + exchangeIndex) % count;
        }
    }

    const WeaponString& selectWeaponString(
        WeaponArchetype archetype, std::uint32_t fighterKey, std::uint32_t exchangeIndex) noexcept
    {
        const auto& table = tableFor(archetype);
        const std::uint32_t idx
            = selectWeaponStringIndex(fighterKey, exchangeIndex, static_cast<std::uint32_t>(table.size()));
        return table[idx];
    }

    WeaponStringStep weaponStringStepAt(const WeaponString& seq, int stepIndex) noexcept
    {
        const int clamped = std::clamp(stepIndex, 0, std::max(0, seq.mLength - 1));
        return seq.mSteps[static_cast<std::size_t>(clamped)];
    }

    std::string_view weaponAttackTypeForAngle(float wheelAngle) noexcept
    {
        constexpr float sTau = 2.0f * sPi;
        float a = std::isfinite(wheelAngle) ? std::fmod(wheelAngle, sTau) : (0.5f * sPi);
        if (a < 0.0f)
            a += sTau;
        // 6*sQ (270 deg) = thrust; 1..3*sQ (45, 90, 135 deg) = chop; rest = slash.
        if (a >= 5.5f * sQ && a <= 6.5f * sQ)
            return "thrust";
        if (a >= 0.5f * sQ && a <= 3.5f * sQ)
            return "chop";
        return "slash";
    }

    const WeaponString& WeaponStringTracker::next(
        WeaponArchetype archetype, std::uint32_t fighterKey, bool opener, WeaponStringStep& stepOut) noexcept
    {
        const auto& table = tableFor(archetype);
        const std::uint32_t count = static_cast<std::uint32_t>(table.size());
        if (opener || !mActive || archetype != mArchetype)
        {
            const bool sameArchetype = mActive && archetype == mArchetype;
            const std::uint32_t prevIndex = mActiveStringIndex;
            mExchangeIndex = sameArchetype ? (mExchangeIndex + 1u) : 0u;
            mActive = true;
            mArchetype = archetype;
            mFighterKey = fighterKey;
            mStepIndex = 0;
            std::uint32_t idx = selectWeaponStringIndex(mFighterKey, mExchangeIndex, count);
            if (sameArchetype && count > 1u && idx == prevIndex)
                idx = (idx + 1u) % count;
            mActiveStringIndex = idx;
        }
        else
        {
            ++mStepIndex;
        }
        const WeaponString& seq = table[mActiveStringIndex];
        stepOut = weaponStringStepAt(seq, mStepIndex);
        return seq;
    }

    JPH::Vec3 computeStrikeLungeVelocity(const StrikeLungeInput& input) noexcept
    {
        if (!input.mInWind && !input.mInCut)
            return JPH::Vec3::sZero();

        const float dist = std::isfinite(input.mDistanceToFoe) ? input.mDistanceToFoe : 90.0f;
        const float reach = std::clamp(std::isfinite(input.mWeaponReach) ? input.mWeaponReach : 70.0f, 35.0f, 150.0f);

        // Taper smoothly to zero at close quarters so fighters never walk inside
        // each other's capsules; unarmed boxing operates tighter (32..54 u) than
        // armed weapons (50..78 u).
        const bool isUnarmed = input.mArchetype == WeaponArchetype::Unarmed;
        const float closeFloor = isUnarmed ? 32.0f : 50.0f;
        const float closeSpan = isUnarmed ? 22.0f : 28.0f;
        const float farPad = isUnarmed ? 68.0f : 85.0f;
        const float closeFade = std::clamp((dist - closeFloor) / closeSpan, 0.0f, 1.0f);
        const float farFade = std::clamp(1.0f - (dist - (reach + farPad)) / 90.0f, 0.0f, 1.0f);
        const float rangeGain = closeFade * farFade;
        if (rangeGain <= 0.01f)
            return JPH::Vec3::sZero();

        float phaseEnvelope = 0.0f;
        if (input.mInWind)
        {
            const float w = std::clamp(input.mWindProgress, 0.0f, 1.0f);
            // Step begins loading forward in the final 40% of the wind-up (50% for brisk fists).
            const float windStart = isUnarmed ? 0.45f : 0.60f;
            phaseEnvelope = std::clamp((w - windStart) / (1.0f - windStart), 0.0f, 1.0f) * 0.72f;
        }
        else if (input.mInCut)
        {
            const float c = std::clamp(input.mCutProgress, 0.0f, 1.0f);
            // Peak drive over the first 65% of the cut, settling cleanly at arrival.
            phaseEnvelope = c < 0.65f ? (0.72f + 0.28f * (c / 0.65f)) : std::max(0.0f, 1.0f - (c - 0.65f) / 0.30f);
        }
        if (phaseEnvelope <= 0.01f)
            return JPH::Vec3::sZero();

        float baseSpeed = 68.0f;
        switch (input.mArchetype)
        {
            case WeaponArchetype::HeavyAxeOrHammer:
                baseSpeed = 98.0f;
                break;
            case WeaponArchetype::Greatsword:
                baseSpeed = 92.0f;
                break;
            case WeaponArchetype::SpearOrStaff:
                baseSpeed = 84.0f;
                break;
            case WeaponArchetype::ShortBlade:
                baseSpeed = 82.0f;
                break;
            case WeaponArchetype::Unarmed:
                baseSpeed = 88.0f;
                break;
            case WeaponArchetype::SwordAndShield:
                baseSpeed = 66.0f;
                break;
            case WeaponArchetype::BluntOneHand:
            case WeaponArchetype::OneHandBlade:
                baseSpeed = 72.0f;
                break;
        }

        const JPH::Vec3 fwd = JPH::Vec3(input.mForward.GetX(), input.mForward.GetY(), 0.0f).NormalizedOr(JPH::Vec3::sAxisY());
        const JPH::Vec3 right = JPH::Vec3(input.mRight.GetX(), input.mRight.GetY(), 0.0f).NormalizedOr(JPH::Vec3::sAxisX());
        // Subtle lateral angle-off into diagonal cuts (stepping slightly toward the open flank).
        const float cosA = std::cos(input.mWheelAngle);
        const bool isThrust = std::abs(std::sin(input.mWheelAngle) + 1.0f) < 0.15f;
        const float sideShare = isThrust ? 0.0f : (-0.16f * cosA);
        const JPH::Vec3 dir = (fwd + right * sideShare).NormalizedOr(fwd);
        return dir * (baseSpeed * rangeGain * phaseEnvelope);
    }
}
