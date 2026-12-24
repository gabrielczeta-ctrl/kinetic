#include <ragdollcore/combatconfig.hpp>
#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <sstream>

namespace RagdollCore
{
    namespace
    {
        std::mutex gConfigMutex;
        KineticCombatConfig gActiveConfig{};

        std::string_view trimView(std::string_view sv) noexcept
        {
            while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front())))
                sv.remove_prefix(1);
            while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back())))
                sv.remove_suffix(1);
            return sv;
        }

        std::string toLowerAscii(std::string_view sv)
        {
            std::string out(sv);
            for (char& c : out)
                c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            return out;
        }

        bool parseFloatValue(std::string_view sv, float& out)
        {
            const std::string token(trimView(sv));
            if (token.empty())
                return false;
            char* end = nullptr;
            const float val = std::strtof(token.c_str(), &end);
            if (end == token.c_str() || *end != '\0' || !std::isfinite(val))
                return false;
            out = val;
            return true;
        }

        bool parseBoolValue(std::string_view sv, bool& out)
        {
            const std::string token = toLowerAscii(trimView(sv));
            if (token == "1" || token == "true" || token == "yes" || token == "on")
            {
                out = true;
                return true;
            }
            if (token == "0" || token == "false" || token == "no" || token == "off")
            {
                out = false;
                return true;
            }
            return false;
        }

        std::string fmtFloat(float v)
        {
            std::ostringstream os;
            os << v;
            return os.str();
        }
    }

    ParsedKineticCombatConfig parseKineticCombatConfig(std::string_view text)
    {
        ParsedKineticCombatConfig result;
        std::string section;
        std::size_t lineNo = 0;

        std::size_t pos = 0;
        while (pos <= text.size())
        {
            const std::size_t nl = text.find('\n', pos);
            std::string_view rawLine
                = nl == std::string_view::npos ? text.substr(pos) : text.substr(pos, nl - pos);
            ++lineNo;

            // Strip inline '#' or ';' comments.
            const std::size_t hashPos = rawLine.find('#');
            const std::size_t semiPos = rawLine.find(';');
            const std::size_t commentPos = std::min(hashPos, semiPos);
            if (commentPos != std::string_view::npos)
                rawLine = rawLine.substr(0, commentPos);

            const std::string_view line = trimView(rawLine);
            if (!line.empty())
            {
                if (line.front() == '[' && line.back() == ']' && line.size() >= 2)
                {
                    section = toLowerAscii(trimView(line.substr(1, line.size() - 2)));
                }
                else
                {
                    const std::size_t eq = line.find('=');
                    if (eq == std::string_view::npos)
                    {
                        result.mWarnings.push_back(
                            "kinetic_combat.cfg line " + std::to_string(lineNo) + ": expected key = value");
                    }
                    else
                    {
                        const std::string rawKey = toLowerAscii(trimView(line.substr(0, eq)));
                        const std::string_view valView = trimView(line.substr(eq + 1));
                        const std::string fullKey = (rawKey.find('.') != std::string::npos || section.empty())
                            ? rawKey
                            : (section + "." + rawKey);

                        KineticCombatConfig& c = result.mConfig;
                        float f = 0.0f;
                        bool b = false;
                        bool matched = true;
                        bool valid = true;

                        if (fullKey == "impulses.reaction_push_scale")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mReactionPushScale = std::clamp(f, 0.1f, 4.0f);
                        }
                        else if (fullKey == "impulses.reaction_push_cap")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mReactionPushCap = std::clamp(f, 50.0f, 2000.0f);
                        }
                        else if (fullKey == "impulses.visual_reaction_scale")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mVisualReactionScale = std::clamp(f, 0.2f, 2.5f);
                        }
                        else if (fullKey == "blade_bind.min_approach_speed")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mMinBindApproachSpeed = std::clamp(f, 60.0f, 600.0f);
                        }
                        else if (fullKey == "blade_bind.min_bind_seconds")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mMinBindSeconds = std::clamp(f, 0.02f, 0.40f);
                        }
                        else if (fullKey == "blade_bind.max_bind_seconds")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mMaxBindSeconds = std::clamp(f, 0.04f, 0.50f);
                        }
                        else if (fullKey == "blade_bind.max_guard_inward_yield")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mMaxGuardInwardYield = std::clamp(f, 0.0f, 22.0f);
                        }
                        else if (fullKey == "lunges.short_reach_lunge")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mShortReachLunge = std::clamp(f, 0.0f, 40.0f);
                        }
                        else if (fullKey == "lunges.fist_lunge")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistLunge = std::clamp(f, 0.0f, 40.0f);
                        }
                        else if (fullKey == "lunges.blade_lunge")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mBladeLunge = std::clamp(f, 0.0f, 40.0f);
                        }
                        else if (fullKey == "endgame.kneel_hp_threshold")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mKneelHpThreshold = std::clamp(f, 0.0f, 0.45f);
                        }
                        else if (fullKey == "endgame.kneel_hold_seconds")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mKneelHoldSeconds = std::clamp(f, 0.4f, 3.5f);
                        }
                        else if (fullKey == "endgame.brutal_launch_carry_cap")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mBrutalLaunchCarryCap = std::clamp(f, 15.0f, 140.0f);
                        }
                        else if (fullKey == "endgame.physical_death_enabled")
                        {
                            valid = parseBoolValue(valView, b);
                            if (valid)
                                c.mPhysicalDeathEnabled = b;
                        }
                        else if (fullKey == "endgame.physical_death_max_seconds")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mPhysicalDeathMaxSeconds = std::clamp(f, 0.1f, 3.0f);
                        }
                        else if (fullKey == "audio.hit_sounds_enabled")
                        {
                            valid = parseBoolValue(valView, b);
                            if (valid)
                                c.mHitSoundsEnabled = b;
                        }
                        else if (fullKey == "audio.guard_hit_sound_enabled")
                        {
                            valid = parseBoolValue(valView, b);
                            if (valid)
                                c.mGuardHitSoundEnabled = b;
                        }
                        else if (fullKey == "hand_to_hand.tap_seconds")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistTapSeconds = std::clamp(f, 0.08f, 0.35f);
                        }
                        else if (fullKey == "hand_to_hand.charge_seconds")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistChargeSeconds = std::clamp(f, 0.10f, 0.80f);
                        }
                        else if (fullKey == "hand_to_hand.combo_speed_scale")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistComboSpeedScale = std::clamp(f, 0.60f, 1.65f);
                        }
                        else if (fullKey == "hand_to_hand.lunge_scale")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistLungeScale = std::clamp(f, 0.0f, 1.80f);
                        }
                        else if (fullKey == "hand_to_hand.counter_damage_mult")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistCounterDamageMult = std::clamp(f, 1.0f, 2.25f);
                        }
                        else if (fullKey == "hand_to_hand.ko_fatigue_cushion")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistKoFatigueCushion = std::clamp(f, 0.0f, 50.0f);
                        }
                        else if (fullKey == "hand_to_hand.fist_drive_hz")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistDriveHz = std::clamp(f, 5.0f, 15.0f);
                        }
                        else if (fullKey == "hand_to_hand.fist_drive_g")
                        {
                            valid = parseFloatValue(valView, f);
                            if (valid)
                                c.mFistDriveG = std::clamp(f, 10.0f, 45.0f);
                        }
                        else
                        {
                            matched = false;
                            result.mWarnings.push_back("kinetic_combat.cfg line " + std::to_string(lineNo)
                                + ": unknown key '" + fullKey + "'");
                        }

                        if (matched && !valid)
                        {
                            result.mWarnings.push_back("kinetic_combat.cfg line " + std::to_string(lineNo)
                                + ": invalid value for '" + fullKey + "'");
                        }
                        else if (matched)
                        {
                            ++result.mAppliedKeys;
                        }
                    }
                }
            }

            if (nl == std::string_view::npos)
                break;
            pos = nl + 1;
        }
        return result;
    }

    std::string formatDefaultKineticCombatConfigTemplate(const KineticCombatConfig& d)
    {
        std::ostringstream os;
        os << "# KINETIC Heavy-Fantasy Combat Tuning (hot-reloaded every 0.5 s while playing)\n";
        os << "# Uncomment any line below and save to override live without restarting OpenMW.\n\n";
        os << "[impulses]\n";
        os << "# reaction_push_scale = " << d.mReactionPushScale << "\n";
        os << "# reaction_push_cap = " << d.mReactionPushCap << "\n";
        os << "# visual_reaction_scale = " << d.mVisualReactionScale << "\n\n";
        os << "[blade_bind]\n";
        os << "# min_approach_speed = " << d.mMinBindApproachSpeed << "\n";
        os << "# min_bind_seconds = " << d.mMinBindSeconds << "\n";
        os << "# max_bind_seconds = " << d.mMaxBindSeconds << "\n";
        os << "# max_guard_inward_yield = " << d.mMaxGuardInwardYield << "\n\n";
        os << "[lunges]\n";
        os << "# short_reach_lunge = " << d.mShortReachLunge << "\n";
        os << "# fist_lunge = " << d.mFistLunge << "\n";
        os << "# blade_lunge = " << d.mBladeLunge << "\n\n";
        os << "[endgame]\n";
        os << "# kneel_hp_threshold = " << d.mKneelHpThreshold << "\n";
        os << "# kneel_hold_seconds = " << d.mKneelHoldSeconds << "\n";
        os << "# brutal_launch_carry_cap = " << d.mBrutalLaunchCarryCap << "\n";
        os << "# physical_death_enabled = " << (d.mPhysicalDeathEnabled ? "true" : "false") << "\n";
        os << "# physical_death_max_seconds = " << d.mPhysicalDeathMaxSeconds << "\n\n";
        os << "[audio]\n";
        os << "# hit_sounds_enabled = " << (d.mHitSoundsEnabled ? "true" : "false") << "\n";
        os << "# guard_hit_sound_enabled = " << (d.mGuardHitSoundEnabled ? "true" : "false") << "\n\n";
        os << "[hand_to_hand]\n";
        os << "# tap_seconds = " << d.mFistTapSeconds << "\n";
        os << "# charge_seconds = " << d.mFistChargeSeconds << "\n";
        os << "# combo_speed_scale = " << d.mFistComboSpeedScale << "\n";
        os << "# lunge_scale = " << d.mFistLungeScale << "\n";
        os << "# counter_damage_mult = " << d.mFistCounterDamageMult << "\n";
        os << "# ko_fatigue_cushion = " << d.mFistKoFatigueCushion << "\n";
        os << "# fist_drive_hz = " << d.mFistDriveHz << "\n";
        os << "# fist_drive_g = " << d.mFistDriveG << "\n";
        return os.str();
    }

    std::string serializeKineticCombatConfig(const KineticCombatConfig& d)
    {
        std::ostringstream os;
        os << "[impulses]\n";
        os << "reaction_push_scale = " << d.mReactionPushScale << "\n";
        os << "reaction_push_cap = " << d.mReactionPushCap << "\n";
        os << "visual_reaction_scale = " << d.mVisualReactionScale << "\n\n";
        os << "[blade_bind]\n";
        os << "min_approach_speed = " << d.mMinBindApproachSpeed << "\n";
        os << "min_bind_seconds = " << d.mMinBindSeconds << "\n";
        os << "max_bind_seconds = " << d.mMaxBindSeconds << "\n";
        os << "max_guard_inward_yield = " << d.mMaxGuardInwardYield << "\n\n";
        os << "[lunges]\n";
        os << "short_reach_lunge = " << d.mShortReachLunge << "\n";
        os << "fist_lunge = " << d.mFistLunge << "\n";
        os << "blade_lunge = " << d.mBladeLunge << "\n\n";
        os << "[endgame]\n";
        os << "kneel_hp_threshold = " << d.mKneelHpThreshold << "\n";
        os << "kneel_hold_seconds = " << d.mKneelHoldSeconds << "\n";
        os << "brutal_launch_carry_cap = " << d.mBrutalLaunchCarryCap << "\n";
        os << "physical_death_enabled = " << (d.mPhysicalDeathEnabled ? "true" : "false") << "\n";
        os << "physical_death_max_seconds = " << d.mPhysicalDeathMaxSeconds << "\n\n";
        os << "[audio]\n";
        os << "hit_sounds_enabled = " << (d.mHitSoundsEnabled ? "true" : "false") << "\n";
        os << "guard_hit_sound_enabled = " << (d.mGuardHitSoundEnabled ? "true" : "false") << "\n\n";
        os << "[hand_to_hand]\n";
        os << "tap_seconds = " << d.mFistTapSeconds << "\n";
        os << "charge_seconds = " << d.mFistChargeSeconds << "\n";
        os << "combo_speed_scale = " << d.mFistComboSpeedScale << "\n";
        os << "lunge_scale = " << d.mFistLungeScale << "\n";
        os << "counter_damage_mult = " << d.mFistCounterDamageMult << "\n";
        os << "ko_fatigue_cushion = " << d.mFistKoFatigueCushion << "\n";
        os << "fist_drive_hz = " << d.mFistDriveHz << "\n";
        os << "fist_drive_g = " << d.mFistDriveG << "\n";
        return os.str();
    }

    void applyKineticCombatConfigOverrides(const KineticCombatConfig& cfg)
    {
        {
            std::scoped_lock lock(gConfigMutex);
            gActiveConfig = cfg;
        }
        setTuningOverride("OPENMW_RAGDOLL_REACTION_V2_PUSH",
            fmtFloat(cfg.mReactionPushScale) + "," + fmtFloat(cfg.mReactionPushCap));
        setTuningOverride("OPENMW_RAGDOLL_REACTION_V2_VIS", fmtFloat(cfg.mVisualReactionScale));
        setTuningOverride("OPENMW_RAGDOLL_HSC_LUNGE",
            fmtFloat(cfg.mShortReachLunge) + "," + fmtFloat(cfg.mFistLunge) + "," + fmtFloat(cfg.mBladeLunge));
        setTuningOverride("OPENMW_RAGDOLL_DEATH_PHYSICAL",
            std::string(cfg.mPhysicalDeathEnabled ? "1," : "0,") + fmtFloat(cfg.mPhysicalDeathMaxSeconds) + ",6000");
        setTuningOverride("OPENMW_RAGDOLL_HIT_SOUNDS", cfg.mHitSoundsEnabled ? "1" : "0");
        setTuningOverride("OPENMW_RAGDOLL_GUARD_HIT_SOUND", cfg.mGuardHitSoundEnabled ? "1" : "0");
        setTuningOverride("OPENMW_RAGDOLL_K2_FIST_DRIVE",
            fmtFloat(cfg.mFistDriveHz) + "," + fmtFloat(cfg.mFistDriveG));
    }

    const KineticCombatConfig& activeKineticCombatConfig() noexcept
    {
        return gActiveConfig;
    }
}
