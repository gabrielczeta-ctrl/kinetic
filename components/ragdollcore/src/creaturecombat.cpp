#include <ragdollcore/creaturecombat.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <vector>

namespace RagdollCore
{
    namespace
    {
        std::string toLowerCopy(std::string_view input)
        {
            std::string out;
            out.reserve(input.size());
            for (const unsigned char ch : input)
                out.push_back(static_cast<char>(std::tolower(ch)));
            return out;
        }

        std::string_view trimView(std::string_view s)
        {
            while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front())))
                s.remove_prefix(1);
            while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back())))
                s.remove_suffix(1);
            return s;
        }

        bool parseBoolValue(std::string_view v, bool& out)
        {
            const std::string low = toLowerCopy(trimView(v));
            if (low == "1" || low == "true" || low == "yes" || low == "on")
            {
                out = true;
                return true;
            }
            if (low == "0" || low == "false" || low == "no" || low == "off")
            {
                out = false;
                return true;
            }
            return false;
        }

        bool parseFloatValue(std::string_view v, float& out)
        {
            const std::string text(trimView(v));
            if (text.empty())
                return false;
            char* end = nullptr;
            const float parsed = std::strtof(text.c_str(), &end);
            if (end == text.c_str() || *end != '\0' || !std::isfinite(parsed))
                return false;
            out = parsed;
            return true;
        }

        bool parseIntValue(std::string_view v, int& out)
        {
            const std::string text(trimView(v));
            if (text.empty())
                return false;
            char* end = nullptr;
            const long parsed = std::strtol(text.c_str(), &end, 10);
            if (end == text.c_str() || *end != '\0')
                return false;
            out = static_cast<int>(parsed);
            return true;
        }

        bool parseMaterial(std::string_view v, CreatureMaterial& out)
        {
            const std::string low = toLowerCopy(trimView(v));
            if (low == "flesh") { out = CreatureMaterial::Flesh; return true; }
            if (low == "hide") { out = CreatureMaterial::Hide; return true; }
            if (low == "chitin") { out = CreatureMaterial::Chitin; return true; }
            if (low == "bone") { out = CreatureMaterial::Bone; return true; }
            if (low == "stone") { out = CreatureMaterial::Stone; return true; }
            if (low == "metal") { out = CreatureMaterial::Metal; return true; }
            if (low == "ethereal") { out = CreatureMaterial::Ethereal; return true; }
            if (low == "flame") { out = CreatureMaterial::Flame; return true; }
            return false;
        }

        bool parseDefense(std::string_view v, CreatureDefenseStyle& out)
        {
            const std::string low = toLowerCopy(trimView(v));
            if (low == "none") { out = CreatureDefenseStyle::None; return true; }
            if (low == "carapace") { out = CreatureDefenseStyle::Carapace; return true; }
            if (low == "horn_and_hide" || low == "hornandhide") { out = CreatureDefenseStyle::HornAndHide; return true; }
            if (low == "claw_swat" || low == "clawswat") { out = CreatureDefenseStyle::ClawSwat; return true; }
            if (low == "brass_guard" || low == "brassguard") { out = CreatureDefenseStyle::BrassGuard; return true; }
            if (low == "agile_evade" || low == "agileevade") { out = CreatureDefenseStyle::AgileEvade; return true; }
            if (low == "aerial_swoop" || low == "aerialswoop") { out = CreatureDefenseStyle::AerialSwoop; return true; }
            return false;
        }

        void appendCommaSeparatedLower(std::string_view csv, std::vector<std::string>& dst)
        {
            std::size_t start = 0;
            while (start <= csv.size())
            {
                const std::size_t comma = csv.find(',', start);
                const std::string_view token = trimView(
                    comma == std::string_view::npos ? csv.substr(start) : csv.substr(start, comma - start));
                if (!token.empty())
                    dst.push_back(toLowerCopy(token));
                if (comma == std::string_view::npos)
                    break;
                start = comma + 1;
            }
        }

        std::shared_mutex& customRulesMutex()
        {
            static std::shared_mutex sMutex;
            return sMutex;
        }

        std::vector<CreatureProfileRule>& customRulesStorage()
        {
            static std::vector<CreatureProfileRule> sRules;
            return sRules;
        }

        bool ruleFiltersMatch(const CreatureProfileRule& rule, int creatureType, int bloodType, bool flies)
        {
            if (rule.mCreatureType && *rule.mCreatureType != creatureType)
                return false;
            if (rule.mBloodType && *rule.mBloodType != bloodType)
                return false;
            if (rule.mFlies && *rule.mFlies != flies)
                return false;
            return true;
        }

        CreatureCombatProfile materializeRuleProfile(const CreatureProfileRule& rule, float defaultMassKg, float lvl)
        {
            CreatureCombatProfile out = rule.mProfile;
            out.mBaseHardness = std::clamp(out.mBaseHardness, 0.0f, 1.0f);
            out.mArmoredZoneHardness = std::clamp(std::max(out.mArmoredZoneHardness, out.mBaseHardness), 0.0f, 1.0f);
            out.mMassKg = rule.mHasMass ? std::clamp(out.mMassKg, 8.0f, 500.0f) : defaultMassKg;
            out.mDeflectStrength = std::clamp(out.mDeflectStrength, 0.0f, 1500.0f);
            out.mPoiseThreshold = rule.mHasPoise
                ? std::clamp(out.mPoiseThreshold, 80.0f, 1400.0f)
                : std::clamp(200.0f + out.mMassKg * 1.6f + lvl * 6.0f, 120.0f, 1200.0f);
            out.mDeflectCooldown = std::clamp(out.mDeflectCooldown, 0.4f, 10.0f);
            out.mEvadeCooldown = std::clamp(out.mEvadeCooldown, 0.4f, 10.0f);
            out.mEvadeImpulse = std::clamp(out.mEvadeImpulse, 0.0f, 360.0f);
            return out;
        }

        bool containsAny(const std::string& haystack, std::initializer_list<std::string_view> needles)
        {
            for (const std::string_view needle : needles)
                if (!needle.empty() && haystack.find(needle) != std::string::npos)
                    return true;
            return false;
        }
    }

    const char* creatureMaterialName(CreatureMaterial material) noexcept
    {
        switch (material)
        {
            case CreatureMaterial::Flesh: return "flesh";
            case CreatureMaterial::Hide: return "hide";
            case CreatureMaterial::Chitin: return "chitin";
            case CreatureMaterial::Bone: return "bone";
            case CreatureMaterial::Stone: return "stone";
            case CreatureMaterial::Metal: return "metal";
            case CreatureMaterial::Ethereal: return "ethereal";
            case CreatureMaterial::Flame: return "flame";
        }
        return "flesh";
    }

    const char* creatureDefenseStyleName(CreatureDefenseStyle style) noexcept
    {
        switch (style)
        {
            case CreatureDefenseStyle::None: return "none";
            case CreatureDefenseStyle::Carapace: return "carapace";
            case CreatureDefenseStyle::HornAndHide: return "horn_and_hide";
            case CreatureDefenseStyle::ClawSwat: return "claw_swat";
            case CreatureDefenseStyle::BrassGuard: return "brass_guard";
            case CreatureDefenseStyle::AgileEvade: return "agile_evade";
            case CreatureDefenseStyle::AerialSwoop: return "aerial_swoop";
        }
        return "none";
    }

    const char* playerCreatureBlockOutcomeName(PlayerCreatureBlockOutcome outcome) noexcept
    {
        switch (outcome)
        {
            case PlayerCreatureBlockOutcome::Unblocked: return "unblocked";
            case PlayerCreatureBlockOutcome::Blocked: return "blocked";
            case PlayerCreatureBlockOutcome::Parried: return "parried";
            case PlayerCreatureBlockOutcome::GuardBroken: return "guard_broken";
        }
        return "unblocked";
    }

    CreatureConfigParseResult parseCreatureProfileConfig(std::string_view text, std::string_view sourceName)
    {
        CreatureConfigParseResult res;
        const std::string srcLabel = sourceName.empty() ? std::string("creature.cfg") : std::string(sourceName);
        std::optional<CreatureProfileRule> current;

        auto flushCurrent = [&]() {
            if (!current)
                return;
            if (current->mExactIds.empty() && current->mMatches.empty())
            {
                res.mWarnings.push_back(
                    srcLabel + ": section [" + current->mName + "] has no 'id' or 'match' patterns; skipped");
            }
            else
            {
                res.mRules.push_back(std::move(*current));
            }
            current.reset();
        };

        std::size_t lineNo = 0;
        std::size_t pos = 0;
        while (pos <= text.size())
        {
            ++lineNo;
            const std::size_t nl = text.find('\n', pos);
            std::string_view rawLine
                = nl == std::string_view::npos ? text.substr(pos) : text.substr(pos, nl - pos);
            pos = nl == std::string_view::npos ? text.size() + 1 : nl + 1;

            if (const std::size_t hash = rawLine.find('#'); hash != std::string_view::npos)
                rawLine = rawLine.substr(0, hash);
            if (const std::size_t semi = rawLine.find(';'); semi != std::string_view::npos)
                rawLine = rawLine.substr(0, semi);
            const std::string_view line = trimView(rawLine);
            if (line.empty())
                continue;

            if (line.front() == '[' && line.back() == ']')
            {
                flushCurrent();
                const std::string_view section = trimView(line.substr(1, line.size() - 2));
                if (section.empty())
                {
                    res.mWarnings.push_back(srcLabel + ":" + std::to_string(lineNo) + ": empty section header");
                    continue;
                }
                current.emplace();
                current->mName = std::string(section);
                continue;
            }

            const std::size_t eq = line.find('=');
            if (eq == std::string_view::npos)
            {
                res.mWarnings.push_back(srcLabel + ":" + std::to_string(lineNo) + ": missing '='");
                continue;
            }
            if (!current)
            {
                res.mWarnings.push_back(srcLabel + ":" + std::to_string(lineNo) + ": key outside [section]");
                continue;
            }

            const std::string key = toLowerCopy(trimView(line.substr(0, eq)));
            const std::string_view val = trimView(line.substr(eq + 1));
            const auto warnBad = [&](const char* expected) {
                res.mWarnings.push_back(srcLabel + ":" + std::to_string(lineNo) + ": invalid " + key + " '"
                    + std::string(val) + "' (expected " + expected + ")");
            };

            if (key == "id" || key == "ids")
                appendCommaSeparatedLower(val, current->mExactIds);
            else if (key == "match" || key == "matches")
                appendCommaSeparatedLower(val, current->mMatches);
            else if (key == "material")
            {
                if (!parseMaterial(val, current->mProfile.mMaterial))
                    warnBad("flesh|hide|chitin|bone|stone|metal|ethereal|flame");
            }
            else if (key == "defense")
            {
                if (!parseDefense(val, current->mProfile.mDefense))
                    warnBad("none|carapace|horn_and_hide|claw_swat|brass_guard|agile_evade|aerial_swoop");
            }
            else if (key == "base_hardness")
            {
                if (!parseFloatValue(val, current->mProfile.mBaseHardness))
                    warnBad("float 0..1");
            }
            else if (key == "armored_hardness")
            {
                if (!parseFloatValue(val, current->mProfile.mArmoredZoneHardness))
                    warnBad("float 0..1");
            }
            else if (key == "mass_kg")
            {
                if (parseFloatValue(val, current->mProfile.mMassKg))
                    current->mHasMass = true;
                else
                    warnBad("positive float");
            }
            else if (key == "deflect_strength")
            {
                if (!parseFloatValue(val, current->mProfile.mDeflectStrength))
                    warnBad("float >= 0");
            }
            else if (key == "poise")
            {
                if (parseFloatValue(val, current->mProfile.mPoiseThreshold))
                    current->mHasPoise = true;
                else
                    warnBad("positive float");
            }
            else if (key == "deflect_cooldown")
            {
                if (!parseFloatValue(val, current->mProfile.mDeflectCooldown))
                    warnBad("positive float");
            }
            else if (key == "evade_cooldown")
            {
                if (!parseFloatValue(val, current->mProfile.mEvadeCooldown))
                    warnBad("positive float");
            }
            else if (key == "evade_impulse")
            {
                if (!parseFloatValue(val, current->mProfile.mEvadeImpulse))
                    warnBad("float >= 0");
            }
            else if (key == "hyper_armor")
            {
                if (!parseBoolValue(val, current->mProfile.mHasHyperArmorAttack))
                    warnBad("true|false");
            }
            else if (key == "shock_feedback")
            {
                if (!parseBoolValue(val, current->mProfile.mShockFeedback))
                    warnBad("true|false");
            }
            else if (key == "fire_feedback")
            {
                if (!parseBoolValue(val, current->mProfile.mFireFeedback))
                    warnBad("true|false");
            }
            else if (key == "creature_type")
            {
                int ct = 0;
                if (parseIntValue(val, ct) && ct >= 0 && ct <= 3)
                    current->mCreatureType = ct;
                else
                    warnBad("integer 0..3");
            }
            else if (key == "blood_type")
            {
                int bt = 0;
                if (parseIntValue(val, bt) && bt >= 0 && bt <= 2)
                    current->mBloodType = bt;
                else
                    warnBad("integer 0..2");
            }
            else if (key == "flies")
            {
                bool f = false;
                if (parseBoolValue(val, f))
                    current->mFlies = f;
                else
                    warnBad("true|false");
            }
            else
            {
                res.mWarnings.push_back(srcLabel + ":" + std::to_string(lineNo) + ": unknown key '" + key + "'");
            }
        }
        flushCurrent();
        return res;
    }

    void clearCustomCreatureProfileRules()
    {
        std::unique_lock lock(customRulesMutex());
        customRulesStorage().clear();
    }

    void appendCustomCreatureProfileRules(std::vector<CreatureProfileRule> rules)
    {
        if (rules.empty())
            return;
        std::unique_lock lock(customRulesMutex());
        auto& dst = customRulesStorage();
        dst.reserve(dst.size() + rules.size());
        for (auto& r : rules)
            dst.push_back(std::move(r));
    }

    std::size_t customCreatureProfileRuleCount()
    {
        std::shared_lock lock(customRulesMutex());
        return customRulesStorage().size();
    }

    CreatureCombatProfile classifyCreatureProfile(std::string_view recordId, std::string_view modelPath,
        int creatureType, int bloodType, bool flies, float boundingRadius, int level)
    {
        const std::string id = toLowerCopy(recordId);
        const std::string model = toLowerCopy(modelPath);
        const std::string key = id + " " + model;
        const float radius = std::isfinite(boundingRadius) && boundingRadius > 1.0f ? boundingRadius : 24.0f;
        const float lvl = static_cast<float>(std::clamp(level, 1, 60));

        CreatureCombatProfile p;
        p.mMassKg = std::clamp(radius * 2.4f, 15.0f, 380.0f);

        // 0. Data-driven VFS / local creature configs (`ragdoll/creatures/*.cfg`).
        // Checked in reverse load order so later mods override earlier packs;
        // exact ESM record IDs take priority over substring patterns.
        {
            std::shared_lock lock(customRulesMutex());
            const auto& rules = customRulesStorage();
            for (auto it = rules.rbegin(); it != rules.rend(); ++it)
            {
                if (!ruleFiltersMatch(*it, creatureType, bloodType, flies))
                    continue;
                for (const std::string& exact : it->mExactIds)
                    if (!exact.empty() && id == exact)
                        return materializeRuleProfile(*it, p.mMassKg, lvl);
            }
            for (auto it = rules.rbegin(); it != rules.rend(); ++it)
            {
                if (!ruleFiltersMatch(*it, creatureType, bloodType, flies))
                    continue;
                for (const std::string& pat : it->mMatches)
                    if (!pat.empty() && key.find(pat) != std::string::npos)
                        return materializeRuleProfile(*it, p.mMassKg, lvl);
            }
        }

        // 1. Dwemer constructs & Tribunal clockwork fabricants
        if (bloodType == 2
            || containsAny(key, { "centurion", "dwemer", "fabricant", "imperfect", "dwarven", "automaton", "sphere", "steam" }))
        {
            p.mMaterial = CreatureMaterial::Metal;
            if (containsAny(key, { "verminous" }))
            {
                // Tribunal Verminous Fabricant: fast skittering clockwork hunter
                p.mDefense = CreatureDefenseStyle::AgileEvade;
                p.mBaseHardness = 0.76f;
                p.mArmoredZoneHardness = 0.88f;
                p.mMassKg = 82.0f;
                p.mPoiseThreshold = 340.0f;
                p.mEvadeCooldown = 1.65f;
                p.mEvadeImpulse = 225.0f;
                return p;
            }
            p.mDefense = CreatureDefenseStyle::BrassGuard;
            p.mBaseHardness = 0.84f;
            p.mArmoredZoneHardness = 0.95f;
            if (containsAny(key, { "imperfect" }))
            {
                // Tribunal Imperfect boss construct: massive shock-charged colossus
                p.mMassKg = 380.0f;
                p.mDeflectStrength = 1300.0f;
                p.mPoiseThreshold = 1050.0f;
                p.mDeflectCooldown = 1.35f;
                p.mHasHyperArmorAttack = true;
                p.mShockFeedback = true;
            }
            else if (containsAny(key, { "hulking" }))
            {
                // Tribunal Hulking Fabricant: heavy armored clockwork bruiser
                p.mMassKg = 290.0f;
                p.mDeflectStrength = 980.0f;
                p.mPoiseThreshold = 820.0f;
                p.mDeflectCooldown = 1.4f;
                p.mHasHyperArmorAttack = true;
            }
            else if (containsAny(key, { "spider" }))
            {
                p.mMassKg = 68.0f;
                p.mDeflectStrength = 480.0f;
                p.mPoiseThreshold = 340.0f;
                p.mDeflectCooldown = 1.4f;
            }
            else if (containsAny(key, { "sphere", "archer" }))
            {
                p.mMassKg = 155.0f;
                p.mDeflectStrength = 820.0f;
                p.mPoiseThreshold = 520.0f;
                p.mDeflectCooldown = 1.25f;
                p.mHasHyperArmorAttack = true;
            }
            else
            {
                // Steam Centurion / heavy construct
                p.mMassKg = 340.0f;
                p.mDeflectStrength = 1150.0f;
                p.mPoiseThreshold = 900.0f;
                p.mDeflectCooldown = 1.5f;
                p.mHasHyperArmorAttack = true;
            }
            return p;
        }

        // 2. Ethereal undead (ghosts, wraiths, specters)
        if (containsAny(key, { "ghost", "wraith", "specter", "spectre", "spirit", "gateway_haunt" }))
        {
            p.mMaterial = CreatureMaterial::Ethereal;
            p.mDefense = flies ? CreatureDefenseStyle::AerialSwoop : CreatureDefenseStyle::None;
            p.mBaseHardness = 0.0f;
            p.mArmoredZoneHardness = 0.0f;
            p.mMassKg = 25.0f;
            p.mPoiseThreshold = 220.0f;
            p.mEvadeCooldown = 2.0f;
            p.mEvadeImpulse = 160.0f;
            return p;
        }

        // 3. Elemental Atronachs
        if (containsAny(key, { "atronach_flame", "flame_atronach", "flame atronach" }))
        {
            p.mMaterial = CreatureMaterial::Flame;
            p.mDefense = CreatureDefenseStyle::AgileEvade;
            p.mBaseHardness = 0.14f;
            p.mArmoredZoneHardness = 0.22f;
            p.mMassKg = 95.0f;
            p.mPoiseThreshold = 360.0f;
            p.mEvadeCooldown = 2.0f;
            p.mEvadeImpulse = 190.0f;
            p.mFireFeedback = true;
            return p;
        }
        if (containsAny(key, { "atronach_frost", "frost_atronach", "frost atronach" }))
        {
            p.mMaterial = CreatureMaterial::Stone;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.74f;
            p.mArmoredZoneHardness = 0.86f;
            p.mMassKg = 260.0f;
            p.mDeflectStrength = 880.0f;
            p.mPoiseThreshold = 780.0f;
            p.mDeflectCooldown = 1.6f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "atronach_storm", "storm_atronach", "storm atronach" }))
        {
            p.mMaterial = CreatureMaterial::Stone;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.82f;
            p.mArmoredZoneHardness = 0.92f;
            p.mMassKg = 300.0f;
            p.mDeflectStrength = 980.0f;
            p.mPoiseThreshold = 860.0f;
            p.mDeflectCooldown = 1.5f;
            p.mHasHyperArmorAttack = true;
            p.mShockFeedback = true;
            return p;
        }

        // 4. Chitin / armored carapace beasts (mudcrab, shalk, kwama warrior, nix-hound)
        if (containsAny(key, { "mudcrab", "crab" }))
        {
            p.mMaterial = CreatureMaterial::Chitin;
            p.mDefense = CreatureDefenseStyle::Carapace;
            p.mBaseHardness = 0.56f;
            p.mArmoredZoneHardness = 0.82f; // dorsal dome & front pincers
            p.mMassKg = 24.0f;
            p.mDeflectStrength = 440.0f; // snaps pincers to turn light slashes
            p.mPoiseThreshold = 200.0f;
            p.mDeflectCooldown = 1.5f;
            return p;
        }
        if (containsAny(key, { "shalk" }))
        {
            p.mMaterial = CreatureMaterial::Chitin;
            p.mDefense = CreatureDefenseStyle::Carapace;
            p.mBaseHardness = 0.58f;
            p.mArmoredZoneHardness = 0.84f;
            p.mMassKg = 72.0f;
            p.mDeflectStrength = 560.0f;
            p.mPoiseThreshold = 340.0f;
            p.mDeflectCooldown = 1.6f;
            return p;
        }
        if (containsAny(key, { "kwama warrior", "kwama_warrior", "kwama queen", "kwama_queen" }))
        {
            p.mMaterial = CreatureMaterial::Chitin;
            p.mDefense = CreatureDefenseStyle::Carapace;
            p.mBaseHardness = 0.52f;
            p.mArmoredZoneHardness = 0.78f;
            p.mMassKg = 130.0f;
            p.mDeflectStrength = 640.0f;
            p.mPoiseThreshold = 460.0f;
            p.mDeflectCooldown = 1.45f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "nix-hound", "nix_hound", "nixhound", "kwama worker", "kwama_worker" }))
        {
            p.mMaterial = CreatureMaterial::Chitin;
            p.mDefense = CreatureDefenseStyle::AgileEvade;
            p.mBaseHardness = 0.42f;
            p.mArmoredZoneHardness = 0.62f;
            p.mMassKg = 70.0f;
            p.mPoiseThreshold = 275.0f;
            p.mEvadeCooldown = 1.9f;
            p.mEvadeImpulse = 215.0f;
            return p;
        }

        // 5. Horn & heavy hide beasts (kagouti, guar, alit, clannfear)
        if (containsAny(key, { "kagouti" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::HornAndHide;
            p.mBaseHardness = 0.34f;
            p.mArmoredZoneHardness = 0.64f; // tusks & armored brow
            p.mMassKg = 170.0f;
            p.mDeflectStrength = 650.0f;
            p.mPoiseThreshold = 520.0f;
            p.mDeflectCooldown = 1.65f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "clannfear" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::HornAndHide;
            p.mBaseHardness = 0.38f;
            p.mArmoredZoneHardness = 0.74f; // bony neck frill
            p.mMassKg = 140.0f;
            p.mDeflectStrength = 700.0f;
            p.mPoiseThreshold = 480.0f;
            p.mDeflectCooldown = 1.4f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "guar" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::HornAndHide;
            p.mBaseHardness = 0.32f;
            p.mArmoredZoneHardness = 0.56f;
            p.mMassKg = 225.0f;
            p.mDeflectStrength = 560.0f;
            p.mPoiseThreshold = 560.0f;
            p.mDeflectCooldown = 2.0f;
            return p;
        }
        if (containsAny(key, { "alit" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::AgileEvade;
            p.mBaseHardness = 0.28f;
            p.mArmoredZoneHardness = 0.48f;
            p.mMassKg = 105.0f;
            p.mPoiseThreshold = 340.0f;
            p.mEvadeCooldown = 2.2f;
            p.mEvadeImpulse = 195.0f;
            return p;
        }

        // 6. Heavy claw / Daedric bruisers (daedroth, ogrim, hunger, winged twilight)
        if (containsAny(key, { "ogrim" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.38f;
            p.mArmoredZoneHardness = 0.58f;
            p.mMassKg = 330.0f;
            p.mDeflectStrength = 920.0f;
            p.mPoiseThreshold = 840.0f;
            p.mDeflectCooldown = 1.7f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "daedroth" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.44f;
            p.mArmoredZoneHardness = 0.68f; // armored croc scales
            p.mMassKg = 195.0f;
            p.mDeflectStrength = 760.0f;
            p.mPoiseThreshold = 620.0f;
            p.mDeflectCooldown = 1.45f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "hunger" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::AgileEvade;
            p.mBaseHardness = 0.22f;
            p.mArmoredZoneHardness = 0.42f;
            p.mMassKg = 85.0f;
            p.mDeflectStrength = 520.0f;
            p.mPoiseThreshold = 310.0f;
            p.mEvadeCooldown = 1.7f;
            p.mEvadeImpulse = 230.0f;
            return p;
        }
        if (containsAny(key, { "winged twilight", "winged_twilight", "twilight" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.30f;
            p.mArmoredZoneHardness = 0.52f;
            p.mMassKg = 105.0f;
            p.mDeflectStrength = 640.0f;
            p.mPoiseThreshold = 380.0f;
            p.mDeflectCooldown = 1.4f;
            return p;
        }
        if (containsAny(key, { "scamp" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::AgileEvade;
            p.mBaseHardness = 0.16f;
            p.mArmoredZoneHardness = 0.28f;
            p.mMassKg = 42.0f;
            p.mPoiseThreshold = 210.0f;
            p.mEvadeCooldown = 1.85f;
            p.mEvadeImpulse = 220.0f;
            return p;
        }

        // 7. Flyers (cliff racer, netch)
        if (containsAny(key, { "cliff racer", "cliff_racer", "cliffracer" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::AerialSwoop;
            p.mBaseHardness = 0.22f;
            p.mArmoredZoneHardness = 0.42f; // dorsal spine ridge
            p.mMassKg = 28.0f;
            p.mPoiseThreshold = 175.0f;
            p.mEvadeCooldown = 2.0f;
            p.mEvadeImpulse = 200.0f;
            return p;
        }
        if (containsAny(key, { "netch" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::AerialSwoop;
            p.mBaseHardness = 0.24f;
            p.mArmoredZoneHardness = 0.36f;
            p.mMassKg = 250.0f;
            p.mPoiseThreshold = 620.0f;
            p.mEvadeCooldown = 3.2f;
            p.mEvadeImpulse = 110.0f;
            return p;
        }

        // 8. Undead bone creatures (bonelord, bonewalker, skeleton, Bloodmoon draugr & skeleton wolves)
        if (bloodType == 1 || containsAny(key, { "draugr", "bonelord", "bonewalker", "skeleton", "lich" }))
        {
            p.mMaterial = CreatureMaterial::Bone;
            if (containsAny(key, { "draugr" }))
            {
                p.mDefense = CreatureDefenseStyle::ClawSwat;
                p.mBaseHardness = 0.52f;
                p.mArmoredZoneHardness = 0.70f;
                p.mMassKg = 92.0f;
                p.mDeflectStrength = 580.0f;
                p.mPoiseThreshold = 420.0f;
                p.mDeflectCooldown = 1.35f;
                p.mHasHyperArmorAttack = true;
                return p;
            }
            if (containsAny(key, { "wolf" }))
            {
                p.mDefense = CreatureDefenseStyle::AgileEvade;
                p.mBaseHardness = 0.44f;
                p.mArmoredZoneHardness = 0.58f;
                p.mMassKg = 56.0f;
                p.mPoiseThreshold = 230.0f;
                p.mEvadeCooldown = 1.75f;
                p.mEvadeImpulse = 210.0f;
                return p;
            }
            p.mDefense = containsAny(key, { "bonelord" }) ? CreatureDefenseStyle::ClawSwat : CreatureDefenseStyle::None;
            p.mBaseHardness = 0.46f;
            p.mArmoredZoneHardness = 0.64f;
            p.mMassKg = containsAny(key, { "greater" }) ? 95.0f : 72.0f;
            p.mDeflectStrength = 540.0f;
            p.mPoiseThreshold = 340.0f;
            p.mDeflectCooldown = 1.6f;
            return p;
        }

        // 8b. Bloodmoon & Tribunal beasts, giants, werewolves, spriggans, durzogs, and raiders
        if (containsAny(key, { "karstaag", "frost_giant", "frost giant", "grahl", "udyrfrykte", "ice_troll", "troll" }))
        {
            const bool glacial = containsAny(key, { "karstaag", "frost_giant", "frost giant", "grahl" });
            const bool boss = containsAny(key, { "karstaag", "udyrfrykte" });
            p.mMaterial = glacial ? CreatureMaterial::Stone : CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = glacial ? 0.72f : 0.46f;
            p.mArmoredZoneHardness = glacial ? 0.88f : 0.68f;
            p.mMassKg = boss ? 380.0f : 275.0f;
            p.mDeflectStrength = boss ? 1180.0f : 920.0f;
            p.mPoiseThreshold = boss ? 1080.0f : 820.0f;
            p.mDeflectCooldown = 1.5f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "werewolf", "hircine" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.34f;
            p.mArmoredZoneHardness = 0.54f;
            p.mMassKg = 155.0f;
            p.mDeflectStrength = 740.0f;
            p.mPoiseThreshold = 540.0f;
            p.mDeflectCooldown = 1.25f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "bear", "grizzly" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.38f;
            p.mArmoredZoneHardness = 0.58f;
            p.mMassKg = containsAny(key, { "snow", "grizzly" }) ? 285.0f : 245.0f;
            p.mDeflectStrength = 860.0f;
            p.mPoiseThreshold = 680.0f;
            p.mDeflectCooldown = 1.6f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "durzog" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::HornAndHide;
            p.mBaseHardness = 0.44f;
            p.mArmoredZoneHardness = 0.72f;
            p.mMassKg = 125.0f;
            p.mDeflectStrength = 620.0f;
            p.mPoiseThreshold = 440.0f;
            p.mDeflectCooldown = 1.5f;
            p.mHasHyperArmorAttack = true;
            return p;
        }
        if (containsAny(key, { "boar", "bristleback", "horker" }))
        {
            const bool horker = containsAny(key, { "horker" });
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::HornAndHide;
            p.mBaseHardness = 0.34f;
            p.mArmoredZoneHardness = horker ? 0.56f : 0.66f;
            p.mMassKg = horker ? 235.0f : 175.0f;
            p.mDeflectStrength = horker ? 520.0f : 640.0f;
            p.mPoiseThreshold = horker ? 580.0f : 520.0f;
            p.mDeflectCooldown = 1.65f;
            p.mHasHyperArmorAttack = !horker;
            return p;
        }
        if (containsAny(key, { "spriggan" }))
        {
            p.mMaterial = CreatureMaterial::Stone; // living hardwood bark
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.58f;
            p.mArmoredZoneHardness = 0.76f;
            p.mMassKg = 95.0f;
            p.mDeflectStrength = 580.0f;
            p.mPoiseThreshold = 380.0f;
            p.mDeflectCooldown = 1.5f;
            return p;
        }
        if (containsAny(key, { "wolf" }))
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::AgileEvade;
            p.mBaseHardness = 0.20f;
            p.mArmoredZoneHardness = 0.34f;
            p.mMassKg = 58.0f;
            p.mPoiseThreshold = 235.0f;
            p.mEvadeCooldown = 1.7f;
            p.mEvadeImpulse = 225.0f;
            return p;
        }
        if (containsAny(key, { "riekling", "goblin" }))
        {
            const bool mounted = containsAny(key, { "boarmaster", "rider" });
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = mounted ? CreatureDefenseStyle::HornAndHide : CreatureDefenseStyle::AgileEvade;
            p.mBaseHardness = mounted ? 0.36f : 0.22f;
            p.mArmoredZoneHardness = mounted ? 0.64f : 0.42f;
            p.mMassKg = mounted ? 190.0f : 52.0f;
            p.mDeflectStrength = mounted ? 660.0f : 420.0f;
            p.mPoiseThreshold = mounted ? 540.0f : 250.0f;
            p.mEvadeCooldown = 1.8f;
            p.mEvadeImpulse = mounted ? 0.0f : 215.0f;
            p.mHasHyperArmorAttack = mounted;
            return p;
        }

        // 9. Small agile pests & soft beasts
        if (containsAny(key, { "rat", "scrib", "kwama forager", "kwama_forager", "slaughterfish", "dreugh" }))
        {
            const bool dreugh = containsAny(key, { "dreugh" });
            p.mMaterial = dreugh ? CreatureMaterial::Chitin : CreatureMaterial::Flesh;
            p.mDefense = dreugh ? CreatureDefenseStyle::Carapace
                : containsAny(key, { "rat" }) ? CreatureDefenseStyle::AgileEvade
                                              : CreatureDefenseStyle::None;
            p.mBaseHardness = dreugh ? 0.56f : 0.05f;
            p.mArmoredZoneHardness = dreugh ? 0.80f : 0.12f;
            p.mMassKg = dreugh ? 135.0f : (containsAny(key, { "rat" }) ? 14.0f : 18.0f);
            p.mDeflectStrength = dreugh ? 680.0f : 0.0f;
            p.mPoiseThreshold = dreugh ? 460.0f : 140.0f;
            p.mEvadeCooldown = 2.4f;
            p.mEvadeImpulse = 185.0f;
            return p;
        }

        // 10. Sixth House / Ash creatures & generic fallback by ESM creature type
        if (containsAny(key, { "ascended_sleeper", "ascended sleeper", "ash_ghoul", "ash ghoul", "dagoth" }))
        {
            p.mMaterial = CreatureMaterial::Flesh;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.18f;
            p.mArmoredZoneHardness = 0.35f;
            p.mMassKg = 115.0f;
            p.mDeflectStrength = 600.0f;
            p.mPoiseThreshold = 420.0f;
            p.mDeflectCooldown = 1.6f;
            return p;
        }
        if (containsAny(key, { "ash_slave", "ash slave", "ash_zombie", "ash zombie", "corprus" }))
        {
            p.mMaterial = CreatureMaterial::Flesh;
            p.mDefense = CreatureDefenseStyle::None;
            p.mBaseHardness = 0.12f;
            p.mArmoredZoneHardness = 0.20f;
            p.mMassKg = 90.0f;
            p.mPoiseThreshold = 340.0f;
            return p;
        }

        // Generic fallback for unknown / modded creatures
        if (creatureType == 1) // Daedra
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::ClawSwat;
            p.mBaseHardness = 0.32f;
            p.mArmoredZoneHardness = 0.55f;
            p.mDeflectStrength = 520.0f + lvl * 12.0f;
            p.mPoiseThreshold = 340.0f + lvl * 10.0f;
        }
        else if (creatureType == 2) // Undead
        {
            p.mMaterial = CreatureMaterial::Bone;
            p.mDefense = CreatureDefenseStyle::None;
            p.mBaseHardness = 0.42f;
            p.mArmoredZoneHardness = 0.58f;
            p.mPoiseThreshold = 300.0f + lvl * 8.0f;
        }
        else if (flies)
        {
            p.mMaterial = CreatureMaterial::Hide;
            p.mDefense = CreatureDefenseStyle::AerialSwoop;
            p.mBaseHardness = 0.18f;
            p.mArmoredZoneHardness = 0.32f;
            p.mPoiseThreshold = 200.0f + lvl * 6.0f;
            p.mEvadeImpulse = 170.0f;
        }
        else
        {
            p.mMaterial = CreatureMaterial::Flesh;
            p.mDefense = CreatureDefenseStyle::None;
            p.mBaseHardness = 0.10f;
            p.mArmoredZoneHardness = 0.22f;
            p.mPoiseThreshold = 220.0f + p.mMassKg * 1.4f;
        }
        return p;
    }

    CreatureStrikeResult evaluateCreatureStrike(const CreatureStrikeInput& input)
    {
        CreatureStrikeResult out;
        const CreatureCombatProfile& p = input.mProfile;
        const float normalSpeed = std::max(0.0f, input.mNormalSpeed);
        const float tangentSpeed = std::max(0.0f, input.mTangentSpeed);
        const float carriedMass = std::max(0.3f, input.mCarriedMass);
        const float momentum = carriedMass * normalSpeed;

        // Ethereal creatures (ghosts): normal non-magic/non-silver blades pass
        // through cleanly with zero physical stop, bounce, or stagger.
        if (p.mMaterial == CreatureMaterial::Ethereal && !input.mIsSilverOrMagic)
        {
            out.mContact.mOutcome = BodyContactOutcome::Cleave;
            out.mContact.mDamageScale = 1.0f; // RPG resistNormalWeapon handles immunity
            out.mEffectiveHardness = 0.0f;
            out.mDamageScale = 1.0f;
            out.mSoundTier = CreatureImpactSoundTier::Flesh;
            out.mSoundPitch = 1.35f;
            return out;
        }

        // Determine if the strike hit a naturally armored zone (dorsal shell,
        // horned brow/frill, or frontal Dwemer brass plating).
        bool armoredZone = false;
        switch (p.mDefense)
        {
            case CreatureDefenseStyle::Carapace:
                armoredZone = input.mHitHeightFraction >= 0.48f || input.mAttackFromAbove || input.mFrontDot > 0.35f;
                break;
            case CreatureDefenseStyle::HornAndHide:
                armoredZone = input.mFrontDot > 0.35f && input.mHitHeightFraction >= 0.45f;
                break;
            case CreatureDefenseStyle::BrassGuard:
                armoredZone = input.mFrontDot > 0.15f || input.mHitHeightFraction >= 0.35f;
                break;
            default:
                armoredZone = p.mMaterial == CreatureMaterial::Stone || p.mMaterial == CreatureMaterial::Metal;
                break;
        }
        out.mHitArmoredZone = armoredZone;

        // Active natural deflect: creature intercepts a frontal strike with
        // pincers, claws, horns, or a Dwemer brass shield-arm when off cooldown
        // and not already staggered. Heavy / blunt blows overpower it!
        const bool canActivelyDeflect = input.mCreatureDeflectReady && !input.mCreatureStaggered
            && p.mDeflectStrength > 0.0f && input.mFrontDot > 0.25f
            && (p.mDefense == CreatureDefenseStyle::Carapace
                || p.mDefense == CreatureDefenseStyle::HornAndHide
                || p.mDefense == CreatureDefenseStyle::ClawSwat
                || p.mDefense == CreatureDefenseStyle::BrassGuard);

        if (canActivelyDeflect)
        {
            // Blunt weapons and thrusts punch through natural guards far better than light slashes.
            const float breakBonus = input.mKind == BlowKind::Blunt ? 1.45f
                : input.mKind == BlowKind::Point ? 1.18f
                : input.mKind == BlowKind::Fist ? 0.72f
                                                : 1.0f;
            const float effectiveMomentum = momentum * breakBonus;
            if (effectiveMomentum < p.mDeflectStrength)
            {
                // Clean natural deflection!
                out.mDeflected = true;
                out.mEffectiveHardness = std::max(0.65f, p.mArmoredZoneHardness);
                out.mContact.mOutcome = BodyContactOutcome::Stop;
                out.mContact.mDamageScale = p.mDefense == CreatureDefenseStyle::BrassGuard ? 0.0f : 0.15f;
                out.mDamageScale = out.mContact.mDamageScale;
                out.mWeaponFreeze = p.mDefense == CreatureDefenseStyle::BrassGuard ? 0.055f : 0.042f;
                out.mWeaponRecoil = std::clamp(normalSpeed * (0.45f + 0.55f * out.mEffectiveHardness), 160.0f, 760.0f);
                out.mAttackerLockout = p.mDefense == CreatureDefenseStyle::BrassGuard ? 0.32f : 0.22f;
                out.mKnockbackSpeed = std::clamp((momentum / std::max(25.0f, p.mMassKg)) * 18.0f, 12.0f, 55.0f);
                out.mSpawnSparks = (p.mMaterial == CreatureMaterial::Metal || p.mMaterial == CreatureMaterial::Stone
                    || p.mMaterial == CreatureMaterial::Chitin);
                out.mShockFeedback = p.mShockFeedback && input.mKind != BlowKind::Fist;
                out.mFireFeedback = p.mFireFeedback;
                out.mSoundTier = p.mMaterial == CreatureMaterial::Metal ? CreatureImpactSoundTier::Metal
                    : p.mMaterial == CreatureMaterial::Stone ? CreatureImpactSoundTier::StoneOrHide
                    : p.mMaterial == CreatureMaterial::Chitin || p.mMaterial == CreatureMaterial::Bone
                        ? CreatureImpactSoundTier::ChitinOrBone
                        : CreatureImpactSoundTier::StoneOrHide;
                out.mSoundPitch = p.mMaterial == CreatureMaterial::Metal ? 1.25f
                    : p.mMaterial == CreatureMaterial::Chitin ? 1.18f
                                                              : 0.92f;
                return out;
            }
            else if (effectiveMomentum >= p.mDeflectStrength * 1.35f)
            {
                // Overwhelming heavy/blunt blow breaks straight through the natural guard!
                out.mGuardBroken = true;
            }
        }

        // Standard material-aware body contact via KINETIC's classifyBodyContact.
        float hardness = armoredZone ? p.mArmoredZoneHardness : p.mBaseHardness;
        if (out.mGuardBroken)
            hardness *= 0.6f; // cracked through the shell/guard
        if (input.mKind == BlowKind::Blunt && (p.mMaterial == CreatureMaterial::Chitin
                || p.mMaterial == CreatureMaterial::Bone || p.mMaterial == CreatureMaterial::Stone))
            hardness *= 0.72f; // blunt crushes brittle carapace/bone/ice effectively

        BodyContactInput bodyIn;
        bodyIn.mKind = input.mKind;
        bodyIn.mNormalSpeed = normalSpeed;
        bodyIn.mTangentSpeed = tangentSpeed;
        bodyIn.mEdgeAlignment = input.mEdgeAlignment;
        bodyIn.mEffectiveMass = carriedMass;
        bodyIn.mHardness = std::clamp(hardness, 0.0f, 1.0f);
        bodyIn.mSoftPart = p.mMassKg < 60.0f && p.mMaterial == CreatureMaterial::Flesh;

        out.mContact = classifyBodyContact(bodyIn);
        out.mEffectiveHardness = bodyIn.mHardness;

        // Damage scale from contact outcome (glance chips, guard-break rewards heavy impact)
        if (out.mContact.mOutcome == BodyContactOutcome::Glance)
            out.mDamageScale = 0.35f;
        else if (out.mGuardBroken)
            out.mDamageScale = 1.12f;
        else
            out.mDamageScale = out.mContact.mDamageScale;

        // Weapon recoil & hit-stop: metal/stone/chitin stops bounce the blade back;
        // soft flesh bites/presses smoothly with minimal throw-back.
        switch (out.mContact.mOutcome)
        {
            case BodyContactOutcome::Glance:
                out.mWeaponFreeze = 0.0f;
                out.mWeaponRecoil = hardness >= 0.45f
                    ? std::clamp(normalSpeed * hardness * 0.45f, 60.0f, 320.0f)
                    : 0.0f;
                break;
            case BodyContactOutcome::Stop:
                out.mWeaponFreeze = normalSpeed >= 150.0f ? 0.048f : 0.025f;
                out.mWeaponRecoil = std::clamp(
                    carriedMass * normalSpeed * std::max(0.25f, hardness) * 0.65f, 80.0f, 680.0f);
                break;
            case BodyContactOutcome::Bite:
                out.mWeaponFreeze = out.mContact.mHoldTime;
                out.mWeaponRecoil = hardness >= 0.50f
                    ? std::clamp(normalSpeed * hardness * 0.25f, 0.0f, 220.0f)
                    : 0.0f;
                break;
            case BodyContactOutcome::Cleave:
                out.mWeaponFreeze = 0.0f;
                out.mWeaponRecoil = 0.0f;
                break;
        }

        // Physical knockback & poise stagger (scaled inversely by creature mass)
        const float bluntMult = input.mKind == BlowKind::Blunt ? 1.45f
            : input.mKind == BlowKind::Fist ? 1.15f
                                            : 1.0f;
        const float glanceMult = out.mContact.mOutcome == BodyContactOutcome::Glance ? 0.25f : 1.0f;
        const float rawImpulse = momentum * bluntMult * glanceMult * (out.mGuardBroken ? 1.35f : 1.0f);
        const float hyperArmorMult = (input.mCreatureAttacking && p.mHasHyperArmorAttack && !out.mGuardBroken)
            ? 2.15f
            : 1.0f;
        out.mStaggersCreature = out.mGuardBroken || (rawImpulse >= p.mPoiseThreshold * hyperArmorMult);

        // Compress extreme tip-speed spikes (> 550 u/s, e.g. 1555 u/s on a 2H blade tip)
        // and lower knockback/lift caps so medium creatures (like ~70 kg Nix-Hounds)
        // take a weighty, grounded shove instead of getting launched across the clearing.
        const float effKbSpeed = normalSpeed <= 550.0f ? normalSpeed : (550.0f + 0.28f * (normalSpeed - 550.0f));
        const float kbMomentum = carriedMass * effKbSpeed;
        const float kbImpulse = kbMomentum * bluntMult * glanceMult * (out.mGuardBroken ? 1.35f : 1.0f);
        const float massScale = 75.0f / std::max(22.0f, p.mMassKg);
        const float knockbackBase = (kbImpulse / 16.0f) * massScale
            * (input.mCreatureAttacking && p.mHasHyperArmorAttack ? 0.35f : 1.0f);
        out.mKnockbackSpeed = std::clamp(knockbackBase, 10.0f, 125.0f);
        if (out.mStaggersCreature && p.mMassKg < 50.0f)
            out.mKnockbackLift = std::clamp(out.mKnockbackSpeed * 0.18f, 8.0f, 24.0f);
        else if (out.mStaggersCreature && p.mMassKg < 85.0f)
            out.mKnockbackLift = std::clamp(out.mKnockbackSpeed * 0.08f, 4.0f, 12.0f);

        // Sparks & material audio feedback
        out.mSpawnSparks = (p.mMaterial == CreatureMaterial::Metal)
            || (p.mMaterial == CreatureMaterial::Stone && normalSpeed >= 180.0f)
            || (p.mMaterial == CreatureMaterial::Chitin && armoredZone
                && (out.mContact.mOutcome == BodyContactOutcome::Glance
                    || out.mContact.mOutcome == BodyContactOutcome::Stop));
        out.mShockFeedback = p.mShockFeedback && input.mKind != BlowKind::Fist;
        out.mFireFeedback = p.mFireFeedback;

        switch (p.mMaterial)
        {
            case CreatureMaterial::Metal:
                out.mSoundTier = CreatureImpactSoundTier::Metal;
                out.mSoundPitch = out.mContact.mOutcome == BodyContactOutcome::Glance ? 1.35f : 1.15f;
                break;
            case CreatureMaterial::Stone:
                out.mSoundTier = CreatureImpactSoundTier::StoneOrHide;
                out.mSoundPitch = 0.85f;
                break;
            case CreatureMaterial::Chitin:
                out.mSoundTier = CreatureImpactSoundTier::ChitinOrBone;
                out.mSoundPitch = armoredZone ? 1.18f : 0.95f;
                break;
            case CreatureMaterial::Bone:
                out.mSoundTier = CreatureImpactSoundTier::ChitinOrBone;
                out.mSoundPitch = 1.28f;
                break;
            case CreatureMaterial::Hide:
                out.mSoundTier = armoredZone ? CreatureImpactSoundTier::StoneOrHide : CreatureImpactSoundTier::Flesh;
                out.mSoundPitch = 0.88f;
                break;
            case CreatureMaterial::Flame:
                out.mSoundTier = CreatureImpactSoundTier::Flesh;
                out.mSoundPitch = 1.15f;
                break;
            case CreatureMaterial::Flesh:
            case CreatureMaterial::Ethereal:
            default:
                out.mSoundTier = CreatureImpactSoundTier::Flesh;
                out.mSoundPitch = 1.0f;
                break;
        }
        return out;
    }

    CreatureEvadeResult evaluateCreatureEvade(const CreatureEvadeInput& input)
    {
        CreatureEvadeResult out;
        const CreatureCombatProfile& p = input.mProfile;
        if (!input.mAttackerWindingOrSwinging || !input.mEvadeReady || input.mCreatureStaggered
            || input.mCreatureAttacking || !(p.mEvadeImpulse > 0.0f))
            return out;
        if (p.mDefense != CreatureDefenseStyle::AgileEvade && p.mDefense != CreatureDefenseStyle::AerialSwoop)
            return out;
        if (input.mDistance < 24.0f || input.mDistance > 165.0f || input.mFrontDot < 0.25f)
            return out;
        // Weak creatures (level <= 5) evade rarely (~1 in 5 swings overall, strictly
        // never two swings in a row): blocking consecutive evades and taking 1 in 4
        // eligible swings gives steady-state rate (1/4) / (1 + 1/4) = 1/5 = 20%.
        if (input.mCreatureLevel <= 5)
        {
            if (input.mEvadedPreviousSwing)
                return out;
            std::uint32_t h = input.mSwingRoll;
            h = (h ^ (h >> 16)) * 0x45d9f3bu;
            h = (h ^ (h >> 16)) * 0x45d9f3bu;
            h = h ^ (h >> 16);
            if ((h & 3u) != 0u)
                return out;
        }

        out.mShouldEvade = true;
        if (p.mDefense == CreatureDefenseStyle::AerialSwoop)
        {
            out.mBackSpeed = p.mEvadeImpulse * 0.55f;
            out.mLateralSpeed = p.mEvadeImpulse * 0.70f;
            out.mUpSpeed = p.mEvadeImpulse * 0.65f;
        }
        else
        {
            out.mBackSpeed = p.mEvadeImpulse * 0.78f;
            out.mLateralSpeed = p.mEvadeImpulse * 0.62f;
            out.mUpSpeed = 65.0f;
        }
        return out;
    }

    PlayerVsCreatureBlockResult evaluatePlayerVsCreatureBlock(const PlayerVsCreatureBlockInput& input)
    {
        PlayerVsCreatureBlockResult out;
        const bool unarmedShell = input.mUnarmedGuard && !input.mHasShield && !input.mHasWeapon;
        if (!input.mGuardActive || input.mPlayerKnockedDownOrStunned
            || (!input.mHasShield && !input.mHasWeapon && !unarmedShell) || input.mFacingDot < 0.25f)
            return out;

        const CreatureCombatProfile& c = input.mCreature;
        // Ethereal creatures ignore mundane physical shields/blades slightly less,
        // still blockable when guarding with skill.
        const float swing = std::clamp(input.mAttackStrength, 0.25f, 1.0f);
        // Creature attack momentum proxy: heavier monsters hit much harder.
        const float creatureForce = (45.0f + c.mMassKg * 1.15f + input.mRawDamage * 4.5f) * (0.65f + 0.35f * swing);

        // Player guard firmness: shields hold strongest, two-handers next, skilled forearm shell / 1H blades, light daggers weakest.
        const float clampedSkill = std::clamp(input.mBlockSkill, 0.0f, 100.0f);
        const float itemWeight = std::max(1.0f, input.mGuardItemWeight);
        const float guardGear = input.mHasShield
            ? (130.0f + itemWeight * 10.5f)
            : unarmedShell
                ? (92.0f + clampedSkill * 0.88f)
                : (input.mTwoHandedWeapon ? (95.0f + itemWeight * 6.5f) : (60.0f + itemWeight * 5.0f));
        const float skillMult = 0.65f + 0.007f * clampedSkill;
        const float fatigueMult = 0.55f + 0.45f * std::clamp(input.mFatigueRatio, 0.0f, 1.0f);
        const float parryBonus = input.mActiveParryWindow ? (unarmedShell ? 1.65f : 1.55f) : 1.0f;
        const float guardCapacity = guardGear * skillMult * fatigueMult * parryBonus;

        const float ratio = creatureForce / std::max(1.0f, guardCapacity);
        out.mArmStrainRatio = std::clamp(ratio * 0.85f, 0.20f, 1.80f);
        out.mPlayerKnockback = std::clamp(40.0f + (c.mMassKg * 0.60f) * ratio, 40.0f, 240.0f);
        out.mAttackerWeaponRecoil = unarmedShell ? 0.0f : std::clamp(110.0f + creatureForce * 0.65f, 120.0f, 520.0f);
        out.mSpawnSparks = !unarmedShell
            && (input.mHasShield || c.mMaterial == CreatureMaterial::Metal
                || c.mMaterial == CreatureMaterial::Stone || c.mMaterial == CreatureMaterial::Chitin);
        out.mSoundTier = unarmedShell
            ? ((c.mMaterial == CreatureMaterial::Chitin || c.mMaterial == CreatureMaterial::Bone)
                    ? CreatureImpactSoundTier::ChitinOrBone
                    : CreatureImpactSoundTier::Flesh)
            : (c.mMaterial == CreatureMaterial::Metal
                    ? CreatureImpactSoundTier::Metal
                    : (input.mHasShield ? CreatureImpactSoundTier::StoneOrHide : CreatureImpactSoundTier::ChitinOrBone));
        out.mSoundPitch = unarmedShell ? (input.mActiveParryWindow ? 1.08f : 0.92f)
            : (c.mMaterial == CreatureMaterial::Metal ? 1.22f : (input.mActiveParryWindow ? 1.15f : 0.94f));

        if (input.mActiveParryWindow && ratio <= 1.45f)
        {
            // Clean active parry / palm-slap redirect! Turns the creature's lunge and opens a riposte!
            out.mOutcome = PlayerCreatureBlockOutcome::Parried;
            out.mDamageMultiplier = 0.0f;
            out.mPlayerKnockback *= 0.45f;
            out.mArmStrainRatio *= 0.55f;
            out.mCreatureRecoilSpeed = std::clamp(155.0f * (95.0f / std::max(30.0f, c.mMassKg)), 55.0f, 220.0f);
            out.mStaggersCreature = true;
            return out;
        }

        if (ratio <= (unarmedShell ? 1.28f : 1.35f))
        {
            // Solid held block (bare-handed forearm shell takes minor bruise chip until high H2H mastery).
            out.mOutcome = PlayerCreatureBlockOutcome::Blocked;
            out.mDamageMultiplier = unarmedShell
                ? std::clamp(0.16f * (1.0f - clampedSkill / 85.0f), 0.0f, 0.16f)
                : 0.0f;
            out.mCreatureRecoilSpeed = std::clamp(95.0f * (95.0f / std::max(30.0f, c.mMassKg)), 30.0f, 150.0f);
            // Blocking a light/medium creature cleanly with a shield still recoils/staggers it.
            out.mStaggersCreature = input.mHasShield && c.mMassKg <= 140.0f;
            return out;
        }

        // Heavy monster overwhelmed a light/tired passive guard (e.g. dagger vs Steam Centurion/Ogrim).
        out.mOutcome = PlayerCreatureBlockOutcome::GuardBroken;
        out.mDamageMultiplier = std::clamp(0.25f + 0.25f * (ratio - 1.35f), 0.25f, 0.65f);
        out.mBreaksPlayerGuard = true;
        out.mCreatureRecoilSpeed = 20.0f;
        out.mStaggersCreature = false;
        return out;
    }
}
