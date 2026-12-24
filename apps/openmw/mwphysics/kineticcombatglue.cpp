#include "kineticcombatglue.hpp"
#include "physicssystem.hpp"

#include <ragdollcore/combatconfig.hpp>
#include <ragdollcore/tuning.hpp>

#include <components/debug/debuglog.hpp>
#include <components/esm/refid.hpp>
#include <components/esm3/loadligh.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwlua/kineticbindings.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/ptr.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

namespace MWPhysics
{
    ClassifiedWorldImpact classifyWorldImpactMaterial(const MWWorld::Ptr& objPtr)
    {
        ClassifiedWorldImpact out;
        if (objPtr.isEmpty())
            return out;

        const unsigned int recType = objPtr.getType();
        const bool isCarryLight = recType == ESM::REC_LIGH
            && (objPtr.get<ESM::Light>()->mBase->mData.mFlags & ESM::Light::Carry) != 0;
        const bool isClutter = recType == ESM::REC_MISC || recType == ESM::REC_ALCH
            || recType == ESM::REC_BOOK || recType == ESM::REC_APPA
            || recType == ESM::REC_INGR || recType == ESM::REC_CLOT || isCarryLight;
        if (isClutter)
        {
            out.mMaterial = WorldImpactMaterial::Clutter;
            out.mHitRef = objPtr.mRef;
            return out;
        }

        std::string id = objPtr.getCellRef().getRefId().serializeText();
        for (char& c : id)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));

        const bool isMetal = id.find("metal") != std::string::npos
            || id.find("iron") != std::string::npos || id.find("steel") != std::string::npos
            || id.find("dwemer") != std::string::npos || id.find("dwrv") != std::string::npos
            || id.find("gate") != std::string::npos || id.find("grate") != std::string::npos
            || id.find("anvil") != std::string::npos || id.find("armor") != std::string::npos
            || id.find("weap") != std::string::npos || id.find("cage") != std::string::npos
            || id.find("chain") != std::string::npos;
        const bool isWood = !isMetal && (id.find("wood") != std::string::npos
            || id.find("tree") != std::string::npos || id.find("flora") != std::string::npos
            || id.find("log") != std::string::npos || id.find("plank") != std::string::npos
            || id.find("table") != std::string::npos || id.find("barrel") != std::string::npos
            || id.find("crate") != std::string::npos || id.find("door") != std::string::npos
            || id.find("chair") != std::string::npos || id.find("post") != std::string::npos
            || id.find("beam") != std::string::npos || id.find("chest") != std::string::npos
            || id.find("bench") != std::string::npos || id.find("shelf") != std::string::npos
            || id.find("bookcase") != std::string::npos || id.find("bed") != std::string::npos
            || id.find("boat") != std::string::npos || id.find("ship") != std::string::npos
            || id.find("dock") != std::string::npos || id.find("bridge") != std::string::npos
            || id.find("fence") != std::string::npos || id.find("sign") != std::string::npos);

        if (isMetal)
            out.mMaterial = WorldImpactMaterial::Metal;
        else if (isWood)
            out.mMaterial = WorldImpactMaterial::Wood;
        return out;
    }

    void playLayeredPhysicalHitAudio(const MWWorld::Ptr& victim, const LayeredHitAudioInput& in)
    {
        MWBase::SoundManager* soundPtr = MWBase::Environment::get().getSoundManager();
        if (!soundPtr || victim.isEmpty())
            return;
        MWBase::SoundManager& sounds = *soundPtr;

        // Deterministic micro-variation (+/- 4%) from approach/damage so rapid
        // exchanges feel organic instead of repeating identical sample pitch.
        static std::uint32_t hitVoiceSalt = 1u;
        hitVoiceSalt = hitVoiceSalt * 1664525u + 1013904223u;
        const float jitter = (((hitVoiceSalt >> 16) & 0xffu) / 255.0f - 0.5f) * 0.08f;

        const float energy = std::clamp(in.mEffectiveApproach / 560.0f, 0.0f, 1.0f);
        const float dmgWeight = std::clamp(in.mFinalDamage / 28.0f, 0.0f, 1.0f);
        const float weight = std::clamp(0.55f * energy + 0.45f * dmgWeight, 0.15f, 1.0f);
        const float loud = std::clamp(0.58f + 0.42f * weight, 0.58f, 1.0f);

        const bool isGlance
            = in.mBodyOutcome && in.mBodyOutcome->mOutcome == RagdollCore::BodyContactOutcome::Glance;
        const bool isStop
            = in.mBodyOutcome && in.mBodyOutcome->mOutcome == RagdollCore::BodyContactOutcome::Stop;
        const bool isDeepCut = in.mBodyOutcome
            && (in.mBodyOutcome->mOutcome == RagdollCore::BodyContactOutcome::Bite
                || in.mBodyOutcome->mOutcome == RagdollCore::BodyContactOutcome::Cleave);
        // Only treat truly tiny (< 2.5 HP) low-speed grazes as pure armor scrapes;
        // real damaging blows (including killing glances like 5:49.3) always get body weight!
        const bool tinyArmorScrape = in.mArmor >= 0.15f && !in.mUnarmedStrike && isGlance
            && in.mFinalDamage < 2.5f && in.mEffectiveApproach < 340.0f;

        static const ESM::RefId heavy = ESM::RefId::stringRefId("Heavy Armor Hit");
        static const ESM::RefId medium = ESM::RefId::stringRefId("Medium Armor Hit");
        static const ESM::RefId light = ESM::RefId::stringRefId("Light Armor Hit");
        static const ESM::RefId flesh = ESM::RefId::stringRefId("Health Damage");
        static const ESM::RefId thud = ESM::RefId::stringRefId("Hand To Hand Hit");
        static const ESM::RefId crack = ESM::RefId::stringRefId("Hand To Hand Hit 2");
        static const ESM::RefId deep = ESM::RefId::stringRefId("critical damage");

        // A failed hit roll on a body contact sounds like a light glancing
        // contact matching the struck surface and weapon instead of a full cut
        // or heavy impact (and never an armor knock on bare flesh).
        if (in.mMissedRollGlance)
        {
            if (in.mUnarmedStrike)
            {
                if (in.mArmor >= 0.15f)
                {
                    const ESM::RefId& armorSound
                        = in.mArmor >= 0.75f ? heavy : (in.mArmor >= 0.45f ? medium : light);
                    if (MWBase::Sound* s = sounds.playSound3D(victim, armorSound, 0.28f * loud, 1.04f + jitter))
                        sounds.setSoundLowpass(s, 1.0f, 0.78f);
                }
                if (MWBase::Sound* s = sounds.playSound3D(victim, thud, 0.36f * loud, 1.14f + jitter))
                    sounds.setSoundLowpass(s, 1.0f, 0.68f);
            }
            else if (in.mArmor >= 0.15f)
            {
                const ESM::RefId& armorSound
                    = in.mArmor >= 0.75f ? heavy : (in.mArmor >= 0.45f ? medium : light);
                const float armorPitch = (in.mBlunt ? 0.96f : 1.14f) + jitter;
                const float armorHF = in.mBlunt ? 0.74f : 0.86f;
                if (MWBase::Sound* s = sounds.playSound3D(victim, armorSound, 0.42f * loud, armorPitch))
                    sounds.setSoundLowpass(s, 1.0f, armorHF);
            }
            else if (in.mBlunt)
            {
                if (MWBase::Sound* s = sounds.playSound3D(victim, thud, 0.36f * loud, 0.98f + jitter))
                    sounds.setSoundLowpass(s, 1.0f, 0.70f);
            }
            else
            {
                const float grazePitch = (in.mPoint ? 1.16f : 1.12f) + jitter;
                if (MWBase::Sound* s = sounds.playSound3D(victim, flesh, 0.34f * loud, grazePitch))
                    sounds.setSoundLowpass(s, 1.0f, 0.74f);
            }
            return;
        }

        // Crisp, clean weapon-and-surface impact audio: avoid stacking pitched-down,
        // heavily low-passed "critical damage" groans or delayed sub-thuds (which mixed
        // into a wet, muffled coughing sound in combat).
        if (in.mArmor >= 0.15f)
        {
            const bool bluntArmor = in.mBlunt || in.mUnarmedStrike;
            const float armorVol = tinyArmorScrape ? 0.58f * loud
                : in.mUnarmedStrike                ? 0.36f * loud
                                                   : (isStop ? 0.56f : 0.42f) * loud;
            const float baseArmorPitch = in.mUnarmedStrike ? 0.86f : (in.mBlunt ? 0.88f : (isStop ? 0.98f : 1.04f));
            const float armorPitch = std::clamp(baseArmorPitch - 0.04f * dmgWeight + jitter, 0.80f, 1.12f);
            const float armorHF = bluntArmor ? 0.72f : 0.88f;
            const ESM::RefId& armorSound
                = in.mArmor >= 0.75f ? heavy : (in.mArmor >= 0.45f ? medium : light);
            if (MWBase::Sound* s = sounds.playSound3D(victim, armorSound, armorVol, armorPitch))
                sounds.setSoundLowpass(s, 1.0f, armorHF);
        }

        if (tinyArmorScrape)
            return;

        if (in.mUnarmedStrike)
        {
            const float fistVol = std::clamp(0.75f + in.mEffectiveApproach / 520.0f, 0.75f, 1.0f);
            const float fistPitch
                = (in.mTargetRegion == RagdollCore::AnatomicalRegion::Head ? 0.94f : 1.00f) + jitter;
            if (MWBase::Sound* s = sounds.playSound3D(victim, thud, fistVol, fistPitch))
                sounds.setSoundLowpass(s, 1.0f, 0.84f);
            if (in.mHeavyFist)
            {
                const float crackVol = std::clamp(0.72f + 0.25f * weight, 0.72f, 1.0f);
                const float crackPitch
                    = (in.mTargetRegion == RagdollCore::AnatomicalRegion::Head ? 1.04f : 0.98f) + jitter;
                if (MWBase::Sound* s = sounds.playSound3D(victim, crack, crackVol, crackPitch))
                    sounds.setSoundLowpass(s, 1.0f, 0.90f);
            }
        }
        else if (in.mBlunt)
        {
            const float bluntThudVol = std::clamp(0.68f * loud, 0.42f, 0.88f);
            if (MWBase::Sound* s = sounds.playSound3D(victim, thud, bluntThudVol, 0.86f + jitter))
                sounds.setSoundLowpass(s, 1.0f, 0.72f);
            if (in.mArmor < 0.65f || isDeepCut || in.mFinalDamage >= 12.0f)
            {
                if (MWBase::Sound* s = sounds.playSound3D(victim, flesh, 0.78f * loud, 0.92f + jitter))
                    sounds.setSoundLowpass(s, 1.0f, 0.82f);
            }
        }
        else if (in.mPoint)
        {
            if (MWBase::Sound* s = sounds.playSound3D(victim, flesh, std::max(0.84f, loud), 1.06f + jitter))
                sounds.setSoundLowpass(s, 1.0f, 0.92f);
        }
        else
        {
            const float cutPitch = (isGlance ? 1.04f : (isDeepCut ? 0.95f : 0.99f)) - 0.03f * dmgWeight + jitter;
            if (MWBase::Sound* s = sounds.playSound3D(victim, flesh, std::max(0.85f, loud), cutPitch))
                sounds.setSoundLowpass(s, 1.0f, 0.90f);
        }
    }

    namespace
    {
        std::filesystem::path resolveKineticCombatConfigPath()
        {
            if (const auto switches = MWLua::kineticSwitchesPath(); !switches.empty())
                return switches.parent_path() / "kinetic_combat.cfg";
            if (const auto ragdollDir = PhysicsSystem::resolveRagdollDirectory(); !ragdollDir.empty())
                return ragdollDir / "kinetic_combat.cfg";
            return {};
        }
    }

    void pollKineticCombatConfig(float dt)
    {
        static float pollAccum = 0.5f;
        static bool initialized = false;
        static std::filesystem::file_time_type lastWrite{};

        pollAccum += dt;
        if (pollAccum < 0.5f)
            return;
        pollAccum = 0.0f;

        const std::filesystem::path cfgPath = resolveKineticCombatConfigPath();
        if (cfgPath.empty())
            return;

        std::error_code ec;
        if (!std::filesystem::exists(cfgPath, ec))
        {
            if (!initialized)
            {
                initialized = true;
                std::filesystem::create_directories(cfgPath.parent_path(), ec);
                std::ofstream out(cfgPath, std::ios::binary);
                if (out)
                {
                    const std::string tmpl = RagdollCore::formatDefaultKineticCombatConfigTemplate();
                    out.write(tmpl.data(), static_cast<std::streamsize>(tmpl.size()));
                    Log(Debug::Info) << "KINETIC created combat config template: " << cfgPath;
                }
                lastWrite = std::filesystem::last_write_time(cfgPath, ec);
            }
            return;
        }

        const auto currentWrite = std::filesystem::last_write_time(cfgPath, ec);
        if (ec || (initialized && currentWrite == lastWrite))
            return;
        initialized = true;
        lastWrite = currentWrite;

        std::ifstream in(cfgPath);
        if (!in)
            return;
        std::ostringstream buffer;
        buffer << in.rdbuf();
        const auto parsed = RagdollCore::parseKineticCombatConfig(buffer.str());
        for (const std::string& w : parsed.mWarnings)
            Log(Debug::Warning) << w;
        if (parsed.mAppliedKeys > 0)
        {
            RagdollCore::applyKineticCombatConfigOverrides(parsed.mConfig);
            Log(Debug::Info) << "KINETIC hot-reloaded " << parsed.mAppliedKeys << " combat config keys from "
                             << cfgPath;
        }
    }
}
