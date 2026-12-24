#include "mousemanager.hpp"
#include <ragdollcore/tuning.hpp>
#include <ragdollcore/palmparry.hpp>
#include <ragdollcore/targetlock.hpp>
#include "../manualdiagnostics.hpp"

#include "actions.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <components/debug/debuglog.hpp>

#include <MyGUI_Button.h>
#include <MyGUI_InputManager.h>
#include <MyGUI_RenderManager.h>

#include <components/sdlutil/sdlinputwrapper.hpp>
#include <components/sdlutil/sdlmappings.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwgui/settingswindow.hpp"

#include "../mwworld/player.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/drawstate.hpp"

#include "actions.hpp"
#include "bindingsmanager.hpp"

namespace MWInput
{
    namespace
    {
        // KICK-01: the middle button kicks while the player's body is
        // powered (it was Physical thrust's default; user 11-03: "kick
        // replaces it"). OPENMW_RAGDOLL_KICK's first value (0 = off).
        bool kickEnabled()
        {
            static const auto on_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_KICK");
                return text && std::atof(text) > 0.0;
            });
            static const auto& on = on_tuned.get();
            return on;
        }

        // K2_HOLD_AIM (settled): an undecided attack press keeps the mouse
        // off the view, and RagdollTapDrag::sDragCounts of travel make it a
        // drag at once, its wind-up from the way the mouse went.

        // K2_MIDDLE_PARRY (registry): what the middle button does. 0 = nothing
        // here (it is kept for the left-hand spell; the kick is its own
        // action, A_PhysicalKick); 1 = it guards and parries as the right one
        // does, without the shove; 2 = it kicks.
        int middleButtonMode()
        {
            static const auto mode_tuned = RagdollCore::tuned<int>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_MIDDLE_PARRY");
                return text ? std::clamp(std::atoi(text), 0, 2) : 0;
            });
            return mode_tuned.get();
        }
        bool middleParryEnabled()
        {
            return middleButtonMode() == 1;
        }

        // K2_TAP_PARRY_AIM (registry): a tapped parry's zone takes the mouse
        // until its window ends, not only while the button is down (a tap is
        // under 0.2 s: the flick that aims it mostly comes after the release).
        // Its second value, flick counts: for a press's first 0.35 s (the
        // tap's window) this much mouse travel picks a zone, where the guard
        // asks 150 (PassiveRagdollEntry::sGuardZoneDeadCounts) - of the
        // user's 33 single parry taps on 11-11/12, 21 stayed under 150 in
        // the window and 12 under 60. 0 or 150 = the guard's 150.
        const std::array<float, 2>& tapParryAimSettings()
        {
            // K2_TAP_PARRY_AIM, settled (was a switch, "1,60").
            static constexpr std::array<float, 2> valueSettled{ 1.0f, 60.0f };
            return valueSettled;
        }
        bool tapParryAimEnabled()
        {
            return tapParryAimSettings()[0] > 0.0f;
        }
        // The mouse's gain on the guard's zone `sincePress` s into a press.
        float guardZoneGain(float sincePress)
        {
            const float flick = tapParryAimSettings()[1];
            return tapParryAimEnabled() && flick >= 10.0f && sincePress < 0.35f ? 150.0f / flick : 1.0f;
        }

        // K2_PALM_TAP (registry): bare-hand RMB tap parry window & carry.
        const RagdollCore::PalmTapSettings& palmTapSettings()
        {
            static const auto value_tuned = RagdollCore::tuned<RagdollCore::PalmTapSettings>([] {
                return RagdollCore::parsePalmTapSettings(RagdollCore::tuningText("OPENMW_RAGDOLL_K2_PALM_TAP"));
            });
            return value_tuned.get();
        }

        bool rmbGuardEnabled()
        {
            static const auto on_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_RMB_GUARD");
                return text && std::atoi(text) != 0;
            });
            static const auto& on = on_tuned.get();
            return on;
        }

        // GUARD-03 (user 10-31: "when guard button is clicked and then the
        // attack button is clicked at the same time the guard stops and
        // immediately goes into attack/drag mode"): an attack press while the
        // guard is up (held, or a tap's parry window) lowers the guard and the
        // press goes to the attack - a click swings, a hold drags on the cut
        // wheel. The guard stays down until its button is let go. Before, the
        // guard stayed up and the attack path ignored the click under it (the
        // block owns the arm; a click attack starts only with no guard).
        // OPENMW_RAGDOLL_GUARD_TO_ATTACK=0 = the guard wins as before.
        bool guardToAttackEnabled()
        {
            static const auto on_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GUARD_TO_ATTACK");
                return !(text && std::atoi(text) == 0);
            });
            static const auto& on = on_tuned.get();
            return on;
        }
    }

    namespace
    {
        MWWorld::Ptr playerWeapon(MWBase::World& world)
        {
            const auto player = world.getPlayerPtr();
            auto& inventory = player.getClass().getInventoryStore(player);
            const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            return equipped == inventory.end() ? MWWorld::Ptr{} : *equipped;
        }

        bool playerShieldEquipped(MWBase::World& world)
        {
            const auto player = world.getPlayerPtr();
            if (player.isEmpty() || !player.getClass().hasInventoryStore(player))
                return false;
            auto& inventory = player.getClass().getInventoryStore(player);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            return left != inventory.end() && left->getType() == ESM::Armor::sRecordId;
        }

        bool playerSpellStance(MWBase::World& world)
        {
            const auto player = world.getPlayerPtr();
            return !player.isEmpty()
                && player.getClass().getCreatureStats(player).getDrawState() == MWMechanics::DrawState::Spell;
        }

        // Physical bare-handed boxing: true whenever the player has bare fists drawn.
        bool singleButtonFists(MWBase::World& world)
        {
            const MWWorld::Ptr player = world.getPlayerPtr();
            return !player.isEmpty() && world.isActorPoweredRagdoll(player)
                && player.getClass().getCreatureStats(player).getDrawState() == MWMechanics::DrawState::Weapon
                && playerWeapon(world).isEmpty();
        }

        // Dual-hand boxing (no weapon, no shield): LMB = Left Hand, RMB = Right Hand
        // (both quick tap jabs & 360-deg Aim Wheel); C (A_PhysicalGuard) or MMB guards/parries/shoves.
        // With a shield equipped, RMB stays Shield Guard/Parry/Bash.
        bool dualHandFists(MWBase::World& world)
        {
            return singleButtonFists(world) && !playerShieldEquipped(world);
        }
    }

    MouseManager::MouseManager(
        BindingsManager* bindingsManager, SDLUtil::InputWrapper* inputWrapper, SDL_Window* window)
        : mBindingsManager(bindingsManager)
        , mInputWrapper(inputWrapper)
        , mWindow(window)
        , mWindowHadFocus((SDL_GetWindowFlags(window) & SDL_WINDOW_INPUT_FOCUS) != 0)
        , mGuiCursorX(0)
        , mGuiCursorY(0)
        , mMouseWheel(0)
        , mMouseLookEnabled(false)
        , mGuiCursorEnabled(true)
        , mLastWarpX(-1)
        , mLastWarpY(-1)
        , mMouseMoveX(0)
        , mMouseMoveY(0)
    {
        int w, h;
        SDL_GetWindowSize(window, &w, &h);

        float uiScale = MWBase::Environment::get().getWindowManager()->getScalingFactor();
        mGuiCursorX = w / (2.f * uiScale);
        mGuiCursorY = h / (2.f * uiScale);
    }

    void MouseManager::mouseMoved(const SDLUtil::MouseMotionEvent& arg)
    {
        ManualDiagnostics::recorder().mouse(arg.xrel, arg.yrel, 0, false, mMouseLookEnabled, mGuiCursorEnabled);
        cancelInvalidRagdollTapDrag();
        static unsigned traceCount = 0;
        if (std::getenv("OPENMW_MOUSE_INPUT_TRACE") && traceCount++ < 32)
            Log(Debug::Info) << "MOUSE_INPUT gameplay dx=" << arg.xrel << " dy=" << arg.yrel
                << " look=" << mMouseLookEnabled << " use=" << mBindingsManager->actionIsActive(A_Use)
                << " pending=" << (mPendingRagdollMouseUse ? (*mPendingRagdollMouseUse ? 1 : 0) : -1);
        mBindingsManager->mouseMoved(arg);

        MWBase::InputManager* input = MWBase::Environment::get().getInputManager();
        input->setJoystickLastUsed(false);
        input->resetIdleTime();

        if (mGuiCursorEnabled)
        {
            input->setGamepadGuiCursorEnabled(true);

            // We keep track of our own mouse position, so that moving the mouse while in
            // game mode does not move the position of the GUI cursor
            MWBase::WindowManager* winMgr = MWBase::Environment::get().getWindowManager();
            float uiScale = winMgr->getScalingFactor();
            mGuiCursorX = static_cast<float>(arg.x) / uiScale;
            mGuiCursorY = static_cast<float>(arg.y) / uiScale;

            if (arg.zrel != 0)
                mMouseWheel = static_cast<int>(arg.z);

            MyGUI::InputManager::getInstance().injectMouseMove(
                static_cast<int>(mGuiCursorX), static_cast<int>(mGuiCursorY), mMouseWheel);

            winMgr->setCursorActive(true);

            // Check if this movement is from our recent mouse warp
            bool isFromWarp = (mLastWarpX >= 0 && mLastWarpY >= 0 && std::abs(mGuiCursorX - mLastWarpX) < 0.5f
                && std::abs(mGuiCursorY - mLastWarpY) < 0.5f);

            if (Settings::gui().mControllerMenus && !winMgr->getCursorVisible()
                && (std::abs(arg.xrel) > 1 || std::abs(arg.yrel) > 1) && !isFromWarp)
            {
                // Unhide the cursor if it was hidden to show a controller tooltip.
                winMgr->setControllerTooltipVisible(false);
                winMgr->setCursorVisible(true);
            }

            // Clear warp tracking after processing
            mLastWarpX = -1;
            mLastWarpY = -1;
        }

        if (mMouseLookEnabled && !input->controlsDisabled())
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();

            const float cameraSensitivity = Settings::input().mCameraSensitivity;
            float x = arg.xrel * cameraSensitivity * (Settings::input().mInvertXAxis ? -1 : 1) / 256.f;
            float y = arg.yrel * cameraSensitivity * (Settings::input().mInvertYAxis ? -1 : 1)
                * Settings::input().mCameraYMultiplier / 256.f;
            // Combat gestures (Aim Wheel, Fist Wheel, Guard Zone) use raw isotropic
            // mouse counts independent of camera sensitivity, Y-multiplier, and axis
            // inversion so changing look sensitivity never slows down or speeds up swings.
            const float gestureX = static_cast<float>(arg.xrel) / 256.f;
            const float gestureY = static_cast<float>(arg.yrel) / 256.f;

            // The right-click guard's directional zone and continuous shield
            // orbit/roll take the mouse while a weapon, shield, or spell is
            // held; bare-handed high boxing guard (no shield) keeps camera look
            // free so you can track opponents smoothly while guarding.
            const bool hasShield = playerShieldEquipped(*world);
            if ((mRmbGuardHeld || (mRmbGuardTapLeft > 0.0f && tapParryAimEnabled())) && !mGuardYielded
                && (!playerWeapon(*world).isEmpty() || hasShield || playerSpellStance(*world)))
            {
                const float gain = hasShield
                    ? 1.0f
                    : guardZoneGain(mRmbGuardHeld ? mRmbGuardHeldTime : mGuardTapWindow - mRmbGuardTapLeft);
                if (world->driveActorRagdollGuardZone(gestureX * gain, -gestureY * gain, false))
                    return;
            }

            // Dual-hand bare fists RMB (Right Hand) pending tap-vs-drag check:
            if (mRightFistTapDrag.pending())
            {
                if (mRightFistTapDrag.move(static_cast<float>(arg.xrel), static_cast<float>(arg.yrel), gestureX, gestureY)
                    == RagdollTapDragAction::BeginDrag)
                {
                    if (world->driveActorRagdollFist(true, 0.0f, 0.0f, true, false))
                    {
                        mRightFistDragClaimed = true;
                        world->driveActorRagdollFist(
                            true, mRightFistTapDrag.pendingX(), -mRightFistTapDrag.pendingY(), true, false);
                    }
                    else
                        mRightFistTapDrag.cancel();
                }
                return;
            }

            // K2_HOLD_AIM (weapons + bare fists): undecided press keeps view steady;
            // moving >= 24 counts or holding >= 0.50 s starts Aim Wheel drag.
            if (mRagdollTapDrag.pending())
            {
                if (mRagdollTapDrag.move(static_cast<float>(arg.xrel), static_cast<float>(arg.yrel), gestureX, gestureY)
                    == RagdollTapDragAction::BeginDrag)
                {
                    world->cancelPlayerRagdollAttackInput();
                    if (dualHandFists(*world))
                    {
                        if (world->driveActorRagdollFist(false, 0.0f, 0.0f, true, false))
                        {
                            mLeftFistDragClaimed = true;
                            mRagdollUseClaimed = true;
                            world->driveActorRagdollFist(
                                false, mRagdollTapDrag.pendingX(), -mRagdollTapDrag.pendingY(), true, false);
                        }
                        else
                            mRagdollTapDrag.cancel();
                    }
                    else if (world->driveActorRagdollSwing(0.0f, 0.0f, true))
                    {
                        mRagdollUseClaimed = true;
                        mRagdollSwingHeld = true;
                        world->driveActorRagdollSwing(mRagdollTapDrag.pendingX(), -mRagdollTapDrag.pendingY(), true);
                    }
                    else
                        mRagdollTapDrag.cancel();
                }
                return;
            }

            // Active dual-hand bare-fist Aim Wheel drags (LMB = Left, RMB = Right).
            if (mRightFistDragClaimed && world->driveActorRagdollFist(true, gestureX, -gestureY, true, false))
                return;
            if (mLeftFistDragClaimed && world->driveActorRagdollFist(false, gestureX, -gestureY, true, false))
                return;

            // While the attack drag is held the mouse belongs to the weapon / fist Aim Wheel,
            // not the view. Quick taps release inside pending() without locking camera look.
            if ((!mRagdollAnimationUseClaimed || mRagdollThrustClaimed)
                && (mRagdollThrustClaimed || mBindingsManager->actionIsActive(A_PhysicalThrust) || mRagdollUseClaimed
                    || mPendingRagdollMouseUse.value_or(mBindingsManager->actionIsActive(A_Use)))
                && world->driveActorRagdollSwing(gestureX, -gestureY, true,
                    mRagdollThrustClaimed || mBindingsManager->actionIsActive(A_PhysicalThrust)))
            {
                mRagdollSwingHeld = true;
                return;
            }

            float rot[3];
            rot[0] = -y;
            rot[1] = 0.0f;
            rot[2] = -x;

            // Only actually turn player when we're not in vanity mode
            if (input->getControlSwitch("playerlooking") && world->handlePlayerTargetLockLook(x, y))
            {
                // Consumed by target lock (look-away up to ~25 deg or sideways flick).
            }
            else if (!world->vanityRotateCamera(rot) && input->getControlSwitch("playerlooking"))
            {
                MWWorld::Player& player = world->getPlayer();
                player.yaw(x);
                player.pitch(y);
            }
            else if (!input->getControlSwitch("playerlooking"))
                MWBase::Environment::get().getWorld()->disableDeferredPreviewRotation();
        }
    }

    bool MouseManager::beginBothGuard()
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        if (!world || mBothGuard || mBothRelease || !mLeftDown || !mRightDown || !dualHandFists(*world))
            return false;
        cancelRagdollUse();
        // Double-tapping both buttons together shoves directly on the second press
        // (no update-frame edge latency or swallowed rapid double-taps).
        if (mBothSincePress < 0.42f && world->shoveActorRagdoll())
        {
            mBothSincePress = 10.0f;
            mBothGuard = false;
            mBothRelease = true;
            mBothShoveConsumed = true;
            mGuardYielded = true;
            mRmbGuardTapLeft = 0.0f;
            mFistTapParry = false;
            if (mRagdollGuardHeld)
                mRagdollGuardHeld = !world->setActorRagdollGuard(false);
            return true;
        }
        mBothGuard = true;
        mBothRelease = false;
        mBothShoveConsumed = false;
        mBothHeldTime = 0.0f;
        mBothSincePress = 0.0f;
        mGuardYielded = false;
        mRmbGuardTapLeft = 0.0f;
        mFistTapParry = false;
        // Raise the physical guard immediately on the press event (zero 1-frame lag).
        mRagdollGuardHeld = world->setActorRagdollGuard(true);
        return true;
    }

    void MouseManager::mouseReleased(const SDL_MouseButtonEvent& arg, Uint8 id)
    {
        ManualDiagnostics::recorder().mouse(0, 0, id, false, mMouseLookEnabled, mGuiCursorEnabled);
        if (id == SDL_BUTTON_LEFT || id == SDL_BUTTON_RIGHT)
        {
            (id == SDL_BUTTON_LEFT ? mLeftDown : mRightDown) = false;
            bool& kick = id == SDL_BUTTON_LEFT ? mLeftKickPress : mRightKickPress;
            const bool guard = mBothGuard || mBothRelease;
            if (mBothGuard)
            {
                MWBase::World* world = MWBase::Environment::get().getWorld();
                if (!mBothShoveConsumed && world && dualHandFists(*world) && palmTapSettings().mWindow > 0.0f
                    && mBothHeldTime < RagdollCore::sPalmTapHeld && !mGuardYielded)
                {
                    mGuardTapWindow = palmTapSettings().mWindow;
                    mRmbGuardTapLeft = RagdollCore::palmTapLeft(palmTapSettings(), mBothHeldTime);
                    mFistTapParry = true;
                    mFistGuardSincePress = mBothHeldTime;
                }
                mBothGuard = false;
                mBothShoveConsumed = false;
                mBothRelease = mLeftDown || mRightDown;
            }
            else if (mBothRelease)
            {
                mBothRelease = mLeftDown || mRightDown;
                if (!mBothRelease)
                    mBothShoveConsumed = false;
            }
            if (kick || guard)
            {
                kick = false;
                MyGUI::InputManager::getInstance().injectMouseRelease(static_cast<int>(mGuiCursorX),
                    static_cast<int>(mGuiCursorY), SDLUtil::sdlMouseButtonToMyGui(id));
                MWBase::Environment::get().getLuaManager()->inputEvent(
                    { MWBase::LuaManager::InputEvent::MouseButtonReleased, arg.button });
                return;
            }
        }
        if (id == SDL_BUTTON_RIGHT
            && (mRightFistTapDrag.pending() || mRightFistTapDrag.dragging() || mRightFistDragClaimed))
        {
            const auto tapDrag = mRightFistTapDrag.release();
            MWBase::World* world = MWBase::Environment::get().getWorld();
            if (tapDrag == RagdollTapDragAction::QuickAttack)
                world->driveActorRagdollFist(true, 0.0f, 0.0f, false, true);
            else
                world->driveActorRagdollFist(true, 0.0f, 0.0f, false, false);
            mRightFistDragClaimed = false;
            MWBase::Environment::get().getLuaManager()->inputEvent(
                { MWBase::LuaManager::InputEvent::MouseButtonReleased, arg.button });
            return;
        }
        if (mRmbGuardHeld && id == mGuardButton)
        {
            mRmbGuardHeld = false;
            // A tap holds the guard up long enough to meet the blow: the parry
            // window counts from the raise (not after an attack took over).
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const bool bareFistParry = world && singleButtonFists(*world) && palmTapSettings().mWindow > 0.0f;
            if (bareFistParry && mRmbGuardHeldTime < RagdollCore::sPalmTapHeld && !mGuardYielded)
            {
                mGuardTapWindow = palmTapSettings().mWindow;
                mRmbGuardTapLeft = RagdollCore::palmTapLeft(palmTapSettings(), mRmbGuardHeldTime);
                mFistTapParry = true;
                mFistGuardSincePress = mRmbGuardHeldTime;
            }
            else if (mRmbGuardHeldTime < 0.2f && !mGuardYielded)
            {
                mGuardTapWindow = 0.35f;
                mRmbGuardTapLeft = 0.35f - mRmbGuardHeldTime;
            }
            return;
        }
        cancelInvalidRagdollTapDrag();
        MWBase::Environment::get().getInputManager()->setJoystickLastUsed(false);
        if (mRagdollThrustClaimed && mBindingsManager->isMouseButtonBound(A_PhysicalThrust, id))
        {
            mRagdollThrustClaimed = false;
            MWBase::Environment::get().getWorld()->driveActorRagdollSwing(0, 0, mRagdollUseClaimed, false);
            mRagdollSwingHeld = mRagdollUseClaimed;
            return;
        }
        const bool releasesAnimationUse
            = mRagdollAnimationUseClaimed && mBindingsManager->isMouseButtonBound(A_Use, id);
        const bool releasesTapDrag = (mRagdollTapDrag.pending() || mRagdollTapDrag.dragging())
            && mBindingsManager->isMouseButtonBound(A_Use, id);
        const bool releasesClaimedRagdollUse
            = (mRagdollUseClaimed || releasesAnimationUse || releasesTapDrag)
            && mBindingsManager->isMouseButtonBound(A_Use, id);

        if (mBindingsManager->isDetectingBindingState())
        {
            if (!releasesClaimedRagdollUse)
                mBindingsManager->mouseReleased(arg, id);
        }
        else
        {
            bool guiMode = MWBase::Environment::get().getWindowManager()->isGuiMode();
            guiMode = MyGUI::InputManager::getInstance().injectMouseRelease(static_cast<int>(mGuiCursorX),
                          static_cast<int>(mGuiCursorY), SDLUtil::sdlMouseButtonToMyGui(id))
                && guiMode;

            if (mBindingsManager->isDetectingBindingState())
                return; // don't allow same mouseup to bind as initiated bind

            mBindingsManager->setPlayerControlsEnabled(!guiMode);
            if (!releasesClaimedRagdollUse)
                mBindingsManager->mouseReleased(arg, id);
        }

        if (mBindingsManager->isMouseButtonBound(A_Use, id))
        {
            mPendingRagdollMouseUse = false;
            const auto tapDrag = releasesTapDrag ? mRagdollTapDrag.release() : RagdollTapDragAction::None;
            mRagdollTapDragWeapon.reset();
            if (tapDrag == RagdollTapDragAction::QuickAttack)
            {
                auto world = MWBase::Environment::get().getWorld();
                if (dualHandFists(*world))
                {
                    // Dual-hand bare fists: LMB quick click throws Left Hand jab directly.
                    world->driveActorRagdollFist(false, 0.0f, 0.0f, false, true);
                }
                else if (world->queuePlayerRagdollAttackInput(true))
                    world->queuePlayerRagdollAttackInput(false);
                else
                    world->cancelPlayerRagdollAttackInput();
            }
            else if (tapDrag == RagdollTapDragAction::EndDrag)
            {
                mRagdollUseClaimed = false;
                if (mLeftFistDragClaimed)
                {
                    mLeftFistDragClaimed = false;
                    MWBase::Environment::get().getWorld()->driveActorRagdollFist(false, 0.0f, 0.0f, false, false);
                }
                else
                {
                    MWBase::Environment::get().getWorld()->driveActorRagdollSwing(
                        0.0f, 0.0f, mRagdollThrustClaimed, mRagdollThrustClaimed);
                    mRagdollSwingHeld = mRagdollThrustClaimed;
                }
            }
            else if (releasesAnimationUse)
            {
                mRagdollAnimationUseClaimed = false;
                MWBase::Environment::get().getWorld()->queuePlayerRagdollAttackInput(false);
            }
            else if (releasesClaimedRagdollUse)
            {
                mRagdollUseClaimed = false;
                if (mLeftFistDragClaimed)
                {
                    mLeftFistDragClaimed = false;
                    MWBase::Environment::get().getWorld()->driveActorRagdollFist(false, 0.0f, 0.0f, false, false);
                }
                else
                {
                    MWBase::Environment::get().getWorld()->driveActorRagdollSwing(0.0f, 0.0f,
                        mRagdollThrustClaimed, mRagdollThrustClaimed);
                    mRagdollSwingHeld = mRagdollThrustClaimed;
                }
            }
        }

        MWBase::Environment::get().getLuaManager()->inputEvent(
            { MWBase::LuaManager::InputEvent::MouseButtonReleased, arg.button });
    }

    void MouseManager::mouseWheelMoved(const SDL_MouseWheelEvent& arg)
    {
        MWBase::InputManager* input = MWBase::Environment::get().getInputManager();
        if (mBindingsManager->isDetectingBindingState() || !input->controlsDisabled())
        {
            mBindingsManager->mouseWheelMoved(arg);
        }

        input->setJoystickLastUsed(false);
        MWBase::Environment::get().getLuaManager()->inputEvent({ MWBase::LuaManager::InputEvent::MouseWheel,
            MWBase::LuaManager::InputEvent::WheelChange{ arg.x, arg.y } });
    }

    void MouseManager::mousePressed(const SDL_MouseButtonEvent& arg, Uint8 id)
    {
        ManualDiagnostics::recorder().mouse(0, 0, id, true, mMouseLookEnabled, mGuiCursorEnabled);
        MWBase::InputManager* input = MWBase::Environment::get().getInputManager();
        input->setJoystickLastUsed(false);
        bool guiMode = MWBase::Environment::get().getWindowManager()->isGuiMode();

        if (id == SDL_BUTTON_LEFT || id == SDL_BUTTON_RIGHT) // MyGUI only uses these mouse events
        {
            guiMode = MWBase::Environment::get().getWindowManager()->isGuiMode();
            guiMode = MyGUI::InputManager::getInstance().injectMousePress(static_cast<int>(mGuiCursorX),
                          static_cast<int>(mGuiCursorY), SDLUtil::sdlMouseButtonToMyGui(id))
                && guiMode;
            if (MyGUI::InputManager::getInstance().getMouseFocusWidget() != nullptr)
            {
                MyGUI::Button* b
                    = MyGUI::InputManager::getInstance().getMouseFocusWidget()->castType<MyGUI::Button>(false);
                if (b && b->getEnabled() && id == SDL_BUTTON_LEFT)
                {
                    MWBase::Environment::get().getWindowManager()->playSound(ESM::RefId::stringRefId("Menu Click"));
                }
            }
            MWBase::Environment::get().getWindowManager()->setCursorActive(true);
        }

        mBindingsManager->setPlayerControlsEnabled(!guiMode);

        // The kick: its key held, the left button kicks with the left leg, the right with the right.
        if ((id == SDL_BUTTON_LEFT || id == SDL_BUTTON_RIGHT) && !guiMode && mMouseLookEnabled
            && !mBindingsManager->isDetectingBindingState()
            && !MWBase::Environment::get().getWindowManager()->isSettingsWindowVisible() && !input->controlsDisabled())
        {
            const bool left = id == SDL_BUTTON_LEFT;
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const bool kick = kickEnabled() && mBindingsManager->actionIsActive(A_PhysicalKick)
                && world->isActorPoweredRagdoll(world->getPlayerPtr());
            bool taken = kick;
            if (kick)
            {
                (left ? mLeftKickPress : mRightKickPress) = true;
                world->kickActorRagdoll(left ? -1 : 1);
            }
            else
            {
                (left ? mLeftDown : mRightDown) = true;
                taken = mBothRelease || beginBothGuard();
            }
            if (taken)
            {
                MWBase::Environment::get().getLuaManager()->inputEvent(
                    { MWBase::LuaManager::InputEvent::MouseButtonPressed, arg.button });
                return;
            }
        }

        // Bare-handed dual fists (no weapon, no shield): RMB drives the RIGHT hand
        // (tap = right jab/straight; hold + drag + flick = right-hand Aim Wheel),
        // while LMB drives the LEFT hand and both together guard/parry/shove (C still does too).
        const bool targetBound
            = RagdollCore::targetLockEnabled() && mBindingsManager->isMouseButtonBound(A_PhysicalTarget, id);
        if (id == SDL_BUTTON_RIGHT && !targetBound && !guiMode && !mBindingsManager->isDetectingBindingState()
            && !MWBase::Environment::get().getWindowManager()->isSettingsWindowVisible() && !input->controlsDisabled())
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            if (world && dualHandFists(*world))
            {
                if (guardToAttackEnabled()
                    && (mRagdollGuardHeld || mRmbGuardHeld || mRmbGuardTapLeft > 0.0f
                        || mBindingsManager->actionIsActive(A_PhysicalGuard)))
                {
                    mGuardYielded = true;
                    mRmbGuardTapLeft = 0.0f;
                    if (mRagdollGuardHeld)
                        mRagdollGuardHeld = !world->setActorRagdollGuard(false);
                }
                if (!mRightFistTapDrag.pending() && !mRightFistTapDrag.dragging())
                    mRightFistTapDrag.press();
                MWBase::Environment::get().getLuaManager()->inputEvent(
                    { MWBase::LuaManager::InputEvent::MouseButtonPressed, arg.button });
                return;
            }
        }

        // Right-click guard (user 10-07): with a weapon, shield, or spell drawn the
        // right button is the guard - held, the mouse picks its zone; a tap is
        // a timed parry. Sheathed, it stays the inventory (also on I).
        // OPENMW_RAGDOLL_RMB_GUARD=1.
        const bool rightGuard = id == SDL_BUTTON_RIGHT && !targetBound && rmbGuardEnabled();
        const bool middleGuard = id == SDL_BUTTON_MIDDLE && !targetBound && middleParryEnabled();
        if ((rightGuard || middleGuard) && !guiMode && !mBindingsManager->isDetectingBindingState()
            && !MWBase::Environment::get().getWindowManager()->isSettingsWindowVisible() && !input->controlsDisabled())
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const MWWorld::Ptr player = world->getPlayerPtr();
            const auto drawState = !player.isEmpty() ? player.getClass().getCreatureStats(player).getDrawState()
                                                     : MWMechanics::DrawState::Nothing;
            if (!player.isEmpty() && world->isActorPoweredRagdoll(player)
                && (drawState == MWMechanics::DrawState::Weapon || drawState == MWMechanics::DrawState::Spell))
            {
                // A double click shoves (SHOVE-01, user 10-29); the first
                // click was a tap of the guard. Clicking on rapidly adds power.
                if (rightGuard && (mRmbShoveBurst > 0.0f || mRmbSincePress < 0.3f))
                {
                    mRmbSincePress = 10.0f;
                    if (world->shoveActorRagdoll())
                    {
                        mRmbGuardHeld = false;
                        mRmbGuardTapLeft = 0.0f;
                        mRmbShoveBurst = 0.3f;
                        return;
                    }
                }
                // The other guard button while one holds the guard: nothing new.
                if (mRmbGuardHeld && id != mGuardButton)
                    return;
                if (rightGuard)
                    mRmbSincePress = 0.0f;
                mGuardButton = id;
                mRmbGuardHeld = true;
                mGuardYielded = false;
                mRmbGuardHeldTime = 0.0f;
                world->driveActorRagdollGuardZone(0.0f, 0.0f, true);
                return;
            }
        }

        if (id == SDL_BUTTON_MIDDLE && !targetBound && kickEnabled() && middleButtonMode() == 2 && !guiMode
            && !mBindingsManager->isDetectingBindingState()
            && !MWBase::Environment::get().getWindowManager()->isSettingsWindowVisible() && !input->controlsDisabled())
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            if (world->isActorPoweredRagdoll(world->getPlayerPtr()))
            {
                world->kickActorRagdoll();
                return;
            }
        }

        // Don't trigger any mouse bindings while in settings menu, otherwise rebinding controls becomes impossible
        // Also do not trigger bindings when input controls are disabled, e.g. during save loading
        if (!MWBase::Environment::get().getWindowManager()->isSettingsWindowVisible() && !input->controlsDisabled())
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            // The physical body owns attack for attached melee weapons and
            // physical bare-handed fighting.
            const bool playerPhysical
                = world->isPlayerRagdollWeaponAttached() || singleButtonFists(*world);
            // RMB + LMB while bare-handed performs a two-hand chest shove out of high guard;
            // if RMB was already released (e.g. lingering parry tap window), lower it and counter-punch.
            if (!guiMode && !mBindingsManager->isDetectingBindingState() && singleButtonFists(*world)
                && mBindingsManager->isMouseButtonBound(A_Use, id) && mRmbGuardHeld)
            {
                if (world->shoveActorRagdoll())
                {
                    mRmbGuardHeld = false;
                    mRmbGuardTapLeft = 0.0f;
                    mRmbShoveBurst = 0.3f;
                    MWBase::Environment::get().getLuaManager()->inputEvent(
                        { MWBase::LuaManager::InputEvent::MouseButtonPressed, arg.button });
                    return;
                }
            }
            // GUARD-03: the attack press lowers the guard first (including
            // bare-handed high boxing guard), so clicking LMB fires immediately.
            const bool playerPowered = playerPhysical || world->isActorPoweredRagdoll(world->getPlayerPtr());
            if (guardToAttackEnabled() && !guiMode && !mBindingsManager->isDetectingBindingState() && playerPowered
                && (mBindingsManager->isMouseButtonBound(A_Use, id)
                    || mBindingsManager->isMouseButtonBound(A_PhysicalThrust, id))
                && (mRagdollGuardHeld || mRmbGuardHeld || mRmbGuardTapLeft > 0.0f
                    || mBindingsManager->actionIsActive(A_PhysicalGuard)))
            {
                mGuardYielded = true;
                mRmbGuardTapLeft = 0.0f;
                if (mRagdollGuardHeld)
                    mRagdollGuardHeld = !world->setActorRagdollGuard(false);
            }
            if (!guiMode && !mBindingsManager->isDetectingBindingState()
                && mBindingsManager->isMouseButtonBound(A_PhysicalThrust, id) && playerPhysical)
            {
                cancelRagdollUse();
                if (world->driveActorRagdollSwing(0, 0, true, true))
                {
                    mRagdollThrustClaimed = true;
                    mRagdollSwingHeld = true;
                    return;
                }
            }
            const bool normalUse = !guiMode && !mBindingsManager->isDetectingBindingState()
                && mBindingsManager->isMouseButtonBound(A_Use, id);
            // Both weapons AND bare fists share the exact same tap-vs-drag splitter:
            //   - Quick LMB tap (< 0.50 s & < 24 counts) -> QuickAttack
            //   - Hold (>= 0.50 s) / drag (>= 24 counts) -> Aim Wheel wind-up (undragged release cancels cleanly)
            const bool tapDragUse = normalUse && !mRagdollThrustClaimed
                && world->usesPlayerRagdollAttackAnimation()
                && (mRagdollTapDrag.pending() || mRagdollTapDrag.dragging() || mRagdollTapDrag.press());
            const bool ragdollUse = normalUse && !tapDragUse && playerPhysical
                && world->driveActorRagdollSwing(0.0f, 0.0f, true);
            if (tapDragUse)
            {
                if (!mRagdollTapDragWeapon)
                    mRagdollTapDragWeapon = playerWeapon(*world);
                // Keep the undecided press out of the polled Use channel.
                // Before the threshold mouse motion remains ordinary aim.
                mPendingRagdollMouseUse = false;
            }
            else if (ragdollUse)
            {
                // The physical weapon owns this complete press/release pair.
                // Do not arm the ordinary animation hit path as well.
                mRagdollUseClaimed = true;
                mRagdollSwingHeld = true;
                mPendingRagdollMouseUse = true;
            }
            else
            {
                mBindingsManager->mousePressed(arg, id);
                if (!guiMode && !mBindingsManager->isDetectingBindingState()
                    && mBindingsManager->isMouseButtonBound(A_Use, id))
                    mPendingRagdollMouseUse = true;
            }
        }
        MWBase::Environment::get().getLuaManager()->inputEvent(
            { MWBase::LuaManager::InputEvent::MouseButtonPressed, arg.button });
    }

    void MouseManager::updateCursorMode()
    {
        bool grab = !MWBase::Environment::get().getWindowManager()->containsMode(MWGui::GM_MainMenu)
            && !MWBase::Environment::get().getWindowManager()->isConsoleMode();

        bool wasRelative = mInputWrapper->getMouseRelative();
        bool isRelative = !MWBase::Environment::get().getWindowManager()->isGuiMode();

        // don't keep the pointer away from the window edge in gui mode
        // stop using raw mouse motions and switch to system cursor movements
        mInputWrapper->setMouseRelative(isRelative);

        // we let the mouse escape in the main menu
        mInputWrapper->setGrabPointer(grab && (Settings::input().mGrabCursor || isRelative));

        // we switched to non-relative mode, move our cursor to where the in-game
        // cursor is
        if (!isRelative && wasRelative != isRelative)
        {
            warpMouse();
        }
    }

    void MouseManager::setMouseLookEnabled(bool enabled)
    {
        if (mMouseLookEnabled && !enabled)
            cancelRagdollUse();
        mMouseLookEnabled = enabled;
    }

    void MouseManager::cancelRagdollUse()
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        world->cancelPlayerRagdollAttackInput();
        mRagdollAnimationUseClaimed = false;
        const auto tapDrag = mRagdollTapDrag.cancel();
        const auto rightTapDrag = mRightFistTapDrag.cancel();
        mRagdollTapDragWeapon.reset();
        if (mLeftFistDragClaimed)
            world->driveActorRagdollFist(false, 0.0f, 0.0f, false, false);
        if (mRightFistDragClaimed || rightTapDrag == RagdollTapDragAction::EndDrag)
            world->driveActorRagdollFist(true, 0.0f, 0.0f, false, false);
        if ((tapDrag == RagdollTapDragAction::EndDrag && !mLeftFistDragClaimed)
            || (mRagdollUseClaimed && !mLeftFistDragClaimed) || mRagdollThrustClaimed || mRagdollSwingHeld)
            world->driveActorRagdollSwing(0.0f, 0.0f, false);
        mLeftFistDragClaimed = false;
        mRightFistDragClaimed = false;
        mRagdollUseClaimed = false;
        mRagdollThrustClaimed = false;
        mRagdollSwingHeld = false;
        mPendingRagdollMouseUse = false;
    }

    void MouseManager::cancelInvalidRagdollTapDrag()
    {
        auto& world = *MWBase::Environment::get().getWorld();
        if ((mRightFistTapDrag.pending() || mRightFistTapDrag.dragging() || mRightFistDragClaimed)
            && !dualHandFists(world))
        {
            cancelRagdollUse();
            return;
        }
        if (!mRagdollTapDrag.pending() && !mRagdollTapDrag.dragging())
            return;
        if (!world.usesPlayerRagdollAttackAnimation() || !mRagdollTapDragWeapon
            || *mRagdollTapDragWeapon != playerWeapon(world))
            cancelRagdollUse();
    }

    void MouseManager::update(float dt)
    {
        // The press belongs to the equipment and powered body that received
        // it. A replacement cannot inherit an undecided click or held drag.
        cancelInvalidRagdollTapDrag();
        // BindingsManager has now advanced the action channels. During event
        // capture, button edges must govern motion in that same event batch.
        mPendingRagdollMouseUse.reset();
        SDL_GetRelativeMouseState(&mMouseMoveX, &mMouseMoveY);

        MWBase::InputManager* input = MWBase::Environment::get().getInputManager();
        const bool windowHasFocus = (SDL_GetWindowFlags(mWindow) & SDL_WINDOW_INPUT_FOCUS) != 0;
        const bool focusLost = mWindowHadFocus && !windowHasFocus;
        if (focusLost)
        {
            cancelRagdollUse();
            if (mRmbGuardHeld || mRmbGuardTapLeft > 0.0f || mFistTapParry)
            {
                mRmbGuardHeld = false;
                mRmbGuardTapLeft = 0.0f;
                mFistTapParry = false;
            }
        }
        mWindowHadFocus = windowHasFocus;
        if (!mMouseLookEnabled || input->controlsDisabled()
            || MWBase::Environment::get().getWindowManager()->isGuiMode())
            cancelRagdollUse();
        if (mRagdollTapDrag.pending())
        {
            // The pending press is intentionally withheld from BindingsManager,
            // so its inactive Use channel cannot be treated as a release. The
            // button-up edge and the explicit focus/control/GUI gates above own
            // cancellation.
            if (mRagdollTapDrag.advance(dt, true) == RagdollTapDragAction::BeginDrag)
            {
                auto world = MWBase::Environment::get().getWorld();
                world->cancelPlayerRagdollAttackInput();
                if (dualHandFists(*world))
                {
                    if (world->driveActorRagdollFist(false, 0.0f, 0.0f, true, false))
                    {
                        mLeftFistDragClaimed = true;
                        mRagdollUseClaimed = true;
                    }
                    else
                        mRagdollTapDrag.cancel();
                }
                else if (world->driveActorRagdollSwing(0.0f, 0.0f, true))
                {
                    mRagdollUseClaimed = true;
                    mRagdollSwingHeld = true;
                }
                else
                    mRagdollTapDrag.cancel();
            }
        }
        if (mRightFistTapDrag.pending())
        {
            if (mRightFistTapDrag.advance(dt, true) == RagdollTapDragAction::BeginDrag)
            {
                auto world = MWBase::Environment::get().getWorld();
                if (dualHandFists(*world) && world->driveActorRagdollFist(true, 0.0f, 0.0f, true, false))
                    mRightFistDragClaimed = true;
                else
                    mRightFistTapDrag.cancel();
            }
        }
        // Keep bare-hand A_PhysicalGuard (C by default) supporting timed palm-parry
        // tap carry AND double-tap two-hand chest shove alongside both-button defense.
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const bool bareDual = world && dualHandFists(*world);
            mBothSincePress += dt;
            if (mBothGuard)
                mBothHeldTime += dt;
            if (focusLost || !mMouseLookEnabled || input->controlsDisabled()
                || MWBase::Environment::get().getWindowManager()->isGuiMode() || !bareDual)
            {
                mBothGuard = mBothRelease = mBothShoveConsumed = false;
                if (focusLost || !mMouseLookEnabled || input->controlsDisabled()
                    || MWBase::Environment::get().getWindowManager()->isGuiMode())
                {
                    mLeftDown = mRightDown = false;
                    mLeftKickPress = mRightKickPress = false;
                }
            }
            const bool guardKeyDown = mBindingsManager->actionIsActive(A_PhysicalGuard) && mMouseLookEnabled
                && !input->controlsDisabled() && !MWBase::Environment::get().getWindowManager()->isGuiMode();
            if (guardKeyDown && !mGuardKeyWasDown && bareDual)
            {
                if (mGuardKeySincePress < 0.30f && world->shoveActorRagdoll())
                {
                    mGuardKeySincePress = 10.0f;
                    mGuardYielded = true;
                    mRmbGuardTapLeft = 0.0f;
                }
                else
                {
                    mGuardKeySincePress = 0.0f;
                    mGuardKeyHeldTime = 0.0f;
                }
            }
            else if (guardKeyDown)
            {
                mGuardKeyHeldTime += dt;
            }
            else if (mGuardKeyWasDown && bareDual && palmTapSettings().mWindow > 0.0f
                && mGuardKeyHeldTime < RagdollCore::sPalmTapHeld && !mGuardYielded)
            {
                mGuardTapWindow = palmTapSettings().mWindow;
                mRmbGuardTapLeft = RagdollCore::palmTapLeft(palmTapSettings(), mGuardKeyHeldTime);
                mFistTapParry = true;
                mFistGuardSincePress = mGuardKeyHeldTime;
            }
            mGuardKeyWasDown = guardKeyDown;
            mGuardKeySincePress += dt;
        }
        const bool held = (!mRagdollAnimationUseClaimed || mRagdollThrustClaimed)
            && mMouseLookEnabled && !input->controlsDisabled()
            && ((mRagdollUseClaimed && !mLeftFistDragClaimed) || mRagdollThrustClaimed
                || mBindingsManager->actionIsActive(A_PhysicalThrust));
        // An idle input device must not cancel a swing submitted by another
        // input source. Still release a native hold on button-up, disabled
        // controls or leaving mouse-look, including a press/move/release that
        // was consumed entirely between update calls.
        // Hold the guard key: the body's physical block/parry stance.
        // Raised once per press, so holding it turns a parry into a block.
        if (mRmbGuardHeld)
            mRmbGuardHeldTime += dt;
        // K2_PALM_TAP's carry: a tapped fist guard whose window is ending
        // stays up while it reads a blow or its palm is out (a window an
        // attack's press or a new press ended is at 0 and stays there).
        if (mFistTapParry)
        {
            if (mRmbGuardTapLeft <= 0.0f)
                mFistTapParry = false;
            else if (mRmbGuardTapLeft <= dt && RagdollCore::palmTapCarries(palmTapSettings(), mFistGuardSincePress)
                && MWBase::Environment::get().getWorld()->isPlayerRagdollPalmBusy())
                mRmbGuardTapLeft = dt + 0.001f;
        }
        mRmbGuardTapLeft = std::max(0.0f, mRmbGuardTapLeft - dt);
        mRmbSincePress += dt;
        mFistGuardSincePress += dt;
        mRmbShoveBurst = std::max(0.0f, mRmbShoveBurst - dt);
        if (!mMouseLookEnabled || input->controlsDisabled()
            || MWBase::Environment::get().getWindowManager()->isGuiMode())
            mRmbGuardHeld = false;
        const bool guardInput
            = mBindingsManager->actionIsActive(A_PhysicalGuard) || mBothGuard || mRmbGuardHeld || mRmbGuardTapLeft > 0.0f;
        // GUARD-03: a guard an attack lowered comes back with a new press.
        if (!guardInput)
            mGuardYielded = false;
        const bool guard = guardInput && !mGuardYielded && !input->controlsDisabled();
        if (guard != mRagdollGuardHeld)
            mRagdollGuardHeld = MWBase::Environment::get().getWorld()->setActorRagdollGuard(guard) && guard;
        if (held || mRagdollSwingHeld)
        {
            const bool accepted = MWBase::Environment::get().getWorld()->driveActorRagdollSwing(0.0f, 0.0f, held,
                mRagdollThrustClaimed || mBindingsManager->actionIsActive(A_PhysicalThrust));
            mRagdollSwingHeld = held && accepted;
        }
        if (mLeftFistDragClaimed)
        {
            const bool keep = mMouseLookEnabled && !input->controlsDisabled();
            const bool accepted = MWBase::Environment::get().getWorld()->driveActorRagdollFist(
                false, 0.0f, 0.0f, keep, false);
            mLeftFistDragClaimed = keep && accepted;
            if (!mLeftFistDragClaimed)
                mRagdollUseClaimed = false;
        }
        if (mRightFistDragClaimed)
        {
            const bool keep = mMouseLookEnabled && !input->controlsDisabled();
            const bool accepted = MWBase::Environment::get().getWorld()->driveActorRagdollFist(
                true, 0.0f, 0.0f, keep, false);
            mRightFistDragClaimed = keep && accepted;
        }

        if (!mMouseLookEnabled)
            return;

        float xAxis = mBindingsManager->getActionValue(A_LookLeftRight) * 2.0f - 1.0f;
        float yAxis = mBindingsManager->getActionValue(A_LookUpDown) * 2.0f - 1.0f;
        if (xAxis == 0 && yAxis == 0)
            return;

        const float cameraSensitivity = Settings::input().mCameraSensitivity;
        const float rot[3] = {
            -yAxis * dt * 1000.0f * cameraSensitivity * (Settings::input().mInvertYAxis ? -1 : 1)
                * Settings::input().mCameraYMultiplier / 256.f,
            0.0f,
            -xAxis * dt * 1000.0f * cameraSensitivity * (Settings::input().mInvertXAxis ? -1 : 1) / 256.f,
        };

        // Only actually turn player when we're not in vanity mode
        bool playerLooking = MWBase::Environment::get().getInputManager()->getControlSwitch("playerlooking");
        if (playerLooking && MWBase::Environment::get().getWorld()->handlePlayerTargetLockLook(-rot[2], -rot[0]))
        {
            // Consumed by target lock (look-away or flick).
        }
        else if (!MWBase::Environment::get().getWorld()->vanityRotateCamera(rot) && playerLooking)
        {
            MWWorld::Player& player = MWBase::Environment::get().getWorld()->getPlayer();
            player.yaw(-rot[2]);
            player.pitch(-rot[0]);
        }
        else if (!playerLooking)
            MWBase::Environment::get().getWorld()->disableDeferredPreviewRotation();

        MWBase::Environment::get().getInputManager()->resetIdleTime();
    }

    bool MouseManager::injectMouseButtonPress(Uint8 button)
    {
        return MyGUI::InputManager::getInstance().injectMousePress(
            static_cast<int>(mGuiCursorX), static_cast<int>(mGuiCursorY), SDLUtil::sdlMouseButtonToMyGui(button));
    }

    bool MouseManager::injectMouseButtonRelease(Uint8 button)
    {
        return MyGUI::InputManager::getInstance().injectMouseRelease(
            static_cast<int>(mGuiCursorX), static_cast<int>(mGuiCursorY), SDLUtil::sdlMouseButtonToMyGui(button));
    }

    void MouseManager::injectMouseMove(float xMove, float yMove, float mouseWheelMove)
    {
        mGuiCursorX += xMove;
        mGuiCursorY += yMove;
        mMouseWheel += static_cast<int>(mouseWheelMove);

        const MyGUI::IntSize& viewSize = MyGUI::RenderManager::getInstance().getViewSize();
        mGuiCursorX = std::clamp<float>(mGuiCursorX, 0.f, viewSize.width - 1.f);
        mGuiCursorY = std::clamp<float>(mGuiCursorY, 0.f, viewSize.height - 1.f);

        MyGUI::InputManager::getInstance().injectMouseMove(
            static_cast<int>(mGuiCursorX), static_cast<int>(mGuiCursorY), mMouseWheel);
    }

    void MouseManager::warpMouse()
    {
        float guiUiScale = Settings::gui().mScalingFactor;
        mInputWrapper->warpMouse(
            static_cast<int>(mGuiCursorX * guiUiScale), static_cast<int>(mGuiCursorY * guiUiScale));
    }

    void MouseManager::warpMouseToWidget(MyGUI::Widget* widget)
    {
        float widgetX = widget->getAbsoluteCoord().left + widget->getWidth() / 2.f;
        float widgetY = widget->getAbsoluteCoord().top + widget->getHeight() / 4.f;
        if (std::abs(mGuiCursorX - widgetX) > 1 || std::abs(mGuiCursorY - widgetY) > 1)
        {
            mGuiCursorX = widgetX;
            mGuiCursorY = widgetY;
            // Remember where we warped to so we can ignore movement from this warp
            mLastWarpX = widgetX;
            mLastWarpY = widgetY;
            warpMouse();
        }
    }

}
