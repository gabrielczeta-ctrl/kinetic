#ifndef MWINPUT_MWMOUSEMANAGER_H
#define MWINPUT_MWMOUSEMANAGER_H

#include <components/sdlutil/events.hpp>
#include <components/settings/settings.hpp>
#include <optional>

#include "ragdolltapdrag.hpp"
#include "../mwworld/ptr.hpp"

namespace SDLUtil
{
    class InputWrapper;
}

namespace MWInput
{
    class BindingsManager;

    class MouseManager : public SDLUtil::MouseListener
    {
    public:
        MouseManager(BindingsManager* bindingsManager, SDLUtil::InputWrapper* inputWrapper, SDL_Window* window);

        virtual ~MouseManager() = default;

        void updateCursorMode();
        void update(float dt);

        void mouseMoved(const SDLUtil::MouseMotionEvent& arg) override;
        void mousePressed(const SDL_MouseButtonEvent& arg, Uint8 id) override;
        void mouseReleased(const SDL_MouseButtonEvent& arg, Uint8 id) override;
        void mouseWheelMoved(const SDL_MouseWheelEvent& arg) override;

        bool injectMouseButtonPress(Uint8 button);
        bool injectMouseButtonRelease(Uint8 button);
        void injectMouseMove(float xMove, float yMove, float mouseWheelMove);
        void warpMouse();
        void warpMouseToWidget(MyGUI::Widget* widget);

        void setMouseLookEnabled(bool enabled);
        void cancelRagdollUse();
        void setGuiCursorEnabled(bool enabled) { mGuiCursorEnabled = enabled; }

        int getMouseMoveX() const { return mMouseMoveX; }
        int getMouseMoveY() const { return mMouseMoveY; }

    private:
        void cancelInvalidRagdollTapDrag();
        BindingsManager* mBindingsManager;
        SDLUtil::InputWrapper* mInputWrapper;
        SDL_Window* mWindow;
        bool mWindowHadFocus = false;

        float mGuiCursorX;
        float mGuiCursorY;
        int mMouseWheel;
        bool mMouseLookEnabled;
        bool mGuiCursorEnabled;
        bool mRagdollUseClaimed = false;
        bool mRagdollAnimationUseClaimed = false;
        bool mRagdollSwingHeld = false;
        bool mRagdollGuardHeld = false;
        // Right-click guard (OPENMW_RAGDOLL_RMB_GUARD=1): held, and how long; a
        // short tap keeps the guard up a moment (a timed parry).
        bool mRmbGuardHeld = false;
        // The button holding it: the right one, or the middle one (K2_MIDDLE_PARRY).
        Uint8 mGuardButton = 0;
        float mRmbGuardHeldTime = 0.0f;
        float mRmbGuardTapLeft = 0.0f;
        // SHOVE-01: a second right press this soon after the last is a shove.
        float mRmbSincePress = 10.0f;
        // Right clicks this soon after the last one, once a shove started,
        // add power to it instead of raising the guard.
        float mRmbShoveBurst = 0.0f;
        // GUARD-03: an attack press while the guard is up lowers it until the
        // guard input is let go (OPENMW_RAGDOLL_GUARD_TO_ATTACK).
        bool mGuardYielded = false;
        // K2_PALM_TAP: the window mRmbGuardTapLeft counts down from (the
        // weapons' 0.35 s, or the fists' own), and whether a bare-hand RMB tap
        // parry window is currently carrying on an incoming blow.
        float mGuardTapWindow = 0.35f;
        float mFistGuardSincePress = 10.0f;
        bool mFistTapParry = false;
        bool mRagdollThrustClaimed = false;
        bool mLeftFistDragClaimed = false;
        bool mRightFistDragClaimed = false;
        RagdollTapDrag mRagdollTapDrag;
        RagdollTapDrag mRightFistTapDrag;
        // Buttons pressed for a kick (the kick key held): their release belongs to it too.
        bool mLeftKickPress = false, mRightKickPress = false;
        // Bare hands: both mouse buttons together are the guard key (user 12-22: "for hand to hand
        // move parry/shove/block to click/tap/holding both mouse buttons") - a tap parries, twice
        // shoves, held blocks. While it runs the buttons' punches are off, to the last release.
        bool mLeftDown = false, mRightDown = false;
        bool mBothGuard = false; // both are down as the guard
        bool mBothRelease = false; // the guard/shove is over, a button still to come up
        bool mBothShoveConsumed = false; // double-tap shove already fired on this press
        float mBothHeldTime = 0.0f; // s both buttons have been held for this press
        float mBothSincePress = 10.0f; // s since the last both-buttons guard press
        bool beginBothGuard();
        bool mGuardKeyWasDown = false;
        float mGuardKeyHeldTime = 0.0f;
        float mGuardKeySincePress = 10.0f;
        std::optional<MWWorld::Ptr> mRagdollTapDragWeapon;
        std::optional<bool> mPendingRagdollMouseUse;
        float mLastWarpX;
        float mLastWarpY;

        int mMouseMoveX;
        int mMouseMoveY;
    };
}
#endif
