#ifndef OPENMW_MWPHYSICS_PLAYERCLICKLINE_HPP
#define OPENMW_MWPHYSICS_PLAYERCLICKLINE_HPP

namespace MWPhysics
{
    // Tests only (AIM-05): the wheel line the player's next clicks take, as
    // its drag angle in radians (0 the forehand, pi/2 the chop, pi the
    // backhand, 3pi/2 the thrust); NaN = the game's own choice.
    void setPlayerClickLineOverride(float angle);
    float playerClickLineOverride();
}

#endif
