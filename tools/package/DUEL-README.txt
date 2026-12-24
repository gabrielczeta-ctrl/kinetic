KINETIC DUEL — Online PvP (NET-02)
===================================

Play 1v1 physics-driven duels online with friends or via Quick Match.
No port forwarding or Tailscale required when using the KINETIC DUEL Online
launcher/relay (direct LAN / Tailscale still works via KINETIC-Duel.cmd).

1. Online Launcher (Room Codes & Quick Match)
   - Run Launch-Kinetic-Duel.cmd in the KINETIC DUEL Online launcher's folder
   - Sign in as Guest or register an account to track ELO & wins/losses
   - Click "Find Opponent" (Quick Match) or "Create Room" / enter a 4-letter Room Code
   - When both fighters click Ready Up, KINETIC DUEL launches automatically via UDP Relay
     and upgrades to direct P2P via NAT hole-punching whenever your routers allow.

2. In-Game Controls
   - F8 : Open Loadout & Appearance menu (14 playstyles, Light/Medium/Heavy/None armor,
          materials, spells, and fighter appearance — synced to opponent's puppet)
   - R  : Ready Up (in lobby) / Request Rematch (after match end)
   - F  : Draw weapon / Ready spell
   - LMB: Drag to steer / click to strike (or cast / shoot)
   - RMB: Guard / Shield block
   - Alt: Dodge / Dodge-roll

3. What's Synced in NET-02
   - Full-body physics pose replay (~100 ms jitter buffer)
   - Synced weapon & shield clashes (recoil, parry knock, guard-break, sparks, clang)
   - Synced localized wound marks & blood bursts
   - Synced magic bolts & arrows/projectiles (dodgeable and shield-blockable on victim)
   - Full Best-of-N match flow (3-2-1 countdown, round resets, match victory, rematch)
