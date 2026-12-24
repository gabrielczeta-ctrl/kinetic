-- Debug overlay: live inputs (person vs script), swing wheel with 0.6 s trail,
-- foot balance and momentum, plus wall clock and physics step. Off by default;
-- toggle with F7 or the "Debug overlay" checkbox on the KINETIC options page.
local input = require('openmw.input')
local I = require('openmw.interfaces')
local self = require('openmw.self')
local storage = require('openmw.storage')
local ui = require('openmw.ui')
local util = require('openmw.util')

local okKinetic, kinetic = pcall(require, 'openmw.kinetic')
local debugHudQuery = okKinetic and kinetic and kinetic.debugHud or nil

local hudSettings = storage.playerSection('SettingsKineticHud')

local C = {
    bg      = util.color.rgb(0.04, 0.04, 0.05),
    plate   = util.color.rgb(0.02, 0.02, 0.03),
    border  = util.color.rgb(0.66, 0.60, 0.48),
    outline = util.color.rgb(0.78, 0.75, 0.68),
    gold    = util.color.rgb(0.94, 0.76, 0.28),
    teal    = util.color.rgb(0.22, 0.86, 0.82),
    sun     = util.color.rgb(0.98, 0.88, 0.56),
    silver  = util.color.rgb(0.78, 0.82, 0.88),
    bronze  = util.color.rgb(0.80, 0.58, 0.30),
    red     = util.color.rgb(0.96, 0.26, 0.18),
    ivory   = util.color.rgb(0.96, 0.94, 0.90),
    dark    = util.color.rgb(0.05, 0.05, 0.05),
    shadow  = util.color.rgb(0.0, 0.0, 0.0),
}

local TEX = {
    white  = ui.texture { path = 'white' },
    sun    = ui.texture { path = 'textures/kinetic_brass_sigil_sun.png' },
    star   = ui.texture { path = 'textures/kinetic_brass_sigil_star.png' },
    moons  = {},
    arrows = {},
}
for k = 0, 8 do
    TEX.moons[k] = ui.texture { path = 'textures/kinetic_brass_sigil_moon_' .. k .. '.png' }
end
for k = 0, 15 do
    TEX.arrows[k] = ui.texture { path = 'textures/kinetic_brass_arrow_' .. k .. '.png' }
end

-- Design units at 1920x1080; multiplied by screenScale() (>= 0.8).
local RING_DOTS = 28
local BOUND_DOTS = 28
local ARROW_DOTS = 5
local TRAIL_N = 24
local TRAIL_LIFE = 0.6
local TRAIL_STEP = 0.025
local PANEL_H = 268
local BOTTOM_LIFT = 88 -- clears health/weapon bars and minimap (~70 px at 720p)
local SWING_RADIUS = 450 -- player stance circle (K2_WINDUP_RADIUS)
local SWING_CX, SWING_CY = 104, 102
local SWING_PX = 48
local SWING_MAX = 72
local BAL_CX, BAL_CY = 190, 134
local BAL_PER_UNIT = 1.8
local BAL_FEET_FAR = 54
local BAL_FAR = 64
local BAL_PAD = 12 -- safe capture-point margin around feet, game units
local VEL_SCALE = 0.24
local VEL_MIN_DRAW = 20
local VEL_MAX_DRAW = 68

local root = nil
local W = {} -- direct refs to mutable widget .props (no per-frame widget allocation)
local S = {
    scale = 0,
    clock = 0,
    mvx = 0, mvy = 0,
    prevSwingX = 0, prevSwingY = 0,
    lastCharge = 0,
    trailHead = 0, trailLast = -1, trail = {},
    left = util.vector2(-20, 0), right = util.vector2(20, 0),
    com = util.vector2(0, 0), tip = util.vector2(0, 0),
    leftLoad = 0.5, rightLoad = 0.5, out = 0,
}
for i = 1, TRAIL_N do
    S.trail[i] = { x = 0, y = 0, t = -10, active = false }
end

local function isOn()
    return hudSettings:get('debugOverlay') == true
end

local function clamp01(v)
    if v < 0 then return 0 elseif v > 1 then return 1 end
    return v
end

-- Use the HUD layer's logical size so OpenMW's GUI scaling is respected.
local function screenScale()
    local size = nil
    if ui.layers and ui.layers.indexOf then
        local idx = ui.layers.indexOf('HUD')
        if idx then
            local layer = ui.layers[idx]
            if layer and layer.size then size = layer.size end
        end
    end
    if not size then size = ui.screenSize() end
    local h = (size and size.y and size.y > 0) and size.y or 1080
    return math.max(0.8, h / 1080)
end

local function arrowIndex(dx, dyUp)
    return math.floor(math.atan2(dyUp, dx) / (math.pi / 8) + 0.5) % 16
end

local function panelBackdrop(w, h, k, bgColor, bgAlpha, borderColor, borderAlpha)
    local bw = math.max(2, math.floor(2 * k + 0.5))
    local sw, sh = math.floor(w * k + 0.5), math.floor(h * k + 0.5)
    local bg = bgColor or C.bg
    local ba = bgAlpha or 0.60
    local bc = borderColor or C.border
    local bca = borderAlpha or 0.78
    return {
        { type = ui.TYPE.Image, props = { resource = TEX.white, color = bg, alpha = ba,
            position = util.vector2(0, 0), size = util.vector2(sw, sh) } },
        { type = ui.TYPE.Image, props = { resource = TEX.white, color = bc, alpha = bca,
            position = util.vector2(0, 0), size = util.vector2(sw, bw) } },
        { type = ui.TYPE.Image, props = { resource = TEX.white, color = bc, alpha = bca,
            position = util.vector2(0, sh - bw), size = util.vector2(sw, bw) } },
        { type = ui.TYPE.Image, props = { resource = TEX.white, color = bc, alpha = bca,
            position = util.vector2(0, bw), size = util.vector2(bw, sh - bw * 2) } },
        { type = ui.TYPE.Image, props = { resource = TEX.white, color = bc, alpha = bca,
            position = util.vector2(sw - bw, bw), size = util.vector2(bw, sh - bw * 2) } },
    }
end

local function makePlate(x, y, w, h, k, text, textSize, color)
    local ch = panelBackdrop(w, h, k, C.plate, 0.88, C.border, 0.85)
    local sw, sh = math.floor(w * k + 0.5), math.floor(h * k + 0.5)
    local txt = {
        type = ui.TYPE.Text,
        props = {
            text = text,
            textSize = math.max(12, math.floor(textSize * k + 0.5)),
            textColor = color or C.ivory,
            textShadow = true,
            textShadowColor = C.shadow,
            autoSize = false,
            position = util.vector2(0, 0),
            size = util.vector2(sw, sh),
            textAlignH = ui.ALIGNMENT.Center,
            textAlignV = ui.ALIGNMENT.Center,
        },
    }
    ch[#ch + 1] = txt
    local widget = {
        type = ui.TYPE.Widget,
        props = { position = util.vector2(math.floor(x * k + 0.5), math.floor(y * k + 0.5)),
            size = util.vector2(sw, sh) },
        content = ui.content(ch),
    }
    return widget, txt.props
end

local function makeText(text, x, y, w, h, size, k, color, alignH)
    local node = {
        type = ui.TYPE.Text,
        props = {
            text = text,
            textSize = math.max(12, math.floor((size or 18) * k + 0.5)),
            textColor = color or C.ivory,
            textShadow = true,
            textShadowColor = C.shadow,
            autoSize = false,
            position = util.vector2(math.floor(x * k + 0.5), math.floor(y * k + 0.5)),
            size = util.vector2(math.floor(w * k + 0.5), math.floor(h * k + 0.5)),
            textAlignH = alignH or ui.ALIGNMENT.Center,
            textAlignV = ui.ALIGNMENT.Center,
        },
    }
    return node, node.props
end

-- Outlined keycap or mouse button: fill alpha = 0 when idle, solid gold/teal when active.
local function makeKeycap(label, x, y, w, h, textSize, k)
    local bw = math.max(2, math.floor(2 * k + 0.5))
    local sw, sh = math.floor(w * k + 0.5), math.floor(h * k + 0.5)
    local fill = { type = ui.TYPE.Image, props = { resource = TEX.white, color = C.gold, alpha = 0,
        position = util.vector2(bw, bw), size = util.vector2(sw - bw * 2, sh - bw * 2) } }
    local top = { type = ui.TYPE.Image, props = { resource = TEX.white, color = C.outline, alpha = 0.80,
        position = util.vector2(0, 0), size = util.vector2(sw, bw) } }
    local bot = { type = ui.TYPE.Image, props = { resource = TEX.white, color = C.outline, alpha = 0.80,
        position = util.vector2(0, sh - bw), size = util.vector2(sw, bw) } }
    local lft = { type = ui.TYPE.Image, props = { resource = TEX.white, color = C.outline, alpha = 0.80,
        position = util.vector2(0, bw), size = util.vector2(bw, sh - bw * 2) } }
    local rgt = { type = ui.TYPE.Image, props = { resource = TEX.white, color = C.outline, alpha = 0.80,
        position = util.vector2(sw - bw, bw), size = util.vector2(bw, sh - bw * 2) } }
    local txt, txtProps = makeText(label, 0, 0, w, h, textSize or 18, k, C.ivory, ui.ALIGNMENT.Center)
    local widget = {
        type = ui.TYPE.Widget,
        props = { position = util.vector2(math.floor(x * k + 0.5), math.floor(y * k + 0.5)),
            size = util.vector2(sw, sh) },
        content = ui.content { fill, top, bot, lft, rgt, txt },
    }
    return widget, { fill = fill.props, edges = { top.props, bot.props, lft.props, rgt.props }, text = txtProps }
end

-- Plain solid white square by default so thin dots stay legible when downscaled.
local function makeDot(x, y, size, k, color, alpha, res)
    local px = math.max(3, math.floor(size * k + 0.5))
    local node = {
        type = ui.TYPE.Image,
        props = {
            resource = res or TEX.white,
            position = util.vector2(x * k, y * k),
            size = util.vector2(px, px),
            anchor = util.vector2(0.5, 0.5),
            color = color or C.ivory,
            alpha = alpha or 0,
        },
    }
    return node, node.props
end

local function makeArrow(children, count, dotSize, headSize, k, color)
    local ref = { dots = {} }
    for i = 1, count do
        local node, props = makeDot(0, 0, dotSize, k, color, 0, TEX.white)
        children[#children + 1] = node
        ref.dots[i] = props
    end
    local head, headProps = makeDot(0, 0, headSize, k, color, 0, TEX.arrows[0])
    children[#children + 1] = head
    ref.head = headProps
    return ref
end

local function updateArrow(ref, cx, cy, dx, dyUp, drawLen, color, alpha)
    local len = math.sqrt(dx * dx + dyUp * dyUp)
    if drawLen <= 0 or len < 1e-4 or alpha <= 0 then
        for i = 1, #ref.dots do ref.dots[i].alpha = 0 end
        ref.head.alpha = 0
        return
    end
    local ux, uy = dx / len, -dyUp / len -- screen y goes down
    local n = #ref.dots
    for i = 1, n do
        local d = ref.dots[i]
        local t = drawLen * i / (n + 1)
        d.position = util.vector2(cx + ux * t, cy + uy * t)
        d.color = color
        d.alpha = alpha
    end
    ref.head.position = util.vector2(cx + ux * drawLen, cy + uy * drawLen)
    ref.head.resource = TEX.arrows[arrowIndex(dx, dyUp)]
    ref.head.color = color
    ref.head.alpha = alpha
end

local function setCapState(cap, personDown, scriptActive)
    if personDown then
        cap.fill.color = C.gold
        cap.fill.alpha = 0.96
        for i = 1, 4 do cap.edges[i].color = C.gold; cap.edges[i].alpha = 1.0 end
        cap.text.textColor = C.dark
    elseif scriptActive then
        cap.fill.color = C.teal
        cap.fill.alpha = 0.96
        for i = 1, 4 do cap.edges[i].color = C.teal; cap.edges[i].alpha = 1.0 end
        cap.text.textColor = C.dark
    else
        cap.fill.alpha = 0
        for i = 1, 4 do cap.edges[i].color = C.outline; cap.edges[i].alpha = 0.78 end
        cap.text.textColor = C.ivory
    end
end

local function create(k)
    W = {}
    S.scale = k
    local lift = -math.floor(BOTTOM_LIFT * k + 0.5)
    local padX = math.floor(16 * k + 0.5)

    -- 1. Top-left: PC clock + physics step.
    local clkW, clkH = 380, 40
    local clkCh = panelBackdrop(clkW, clkH, k)
    local clkTxt, clkProps = makeText('--:--:--.---   step -', 12, 0, clkW - 24, clkH, 20, k, C.ivory, ui.ALIGNMENT.Start)
    clkCh[#clkCh + 1] = clkTxt
    W.clock = clkProps
    local clockPanel = {
        type = ui.TYPE.Widget,
        props = { position = util.vector2(padX, padX),
            size = util.vector2(math.floor(clkW * k + 0.5), math.floor(clkH * k + 0.5)) },
        content = ui.content(clkCh),
    }

    -- 2. Bottom-left: keyboard + mouse + mouse velocity arrow/speed.
    local inW, inH = 448, PANEL_H
    local inCh = panelBackdrop(inW, inH, k)
    W.keys = {}
    local keyDefs = {
        { 'W',     'W',     84,  24,  52, 48 },
        { 'E',     'E',    142,  24,  52, 48 },
        { 'A',     'A',     26,  80,  52, 48 },
        { 'S',     'S',     84,  80,  52, 48 },
        { 'D',     'D',    142,  80,  52, 48 },
        { 'Shift', 'Shift', 14, 136,  78, 48 },
        { 'C',     'C',    142, 136,  52, 48 },
        { 'Ctrl',  'Ctrl',  14, 192,  68, 48 },
        { 'Alt',   'Alt',   88, 192,  56, 48 },
        { 'Space', 'Space', 150, 192, 118, 48 },
    }
    for _, kd in ipairs(keyDefs) do
        local cap, ref = makeKeycap(kd[2], kd[3], kd[4], kd[5], kd[6], 20, k)
        inCh[#inCh + 1] = cap
        W.keys[kd[1]] = ref
    end
    local lmb, lmbRef = makeKeycap('L', 300, 24, 42, 50, 20, k)
    local mmb, mmbRef = makeKeycap('M', 346, 24, 32, 50, 20, k)
    local rmb, rmbRef = makeKeycap('R', 382, 24, 42, 50, 20, k)
    local palm, _ = makeKeycap('', 300, 78, 124, 36, 18, k)
    inCh[#inCh + 1] = lmb
    inCh[#inCh + 1] = mmb
    inCh[#inCh + 1] = rmb
    inCh[#inCh + 1] = palm
    W.mouse = { L = lmbRef, M = mmbRef, R = rmbRef }
    local mPivot, _ = makeDot(362, 174, 6, k, C.outline, 0.90)
    inCh[#inCh + 1] = mPivot
    W.mouseArrow = makeArrow(inCh, ARROW_DOTS, 4, 22, k, C.gold)
    local mSpdNode, mSpdProps = makeText('0 c/s', 278, 226, 164, 28, 20, k, C.ivory, ui.ALIGNMENT.Center)
    inCh[#inCh + 1] = mSpdNode
    W.mouseSpeed = mSpdProps
    local inputPanel = {
        type = ui.TYPE.Widget,
        props = {
            relativePosition = util.vector2(0, 1),
            anchor = util.vector2(0, 1),
            position = util.vector2(padX, lift),
            size = util.vector2(math.floor(inW * k + 0.5), math.floor(inH * k + 0.5)),
        },
        content = ui.content(inCh),
    }

    -- 3. Beside bottom-left: swing stance circle, 0.6 s trail, charge counts, big stage/cut plate.
    local swW, swH = 316, PANEL_H
    local swCh = panelBackdrop(swW, swH, k)
    for i = 1, RING_DOTS do
        local a = 2 * math.pi * (i - 1) / RING_DOTS
        local d, _ = makeDot(SWING_CX + math.cos(a) * SWING_PX, SWING_CY + math.sin(a) * SWING_PX,
            4, k, C.bronze, 0.92)
        swCh[#swCh + 1] = d
    end
    local swMid, _ = makeDot(SWING_CX, SWING_CY, 6, k, C.outline, 0.85)
    swCh[#swCh + 1] = swMid
    W.trail = {}
    for i = 1, TRAIL_N do
        local d, p = makeDot(SWING_CX, SWING_CY, 4, k, C.gold, 0)
        swCh[#swCh + 1] = d
        W.trail[i] = p
    end
    W.swingStem = {}
    for i = 1, 4 do
        local d, p = makeDot(SWING_CX, SWING_CY, 4, k, C.gold, 0)
        swCh[#swCh + 1] = d
        W.swingStem[i] = p
    end
    local swPt, swPtProps = makeDot(SWING_CX, SWING_CY, 10, k, C.gold, 1.0)
    swCh[#swCh + 1] = swPt
    W.swingPoint = swPtProps
    local chgNode, chgProps = makeText('0 c', 186, 56, 120, 34, 26, k, C.gold, ui.ALIGNMENT.Center)
    local capNode, _ = makeText('/ 450', 186, 92, 120, 24, 18, k, C.silver, ui.ALIGNMENT.Center)
    local lastNode, lastProps = makeText('last: -', 186, 126, 120, 26, 18, k, C.silver, ui.ALIGNMENT.Center)
    swCh[#swCh + 1] = chgNode
    swCh[#swCh + 1] = capNode
    swCh[#swCh + 1] = lastNode
    W.swingCounts = chgProps
    W.swingLast = lastProps
    local swPlate, swPlateTxt = makePlate(10, 206, swW - 20, 52, k, 'GUARD', 36, C.ivory)
    swCh[#swCh + 1] = swPlate
    W.swingBig = swPlateTxt
    local swingPanel = {
        type = ui.TYPE.Widget,
        props = {
            relativePosition = util.vector2(0, 1),
            anchor = util.vector2(0, 1),
            position = util.vector2(padX + math.floor((inW + 12) * k + 0.5), lift),
            size = util.vector2(math.floor(swW * k + 0.5), math.floor(swH * k + 0.5)),
        },
        content = ui.content(swCh),
    }

    -- 4. Bottom-right: balance panel (same height as swing), big weight-split plate,
    -- feet centered, support bound, momentum (>=5 u/s) & asked arrows, tipping star, status line.
    local balW, balH = 380, PANEL_H
    local balCh = panelBackdrop(balW, balH, k)
    local balPlate, balPlateTxt = makePlate(10, 10, balW - 20, 48, k, 'L -- | -- R', 36, C.gold)
    balCh[#balCh + 1] = balPlate
    W.weightBig = balPlateTxt
    W.bound = {}
    for i = 1, BOUND_DOTS do
        local d, p = makeDot(BAL_CX, BAL_CY, 4, k, C.bronze, 0)
        balCh[#balCh + 1] = d
        W.bound[i] = p
    end
    local moonL, moonLProps = makeDot(BAL_CX - 26, BAL_CY, 34, k, C.gold, 0, TEX.moons[4])
    local moonR, moonRProps = makeDot(BAL_CX + 26, BAL_CY, 34, k, C.gold, 0, TEX.moons[4])
    balCh[#balCh + 1] = moonL
    balCh[#balCh + 1] = moonR
    W.moonL = moonLProps
    W.moonR = moonRProps
    W.askedArrow = makeArrow(balCh, ARROW_DOTS, 4, 20, k, C.teal)
    W.velArrow = makeArrow(balCh, ARROW_DOTS, 4, 22, k, C.gold)
    local starNode, starProps = makeDot(BAL_CX, BAL_CY, 26, k, C.silver, 0, TEX.star)
    local sunNode, sunProps = makeDot(BAL_CX, BAL_CY, 20, k, C.sun, 0, TEX.sun)
    local velStill, velStillProps = makeDot(BAL_CX, BAL_CY, 8, k, C.ivory, 0)
    balCh[#balCh + 1] = starNode
    balCh[#balCh + 1] = sunNode
    balCh[#balCh + 1] = velStill
    W.star = starProps
    W.sun = sunProps
    W.velStill = velStillProps
    local spdNode, spdProps = makeText('vel 0   ask 0 u/s', 10, 210, balW - 20, 24, 18, k, C.ivory, ui.ALIGNMENT.Center)
    local footNode, footProps = makeText('none  push off', 10, 236, balW - 20, 26, 18, k, C.silver, ui.ALIGNMENT.Center)
    balCh[#balCh + 1] = spdNode
    balCh[#balCh + 1] = footNode
    W.balSpeed = spdProps
    W.balStatus = footProps
    local balancePanel = {
        type = ui.TYPE.Widget,
        props = {
            relativePosition = util.vector2(1, 1),
            anchor = util.vector2(1, 1),
            position = util.vector2(-padX, lift),
            size = util.vector2(math.floor(balW * k + 0.5), math.floor(balH * k + 0.5)),
        },
        content = ui.content(balCh),
    }

    root = ui.create {
        layer = 'HUD',
        type = ui.TYPE.Widget,
        props = { relativeSize = util.vector2(1, 1), visible = true },
        content = ui.content { clockPanel, inputPanel, swingPanel, balancePanel },
    }
end

local function stancePoint(x, y, far, k)
    local v = util.vector2(x * BAL_PER_UNIT * k, -y * BAL_PER_UNIT * k)
    local len = v:length()
    local cap = far * k
    if len > cap then v = v * (cap / len) end
    return v
end

local function swingPixel(sx, sy, k)
    local px = sx * (SWING_PX / SWING_RADIUS) * k
    local py = -sy * (SWING_PX / SWING_RADIUS) * k
    local len = math.sqrt(px * px + py * py)
    local cap = SWING_MAX * k
    if len > cap then
        px = px * (cap / len)
        py = py * (cap / len)
        len = cap
    end
    return px, py, len
end

local function update(dt)
    local enabled = isOn()
    local hudVisible = true
    pcall(function() hudVisible = I.UI.isHudVisible() end)
    if not enabled or not hudVisible then
        if root and root.layout.props.visible then
            root.layout.props.visible = false
            root:update()
        end
        return
    end

    local k = screenScale()
    if root and math.abs(k - S.scale) > 0.01 then
        root:destroy()
        root = nil
    end
    if not root then create(k) end
    root.layout.props.visible = true

    local safeDt = (dt and dt > 1e-4) and dt or (1 / 60)
    S.clock = S.clock + safeDt

    local d = debugHudQuery and debugHudQuery() or nil

    -- 1. Top-left: clock + physics step.
    if d then
        W.clock.text = string.format('%s   step %.0f', d.clock or '--:--:--.---', d.step or 0)
    else
        W.clock.text = '--:--:--.---   step -'
    end

    -- 2. Bottom-left: keys + mouse + movement arrow.
    local ctrl = self.controls
    local move = ctrl and ctrl.movement or 0
    local side = ctrl and ctrl.sideMovement or 0
    local runCtrl = ctrl and ctrl.run == true
    local sneakCtrl = ctrl and ctrl.sneak == true
    local jumpCtrl = ctrl and ctrl.jump == true
    local useCtrl = ctrl and ctrl.use ~= nil and ctrl.use ~= 0 and ctrl.use ~= self.ATTACK_TYPE.NoAttack

    local wKey = input.isKeyPressed(input.KEY.W)
    local sKey = input.isKeyPressed(input.KEY.S)
    local aKey = input.isKeyPressed(input.KEY.A)
    local dKey = input.isKeyPressed(input.KEY.D)
    local shiftKey = input.isKeyPressed(input.KEY.LeftShift) or input.isKeyPressed(input.KEY.RightShift)
    local ctrlKey = input.isKeyPressed(input.KEY.LeftCtrl) or input.isKeyPressed(input.KEY.RightCtrl)
    local spaceKey = input.isKeyPressed(input.KEY.Space)
    local eKey = input.isKeyPressed(input.KEY.E)
    local altKey = input.isKeyPressed(input.KEY.LeftAlt) or input.isKeyPressed(input.KEY.RightAlt)
    local cKey = input.isKeyPressed(input.KEY.C)
    local lmbDown = input.isMouseButtonPressed(1)
    local mmbDown = input.isMouseButtonPressed(2)
    local rmbDown = input.isMouseButtonPressed(3)

    local heldAttack = d and d.held and d.held.attack == true
    local heldGuard = d and d.held and d.held.guard == true
    local dodging = d and d.steps == 'dodge'

    setCapState(W.keys.W, wKey, move > 0.1)
    setCapState(W.keys.S, sKey, move < -0.1)
    setCapState(W.keys.A, aKey, side < -0.1)
    setCapState(W.keys.D, dKey, side > 0.1)
    setCapState(W.keys.Shift, shiftKey, runCtrl and (math.abs(move) > 0.1 or math.abs(side) > 0.1))
    setCapState(W.keys.Ctrl, ctrlKey, sneakCtrl)
    setCapState(W.keys.Space, spaceKey, false)
    setCapState(W.keys.E, eKey, jumpCtrl and not spaceKey)
    setCapState(W.keys.Alt, altKey, dodging)
    setCapState(W.keys.C, cKey, false)
    setCapState(W.mouse.L, lmbDown, heldAttack or useCtrl)
    setCapState(W.mouse.M, mmbDown, false)
    setCapState(W.mouse.R, rmbDown, heldGuard and not cKey)

    -- Mouse velocity arrow: real mouse counts/s, or script-driven swing drag.
    local mx = input.getMouseMoveX() or 0
    local my = -(input.getMouseMoveY() or 0)
    local mf = math.min(1, safeDt / 0.03)
    S.mvx = S.mvx + (mx / safeDt - S.mvx) * mf
    S.mvy = S.mvy + (my / safeDt - S.mvy) * mf
    local rawSpeed = math.sqrt(S.mvx * S.mvx + S.mvy * S.mvy)
    local sw = d and d.swing or nil
    local swSpeed = sw and (sw.speed or 0) or 0
    local arrowX, arrowY, shownSpeed, arrowColor = S.mvx, S.mvy, rawSpeed, C.gold
    if sw then
        local dsx = (sw.x or 0) - S.prevSwingX
        local dsy = (sw.y or 0) - S.prevSwingY
        S.prevSwingX, S.prevSwingY = sw.x or 0, sw.y or 0
        if rawSpeed < 20 and swSpeed >= 20 then
            shownSpeed = swSpeed
            arrowColor = C.teal
            if math.abs(dsx) + math.abs(dsy) > 0.5 then
                arrowX, arrowY = dsx * 40, dsy * 40
            else
                local ang = sw.angle or 0
                local sign = (sw.stage == 2) and -1 or 1
                arrowX, arrowY = sign * math.cos(ang) * swSpeed, sign * math.sin(ang) * swSpeed
            end
        elseif heldAttack and swSpeed > 0 then
            shownSpeed = swSpeed
        end
    end
    local mLen = shownSpeed >= 40 and math.min(44 * k, math.max(16 * k, shownSpeed * (40 / 2000) * k)) or 0
    updateArrow(W.mouseArrow, 362 * k, 174 * k, arrowX, arrowY, mLen, arrowColor, 0.96)
    W.mouseSpeed.text = string.format('%d c/s', math.floor(shownSpeed + 0.5))

    -- 3. Beside bottom-left: swing stance circle, 0.6 s trail, charge counts, big stage/cut plate.
    local swCx, swCy = SWING_CX * k, SWING_CY * k
    local stage = sw and sw.stage or 0
    local sx = sw and sw.x or 0
    local sy = sw and sw.y or 0
    local charge = math.sqrt(sx * sx + sy * sy)
    if stage == 1 then
        S.lastCharge = math.max(S.lastCharge, charge)
    elseif stage == 0 or stage == 3 then
        S.lastCharge = 0
    end
    local px, py, plen = swingPixel(sx, sy, k)
    local swColor = stage == 2 and C.red or (stage == 1 and C.gold or (stage == 3 and C.silver or C.ivory))
    W.swingPoint.position = util.vector2(swCx + px, swCy + py)
    W.swingPoint.color = swColor
    for i = 1, 4 do
        local stem = W.swingStem[i]
        if plen > 8 * k then
            local f = i / 5
            stem.position = util.vector2(swCx + px * f, swCy + py * f)
            stem.color = swColor
            stem.alpha = 0.88
        else
            stem.alpha = 0
        end
    end
    -- Record stance point samples during charging so reversals stay visible in stills.
    if stage == 1 or charge > 1 then
        local prev = S.trailHead > 0 and S.trail[S.trailHead] or nil
        local moved = not prev or not prev.active
            or ((sx - prev.x) ^ 2 + (sy - prev.y) ^ 2 >= 225)
        if moved or (S.clock - S.trailLast >= TRAIL_STEP) then
            S.trailLast = S.clock
            S.trailHead = (S.trailHead % TRAIL_N) + 1
            local slot = S.trail[S.trailHead]
            slot.x, slot.y, slot.t, slot.active = sx, sy, S.clock, true
        end
    end
    for i = 1, TRAIL_N do
        local slot = S.trail[i]
        local dot = W.trail[i]
        local age = S.clock - slot.t
        if slot.active and age >= 0 and age < TRAIL_LIFE then
            local tx, ty = swingPixel(slot.x, slot.y, k)
            local fade = 1 - age / TRAIL_LIFE
            dot.position = util.vector2(swCx + tx, swCy + ty)
            dot.color = stage == 2 and C.red or C.gold
            dot.alpha = 0.18 + 0.78 * fade
        else
            dot.alpha = 0
        end
    end
    local shownCharge = (stage == 2 and charge < 1) and S.lastCharge or charge
    W.swingCounts.text = string.format('%d c', math.floor(shownCharge + 0.5))
    W.swingCounts.textColor = swColor
    local began = sw and sw.began or ''
    W.swingLast.text = 'last: ' .. (began ~= '' and began or '-')
    if stage == 2 then
        W.swingBig.text = began ~= '' and ('CUT: ' .. began) or 'CUT'
        W.swingBig.textColor = C.red
    elseif stage == 1 then
        W.swingBig.text = 'CHARGING'
        W.swingBig.textColor = C.gold
    elseif stage == 3 then
        W.swingBig.text = 'RETURN'
        W.swingBig.textColor = C.silver
    else
        W.swingBig.text = 'GUARD'
        W.swingBig.textColor = C.ivory
    end

    -- 4. Bottom-right: balance (big weight split, feet, bound, momentum/asked, star, status).
    local balCx, balCy = BAL_CX * k, BAL_CY * k
    local sig = d and d.sigil or nil
    local rate = math.min(1, safeDt * 14)
    if sig then
        S.left = S.left + (stancePoint(sig.leftX, sig.leftY, BAL_FEET_FAR, k) - S.left) * rate
        S.right = S.right + (stancePoint(sig.rightX, sig.rightY, BAL_FEET_FAR, k) - S.right) * rate
        S.com = S.com + (stancePoint(sig.comX, sig.comY, BAL_FAR, k) - S.com) * rate
        S.tip = S.tip + (stancePoint(sig.tipX, sig.tipY, BAL_FAR, k) - S.tip) * rate
        S.leftLoad = S.leftLoad + (clamp01(sig.leftLoad) - S.leftLoad) * math.min(1, safeDt * 12)
        S.rightLoad = S.rightLoad + (clamp01(sig.rightLoad) - S.rightLoad) * math.min(1, safeDt * 12)
        local lx, ly, rx, ry = sig.leftX, sig.leftY, sig.rightX, sig.rightY
        local ax, ay = rx - lx, ry - ly
        local span2 = ax * ax + ay * ay
        local t = span2 > 1e-3 and clamp01(((sig.tipX - lx) * ax + (sig.tipY - ly) * ay) / span2) or 0.5
        local gap = math.sqrt((sig.tipX - (lx + ax * t)) ^ 2 + (sig.tipY - (ly + ay * t)) ^ 2)
        S.out = S.out + ((gap > BAL_PAD and 1 or 0) - S.out) * math.min(1, safeDt * 12)

        local lPhase = math.floor(clamp01(S.leftLoad) * 8 + 0.5)
        local rPhase = math.floor(clamp01(S.rightLoad) * 8 + 0.5)
        W.moonL.position = util.vector2(balCx + S.left.x, balCy + S.left.y)
        W.moonL.resource = TEX.moons[lPhase]
        W.moonL.alpha = lPhase == 0 and 0.50 or 0.98
        W.moonR.position = util.vector2(balCx + S.right.x, balCy + S.right.y)
        W.moonR.resource = TEX.moons[rPhase]
        W.moonR.alpha = rPhase == 0 and 0.50 or 0.98

        local lNum = math.floor(clamp01(sig.leftLoad) * 100 + 0.5)
        local rNum = math.floor(clamp01(sig.rightLoad) * 100 + 0.5)
        W.weightBig.text = string.format('L %d | %d R', lNum, rNum)
        W.weightBig.textColor = S.out > 0.5 and C.red or C.gold

        local axis = S.right - S.left
        local alen = axis:length()
        local ua = alen > 0.5 and axis / alen or util.vector2(1, 0)
        local un = util.vector2(-ua.y, ua.x)
        local pad = (BAL_PAD * BAL_PER_UNIT + 6) * k
        local bColor = util.color.rgb(
            C.bronze.r + (C.red.r - C.bronze.r) * S.out,
            C.bronze.g + (C.red.g - C.bronze.g) * S.out,
            C.bronze.b + (C.red.b - C.bronze.b) * S.out
        )
        for i = 1, BOUND_DOTS do
            local ang = 2 * math.pi * (i - 0.5) / BOUND_DOTS
            local cs, sn = math.cos(ang), math.sin(ang)
            local from = cs >= 0 and S.right or S.left
            local bp = W.bound[i]
            bp.position = util.vector2(balCx + from.x + (ua.x * cs + un.x * sn) * pad,
                balCy + from.y + (ua.y * cs + un.y * sn) * pad)
            bp.color = bColor
            bp.alpha = 0.72 + 0.28 * S.out
        end

        W.sun.position = util.vector2(balCx + S.com.x, balCy + S.com.y)
        W.sun.alpha = 0.98
        W.star.position = util.vector2(balCx + S.tip.x, balCy + S.tip.y)
        W.star.color = util.color.rgb(
            C.silver.r + (C.red.r - C.silver.r) * S.out,
            C.silver.g + (C.red.g - C.silver.g) * S.out,
            C.silver.b + (C.red.b - C.silver.b) * S.out
        )
        W.star.alpha = 0.98
    else
        W.moonL.alpha = 0
        W.moonR.alpha = 0
        W.sun.alpha = 0
        W.star.alpha = 0
        W.weightBig.text = 'L -- | -- R'
        W.weightBig.textColor = C.silver
        for i = 1, BOUND_DOTS do W.bound[i].alpha = 0 end
    end

    local vr = d and d.velocity and d.velocity.right or 0
    local vf = d and d.velocity and d.velocity.forward or 0
    local ar = d and d.asked and d.asked.right or 0
    local af = d and d.asked and d.asked.forward or 0
    local vSpd = math.sqrt(vr * vr + vf * vf)
    local aSpd = math.sqrt(ar * ar + af * af)
    local origX = sig and (balCx + S.com.x) or balCx
    local origY = sig and (balCy + S.com.y) or balCy
    local askLen = aSpd >= 5 and math.min(VEL_MAX_DRAW * k, math.max(VEL_MIN_DRAW * k, aSpd * VEL_SCALE * k)) or 0
    updateArrow(W.askedArrow, origX, origY, ar, af, askLen, C.teal, 0.92)
    if vSpd >= 5 then
        local velLen = math.min(VEL_MAX_DRAW * k, math.max(VEL_MIN_DRAW * k, vSpd * VEL_SCALE * k))
        updateArrow(W.velArrow, origX, origY, vr, vf, velLen, C.gold, 0.98)
        W.velStill.alpha = 0
    else
        updateArrow(W.velArrow, origX, origY, 0, 0, 0, C.gold, 0)
        W.velStill.position = util.vector2(origX, origY)
        W.velStill.alpha = 0.92
    end
    W.balSpeed.text = string.format('vel %d   ask %d u/s', math.floor(vSpd + 0.5), math.floor(aSpd + 0.5))

    local owner = d and d.steps or 'none'
    local pushText = (d and d.push) and 'push on' or 'push off'
    local react = d and d.reaction or 0
    if react > 0.005 then
        W.balStatus.text = string.format('%s  %s  %.2fs', owner, pushText, react)
        W.balStatus.textColor = C.gold
    else
        W.balStatus.text = string.format('%s  %s', owner, pushText)
        W.balStatus.textColor = C.ivory
    end

    root:update()
end

return {
    engineHandlers = {
        onFrame = function(dt)
            update(dt)
        end,
        onKeyPress = function(key)
            if not key or key.code ~= input.KEY.F7 or I.UI.getMode() ~= nil then return end
            local nextOn = not isOn()
            hudSettings:set('debugOverlay', nextOn)
            ui.showMessage('Debug overlay: ' .. (nextOn and 'ON' or 'OFF'))
        end,
    },
}
