import numpy as np
import time
import math
import arm_feedback

#                   Position(rad)       PWM Reading
#      Yaw          1000(±3)            11000
#      Shoulder     1001(±ℼ/2)          11001  
#      Elbow        1002(-1.74, +1.39)  11002
#      Wrist        1003(±3)            11003 
#      Gripper      1004(%)             11004
#      RGB LED Base [11005,11006,11007]
#      RED on Bicep [11008]

#================================================================

# Channel IDs per joint
POS_CH = {"yaw":1000, "shoulder":1001, "elbow":1002, "wrist":1003, "gripper":1004}

# Limits
LIMITS = {
    "yaw": (-3.0, 3.0),
    "shoulder": (-math.pi/2, math.pi/2),
    "elbow": (-1.74, 1.39),
    "wrist": (-3.0, 3.0),
    "gripper": (0.0, 1.0),
}

#================================================================
def move_with_plan(card, plan):
    """
    plan = {
        "yaw": {"rad": 1.0, "delay": 1.0},
        "shoulder": {"rad": -0.5, "delay": 2.0},
        "elbow": {"rad": 0.3, "delay": 1.5},
        "wrist": {"rad": 0.0, "delay": 1.0},
        "gripper": {"rad": 0.5, "delay": 0.8}
    }
    """
    lis=[]
    for joint, settings in plan.items():
        if joint not in POS_CH:
            print(f"Unknown joint: {joint}")
            continue

        target = float(settings.get("rad", 0.0))
        delay  = float(settings.get("delay", 0.0))

        lo, hi = LIMITS[joint]
        if not (lo <= target <= hi):
            print(f"{joint} {target} out of range → clamped")
            target = np.clip(target, lo, hi)

        # Send joint command
        lis.append(target)
        card.write_other(np.array([POS_CH[joint]], dtype=np.uint32),
                         1,
                         np.array([target], dtype=np.float64))

        # Wait after implementing this joint
        if delay > 0:
            time.sleep(delay)

    return lis


#================================================================
#Separate Movements
def yaw(card,rad,delay=0):
    plan = {
    "yaw": {"rad": rad, "delay": delay}}
    move_with_plan(card, plan)

def shoulder(card,rad,delay=0):
    plan = {
    "shoulder": {"rad": rad, "delay": delay}}
    move_with_plan(card, plan)

def elbow(card,rad,delay=0):
    plan = {
    "elbow": {"rad": rad, "delay": delay}}
    move_with_plan(card, plan)

def wrist(card,rad,delay=0):
    plan = {
    "wrist": {"rad": rad, "delay": delay}}
    move_with_plan(card, plan)

def gripper(card,rad,delay=0):
    plan = {
    "gripper": {"rad": rad, "delay": delay}}
    move_with_plan(card, plan)

#Qarm system fails when it can't do or move to it's given position
# if we givr fully close gripper command  when picking something it can't be fully closed so system will fail
# this safe pick will stop closing gripper when the object picked.
def safe_pick(card,rad=1,delay=0):
    print("run")
    prep=0
    nowp=0
    loop=1
    moveconst=.1
    move=round(arm_feedback.get_positions(card)[-1],2)+moveconst
    color(card,1,1,0)
    # start=time.perf_counter()
    while True:
        # loop=time.perf_counter()-start
        #prep+=.2
        plan = {
        "gripper": {"rad": move, "delay": .1}}
        move_with_plan(card, plan)
        nowp=round(arm_feedback.get_positions(card)[-1],2)
        print("move",move,"moveconst",moveconst)
        print("loc previous",prep,"loc now",nowp,)#"loop time",loop,
        print("change of gripper",(nowp-prep),"feedback pos",arm_feedback.get_positions(card)[-1])
        if nowp-prep<.04:
            print("over")
            # p=feedback.get_positions(card)[-1]
            gripper(card,prep)
            break
        #time.sleep(.2)
        move+=moveconst
        prep=nowp
        # start=time.perf_counter()
    return prep

#================================================================
#Actions

#Rest position
def rest(card,delay=0):
    plan = {
    "yaw": {"rad": 0, "delay": 0},
    "shoulder": {"rad": -1.5, "delay": 0},
    "elbow": {"rad": 1.39, "delay": 0},
    "wrist": {"rad": 0.0, "delay": 0},
    "gripper": {"rad": 0, "delay": 0}}
    move_with_plan(card, plan)
    time.sleep(delay)

#Points toward up
#         l
#         l
#         l
#         l
# -----------
def up_up(card,delay=0):
    plan = {
    "yaw": {"rad": 0, "delay": 0},
    "shoulder": {"rad": 0, "delay": 0},
    "elbow": {"rad": -1.74, "delay": 0},
    "wrist": {"rad": 0.0, "delay": 0},
    "gripper": {"rad": 1, "delay": 0}}
    move_with_plan(card, plan)
    time.sleep(delay)

#Zero Coordinate 
# 
#       ______
#       l
#       l
#------------
def zero(card,delay=0):
    plan = {
    "yaw": {"rad": 0, "delay": 0},
    "shoulder": {"rad": 0, "delay": 0},
    "elbow": {"rad": 0, "delay": 0},
    "wrist": {"rad": 0.0, "delay": 0},
    "gripper": {"rad": 0, "delay": 0}}
    lis=move_with_plan(card, plan)
    time.sleep(delay)
    return lis

def scanning_position(card,delay=0):
    plan = {
    "yaw": {"rad": 0, "delay": 0},
    "shoulder": {"rad": -0.44, "delay": 0},
    "elbow": {"rad": 1.165, "delay": 0},
    "wrist": {"rad": 0.0, "delay": 0},
    "gripper": {"rad": 0, "delay": 0}}
    move_with_plan(card, plan)
    time.sleep(delay)

def gripper_close(card,delay=0):
    plan = {
    "gripper": {"rad": 1, "delay": 1}}
    move_with_plan(card, plan)
    time.sleep(delay)
def gripper_open(card,delay=0):
    plan = {
    "gripper": {"rad": 0, "delay": 1}}
    move_with_plan(card, plan)
    time.sleep(delay)
def zero_except_gripper(card,delay=0):
    plan = {
    "shoulder": {"rad": 0.0, "delay": 0},
    "wrist": {"rad": 0.0, "delay": 0}}
    move_with_plan(card, plan)
    time.sleep(delay)
def place_bottle_position(card,delay=0):
    plan = {
    "yaw": {"rad": 0, "delay": 2},
    "shoulder": {"rad": 0.80, "delay": 0},
    "elbow": {"rad": -0.062, "delay": 0},
    "wrist": {"rad": 0.0, "delay": 0}}
    move_with_plan(card, plan)
    time.sleep(delay)
# =====================================================================
# Colors

def color(card,r=0,g=0,b=0):
    channels = np.array([11005], dtype=np.uint32)
    num_channels = len(channels)
    buffer = np.array([r], dtype=np.float64)
    card.write_other(channels, num_channels, buffer)
    channels = np.array([11006], dtype=np.uint32)
    num_channels = len(channels)
    buffer = np.array([g], dtype=np.float64)
    card.write_other(channels, num_channels, buffer)
    channels = np.array([11007], dtype=np.uint32)
    num_channels = len(channels)
    buffer = np.array([b], dtype=np.float64)
    card.write_other(channels, num_channels, buffer)

def red(card,r=0):
    channels = np.array([11005], dtype=np.uint32)
    num_channels = len(channels)
    buffer = np.array([r], dtype=np.float64)
    card.write_other(channels, num_channels, buffer)
def green(card,r=0):
    channels = np.array([11006], dtype=np.uint32)
    num_channels = len(channels)
    buffer = np.array([r], dtype=np.float64)
    card.write_other(channels, num_channels, buffer)
def blue(card,r=0):
    channels = np.array([11007], dtype=np.uint32)
    num_channels = len(channels)
    buffer = np.array([r], dtype=np.float64)
    card.write_other(channels, num_channels, buffer)

# Channel map: [base R, base G, base B, bicep RED]
_CH = np.array([11005, 11006, 11007, 11008], dtype=np.uint32)
_BUF = np.zeros(4, dtype=np.float64)  # reused buffer to avoid allocations

def _clamp01(x: float) -> float:
    return 0.0 if x <= 0.0 else (1.0 if x >= 1.0 else float(x))

def set_leds(card, r=0.0, g=0.0, b=0.0, bicep=0.0):
    """Write normalized intensities (0..1) to base RGB + bicep red in one call."""
    _BUF[0] = _clamp01(r)
    _BUF[1] = _clamp01(g)
    _BUF[2] = _clamp01(b)
    _BUF[3] = _clamp01(bicep)
    card.write_other(_CH, 4, _BUF)

def set_leds255(card, r=0, g=0, b=0, bicep=0, brightness=1.0):
    """Write 0..255 values (optionally scaled by brightness 0..1)."""
    s = _clamp01(brightness) / 255.0
    set_leds(card, r*s, g*s, b*s, bicep*s)

def color(card, r=0.0, g=0.0, b=0.0):        set_leds(card, r, g, b, 0.0)
def bicep(card, v=0.0):                      set_leds(card, 0.0, 0.0, 0.0, v)
def off(card):                               set_leds(card, 0.0, 0.0, 0.0, 0.0)

def _sleep_until(t_target: float):
    rem = t_target - time.monotonic()
    if rem > 0: time.sleep(rem)

def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t

def solid(card, r, g, b, seconds=None, bicep_red=0.0):
    set_leds(card, r, g, b, bicep_red)
    if seconds is not None:
        time.sleep(seconds)
        off(card)

def blink(card, r, g, b, on_s=0.3, off_s=0.7, total_s=4.0, bicep_red=0.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < total_s:
        set_leds(card, r, g, b, bicep_red); time.sleep(on_s)
        off(card);                           time.sleep(off_s)

def pulse(card, r, g, b, total_s=1.2, steps=30, bicep_red=0.0):
    # fade in
    for i in range(steps):
        a = i/(steps-1)
        set_leds(card, r*a, g*a, b*a, bicep_red*a)
        time.sleep(total_s/(2*steps))
    # fade out
    for i in range(steps):
        a = 1 - i/(steps-1)
        set_leds(card, r*a, g*a, b*a, bicep_red*a)
        time.sleep(total_s/(2*steps))
    off(card)

def breathe(card, r, g, b, period_s=2.0, total_s=4.0, bicep_red=0.0):
    t0 = time.monotonic()
    dt = 1/50.0  # ~50 Hz update
    next_t = time.monotonic()
    while time.monotonic() - t0 < total_s:
        t = (time.monotonic() - t0) % period_s
        a = 0.5*(1 - math.cos(2*math.pi*t/period_s))  # 0..1
        set_leds(card, r*a, g*a, b*a, bicep_red*a)
        next_t += dt
        _sleep_until(next_t)
    off(card)

def strobe(card, r, g, b, flash_ms=60, gap_ms=40, total_s=3.0, bicep_red=0.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < total_s:
        set_leds(card, r, g, b, bicep_red); time.sleep(flash_ms/1000.0)
        off(card);                           time.sleep(gap_ms /1000.0)

def ramp(card, r1, g1, b1, r2, g2, b2, seconds=1.0, steps=30, bicep1=0.0, bicep2=0.0):
    dt = seconds/steps
    for i in range(steps):
        t = i/(steps-1)
        set_leds(card,
                 _lerp(r1, r2, t),
                 _lerp(g1, g2, t),
                 _lerp(b1, b2, t),
                 _lerp(bicep1, bicep2, t))
        time.sleep(dt)

def brightness_sweep(card, r, g, b, levels=(0.25, 0.5, 0.75, 1.0), hold=0.5, bicep_scale=0.0):
    for s in levels:
        set_leds(card, r*s, g*s, b*s, s*bicep_scale); time.sleep(hold)
    off(card)

def color_array(card, colors, hold=1.0, bicep_red=0.0):
    for (r,g,b) in colors:
        set_leds(card, r, g, b, bicep_red); time.sleep(hold)
    off(card)

def variant_color(card, base=(0.0, 0.47, 1.0), levels=(0.25, 0.5, 0.75, 1.0), hold=0.6, bicep_scale=0.0):
    r,g,b = base
    for s in levels:
        set_leds(card, r*s, g*s, b*s, s*bicep_scale); time.sleep(hold)
    off(card)

def estop_color(card, seconds=2.0):
    set_leds(card, 1.0, 0.0, 0.0, 1.0)  # everything red
    time.sleep(seconds)
    off(card)

def rainbow(card, period_s=6.0, total_s=20, brightness=1.0, bicep_red=0.0):
    """HSV hue sweep with brightness cap (0..1)."""
    bcap = _clamp01(brightness)
    dt = 1/50.0
    t0 = time.monotonic()
    next_t = time.monotonic()
    while time.monotonic() - t0 < total_s:
        h = ((time.monotonic() - t0) % period_s) / period_s
        i = int(h * 6) % 6
        f = h * 6 - int(h * 6)
        p = 0.0
        q = 1.0 - f
        t = f
        if   i == 0: rr,gg,bb = 1.0, t,   p
        elif i == 1: rr,gg,bb = q,   1.0, p
        elif i == 2: rr,gg,bb = p,   1.0, t
        elif i == 3: rr,gg,bb = p,   q,   1.0
        elif i == 4: rr,gg,bb = t,   p,   1.0
        else:        rr,gg,bb = 1.0, p,   q
        set_leds(card, rr*bcap, gg*bcap, bb*bcap, bicep_red*bcap)
        next_t += dt
        _sleep_until(next_t)
    off(card)

    def leds_off(card):              off(card)
def led255(card, r, g, b, brightness=1.0):     set_leds255(card, r, g, b, 0, brightness)
def white(card):                  set_leds255(card, 255,255,255, 0)
def red_all(card):                set_leds255(card, 255,0,0, 255)   # base + bicep
def blue(card):                   set_leds255(card, 0,0,255, 0)
def green(card):                  set_leds255(card, 0,255,0, 0)
def cyan(card):                   set_leds255(card, 0,200,200, 0)
def magenta(card):                set_leds255(card, 180,0,255, 0)
def amber(card):                  set_leds255(card, 255,180,0, 0)
def dim_gray(card):               set_leds255(card, 18,18,18, 0)

# Pulses with explicit base/bicep control
def pulse_base(card, r, g, b, total_s=1.2, steps=30):
    pulse(card, r, g, b, total_s, steps, bicep_red=0.0)

def pulse_bicep(card, total_s=1.2, steps=30):
    pulse(card, 0.0, 0.0, 0.0, total_s, steps, bicep_red=1.0)

def pulse_both(card, r, g, b, total_s=1.2, steps=30):
    pulse(card, r, g, b, total_s, steps, bicep_red=1.0)

# ------------------------------------------------------------------------------------
# DEMOS (kept short; call them to SEE effects)
# ------------------------------------------------------------------------------------

def demo_full_colors(card, hold=0.8):
    set_leds(card, 0,0,0,0); time.sleep(hold)
    set_leds(card, 1,1,1,0); time.sleep(hold)   # base white
    set_leds(card, 1,0,0,0); time.sleep(hold)   # base red
    set_leds(card, 0,0,0,1); time.sleep(hold)   # bicep red
    set_leds(card, 1,0,0,1); time.sleep(hold)   # both red
    set_leds(card, 0,0.47,1,0); time.sleep(hold)
    set_leds(card, 0,1,0,0.4); time.sleep(hold)
    set_leds(card, 0,0.78,0.78,0); time.sleep(hold)
    set_leds(card, 0.71,0,1,0); time.sleep(hold)
    set_leds(card, 1,0.71,0,0); time.sleep(hold)
    off(card)

def demo_pulses(card):
    pulse_base(card, 0,1,0, 1.0)           # base green pulse
    pulse_bicep(card, 1.0)                  # bicep red pulse
    pulse_both(card, 0,0.47,1.0, 1.0)       # blue + bicep together

def demo_all(card):
    off(card); time.sleep(0.3)
    pulse(card, 0,1,0, 1.2, 50)                       # smooth success pulse
    blink(card, 0,0.47,1.0, 0.3, 0.7, 3.0)            # blink blue
    breathe(card, 0,0.78,0.78, 2.0, 3.0)              # breathe cyan
    strobe(card, 1,0,0, 60, 60, 10, bicep_red=1.0)   # red strobe both
    ramp(card, 0,0.47,1.0, 0,1,0, 1.5, 40, 0.0, 1.0)  # blue->green with bicep
    brightness_sweep(card, 1.0,0.71,0.0, (0.25,0.5,0.75,1.0), 0.4, bicep_scale=0.5)
    rainbow(card, 6.0, 4.0, 1.0, bicep_red=0.0)
    color_array(card, [(1,0,0),(0,1,0),(0,0,1),(1,1,1)], 0.4)
    variant_color(card, (0,0.47,1.0), (0.25,0.5,0.75,1.0), 0.4, bicep_scale=0.0)
    estop_color(card, 1.0)


# =====================================================================
# Recorded actions implement  = Limp mode with python using a console

def actions(card):
    k = 0.7483258928571428
    lis=[[ [-0.9321208972189496, 0.5700130260359502, 0.1051033439662521, 0.002301533079553053, 0.0] , 1  ],
[ [-0.9321208972189496, 0.5715473814223189, 0.10356898857988339, 0.002301533079553053, 0.0] , 1.5  ],
[ [-0.9321208972189496, 0.5715473814223189, 0.10356898857988339, 0.002301533079553053, 0.0] , 2  ],
[ [-0.9321208972189496, 0.515473814223189, 0.10356898857988339, 0.002301533079553053, 0.7483258928571428] , 2  ],
[ [-0.9336552526053183, 0.49176090133114947, 0.04372912851150623, 0.002301533079553053, 0.7483258928571428] , 1  ],
[ [-0.15420271633004834, 0.49176090133114947, -0.03145428542055706, 0.000767177693184351, 0.7483258928571428] , 1  ],
[ [0.46414250437651416, 0.8385252186504624, -0.22785177487574337, 0.000767177693184351, 0.7483258928571428] , 2  ],
[ [0.46414250437651416, 0.958767157190598, -0.31531003189875584, 0.002301533079553053, 0.7483258928571428] , 2  ],
[ [0.4472645951264589, 0.6881583907863358, -0.3720811811943956, 0.000767177693184351, 0.0] , 2  ],
[ [0.08208801317072245, 0.14959965017094268, 0.03759170696603187, 0.002301533079553053, 0.0] , 1  ],
[ [-0.9321208972189496, 0.39509651198992524, 0.1051033439662521, 0.000767177693184351, 0.0] , 1  ],
[ [-0.9321208972189496, 0.6973645231045476, 0.04219477312513753, 0.000767177693184351, 0.0] , 2  ],
[ [-0.9321208972189496, 0.6912271015590727, 0.08055365778435375, 0.002301533079553053, k] , 2],
[ [-0.9045025002643139, 0.6237154645588525, -0.05753832698882411, 0.000767177693184351, k] , 1  ],
[ [0.005370243852290457, 0.3674781150352895, 0.026851219261451398, 0.000767177693184351, k] , 2  ],
[ [0.46414250437651416, 0.8530749048323612, -0.2963634118759636, -0.000767177693184351, k] , 2  ],
[ [0.46414250437651416, 0.8530749048323612, -0.2963634118759636, -0.000767177693184351, 0.0] , 2  ],
[ [0.46414250437651416, 0.8530749048323612, -0.2963634118759636, 0.000767177693184351, 0.0005022321428571428] , 1  ],
[ [0.4058369996945057, 0.7280516308319203, -0.26467630414859045, 0.000767177693184351, 0.0] , 1  ],
[ [0.03298864080692576, -0.19563031176200152, 0.4365241074218784, 0.000767177693184351, 0.0] , 1  ],
[ [-0.883021524855153, 0.6666774153771748, 0.04833219467061234, 0.000767177693184351, 0.0] , 1  ],
[ [-0.9321208972189496, 0.8078381109230897, 0.011507665397764821, 0.002301533079553053, 0] , 2  ],
[ [-0.9321208972189496, 0.7878914909002974, 0.045263483897874934, 0.000767177693184351, k] , 2  ],
[ [-0.6436620845816452, 0.4165774873990862, 0.15420271633004834, 0.000767177693184351, k] , 1  ],
[ [0.10203463319351469, 0.1818211132846841, 0.15573707171641704, 0.000767177693184351, k] , 1  ],
[ [0.46414250437651416, 0.769982508547125, -0.26538613026211163, 0.000767177693184351, k] , 1  ],
[ [0.46414250437651416, 0.7659982508547125, -0.2638613026211163, 0.002301533079553053, k] , 2  ],
[ [0.46414250437651416, 0.26467630414859045, 0.008438954625027417, 0.000767177693184351, 0.0] , 2  ],]
    for pack in lis:
        pln,t=pack
        y,s,e,w,g=pln
        plan = {
        "yaw": {"rad": y, "delay": 0},
        "shoulder": {"rad": s, "delay": 0},
        "elbow": {"rad": e, "delay": 0},
        "wrist": {"rad": w, "delay": 0},
        "gripper": {"rad": g, "delay": 0}}
        move_with_plan(card, plan)
        time.sleep(t)

# def looper(card,c):
#     for x in range(c):
#         elbow(card,.5,2)
#         elbow(card,-.5,2)


# def zero_exept_gripper(card,delay=0):
#     plan = {
#     "shoulder": {"rad": 0.0, "delay": 0},
#     "wrist": {"rad": 0.0, "delay": 0}}
#     move_with_plan(card, plan)
#     time.sleep(delay)

    
# def wrist_shake(card,delay=0):
#     plan = {
#     "yaw": {"rad": 0, "delay": 0},
#     "shoulder": {"rad": 0, "delay": 0},
#     "elbow": {"rad": 0, "delay": 0},
#     "wrist": {"rad": 0.5, "delay": 1},
#     "wrist": {"rad": -0.5, "delay": 1},
#     "wrist": {"rad": 0, "delay": 1}}
#     move_with_plan(card, plan)
#     time.sleep(delay)

# def gripper_close(card,delay=0):
#     plan = {
#     "gripper": {"rad": 1, "delay": 1}}
#     move_with_plan(card, plan)
#     time.sleep(delay)
# def gripper_open(card,delay=0):
#     plan = {
#     "gripper": {"rad": 0, "delay": 1}}
#     move_with_plan(card, plan)
#     time.sleep(delay)
# def scanning_position(card,delay=0):
#     plan = {
#     "yaw": {"rad": 0, "delay": 0},
#     "shoulder": {"rad": -0.44, "delay": 0},
#     "elbow": {"rad": 1.165, "delay": 0},
#     "wrist": {"rad": 0.0, "delay": 0},
#     "gripper": {"rad": 0, "delay": 0}}
#     move_with_plan(card, plan)
#     time.sleep(delay)
# def scanning_yaw_left(card,delay=0):
#     plan = {
#     "yaw": {"rad": 2, "delay": 0}}
#     move_with_plan(card, plan)
#     time.sleep(delay)
# def scanning_yaw_right(card,delay=0):
#     plan = {
#     "yaw": {"rad": -2, "delay": 0}}
#     move_with_plan(card, plan)
#     time.sleep(delay)
# def scanning_yaw_zero(card,delay=0):
#     plan = {
#     "yaw": {"rad": 0, "delay": 0}}
#     move_with_plan(card, plan)
#     time.sleep(delay)


# def pick_bottle_pos(card,delay=0):
#     plan = {
#     "yaw": {"rad": 0.564, "delay": 0},
#     "shoulder": {"rad":0.738, "delay": 0},
#     "elbow": {"rad": 0.221, "delay": 0},
#     "wrist": {"rad": 0.0, "delay": 0},
#     "gripper": {"rad": 0, "delay": 0}}
#     move_with_plan(card, plan)
#     time.sleep(delay)
    
# def place_bottle_pos(card,delay=0):
#     plan = {
#     "yaw": {"rad": 0, "delay": 2},
#     "shoulder": {"rad": 0.80, "delay": 0},
#     "elbow": {"rad": -0.062, "delay": 0},
#     "wrist": {"rad": 0.0, "delay": 0}}
#     move_with_plan(card, plan)
#     time.sleep(delay)
# def colormix(card):
#     for x in np.arange(0,1.1,.05):
#         color(card,round(x,2))
#         if x==1:
#             break
#         time.sleep(.2)
    


    

    