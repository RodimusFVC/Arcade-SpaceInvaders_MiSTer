#!/usr/bin/env python3
"""Generate MRAs for the Space Invaders (Midway / Taito 8080) core straight from MAME mw8080bw.cpp / 8080bw.cpp.

Region placement matches rtl/boards/mw8080/mw8080_board.sv; images are copied as dumped.
DIP switches and the input map come from the set's MAME INPUT_PORTS.

Release layout: a parent set (MAME parent 0) goes to <releases>/<Title>.mra with the
trailing parentheses dropped; a clone goes to
<releases>/_alternatives/_<Parent Title>/<Full Title>.mra. These carry no artwork. A set with MAME artwork also gets
the same tree under <releases>/_artwork/ with the artwork block (same file name: shares .nvm / .dip with the plain one).

Usage:
    gen_mra.py <driver.cpp[,driver.cpp...]> <releases_dir> [set ...]      (no sets: every supported set)
"""
import copy
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dsnd_boards                                  # noqa: E402  discrete sound engine programs (MRA index 5)
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "RodimusCoresMaster_MiSTer" / "tools"))
import mra_tidy                                     # noqa: E402  fleet MRA comment format

MAME_VERSION = "0289"
RBF = "SpaceInvaders"
MAME_DIR = Path("/Work/Projects/ZZZ_Obsidian_FPGA/FPGA-Brain/Projects/Mame_Source/src/mame/midw8080")   # vault link to the MAME tree
HISCORE_DAT = Path("/CybertronMD/Mame/plugins/hiscore/hiscore.dat")   # current file (user, 2026-09-27)

# ---------------------------------------------------------------- boards

# (driver, machine config, init) -> board variant (rtl/boards/mw8080/mw8080_board.sv)
SUPPORTED = {
    ("mw8080bw.cpp", "invaders", "empty_init"): 0,     # Midway Space Invaders board
    ("8080bw.cpp", "invaders", "empty_init"): 0,       # Taito / bootleg sets on the same board
    ("8080bw.cpp", "cosmicmo", "empty_init"): 0,       # invaders board (cocktail flip gated by a DIP)
    ("8080bw.cpp", "cosmicbat", "empty_init"): 0,      # invaders board, 20 MHz / 10 CPU
    ("8080bw.cpp", "invnomb", "empty_init"): 1,        # no shifter: port 3 reads open (MAME unmapped = 0)
    ("8080bw.cpp", "invasion", "empty_init"): 2,       # no shifter: port 3 reads IN3
    ("8080bw.cpp", "spcewars", "empty_init"): 3,       # Sanritsu: port 3 bit 4 = 1-bit tune speaker, no watchdog
    ("8080bw.cpp", "yosakdon", "empty_init"): 4,       # no shifter, inputs on ports 1-2, own sound bits
    ("8080bw.cpp", "darthvdr", "empty_init"): 5,       # ROM 0-17FF, work RAM 1800, VRAM 4000, vblank RST 7
    ("8080bw.cpp", "attackfc", "init_attackfc"): 6,    # shifter on ports 3 / 7, no sound in MAME, no watchdog
    ("8080bw.cpp", "attackfcu", "empty_init"): 6,
    ("8080bw.cpp", "vortex", "init_vortex"): 7,        # I/O A1 inverted, ROM A0/A3/A9 scrambled, colour per column
    ("8080bw.cpp", "spacecom", "init_spacecom"): 8,    # ports 41 / 42 / 44, 256-pixel picture
    ("8080bw.cpp", "invmulti", "init_invmulti"): 9,    # 128K scrambled ROM in 8 banks, 93C46 EEPROM at 6000
    ("8080bw.cpp", "shuttlei", "empty_init"): 10,      # 256 x 192 MSB-first video at 2000, ports FD-FF
    ("8080bw.cpp", "claybust", "empty_init"): 11,      # light gun: position latch on ports 2 / 6, no sound
}

# Family 3 (Taito colour boards and relatives): machine config -> (board variant, colour mode, colour flags,
# sound map, board flags) = MRA index 1 bytes 0 / 12 / 13 / 14 / 15 (rtl/boards/mw8080/mw8080_board.sv)
#   colour mode: 0 none, 1 colour PROM, 2 colour RAM (C000, per 4 rows), 3 schaser, 4 polaris, 5 rollingc, 6 cosmo
#   colour flags: [2:0] background pen, [3] inverted colour RAM, [4] RGB palette (else RBG), [5] port 3 bit 2 =
#     screen red, [7:6] PROM half: 0 first, 1 port 5 bit 5, 2 inverted port 5 bit 5, 3 port 5 bit 6
#   sound map: 0 invaders board bits, 1 silent, 2 ballbomb, 3 indianbt, 4 indianbtbr, 5 schasercv, 6 rollingc,
#     7 lrescue (invaders board slots, port 5 bit 3 = tune speaker), 8 spcewarla, 10 invrvnge (M6802 + AY-3-8910;
#     its audiocpu ROMs at index 0 0x8000 (C000) / 0xA000 (E000), AUDIOCPU_REGIONS)
#   board flags: [0] no watchdog, [5] port 5 bit 4 = screen red (invrvnge)
FAMILY3 = {
    "invadpt2":   (0, 1, 0x60, 0, 0),
    "spacerng":   (0, 1, 0x20, 0, 0),
    "starw1":     (12, 1, 0x60, 0, 0),
    "spcewarla":  (13, 1, 0x40, 8, 0),
    "astropal":   (2, 0, 0x00, 0, 0),
    "lrescue":    (0, 1, 0x20, 7, 1),
    "lrescuem2":  (1, 1, 0x20, 7, 1),
    "escmars":    (0, 0, 0x00, 7, 1),
    "ozmawars":   (1, 1, 0x60, 0, 0),        # sound bits = invaders board (Taito PV values); port 4 stage loops not modelled
    "ballbomb":   (0, 1, 0x22, 2, 1),
    "polaris":    (14, 4, 0x00, 1, 0),
    "schaser":    (0, 3, 0x00, 1, 0),
    "schasercv":  (16, 2, 0x02, 5, 1),
    "crashrd":    (0, 3, 0x00, 1, 0),
    "steelwkr":   (0, 1, 0x60, 0, 1),        # own dsnd program "8080bw:steelwkr" (tools/dsnd_steelwkr.py), not invaders:taito
    "indianbt":   (15, 1, 0x10, 3, 0),
    "indianbtbr": (0, 1, 0x10, 4, 0),
    "lupin3":     (0, 1, 0xD0, 1, 0),
    "lupin3a":    (0, 2, 0x08, 1, 0),
    "cosmo":      (1, 6, 0x00, 0, 0),
    "rollingc":   (2, 5, 0x00, 6, 1),
    "mraker":     (2, 5, 0x00, 1, 1),
    "cane":       (18, 0, 0x00, 1, 0),
    "orbite":     (19, 2, 0x10, 1, 0),
    "invrvnge":   (0, 1, 0x00, 10, 0x20),    # Zenitone: port 5 bit 4 screen red; sound board M6802 + AY-3-8910
    "sflush":     (21, 3, 0x00, 1, 0x01),    # MC6800 main CPU, colour RAM at A000, pen 0 blue; MAME: no sound
}
for _m, _c in FAMILY3.items():
    SUPPORTED[("8080bw.cpp", _m, "empty_init")] = _c[0]
SUPPORTED[("8080bw.cpp", "invrvnge", "init_invrvnge")] = 0      # init only decrypts the sound CPU ROM


# family 3 machines whose sound CPU ROM loads into index 0 (shared ROM block rom0 port A, Arcade-SpaceInvaders.sv)
AUDIOCPU_REGIONS = {"invrvnge": (-0x4000, 0x10000)}       # C000 -> 0x8000, E000 -> 0xA000


def family3(g):
    return FAMILY3.get(g["machine"]) if g["drv"] == "8080bw.cpp" else None


# Family 4 (Midway one-offs, mw8080bw.cpp): board variant 20 = table-driven I/O (rtl/boards/mw8080/mw8080_board.sv).
#   rd: source per port A2-A0 (index 1 bytes 48-55): 0 open (0), 1-4 IN0-IN3, 5 shifter, 6 shifter bit-reversed,
#       7 shifter inverted, 8 reversible shifter (count bit 3 selects reversed)
#   wr: target bits per port A2-A0 (bytes 56-63): [0] shift count, [1] shift data, [2] watchdog, [3]-[6] sound latch
#       1-4, [7] reversible shift count
#   wd: 0 255 frames, 1 555 2.97 s, 2 555 1.1 s, 3 none; a3: ports 8-15 ignored (A3 decoded); col: colour mode
#   (7 = phantom2 clouds, 8 = spcenctr trench + its I/O decode); snd: sound map (1 silent, 9 two invaders boards,
#   stereo); sel: controller-select line (index 1 byte 296: 0x80 | latch 0-3 << 4 | bit, 0 = latch 1 bit 1);
#   xh: show the gun crosshair; vch: analog channel for POSITIONAL_V (default the Btn 2 / 3 aim)
WC, WD, WW, S1, S2, S3, S4, RC = 1, 2, 4, 8, 16, 32, 64, 128
def _and3(a0):                                   # gunfight / tornbase: A0 sound, A1 count, A2 data (AND gates)
    return [(a0 if p & 1 else 0) | (WC if p & 2 else 0) | (WD if p & 4 else 0) for p in range(8)]
FAMILY4 = {
    "invad2ct": dict(rd=[1, 2, 3, 5] * 2, wr=[0, S3, WC, S1, WD, S2, WW, S4], wd=0, snd=9),
    "maze":     dict(rd=[1, 2, 0, 0] * 2, wr=[0, 0, WW, WW] * 2, wd=1, snd=1),
    "checkmat": dict(rd=[1, 2, 3, 4] * 2, wr=[0, S1, WW, S1 | WW] * 2, wd=1, snd=1),
    "tornbase": dict(rd=[1, 2, 3, 5] * 2, wr=_and3(S1), wd=3, snd=1),
    "dplay":    dict(rd=[1, 2, 3, 5] * 2, wr=[0, WC, WD, S1, WW, S2, S3, 0], wd=0, snd=1),
    "phantom2": dict(rd=[6, 1, 2, 5] * 2, wr=[0, WC, WD, 0, WW, S1, S2, 0], wd=0, snd=1, col=7),
    # batch B: analog / positional controls (index 1 bytes 200+, rtl in Arcade-SpaceInvaders.sv)
    "gunfight": dict(rd=[1, 2, 3, 5] * 2, wr=_and3(S1), wd=3, snd=1),
    "boothill": dict(rd=[1, 2, 3, 8] * 2, wr=[0, RC, WD, S1, WW, S2, S3, 0], wd=1, snd=1),
    "dogpatch": dict(rd=[1, 2, 3, 5] * 2, wr=[0, WC, WD, S1, WW, S2, S3, 0], wd=0, snd=1),
    "seawolf":  dict(rd=[6, 1, 2, 5] * 2, wr=[0, 0, 0, WD, WC, S1, 0, 0], wd=3, snd=1),
    "clowns":   dict(rd=[1, 2, 3, 5] * 2, wr=[0, WC, WD, S1, WW, S2, S3, S4], wd=0, snd=1),
    "spacwalk": dict(rd=[1, 2, 3, 5, 0, 0, 0, 0], wr=[0, WC, WD, S1, WW, S2, S3, S4], wd=0, snd=1),
    "blueshrk": dict(rd=[6, 1, 2, 5] * 2, wr=[0, WC, WD, S1, WW, 0, 0, 0], wd=0, snd=1),
    "zzzap":    dict(rd=[1, 2, 3, 5] * 2, wr=[0, 0, S1, WD, WC, S2, 0, WW], wd=2, snd=1),
    "lagunar":  dict(rd=[1, 2, 3, 5] * 2, wr=[0, 0, S1, WD, WC, S2, 0, WW], wd=2, snd=1),
    "m4":       dict(rd=[1, 2, 3, 8] * 2, wr=[0, RC, WD, S1, WW, S2, 0, 0], wd=0, snd=1),
    "gmissile": dict(rd=[1, 2, 3, 8] * 2, wr=[0, RC, WD, S1, WW, S2, 0, S4], wd=0, snd=1),
    # batch C: gun / trackball / trench
    "desertgu": dict(rd=[6, 1, 2, 5] * 2, wr=[0, WC, WD, S1, WW, S2, S3, S4], wd=0, snd=1, sel=0xB3, xh=1),
    "shuffle":  dict(rd=[0, 5, 1, 6, 2, 3, 4, 0], wr=[0, WC, WD, 0, WW, S1, S2, 0], wd=0, snd=1),
    "bowler":   dict(rd=[0, 7, 1, 6, 2, 3, 4, 0], wr=[0, WC, WD, 0, WW, S1, S2, 0], wd=0, snd=1, a3=1),
    "spcenctr": dict(rd=[1, 2, 3, 0] * 2, wr=[0, 0, WW, 0, 0, 0, 0, 0], wd=0, snd=1, col=8, vch=6),
}
for _m in FAMILY4:
    SUPPORTED[("mw8080bw.cpp", _m, "empty_init")] = 20


# Zaccaria 1B1120 (zaccaria/zac1b1120.cpp): its own board (rtl/boards/zac1b1120/zac1b1120_board.sv), variant 32 / 33 (Dodgem)
SUPPORTED[("zac1b1120.cpp", "tinvader", "empty_init")] = 32
SUPPORTED[("zac1b1120.cpp", "dodgem", "empty_init")] = 33


def family4(g):
    return FAMILY4.get(g["machine"]) if g["drv"] == "mw8080bw.cpp" else None

# ioctl index 0: maincpu 0x0000-0x7FFF (the board keeps 0000-1FFF and 4000-5FFF); invmulti: the raw 128K user1 dump
REGIONS = {"maincpu": (0x0000, 0x8000),
           "maincpu_nibhi": (0x10000, 0x8000)}                  # ROM_SHIFT_NIBBLE_HI chips (spaceattbp)
VARIANT_REGIONS = {9: {"user1": (0x0000, 0x20000)},
                   21: {"maincpu": (-0xC000, 0x10000)},                         # sflush: C000-FFFF at 0
                   32: {"maincpu": (0x0000, 0x2000), "gfx1": (0x2000, 0x400)},   # zac1b1120: program, characters
                   33: {"maincpu": (0x0000, 0x2000), "gfx1": (0x2000, 0x400)}}
INDEX0_TEXT = {9: "raw 128K user1 dump (banked and unscrambled on the read path)"}
IGNORED_REGIONS = {"plds", "unknown", "unk"}
BOARD_IGNORED = {0: {"proms"}, 1: {"user1"}, 10: {"proms"}, 32: {"proms"}, 33: {"proms"}}  # zac: 2621 sync PROM   # dumps the MAME config never reads (invadernc, spacmiss, shuttlei)
RAM_WINDOWS = [(0x2000, 0x4000), (0x6000, 0x8000)]      # CPU reads RAM here; ROM bytes loaded into it are dead (jspecter)
NAME_OVERRIDE = {"invaders": "Space Invaders"}

F_VERT, F_ROT90 = 0x10, 0x80
S_TAITO = 0x01                                          # index 1 byte 2: Taito L-shaped sound board
TAITO_SOUND_DRIVERS = {"8080bw.cpp"}                   # Taito SV/TV sets and their bootlegs; mw8080bw.cpp = Midway
# index 1 byte 2 = sound board values (the invaders_sound board number): 0 Midway, 1 Taito L-shaped, 2 invad2ct board 1,
# 4 Taito PV, 5 Taito CV. Per 8080bw.cpp machine config, then per set (tools/snd_consts.py RTL_BOARDS).
SND_BOARD_MACHINE = {"invadpt2": 4, "lrescue": 4, "lrescuem2": 4, "escmars": 4, "ozmawars": 4}
SND_BOARD_SET = {"sicv": 5, "sicv1": 5,                 # CV board (CVR00002)
                 "invaddlx": 2}                         # Deluxe: A082-90700-A000 = invad2ct board 1, mono


def snd_board(g):
    if g["drv"] not in TAITO_SOUND_DRIVERS:
        return 0
    return SND_BOARD_SET.get(g["name"], SND_BOARD_MACHINE.get(g["machine"], S_TAITO))


S_DS_BOARD = 0x08                                       # index 1 byte 2 bit 3: the dsnd program is the invaders board
INVADERS_BOARD_KEYS = {S_TAITO: "invaders:taito", 4: "invaders:pv", 5: "invaders:cv", 2: "invaders:b1"}
INVADERS_PROGRAMS = {"invaders", "invad2ct"} | set(INVADERS_BOARD_KEYS.values())   # -> engine latches 1 / 2 = board p1 / p2, + tune


def invaders_board_key(cfg):
    """dsnd program for a set whose sound is an invaders_sound board (index 1 byte 2 = board value; A/B 2026-11-02),
    except sound map 10 (index 1 byte 14: invrvnge, its own sound CPU). Midway board 0 goes by machine ("invaders")
    since board 0 is also every mw8080bw one-off. S_DS_BOARD makes the engine read the board's p1 / p2 after the
    per-set remaps (rtl/boards/mw8080/mw8080_board.sv sp1 / sp2) and mixes the tune speaker after it."""
    return None if cfg[14] == 10 else INVADERS_BOARD_KEYS.get(cfg[2])


def dsnd_key(g):
    """Engine program key (tools/dsnd_boards.py BOARDS): mw8080bw.cpp machine name, 8080bw.cpp "8080bw:<machine>",
    zac1b1120.cpp "zac1b1120:<machine>"."""
    return (g["machine"] if g["drv"] == "mw8080bw.cpp" else f'8080bw:{g["machine"]}' if g["drv"] == "8080bw.cpp"
            else f'zac1b1120:{g["machine"]}' if g["drv"] == "zac1b1120.cpp" else None)

# port order on the board: DIP bytes 0-3 and input map bytes 16-47
PORTS = ["IN0", "IN1", "IN2", "IN3"]
PORT_TAGS = {"yosakdon": [None, "IN0", "IN1", None],   # input port tags at board ports 0-3, per machine config
             "darthvdr": ["P1", "P2", None, None],
             "attackfc": ["IN0", None, None, None],
             "attackfcu": [None, "IN0", None, None],
             "spacecom": [None, "IN0", "IN1", "IN2"],
             "shuttlei": [None, "P2", "DSW", "INPUTS"],
             "claybust": [None, "IN1", None, None],       # IN1 bits 0-1 (gun on, trigger) come from the board
             "mraker": [None, "IN0", "IN1", "IN2"],
             "cane": [None, "IN1", None, None],
             "tinvader": ["1E80", "1E81", "1E82", "1E85"],   # zac1b1120 memory-mapped ports
             "dodgem": ["1E80", "1E81", "1E82", "1E85"],
             "starw1": [None, "IN1", "IN2", None],
             "sflush": ["IN0", "PADDLE", "IN2", None]}       # 800B / 8008 / 800A   # ports FC-FF: P2 (read on the cocktail flip), FE DSW, FF   # ports 41 / 42 / 44: board slots 1-3
LINE_BASE = 40      # control ids 40-47 = DIP byte 3 bits: MAME fake-port DIPs read through a custom handler
SEL_BASE = 56       # control ids 56-59 = DIP byte 4 bits 0-3 when the select line is high, else DIP byte 3's
CTL_VBLANK = 36     # control id 36 = VBLANK (spacecom IN2 bit 0)
ROM_DECODE = {"init_attackfc": 0x01,                   # index 1 byte 3: [0] A8/A9 swapped, [1] vortex A0/A3/A9 XOR
              "init_vortex": 0x02}
NIBBLE_SETS = {"spaceattbp"}                            # byte 3 [2]: program = 4-bit bproms, high chip at +0x10000
ROM_PATCH = {"init_spacecom": [(0x10, 0xF5)]}           # MAME: bad dump, "should be push a at RST 10h"

# control ids (Arcade-SpaceInvaders.sv)
CTL = {("JOYSTICK_UP", 1): 1, ("JOYSTICK_DOWN", 1): 2, ("JOYSTICK_LEFT", 1): 3, ("JOYSTICK_RIGHT", 1): 4,
       ("BUTTON1", 1): 5, ("BUTTON2", 1): 6, ("BUTTON3", 1): 7, ("BUTTON4", 1): 8,
       ("JOYSTICK_UP", 2): 9, ("JOYSTICK_DOWN", 2): 10, ("JOYSTICK_LEFT", 2): 11, ("JOYSTICK_RIGHT", 2): 12,
       ("BUTTON1", 2): 13, ("BUTTON2", 2): 14, ("BUTTON3", 2): 15, ("BUTTON4", 2): 16,
       ("BUTTON5", 1): 32, ("BUTTON6", 1): 33, ("BUTTON5", 2): 34, ("BUTTON6", 2): 35,
       ("COIN1", 0): 17, ("COIN2", 0): 18, ("START1", 0): 19, ("START2", 0): 20,
       ("TILT", 0): 21, ("SERVICE1", 0): 22, ("SERVICE", 0): 22, ("SERVICE2", 0): 22, ("COIN3", 0): 23,
       ("MEMORY_RESET", 0): 22,                          # operator "Name Reset" (invaddlx): service key
       ("JOYSTICK_UP", 3): 64, ("JOYSTICK_DOWN", 3): 65, ("JOYSTICK_LEFT", 3): 66, ("JOYSTICK_RIGHT", 3): 67,
       ("BUTTON1", 3): 68,
       ("JOYSTICK_UP", 4): 69, ("JOYSTICK_DOWN", 4): 70, ("JOYSTICK_LEFT", 4): 71, ("JOYSTICK_RIGHT", 4): 72,
       ("BUTTON1", 4): 73, ("START3", 0): 74, ("START4", 0): 75}
IGNORED_TYPES = {"UNUSED", "UNKNOWN"}
READ_LINE_FIXED = {"cosmicmo_cab_r": 0,                # cabinet type: upright
                   "gun_on_r": 0,                     # claybust: driven by the board
                   "sflush_80_r": 0}                  # sflush IN2 bit 7 (vpos bit 7): driven by the board

# PORT_CUSTOM_MEMBER handlers, upright cabinet: the fake port whose bits the handler returns
CUSTOM = {
    "invaders_in0_control_r": "CONTP1",
    "invaders_in1_control_r": "CONTP1",
    "invaders_in2_control_r": "CONTP1",
    "sicv_in2_control_r": "CONTP1",          # | P2GATE factory DIPs ("leave on" = 0)
    "invadpt2_in1_control_r": "CONTP1",      # upright: P1 | P2, both players share the controls
    "invadpt2_in2_control_r": "CONTP1",
    "invaders_sw6_sw7_r": "SW6SW7",
    "invaders_sw5_r": "SW5",
    "tornbase_hit_left_input_r": "LHIT",
    "tornbase_hit_right_input_r": "RHIT",
    "tornbase_pitch_left_input_r": "LPITCH",     # upright: both sides read the left pitch port (MAME)
    "tornbase_pitch_right_input_r": "LPITCH",
    "dplay_pitch_left_input_r": "LPITCH",
    "dplay_pitch_right_input_r": "LPITCH",
    "erase_input_r": "ERASESW",                  # seawolf: high-score erase switch (& its DIP, at default on)
    "blueshrk_coin_input_r": "COIN",
}
ANALOG_TYPES = {"PADDLE", "PEDAL", "POSITIONAL", "POSITIONAL_V", "TRACKBALL_X", "TRACKBALL_Y"}
CUSTOM_FIXED = {"tornbase_score_input_r": 0,     # SCORE switch (not used by the software) & its DIP
                "bg_collision_r": 0}             # zac1b1120 1E80 bit 7: driven by the board

REGION_WORDS = [("US", "US"), ("Japan", "Japan"), ("Spanish", "Spain"), ("Italian", "Italy"), ("French", "France"),
                ("Brazil", "Brazil"), ("Argentina", "Argentina"), ("Greek", "Greece"), ("Hungarian", "Hungary")]

# ---------------------------------------------------------------- parsing

GAME_RE = re.compile(r'^\s*(?:/\*[^*]*\*/)?\s*GAMEL?\(\s*([\w?]+),\s*(\w+),\s*(\w+),\s*(\w+),\s*(\w+),\s*\w+,\s*(\w+),'
                     r'\s*(ROT\d+),\s*"([^"]*)"\s*,\s*"([^"]*)"\s*,\s*([^)]*)\)', re.M)
LOAD_RE = re.compile(r'ROM_LOAD\(\s*"([^"]+)"\s*,\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+),\s*(?:BAD_DUMP\s+)?CRC\(([0-9a-fA-F]+)\)')
LOADX_RE = re.compile(r'ROMX_LOAD\(\s*"([^"]+)"\s*,\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+),\s*CRC\(([0-9a-fA-F]+)\).*\)\s*,\s*([^)]*)\)')
CONT_RE = re.compile(r'ROM_CONTINUE\(\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+)\s*\)')
RELOAD_RE = re.compile(r'ROM_RELOAD\(\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+)\s*\)')
FILL_RE = re.compile(r'ROM_FILL\(\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+)\s*\)')
REGION_RE = re.compile(r'ROM_REGION\(\s*(0x[0-9a-fA-F]+),\s*"([^"]+)"')
MACRO_RE = re.compile(r'\b(PORT_\w+|INPUT_PORTS_\w+)\b(\s*\(((?:[^()"]|"[^"]*"|\([^()]*\))*)\))?')
DEFINE_RE = re.compile(r'^#define\s+(\w+)(\((\w+)\))?[ \t]*((?:.*\\\n)*.*)$', re.M)


def header_macros():
    """#define NAME / NAME(arg) bodies from the driver headers (input port macros, port tags)."""
    out = {}
    for h in ("mw8080bw.h", "8080bw.h"):
        for m in DEFINE_RE.finditer((MAME_DIR / h).read_text()):
            out[m.group(1)] = (m.group(3), m.group(4).replace("\\\n", "\n"))
    for c in ("mw8080bw.cpp", "8080bw.cpp"):         # port tags / cabinet values the drivers define locally
        for m in DEFINE_RE.finditer((MAME_DIR / c).read_text()):
            if m.group(1).endswith("_TAG") or "_CAB_TYPE_" in m.group(1):
                out.setdefault(m.group(1), (m.group(3), m.group(4).replace("\\\n", "\n")))
    return out


MACROS = header_macros()


def expand(text):
    """Expand the header macros used inside INPUT_PORTS blocks."""
    for _ in range(4):
        changed = False
        for name, (arg, body) in MACROS.items():
            if arg is None:
                new = re.sub(r'\b%s\b(?!\s*\()' % name, lambda _: body, text)
            else:
                new = re.sub(r'\b%s\(\s*([^()]*?)\s*\)' % name,
                             lambda m: re.sub(r'\b%s\b' % arg, m.group(1), body), text)
            if new != text:
                text, changed = new, True
        if not changed:
            break
    return text


def parse_games(src):
    games = {}
    for m in GAME_RE.finditer(src):
        year, name, parent, machine, inputs, init, rot, manuf, desc, flags = m.groups()
        games[name] = dict(year=year, name=name, parent=None if parent == "0" else parent,
                           machine=machine, inputs=inputs, init=init, rot=rot, manuf=manuf, desc=desc,
                           working="MACHINE_NOT_WORKING" not in flags,
                           layout=(re.search(r'\blayout_(\w+)', flags) or [None, None])[1])
    return games


def parse_roms(src, setname):
    m = re.search(r'ROM_START\(\s*%s\s*\)(.*?)ROM_END' % re.escape(setname), src, re.S)
    if not m:
        raise SystemExit(f"ROM_START({setname}) not found")
    segs, region, rsize, last = [], None, 0, None
    for line in m.group(1).splitlines():
        line = line.split("//")[0]
        if "NO_DUMP" in line:
            continue
        if (r := REGION_RE.search(line)):
            region, rsize, last = r.group(2), int(r.group(1), 16), None
        elif (l := LOAD_RE.search(line)):
            name, off, length, crc = l.group(1), int(l.group(2), 16), int(l.group(3), 16), l.group(4).lower()
            last = dict(name=name, crc=crc, src=0, dst=off, len=length, flen=length, region=region, rsize=rsize)
            segs.append(last)
        elif (x := LOADX_RE.search(line)):
            name, off, length, crc, fl = x.group(1), int(x.group(2), 16), int(x.group(3), 16), x.group(4).lower(), x.group(5)
            nib = {"ROM_NIBBLE | ROM_SHIFT_NIBBLE_HI": "_nibhi", "ROM_NIBBLE | ROM_SHIFT_NIBBLE_LO": ""}
            if fl.strip() not in nib or setname not in NIBBLE_SETS or region != "maincpu":
                raise SystemExit(f"{setname}: unhandled ROMX_LOAD: {line.strip()}")
            last = dict(name=name, crc=crc, src=0, dst=off, len=length, flen=length, region=region + nib[fl.strip()],
                        rsize=rsize)
            segs.append(last)
        elif (c := CONT_RE.search(line)):
            off, length = int(c.group(1), 16), int(c.group(2), 16)
            nxt = dict(last, src=last["src"] + last["len"], dst=off, len=length)
            segs.append(nxt)
            last = nxt
        elif (r := RELOAD_RE.search(line)):
            base = next(s for s in reversed(segs) if s["name"] == last["name"] and s["src"] == 0)
            last = dict(base, dst=int(r.group(1), 16), len=int(r.group(2), 16))
            segs.append(last)
        elif (f := FILL_RE.search(line)):
            off, length, val = int(f.group(1), 16), int(f.group(2), 16), int(f.group(3), 16)
            segs.append(dict(name=None, crc=None, fill=val, src=0, dst=off, len=length, region=region, rsize=rsize))
            last = None
        elif any(k in line for k in ("ROM_LOAD", "ROMX_LOAD", "ROM_COPY", "ROM_FILL", "ROM_RELOAD", "ROM_CONTINUE")):
            raise SystemExit(f"{setname}: unhandled ROM statement: {line.strip()}")
    return segs


def num(x):
    """MAME numeric argument, possibly a parenthesised macro value: '(1)' -> 1."""
    return int(x.strip().strip("()").strip(), 0)


def def_str(s):
    s = s.strip()
    m = re.fullmatch(r'DEF_STR\(\s*(\w+)\s*\)', s)
    if not m:
        return s.strip('"')
    w = m.group(1)
    c = re.fullmatch(r'(\d+)C_(\d+)C', w)
    if c:
        return f"{c.group(1)}C/{c.group(2)}C"
    return w.replace("_", " ")


def idle_level(arg, mask):
    """Released level from an IP_ACTIVE_LOW / IP_ACTIVE_HIGH keyword or a numeric default."""
    if arg == "IP_ACTIVE_LOW":
        return mask
    if arg == "IP_ACTIVE_HIGH":
        return 0
    return int(arg, 0) & mask


def split_args(a):
    out, depth, cur, q = [], 0, "", False
    for ch in a:
        if ch == '"':
            q = not q
        if not q and ch == "(":
            depth += 1
        elif not q and ch == ")":
            depth -= 1
        if ch == "," and depth == 0 and not q:
            out.append(cur.strip())
            cur = ""
        else:
            cur += ch
    if cur.strip():
        out.append(cur.strip())
    return out


def parse_inputs(src):
    """INPUT_PORTS name -> {tag: [field]}; field = dict(mask, kind, default, type, player, name, settings)."""
    blocks = {m.group(1): expand(m.group(2)) for m in re.finditer(
        r'INPUT_PORTS_START\(\s*(\w+)\s*\)(.*?)INPUT_PORTS_END', src, re.S)}
    cache = {}

    def build(name):
        if name in cache:
            return copy.deepcopy(cache[name])
        ports, cur, fld = {}, None, None
        body = "\n".join(l.split("//")[0] for l in blocks[name].splitlines())
        for m in MACRO_RE.finditer(body):
            mac, args = m.group(1), split_args(m.group(3) or "")
            if mac == "PORT_INCLUDE":
                ports.update(build(args[0]))
            elif mac in ("PORT_START", "PORT_MODIFY"):
                cur = args[0].strip('"()')
                if mac == "PORT_START":
                    ports[cur] = []
                fld = None
            elif mac == "PORT_ADJUSTER":
                fld = dict(mask=0, kind="unused", default=0)   # analogue trimmer (volume), not an input
            elif mac in ("PORT_BIT", "PORT_DIPNAME", "PORT_CONFNAME", "PORT_SERVICE", "PORT_SERVICE_DIPLOC",
                         "PORT_SERVICE_NO_TOGGLE",
                         "PORT_DIPUNUSED", "PORT_DIPUNUSED_DIPLOC", "PORT_DIPUNKNOWN", "PORT_DIPUNKNOWN_DIPLOC"):
                mask = num(args[0])
                ports[cur] = [f for f in ports[cur] if not (f["mask"] & mask)]
                if mac == "PORT_BIT":
                    t = args[2].replace("IPT_", "")
                    fld = dict(mask=mask, kind="unused" if t in IGNORED_TYPES else "input",
                               default=idle_level(args[1], mask), type=t, player=1, name=None, settings=[])
                elif mac in ("PORT_DIPNAME", "PORT_CONFNAME"):
                    fld = dict(mask=mask, kind="dip", default=num(args[1]), name=def_str(args[2]), settings=[])
                elif mac in ("PORT_SERVICE", "PORT_SERVICE_DIPLOC"):
                    off = idle_level(args[1], mask)
                    fld = dict(mask=mask, kind="dip", default=off, name="Service Mode",
                               settings=[(off, "Off", None), (off ^ mask, "On", None)])
                elif mac == "PORT_SERVICE_NO_TOGGLE":
                    fld = dict(mask=mask, kind="input", default=idle_level(args[1], mask), type="SERVICE", player=0,
                               name=None, settings=[])
                else:
                    d = {"IP_ACTIVE_LOW": mask, "IP_ACTIVE_HIGH": 0}.get(args[1])
                    fld = dict(mask=mask, kind="unused", default=num(args[1]) if d is None else d)
                ports[cur].append(fld)
            elif mac in ("PORT_DIPSETTING", "PORT_CONFSETTING"):
                fld["settings"].append((num(args[0]), def_str(args[1]), None))
            elif mac == "PORT_CONDITION":
                cond = (args[0].strip('"'), num(args[1]), args[2], num(args[3]))
                if fld.get("settings"):
                    v, n, _ = fld["settings"][-1]
                    fld["settings"][-1] = (v, n, cond)    # this setting only exists under the condition
                else:
                    fld["cond"] = cond
            elif mac == "PORT_PLAYER":
                fld["player"] = int(args[0])
            elif mac == "PORT_COCKTAIL":
                fld["player"] = 2
            elif mac == "PORT_NAME":
                fld["name"] = args[0].strip('"')
            elif mac == "PORT_READ_LINE_MEMBER":
                fn = re.fullmatch(r'FUNC\(\w+::(\w+)\)', args[0])
                if not fn or fn.group(1) not in READ_LINE_FIXED:
                    raise SystemExit(f"INPUT_PORTS({name}): unhandled read line {args[0]}")
                fld["default"] = READ_LINE_FIXED[fn.group(1)] * fld["mask"]
                fld["custom"] = "fixed"
            elif mac == "PORT_READ_LINE_DEVICE_MEMBER":
                if not (args[0].strip('"') == "screen" and "vblank" in args[1]):
                    raise SystemExit(f"INPUT_PORTS({name}): unhandled device read line {args}")
                fld["custom"] = "vblank"
            elif mac == "PORT_CUSTOM_MEMBER":
                fn = re.fullmatch(r'FUNC\(\w+::(\w+)\)', args[0])
                if not fn:
                    raise SystemExit(f"INPUT_PORTS({name}): unhandled custom {args[0]}")
                fld["custom"] = fn.group(1)
            elif mac == "PORT_MINMAX":
                fld["minmax"] = (num(args[0]), num(args[1]))
            elif mac == "PORT_POSITIONS":
                fld["positions"] = num(args[0])
            elif mac == "PORT_REMAP_TABLE":
                fld["remap"] = args[0].strip()
            elif mac == "PORT_INVERT":
                fld["invert"] = True
            elif mac == "PORT_REVERSE":
                fld["reverse"] = True
            elif mac in ("PORT_DIPLOCATION", "PORT_CODE", "PORT_TOGGLE", "PORT_2WAY", "PORT_4WAY", "PORT_8WAY",
                         "PORT_SENSITIVITY", "PORT_KEYDELTA", "PORT_CHANGED_MEMBER", "PORT_CENTERDELTA",
                         "PORT_CODE_DEC", "PORT_CODE_INC",
                         "PORT_IMPULSE", "PORT_CROSSHAIR"):   # gun axes: the core's crosshair
                pass
            else:
                raise SystemExit(f"INPUT_PORTS({name}): unhandled {mac}")
        cache[name] = ports
        return copy.deepcopy(ports)

    return build


def place(segs, setname, ignored=frozenset(), regions=REGIONS):
    out = []
    for s in clip_ram(segs):
        if s["region"] in IGNORED_REGIONS or s["region"] in ignored:
            continue
        if s["region"] not in regions:
            raise SystemExit(f"{setname}: unmapped region {s['region']}")
        base, size = regions[s["region"]]
        if s["dst"] + s["len"] > size:
            raise SystemExit(f"{setname}: {s['name']} overruns {s['region']}")
        a, e = base + s["dst"], base + s["dst"] + s["len"]
        kept = []
        for o in out:                                  # later loads and fills overwrite earlier bytes
            oe = o["addr"] + o["len"]
            if oe <= a or o["addr"] >= e:
                kept.append(o)
                continue
            if o["addr"] < a:
                kept.append(dict(o, len=a - o["addr"]))
            if oe > e:
                kept.append(dict(o, addr=e, src=o["src"] + e - o["addr"], len=oe - e))
        out = kept + [dict(s, addr=a)]
    out.sort(key=lambda s: s["addr"])
    for a, b in zip(out, out[1:]):
        assert a["addr"] + a["len"] <= b["addr"], f"{setname}: overlap {a['name']} / {b['name']}"
    return out


def clip_ram(segs):
    """Drop the maincpu bytes that fall in the RAM windows."""
    out = []
    for s in segs:
        pieces = [s]
        if s["region"] == "maincpu":
            for lo, hi in RAM_WINDOWS:
                nxt = []
                for p in pieces:
                    a, e = p["dst"], p["dst"] + p["len"]
                    if e <= lo or a >= hi:
                        nxt.append(p)
                        continue
                    if a < lo:
                        nxt.append(dict(p, len=lo - a))
                    if e > hi:
                        nxt.append(dict(p, src=p["src"] + hi - a, dst=hi, len=e - hi))
                pieces = nxt
        out += pieces
    return out


def whole_file(seg, segs):
    """True when this segment is the file's only load (no ROM_CONTINUE pieces)."""
    return (sum(1 for s in segs if s["name"] == seg["name"] and s["crc"] == seg["crc"]) == 1 and seg["src"] == 0
            and seg["len"] == seg["flen"])

# ---------------------------------------------------------------- inputs -> MRA


def contiguous(mask):
    lo = (mask & -mask).bit_length() - 1
    hi = mask.bit_length() - 1
    return lo, hi, mask == ((1 << (hi + 1)) - (1 << lo))


def port_default(fields):
    level = 0xFF
    for f in fields:
        level = (level & ~f["mask"]) | (f["default"] & f["mask"])
    return level


def input_config(g, ports):
    """-> (idle bytes, dip list, input map, P1 button names)."""
    idle, dips, imap, buttons = [], [], [0] * 32, {}
    analog = g.setdefault("analog", [])
    analog.clear()
    lines = []                                         # fake-port DIP bits routed through DIP byte 3
    sel_dips = {3: 0xFF, 4: 0xFF}                      # DIP bytes 3 / 4 switched by the select line

    def holds(cond):
        """PORT_CONDITION under every other DIP at its default (the MRA has no conditional settings)."""
        if cond is None:
            return True
        tag, mask, op, val = cond
        v = port_default(ports[tag]) & mask
        return {"EQUALS": v == val, "NOTEQUALS": v != val}[op]

    def dip(f, byte, lo, hi):
        if not holds(f.get("cond")):
            return
        sets = [(v, n) for v, n, c in f["settings"] if holds(c)]
        vals = [v >> f["lo_src"] for v, _ in sets]
        ids = ",".join(n.replace(",", ";") for _, n in sets)
        bits = f"{byte * 8 + lo}" if lo == hi else f"{byte * 8 + lo},{byte * 8 + hi}"
        seq = vals == list(range(len(vals))) and len(vals) == 1 << (hi - lo + 1)
        dips.append((f["name"], bits, ids, None if seq else ",".join(str(v) for v in vals)))

    def control(f, bit):
        t, pl = f["type"], f["player"]
        key = (t, pl if t.startswith(("JOYSTICK", "BUTTON")) else 0)
        if key not in CTL:
            raise SystemExit(f'{g["name"]}: unmapped input {t} player {pl}')
        imap[bit] = CTL[key]
        if t.startswith("BUTTON") and pl == 1:
            buttons[int(t[6:])] = f["name"] or ("Fire" if t == "BUTTON1" else f"Button {t[6:]}")

    for p, tag in enumerate(PORT_TAGS.get(g["machine"], PORTS)):
        fields = ports.get(tag) if tag else None
        if fields is None:
            idle.append(None)
            continue
        if p == 3 and lines:
            raise SystemExit(f'{g["name"]}: IN3 and fake-port DIPs both need DIP byte 3')
        level = 0xFF
        for f in fields:
            level = (level & ~f["mask"]) | (f["default"] & f["mask"])
            lo, hi, ok = contiguous(f["mask"])
            if f["kind"] == "dip":
                if not ok:
                    raise SystemExit(f'{g["name"]}: non-contiguous DIP {f["name"]} mask {f["mask"]:#x}')
                dip(dict(f, lo_src=lo), p, lo, hi)
            elif f["kind"] == "input" and f["type"] == "CUSTOM" and f.get("custom") in (None, "fixed"):
                continue                               # a fixed level (galxwars protection value, cabinet line)
            elif f["kind"] == "input" and f["type"] == "OTHER":
                if "reset" in (f["name"] or "").lower():
                    control(dict(f, type="MEMORY_RESET", player=0), p * 8 + lo)   # operator name-reset button
                continue                               # spare switches: idle level
            elif f["kind"] == "input" and f["type"] in ANALOG_TYPES:
                analog.append(dict(f, port=p, lo=lo, width=hi - lo + 1))
                continue
            elif f["kind"] == "input" and f["type"] == "CUSTOM" and f.get("custom") == "controller_r":
                src = next(sf for sf in ports["CONTP1"] if sf["type"] == "PADDLE")   # clowns: P1 / P2 paddle by select
                analog.append(dict(src, port=p, lo=lo, width=hi - lo + 1, mux=True))
                continue
            elif f["kind"] == "input" and f["type"] == "CUSTOM" and f.get("custom") == "gun_input_r":
                for sel, src_tag in ((1, "GUNX"), (2, "GUNY")):     # desertgu: gun X / Y by the select line
                    src = next(sf for sf in ports[src_tag] if sf["type"].startswith("LIGHTGUN"))
                    analog.append(dict(src, port=p, lo=lo, width=hi - lo + 1, sel=sel))
                continue
            elif f["kind"] == "input" and f["type"] == "CUSTOM" and f.get("custom") == "dip_sw_0_1_r":
                if lines:
                    raise SystemExit(f'{g["name"]}: switched DIPs and fake-port DIPs both need DIP byte 3')
                for byte, src_tag in ((3, "DIPSW01SET1"), (4, "DIPSW01SET2")):   # set 1 / 2 by the select line
                    for sf in ports[src_tag]:
                        if sf["kind"] != "dip":
                            continue
                        slo, shi, _ = contiguous(sf["mask"])
                        sel_dips[byte] = (sel_dips[byte] & ~sf["mask"]) | (sf["default"] & sf["mask"])
                        dip(dict(sf, lo_src=slo), byte, slo, shi)
                        for b in range(slo, shi + 1):
                            imap[p * 8 + lo + b] = SEL_BASE + b
                continue
            elif f["kind"] == "input" and f["type"] == "CUSTOM" and f.get("custom") in CUSTOM_FIXED:
                level = (level & ~f["mask"]) | (CUSTOM_FIXED[f["custom"]] & f["mask"])
            elif f["kind"] == "input" and f["type"] == "CUSTOM" and f.get("custom") == "game_select_r":
                imap[p * 8 + lo] = CTL[("JOYSTICK_RIGHT", 1)]   # rollingc: bitswap<2>(P1 controls, 1, 2)
                imap[p * 8 + lo + 1] = CTL[("JOYSTICK_LEFT", 1)]
            elif f["kind"] == "input" and f["type"] == "CUSTOM" and f.get("custom") == "vblank":
                imap[p * 8 + lo] = CTL_VBLANK              # the board's VBLANK
            elif f["kind"] == "input" and f["type"] == "CUSTOM":
                src_tag = CUSTOM.get(f.get("custom"))
                if src_tag is None:
                    raise SystemExit(f'{g["name"]}: unhandled custom handler {f.get("custom")} in {tag}')
                for sf in ports[src_tag]:                # an active-low custom field reads its source inverted
                    slo, shi, sok = contiguous(sf["mask"])
                    if sf["kind"] == "input":
                        control(sf, p * 8 + lo + slo)
                    elif sf["kind"] == "dip":
                        base = len(lines)
                        for b in range(slo, shi + 1):
                            lines.append((sf["default"] >> b) & 1)
                            imap[p * 8 + lo + b] = LINE_BASE + base + b - slo
                        dip(dict(sf, lo_src=slo), 3, base, base + shi - slo)
            elif f["kind"] == "input":
                if f["mask"] & (f["mask"] - 1):
                    raise SystemExit(f'{g["name"]}: multi-bit input {f["type"]} in {tag}')
                control(f, p * 8 + lo)
        idle.append(level & 0xFF)
    if lines:
        idle[3] = sum(v << i for i, v in enumerate(lines)) | (0xFF << len(lines)) & 0xFF
    if sel_dips[3] != 0xFF or sel_dips[4] != 0xFF:
        while len(idle) < 5:
            idle.append(None)
        idle[3], idle[4] = sel_dips[3], sel_dips[4]
    idle = [0xFF if b is None else b for b in idle]
    return idle, dips, imap, buttons


def parse_hiscores(path):
    """hiscore.dat -> {set: [entry lines]}; sets listed together share the entry lines below them."""
    out, names, body = {}, [], False
    for line in path.read_text(encoding="latin-1").splitlines():
        line = line.strip()
        if not line or line.startswith(";"):
            names, body = ([], False) if not line else (names, body)
            continue
        if line.endswith(":"):
            if body:
                names, body = [], False
            names.append(line[:-1])
        elif line.startswith("@delay"):
            continue
        elif line.startswith("@"):
            for n in names:
                out.setdefault(n, []).append(line)
            body = True
    return out


# hiscore.v (Arcade-SpaceInvaders.sv: CFG_LENGTHWIDTH 2, max 16 entries / 256 bytes) header after START_WAIT: CHECK_WAIT
# 00FF, CHECK_HOLD 2, WRITE_HOLD 2, WRITE_REPEATCOUNT 1, WRITE_REPEATWAIT 1111, PAUSEPAD 0, CHANGEMASK 0 (as Galaxian)
HISCORE_HEADER_TAIL = "00 FF 00 02 00 02 00 01 11 11 00 00"
HISCORES = parse_hiscores(HISCORE_DAT) if HISCORE_DAT.exists() else {}
# the hiscore port is video RAM port B (mw8080_board, 2000-3FFF): RAM outside it, or the Zaccaria board (no port) = none
HISCORE_SKIP = {"darthvdr", "shuttlei", "skylove"}
HISCORE_DRV_SKIP = {"zac1b1120.cpp"}
# START_WAIT = table init frame + 2, measured in MAME (tools/hs_measure.py, 2026-10-16): last work RAM change, not before
# the boot write burst ends; attract redraws of the video RAM digits and live counters ignored. Core boots in step with MAME
HISCORE_INIT_FRAME = {"280zzzap": 1, "alieninv": 0, "alieninvp2": 0, "attackfc": 12, "ballbomb": 8, "blueshrk": 0,
                      "blueshrkmr": 0, "blueshrkmr2": 0, "bowler": 0, "clowns": 1, "clowns1": 1, "cosmicin": 0,
                      "cosmicm2": 0, "cosmicmo": 0, "cosmo": 10, "crashrd": 28, "desertgu": 1, "desterth": 11,
                      "escmars": 12, "galactic": 0, "galmonst": 0, "galxwars": 0, "galxwars2": 0, "galxwarst": 0,
                      "galxwarst2": 0, "indianbt": 0, "indianbtbr": 0, "intruder": 22, "invaddlx": 0, "invader4": 0,
                      "invaderl": 0, "invadernc": 0, "invaders": 0, "invadersem": 0, "invadpt2": 0, "invadpt2a": 0,
                      "invadpt2br": 0, "invadrmr": 0, "invasion": 0, "invasiona": 0, "invasiona2": 0, "invasionb": 0,
                      "invasionrz": 0, "invrvnge": 0, "invrvngea": 0, "invrvngeb": 0, "invrvngedu": 0,
                      "invrvngegw": 0, "jspecter": 0, "jspecter2": 0, "lagunar": 1, "laser": 16, "lrescue": 11,
                      "lrescuem": 11, "lrescuem2": 11, "lupin3": 7, "mlander": 0, "moonbase": 0, "moonbasea": 0,
                      "ozmawars": 9, "ozmawars2": 9, "ozmawarsmr": 9, "polaris": 0, "polarisa": 0, "polarisb": 0,
                      "polarisbr": 0, "polariso": 0, "resclunar": 33, "rollingc": 1, "schaser": 28, "schasera": 28,
                      "schaserb": 28, "schaserc": 28, "schasercv": 0, "searthie": 0, "searthin": 0, "searthina": 0,
                      "seawolf": 7, "seawolfo": 7, "sicv": 0, "sicv1": 0, "sinvemag": 0, "sinvzen": 0, "sisv": 0,
                      "sisv2": 0, "sisv3": 0, "sitv": 0, "sitv1": 0, "solfight": 9, "spaceat2": 0, "spaceatt": 0,
                      "spaceatt2k": 0, "spaceattbp": 0, "spacecom": 0, "spaceph": 9, "spacerng": 0, "spacewr3": 8,
                      "spacmiss": 0, "spceking": 0, "spcenctr": 6, "spcewarl": 16, "spcewarla": 8, "spcewars": 8,
                      "spclaser": 22, "starw": 0, "starw1": 0, "steelwkr": 0, "superinv": 0, "supinvsion": 0,
                      "swipeout": 8, "ultrainv": 0, "yosakdon": 8, "yosakdona": 8}
HISCORE_UNMEASURED, HISCORE_REJECTED = [], []
CLK_HZ, FRAME_HZ = 39_936_000, 39_936_000 / 8 / 320 / 262      # hiscore clock (CLK_40M), MW8080 frame


def hiscore_xml(g):
    lines = HISCORES.get(g["name"])
    if not lines or g["name"] in HISCORE_SKIP or g["drv"] in HISCORE_DRV_SKIP:
        return ""
    ents = []
    for line in lines:
        f = line.split(",")
        a, n = int(f[2], 16), int(f[3], 16)
        if f[0] != "@:maincpu" or f[1] != "program" or not 0x2000 <= a < a + n <= 0x4000:
            HISCORE_REJECTED.append(g["name"])
            return ""
        ents.append((a, n, int(f[4], 16), int(f[5], 16)))
    total = sum(n for _, n, _, _ in ents)
    if len(ents) > 16 or total > 256:
        HISCORE_REJECTED.append(g["name"])
        return ""
    ref = next((k for k in (g["name"], g["parent"]) if k in HISCORE_INIT_FRAME and HISCORES.get(k) == lines), None)
    if ref is None:
        HISCORE_UNMEASURED.append(g["name"])        # tools/hs_measure.py <set>, then add it above
        return ""
    wait = round((HISCORE_INIT_FRAME[ref] + 2) / FRAME_HZ * CLK_HZ)
    header = " ".join(f"{b:02X}" for b in wait.to_bytes(4, "big")) + " " + HISCORE_HEADER_TAIL
    rows = "\n".join(f"            00 00 {a >> 8:02X} {a & 0xFF:02X} {n >> 8:02X} {n & 0xFF:02X} {s:02X} {e:02X}"
                     for a, n, s, e in ents)
    return f"""
    <!-- Index 3: hiscore config (MAME hiscore.dat), index 4: saved scores -->
    <rom index="3" md5="none">
        <part>
            {header}
{rows}
        </part>
    </rom>
    <rom index="4"></rom>
    <nvram index="4" size="{total}"></nvram>
"""


def board_cfg(g):
    return SUPPORTED.get((g["drv"], g["machine"], g["init"]))


# ---------------------------------------------------------------- colour overlays (MAME layouts)

LAYOUT_DIR = Path("/Work/Projects/ZZZ_Obsidian_FPGA/FPGA-Brain/Projects/Mame_Source/src/mame/layout")
RAW_W, RAW_H = 260, 224                                 # the core's picture: hx 1-260 -> x 0-259, rows 0-223
RAW_DIMS = {8: (256, 224, 4), 10: (256, 192, 4),         # MAME screen (w, h) and its x offset in the core's picture
            32: (720, 256, 0), 33: (720, 256, 0)}           # zac1b1120: master-clock pixels
OV_BASE, OV_MAX = 64, 16                                # index 1: byte 64 = count, then 8 bytes per rectangle


def _bounds(e):
    b = e.find("bounds")
    if b is None:
        return None
    if "x" in b.attrib:
        x, y = float(b.get("x")), float(b.get("y"))
        return x, y, x + float(b.get("width")), y + float(b.get("height"))
    return float(b.get("left")), float(b.get("top")), float(b.get("right")), float(b.get("bottom"))


def overlay_rects(g):
    """MAME layout colour overlay -> [(x0, x1, y0, y1, r, g, b)] in raw scan coordinates (half-open), later wins."""
    if not g.get("layout"):
        return []
    path = LAYOUT_DIR / f'{g["layout"]}.lay'
    if not path.exists():
        raise SystemExit(f'{g["name"]}: layout {path.name} not found')
    root = ET.parse(path).getroot()
    elements = {e.get("name"): e for e in root.findall("element")}
    for view in root.findall("view"):
        scr = view.find("screen")
        ovs = [e for e in view.findall("element") if e.get("blend") == "multiply"]
        if scr is None or not ovs:
            continue
        sx0, sy0, sx1, sy1 = _bounds(scr)
        sw, sh, xo = RAW_DIMS.get(board_cfg(g), (RAW_W, RAW_H, 0))
        rw, rh = (sh, sw) if g["rot"] in ("ROT90", "ROT270") else (sw, sh)
        out = []
        for ov in ovs:
            el = elements[ov.get("ref")]
            rects = el.findall("rect")
            ib = [_bounds(r) or (0.0, 0.0, 1.0, 1.0) for r in rects]   # MAME default: the unit square
            ix0, iy0 = min(b[0] for b in ib), min(b[1] for b in ib)
            ix1, iy1 = max(b[2] for b in ib), max(b[3] for b in ib)
            ex0, ey0, ex1, ey1 = _bounds(ov)
            for r, b in zip(rects, ib):
                col = r.find("color")
                rgb = [round(255 * float(col.get(k, "1"))) if col is not None else 255 for k in ("red", "green", "blue")]
                # element space -> view -> rotated-screen pixels
                vx = [ex0 + (b[i] - ix0) * (ex1 - ex0) / (ix1 - ix0) for i in (0, 2)]
                vy = [ey0 + (b[i] - iy0) * (ey1 - ey0) / (iy1 - iy0) for i in (1, 3)]
                X = [round((v - sx0) / (sx1 - sx0) * rw) for v in vx]
                Y = [round((v - sy0) / (sy1 - sy0) * rh) for v in vy]
                X = [min(max(v, 0), rw) for v in X]
                Y = [min(max(v, 0), rh) for v in Y]
                # rotated screen -> raw scan (half-open)
                if g["rot"] == "ROT270":        # rotated (X, Y) = (raw_y, sw - 1 - raw_x)
                    x0, x1, y0, y1 = sw - Y[1], sw - Y[0], X[0], X[1]
                elif g["rot"] == "ROT90":       # rotated (X, Y) = (sh - 1 - raw_y, raw_x)
                    x0, x1, y0, y1 = Y[0], Y[1], sh - X[1], sh - X[0]
                else:
                    x0, x1, y0, y1 = X[0], X[1], Y[0], Y[1]
                x0, x1 = x0 + xo, x1 + xo
                if x1 > x0 and y1 > y0:
                    out.append((x0, x1, y0, y1, *rgb))
        if len(out) > OV_MAX:
            raise SystemExit(f'{g["name"]}: {len(out)} overlay rectangles (max {OV_MAX})')
        return out
    return []


def overlay_bytes(rects):
    out = [len(rects)]
    for x0, x1, y0, y1, r, gr, b in rects:
        hi = (x0 >> 8 & 1) | (x1 >> 8 & 1) << 1 | (x0 >> 9 & 1) << 2 | (x1 >> 9 & 1) << 3   # x bits 8 / 9
        out += [x0 & 0xFF, hi, x1 & 0xFF, y0, y1 & 0xFF, r, gr, b]   # y1 = 256 -> 0: no bottom edge
    return out


# ---------------------------------------------------------------- MAME artwork zips (rtl/art/artwork.sv, MRA index 6)

ART_DIR = Path(__file__).resolve().parent.parent / "games" / "mame-artwork"
ART_INDEX = 6               # index 5 = discrete sound program
ART_SCREEN_W = 512          # canvas pixels across the game screen (HDMI framebuffer); 2x native fits the DDR budget
ART_SCREEN_H = 512          # vertical games: canvas pixels down the (portrait) screen, same per-frame load as 512 across
ART_MAX_W = 1400            # widest canvas line: the HDMI scaler fetches one per output line; >~1450 shimmers at 1080p (HW 2026-10-24)
ART_BLOB_MAX = (1 << 26)    # PNG bytes + markers after the table: artwork.sv boff is 26 bits (64 MB DDR window)
ART_ROT = {"ROT0": 0, "ROT270": 1, "ROT90": 2}   # layout table byte 10
ART_NATIVE = (RAW_W, RAW_H)  # the core's picture = MAME's screen (boards in RAW_DIMS differ: no artwork yet)


def art_zip(g, games):
    """Artwork zip for a set: its own, else its parent's (MAME order) when the parent has the same orientation
    (tst_invd is ROT0, invaders ROT270). Boards whose picture is not MAME's screen (RAW_DIMS) have none yet."""
    if board_cfg(g) in RAW_DIMS:
        return None
    if (ART_DIR / f'{g["name"]}.zip').exists():
        return g["name"]
    par = games.get(g["parent"]) if g["parent"] else None
    if par and par["rot"] == g["rot"] and (ART_DIR / f'{g["parent"]}.zip').exists():
        return g["parent"]
    return None


def art_table(zipname, rot="ROT0", port_defaults=None):
    """MAME default.lay -> (2048-byte table, [png names], [view names]); see rtl/art/artwork.sv for the format.
    rot = the set's orientation: the layout is in screen orientation (portrait for ROT90 / ROT270), the core's
    picture is the unrotated raster (ART_NATIVE). port_defaults = {port tag: default value} for input-driven elements.
    Layer record: op, image (rect: R), flags, colour alpha, X, Y, W, H, X2 (rect: G, B), W2.
    Flags: [0] flipx, [1] alpha from mask, [3:2] kind (OSD toggle: 0 backdrop, 1 overlay, 2 bezel, 3 control panel /
    marquee), [4] bezel-off rect, [5] side art, [6] rect. A mask layer's colour alpha scales the mask (MAME alphafile)."""
    import struct, zipfile
    z = zipfile.ZipFile(ART_DIR / f"{zipname}.zip")
    lay = ET.fromstring(z.read("default.lay"))

    def png_size(name):
        d = z.read(name)
        return struct.unpack(">II", d[16:24])

    def rgba(c):
        return [float(c.get(k, "1")) if c is not None else 1.0 for k in ("red", "green", "blue", "alpha")]

    # element -> ("img", [image nodes], defstate) | ("rects", [(x0, y0, x1, y1 in element units 0-1, rgba)])
    elems = {}
    for e in lay.findall("element"):
        name, kids = e.get("name"), list(e)
        imgs = [k for k in kids if k.tag == "image"]
        rects = [k for k in kids if k.tag == "rect"]
        if imgs and len(imgs) == len(kids):
            elems[name] = ("img", imgs, e.get("defstate", "0"))
        elif rects and len(rects) == len(kids):
            ib = [_bounds(r) or (0.0, 0.0, 1.0, 1.0) for r in rects]     # MAME default: the unit square
            ix0, iy0 = min(b[0] for b in ib), min(b[1] for b in ib)
            ix1, iy1 = max(b[2] for b in ib), max(b[3] for b in ib)
            out = [((b[0] - ix0) / (ix1 - ix0), (b[1] - iy0) / (iy1 - iy0), (b[2] - ix0) / (ix1 - ix0),
                    (b[3] - iy0) / (iy1 - iy0), rgba(r.find("color"))) for r, b in zip(rects, ib)]
            # rects are separate layers here: overlapping non-white ones would blend instead of the later one winning
            for i, a in enumerate(out):
                for b in out[i + 1:]:
                    if a[4][:3] != [1.0] * 3 and b[4][:3] != [1.0] * 3 and \
                            a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]:
                        print(f"artwork {zipname}: element {name} has overlapping coloured rects (drawn blended)")
            elems[name] = ("rects", out)
        else:
            print(f"artwork {zipname}: element {name} is not plain images or rects, skipped")

    def bounds(n):
        b = _bounds(n)
        return None if b is None else (b[0], b[1], b[2] - b[0], b[3] - b[1])

    images, views, layers = [], [], []

    def img_id(name):
        if name not in images:
            images.append(name)
        return images.index(name)

    groups = {g.get("name"): g for g in lay.findall("group")}

    def state_of(it, el):
        """Element state as MAME shows it with the set's default inputs: inputraw = (port & mask) >> lsb,
        other input items 0 (not pressed), else the element's defstate (outputs are not driven)."""
        tag = it.get("inputtag")
        if not tag:
            return el[2]
        mask = int(it.get("inputmask", "0"), 0)
        if it.get("inputraw") not in ("1", "yes"):
            return "0"
        if port_defaults is None or tag.lstrip(":") not in port_defaults:
            print(f"artwork {zipname}: {it.get('ref')} input {tag} has no default here, defstate used")
            return el[2]
        return str((port_defaults[tag.lstrip(":")] & mask) >> ((mask & -mask).bit_length() - 1 if mask else 0))

    def flatten(node, tr, col, coll):
        """MAME rendlay.cpp add_items: <element ref> / <screen> in document order; <group ref> mapped from the group's
        bounds onto the item's bounds, colour multiplied (a group's blend attribute is ignored by MAME); hidden
        collections dropped (MAME default visibility). -> [(tag, item node, (x0, y0, x1, y1), rgba, collection)]"""
        out = []
        for it in node:
            if it.tag == "collection":
                if it.get("visible", "yes") not in ("no", "0", "false"):
                    out += flatten(it, tr, col, coll or it.get("name"))
            elif it.tag == "group":
                gn = groups[it.get("ref")]
                gb = _bounds(gn)
                if gb is None:
                    bs = [b for _, _, b, _, _ in flatten(gn, lambda b: b, [1.0] * 4, None)]
                    gb = (min(b[0] for b in bs), min(b[1] for b in bs), max(b[2] for b in bs), max(b[3] for b in bs))
                ib = _bounds(it)
                if it.find("orientation") is not None:
                    print(f"artwork {zipname}: group {it.get('ref')} orientation not supported, drawn unrotated")

                def gtr(b, gb=gb, ib=ib, tr=tr):
                    if ib is None:
                        return tr(b)
                    sx, sy = (ib[2] - ib[0]) / (gb[2] - gb[0]), (ib[3] - ib[1]) / (gb[3] - gb[1])
                    return tr((ib[0] + (b[0] - gb[0]) * sx, ib[1] + (b[1] - gb[1]) * sy,
                               ib[0] + (b[2] - gb[0]) * sx, ib[1] + (b[3] - gb[1]) * sy))
                out += flatten(gn, gtr, [a * b for a, b in zip(col, rgba(it.find("color")))], coll)
            elif it.tag in ("screen", "element") and _bounds(it) is not None:
                out.append((it.tag, it, tr(_bounds(it)), [a * b for a, b in zip(col, rgba(it.find("color")))], coll))
            elif it.tag in ("repeat", "param"):
                print(f"artwork {zipname}: view {v.get('name')}: <{it.tag}> not supported, skipped")
        return out

    LEGACY = ("backdrop", "overlay", "bezel", "cpanel", "marquee")
    OP_MUL, OP_ADD, OP_ALPHA, OP_UNDER, OP_MASK = 0, 1, 2, 3, 4
    for v in lay.findall("view"):
        # layer list: (op, kind, element name, (x, y, w, h), rgba, orientation node, state)
        if any(it.tag in LEGACY for it in v):
            items = {k: [] for k in ("backdrop", "screen", "overlay", "bezel", "cpanel", "marquee")}
            for it in v:
                if it.tag in items:
                    items[it.tag].append(it)
            if len(items["screen"]) != 1:
                print(f"artwork {zipname}: view {v.get('name')} needs exactly one screen, skipped")
                continue
            vb = bounds(v)
            if vb is None:      # union of every item
                bs = [bounds(i) for k in items for i in items[k]]
                x0, y0 = min(b[0] for b in bs), min(b[1] for b in bs)
                vb = (x0, y0, max(b[0] + b[2] for b in bs) - x0, max(b[1] + b[3] for b in bs) - y0)
            sb = bounds(items["screen"][0])
            if items["overlay"] or len(items["backdrop"]) <= 1:
                order = [(OP_MUL, "overlay"), (OP_ADD, "backdrop"), (OP_ALPHA, "bezel"), (OP_ALPHA, "cpanel"), (OP_ALPHA, "marquee")]
            else:
                order = [(OP_UNDER, "backdrop"), (OP_ALPHA, "bezel"), (OP_ALPHA, "cpanel"), (OP_ALPHA, "marquee")]
            seq = [(op, kind, it.get("element"), bounds(it), rgba(it.find("color")), it.find("orientation"), None)
                   for op, kind in order for it in items[kind]]
        else:
            # modern layout (element ref / collection / group): draw order = document order, element blend default
            # alpha; the screen draws opaque (BLENDMODE_NONE) unless blend="add". Before the screen: alpha = UNDER,
            # add = ADD; after it: alpha = ALPHA, add = ADD, multiply = MUL. OSD toggle kind from the collection name.
            flat = flatten(v, lambda b: b, [1.0] * 4, None)
            scr = [i for i, f in enumerate(flat) if f[0] == "screen"]
            if len(scr) != 1:
                print(f"artwork {zipname}: view {v.get('name')} needs exactly one screen, skipped")
                continue
            si = scr[0]
            s0 = flat[si][2]
            sb = (s0[0], s0[1], s0[2] - s0[0], s0[3] - s0[1])
            vb = bounds(v)
            if vb is None:
                bs = [f[2] for f in flat]
                x0, y0 = min(b[0] for b in bs), min(b[1] for b in bs)
                vb = (x0, y0, max(b[2] for b in bs) - x0, max(b[3] for b in bs) - y0)
            if flat[si][1].get("blend") not in (None, "none", "alpha", "add"):
                print(f"artwork {zipname}: view {v.get('name')}: screen blend {flat[si][1].get('blend')} not supported")
            opaque = flat[si][1].get("blend") != "add"
            seq = []
            for i, (tag, it, b, col, coll) in enumerate(flat):
                if tag == "screen":
                    continue
                blend = it.get("blend", "alpha")
                if blend == "multiply" and i < si:
                    print(f"artwork {zipname}: {it.get('ref')} multiply under the screen not supported, skipped")
                    continue
                op = {"multiply": OP_MUL, "add": OP_ADD}.get(blend, OP_UNDER if i < si else OP_ALPHA)
                if i < si and opaque and b[0] < s0[2] and s0[0] < b[2] and b[1] < s0[3] and s0[1] < b[3]:
                    print(f"artwork {zipname}: {it.get('ref')} under an opaque screen: drawn under the game")
                cn = (coll or "").lower()
                kind = ("overlay" if "overlay" in cn else "backdrop" if "backdrop" in cn or "background" in cn else
                        "bezel" if "bezel" in cn else "cpanel" if "panel" in cn or "marquee" in cn else "side" if "side" in cn else "art" if cn else
                        "overlay" if op == OP_MUL else "backdrop" if i < si or op == OP_ADD else "art")
                el = elems.get(it.get("ref"))
                seq.append((op, kind, it.get("ref"), (b[0], b[1], b[2] - b[0], b[3] - b[1]), col,
                            it.find("orientation"), state_of(it, el) if el and el[0] == "img" else None))
        vert = rot != "ROT0"
        sc = ART_SCREEN_H / sb[3] if vert else ART_SCREEN_W / sb[2]
        cap = ART_MAX_W / max(vb[2], vb[3])                 # height too: Orientation Horz turns it into the line width
        if sc > cap:
            gq = ART_NATIVE[::-1] if vert else ART_NATIVE
            sc = max(cap, (gq[0] + 2) / sb[2], (gq[1] + 2) / sb[3])  # never below the game's native size + 2
            print(f"artwork {zipname}: view {v.get('name')} shrunk to the {ART_MAX_W} px line cap (scale {sc:.3f})")
        cw, ch = (round(vb[2] * sc) + 1) & ~1, round(vb[3] * sc)
        ox = round((sb[0] - vb[0]) * sc) & 1        # shift the view so the screen starts on an even pixel
        oy = round((sb[1] - vb[1]) * sc) & 1        # and an even row (the view turned 90)
        sx = round((sb[0] - vb[0]) * sc) - ox
        sy = round((sb[1] - vb[1]) * sc) - oy
        sw, sh = round(sb[2] * sc / 2) * 2, round(sb[3] * sc / 2) * 2   # = (512 down / across) when not capped
        ch = (ch + 1) & ~1
        gw, gh = ART_NATIVE[::-1] if vert else ART_NATIVE        # game picture as the layout shows it
        assert cw <= 2048 and ch <= 2048 and sw >= gw and sh >= gh, v.get("name")
        # artwork.sv builds the view at q / 256 to fit the HDMI output, never below this q (screen rect >= native + 2)
        qmin = min(256, max(-(-(gw + 2) * 256 // sw), -(-(gh + 2) * 256 // sh)))
        KIND = {"backdrop": 0, "overlay": 1, "bezel": 2, "cpanel": 3, "marquee": 3, "art": 2, "side": 0}   # OSD toggle per layer
        first, nimg = len(layers), len(images)
        qimg = 1                # this view: smallest q / 256 keeping every PNG within the resampler's 15x downscale
        for op, kind, ename, b, col, o, state in seq:
            if ename not in elems:
                continue
            el = elems[ename]
            if el[0] == "img":    # images visible in this state (no state attribute = every state)
                st = el[2] if state is None else state
                pick = [i for i in el[1] if i.get("state", st) == st]
                if not pick:          # a lamp: no image in its default state (outputs are not driven yet)
                    print(f"artwork {zipname}: element {ename} has no image for state {st}, skipped")
                    continue
                el = ("img", pick[0].get("file"), pick[0].get("alphafile"))
            flipx = o is not None and o.get("flipx") == "yes"
            if o is not None and (o.get("rotate", "0") != "0" or o.get("flipy") == "yes"):
                print(f"artwork {zipname}: {ename} rotate / flipy not supported, drawn unrotated")

            def place(x0, y0, x1, y1):
                x = round((x0 - vb[0]) * sc); y = round((y0 - vb[1]) * sc)
                return x - ox, y - oy, round((x1 - vb[0]) * sc) - x, round((y1 - vb[1]) * sc) - y

            k = KIND[kind] << 2
            if el[0] == "rects":      # one solid-colour layer per rect, item colour x rect colour
                for rx0, ry0, rx1, ry1, rc in el[1]:
                    x, y, w, h = place(b[0] + rx0 * b[2], b[1] + ry0 * b[3], b[0] + rx1 * b[2], b[1] + ry1 * b[3])
                    if w <= 0 or h <= 0:
                        continue
                    r, gr, bl, a = (round(255 * rc[i] * col[i]) for i in range(4))
                    side = kind != "bezel" and (x + w <= sx or x >= sx + sw)
                    layers.append((op, r, 64 | ((k & ~12) if side and KIND[kind] == 2 else k) | (32 if side else 0), a, x, y, w, h, gr | bl << 8, 0))
                continue
            if col[:3] != [1.0] * 3:
                print(f"artwork {zipname}: {ename} colour tint not supported, drawn untinted")
            _, f, af = el
            x, y, w, h = place(b[0], b[1], b[0] + b[2], b[1] + b[3])
            ca = round(255 * col[3])
            assert w <= 2048, f
            for name in [n for n in (af, f) if n]:
                pw, ph = png_size(name)
                assert pw <= 15 * w and ph <= 15 * h, f"{name}: downscale factor over 15"
                qimg = max(qimg, -(-pw * 256 // (15 * max(1, w - 1))), -(-ph * 256 // (15 * max(1, h - 1))))   # view L0 high byte (1 px margin: RTL rounding)
            # side art beside the screen and taller than it: with bezels off it is scaled to the screen's height
            # (flag bit 4, alternate x / width; y / height = the screen's), so the game can fill the display
            alt, x2, w2 = 0, 0, 0
            side = kind != "bezel" and (x + w <= sx or x >= sx + sw)     # side art: OSD Side Art toggle (flag bit 5)
            if side:   # side art never follows the Bezel toggle (bezel off = side art at the screen's height)
                k = ((k & ~12) if KIND[kind] == 2 else k) | 32
            if side and h > sh:
                w2 = max(1, round(w * sh / h))
                x2 = x + w - w2 if x + w <= sx else x
                alt = 16
                for name in [n for n in (af, f) if n]:
                    pw, ph = png_size(name)
                    assert pw <= 15 * w2 and ph <= 15 * sh, f"{name}: downscale factor over 15 (bezel off)"
                    qimg = max(qimg, -(-pw * 256 // (15 * max(1, w2 - 1))), -(-ph * 256 // (15 * max(1, sh - 1))))
            if af:
                layers.append((OP_MASK, img_id(af), k | alt, ca, x, y, w, h, x2, w2))
            layers.append((op, img_id(f), (1 if flipx else 0) | (2 if af else 0) | k | alt, 255 if af else ca, x, y, w, h, x2, w2))
        blob = sum(4 + z.getinfo(n).file_size for n in images)
        if len(views) >= 15 or len(layers) > 112 or len(images) > 32 or blob > ART_BLOB_MAX:   # full: drop, try the next
            print(f"artwork {zipname}: view {v.get('name')} dropped, table full "
                  f"(views {len(views) + 1}/15, layers {len(layers)}/112, images {len(images)}/32, "
                  f"PNG bytes {blob}/{ART_BLOB_MAX})")
            del layers[first:], images[nimg:]
            continue
        # L0 high byte = qimg - 1 (artwork.sv floor for the HDMI fit; L0 itself is 7 bits)
        views.append((v.get("name"), (cw, ch, sx, sy, sw, sh, first | (min(qimg, 256) - 1) << 8, len(layers) - first)))
    t = bytearray(2048)
    struct.pack_into("<2sHHHHB", t, 0, b"AW", len(views), len(images), *ART_NATIVE, ART_ROT[rot])
    for i, (_, rec) in enumerate(views):
        struct.pack_into("<8H", t, 16 + 16 * i, *rec)
    for i, (op, img, fl, ca, x, y, w, h, x2, w2) in enumerate(layers):
        struct.pack_into("<BBBBhhHHHH" if fl & 64 else "<BBBBhhHHhH", t, 256 + 16 * i, op, img, fl, ca, x, y, w, h, x2, w2)
    return bytes(t), images, [n for n, _ in views]


def art_xml(zipname, rot, port_defaults=None):
    table, images, views = art_table(zipname, rot, port_defaults)
    names = ", ".join(f"View {i + 1} = {n.replace('_', ' ')}" for i, n in enumerate(views))
    rows = "\n".join("            " + " ".join(f"{b:02X}" for b in table[i:i + 32]) for i in range(0, 2048, 32))
    parts = "\n".join(f'        <part>41 57 49 {i:02X}</part>\n        <part name="{n}"/>' for i, n in enumerate(images))
    return f"""
    <!-- Index {ART_INDEX}: MAME artwork, layout table (from default.lay) + PNGs from the artwork zip, as-is -->
    <!-- OSD Artwork: {names} -->
    <rom index="{ART_INDEX}" md5="none" zip="/mame-artwork/{zipname}.zip">
        <part>
{rows}
        </part>
{parts}
    </rom>
"""


REMAP_RE = re.compile(r'static const ioport_value (\w+)\[\d*\]\s*=\s*\{([^}]*)\}', re.S)


def remap_table(name):
    for d in ("mw8080bw.cpp", "8080bw.cpp"):
        for m in REMAP_RE.finditer((MAME_DIR / d).read_text()):
            if m.group(1) == name:
                return [int(v, 0) for v in m.group(2).replace("\n", " ").split(",") if v.strip()]
    raise SystemExit(f"remap table {name} not found")


def analog_bytes(g):
    """Index 1 from byte 200: 4 analog field descriptors (8 bytes), 64 bytes of remap tables, the select line (296).
       descriptor: [0] valid | channel (0 / 1 P1 / P2 paddle, 2 / 3 P1 / P2 aim, 4 pedal, 5 paddle P1 / P2 by the
       select line, 6 P1 vertical, 7 / 8 trackball X / Y, 10 / 11 gun X / Y), [1] port, [2] lsb, [3] width,
       [4] min or positions, [5] max, [6] flags ([0] reverse, [1] invert, [2] table + 32, [3] positional,
       [4] remap, [5] only with the select line low, [6] only with it high), [7] remap table offset"""
    f4 = family4(g) or {}
    out, tables, placed = [], [], {}
    for f in g.get("analog", []):
        t, pl = f["type"], f.get("player", 1)
        if f.get("mux"):
            ch = 5
        elif f.get("sel"):
            ch = 9 + f["sel"]
        elif t == "PEDAL":
            ch = 4
        elif t in ("TRACKBALL_X", "TRACKBALL_Y"):
            ch = 7 if t == "TRACKBALL_X" else 8
        elif t == "POSITIONAL_V":
            ch = f4.get("vch", 2 + (pl == 2))
        else:
            ch = 0 + (pl == 2)
        flags = (1 if f.get("reverse") else 0) | (2 if f.get("invert") else 0) | {1: 32, 2: 64}.get(f.get("sel"), 0)
        base = 0
        if t in ("POSITIONAL", "POSITIONAL_V"):
            a, b = f["positions"], 0
            flags |= 8
            if f.get("remap"):
                name, _, off = f["remap"].partition("+")
                name = name.strip()
                if name not in placed:
                    placed[name] = sum(len(x) for x in tables)
                    tables.append(remap_table(name))
                base = placed[name] + int(off or 0)
                flags |= 16
        else:
            a, b = f.get("minmax", (0, (1 << f["width"]) - 1))
        out += [0x80 | ch, f["port"], f["lo"], f["width"], a, b, flags, base]
    tab = [v for x in tables for v in x]
    assert len(out) <= 32 and len(tab) <= 64, g["name"]
    return out + [0] * (32 - len(out)) + tab + [0] * (64 - len(tab)) + [f4.get("sel", 0)]


def config_bytes(g, idle, imap):
    """MRA index 1: variant, flags, sound board, ROM decode, idle levels (bytes 4-11), input map, overlay."""
    flags = (F_VERT if g["rot"] in ("ROT90", "ROT270") else 0) | (F_ROT90 if g["rot"] == "ROT90" else 0)
    sflags = snd_board(g)
    assert len(idle) <= 8, g["name"]
    # the idle levels repeat <switches default>: MiSTer sends DIP bytes (index 254) only when an MRA has a <dip>
    dec = ROM_DECODE.get(g["init"], 0) | (0x04 if g["name"] in NIBBLE_SETS else 0)
    f3, f4 = family3(g), family4(g)
    if f4:
        f3 = (20, f4.get("col", 0), 0, f4["snd"],
              (f4["wd"] << 1) | (8 if f4.get("a3") else 0) | (16 if f4.get("xh") else 0))
    cfg = [board_cfg(g), flags, sflags, dec] + idle + [0] * (8 - len(idle)) + (list(f3[1:]) if f3 else [0] * 4) + imap
    if f4:
        cfg += f4["rd"] + f4["wr"]
    cfg = cfg + [0] * (OV_BASE - len(cfg)) + overlay_bytes(overlay_rects(g))
    if g.get("analog"):
        cfg += [0] * (200 - len(cfg)) + analog_bytes(g)
    return cfg


def mra(g, games, segs, build_inputs, with_art=False):
    variant = board_cfg(g)
    ports = build_inputs(g["inputs"])
    idle, dips, imap, buttons = input_config(g, ports)
    flags = (F_VERT if g["rot"] in ("ROT90", "ROT270") else 0) | (F_ROT90 if g["rot"] == "ROT90" else 0)
    nbtn = max(buttons) if buttons else 0
    names = ",".join([buttons.get(i, "-") for i in range(1, 5)] + ["Coin", "Start 1P", "Start 2P", "Pause"] +
                     [buttons.get(i, "-") for i in (5, 6)])
    parent = g["parent"] or g["name"]
    zipname = f'{g["name"]}.zip' + (f'|{g["parent"]}.zip' if g["parent"] else "")
    rotation = {"ROT0": "horizontal", "ROT270": "vertical (ccw)", "ROT90": "vertical (cw)"}[g["rot"]]
    bootleg = "yes" if "bootleg" in g["manuf"].lower() or "hack" in g["desc"].lower() else "no"
    top = games.get(parent, g)
    series = title_case(clean_title(top["desc"]))
    region = next((r for w, r in REGION_WORDS if w in g["desc"]), "World")

    lines = []
    pos = 0
    for s in segs:
        if s["addr"] > pos:
            lines.append(f'        <part repeat="0x{s["addr"] - pos:X}">00</part>')
        if s.get("fill") is not None:
            lines.append(f'        <part repeat="0x{s["len"]:X}">{s["fill"]:02X}</part>')
        elif whole_file(s, segs):
            lines.append(f'        <part crc="{s["crc"]}" name="{s["name"]}"/>')
        else:
            lines.append(f'        <part crc="{s["crc"]}" name="{s["name"]}" offset="0x{s["src"]:X}" length="0x{s["len"]:X}"/>')
        pos = s["addr"] + s["len"]
    lines += [f'        <patch offset="0x{a:X}">{v:02X}</patch>' for a, v in ROM_PATCH.get(g["init"], [])]

    dip_lines = "\n".join(f'        <dip name="{n}" bits="{b}" ids="{i}"' + (f' values="{v}"' if v else "") + "/>"
                          for n, b, i, v in dips)
    cfg = config_bytes(g, idle, imap)
    key = dsnd_key(g)
    if key not in dsnd_boards.BOARDS:
        key = invaders_board_key(cfg) or key
    ds = dsnd_boards.program(key) if key else None
    if key in INVADERS_PROGRAMS:
        cfg[2] |= S_DS_BOARD
    cfg_rows = "\n".join("            " + " ".join(f"{b:02X}" for b in cfg[i:i + 16]) for i in range(0, len(cfg), 16))
    ds_block = "" if ds is None else (
        f"\n    <!-- Index 5: sound board program for the discrete sound engine (tools/dsnd_boards.py) -->\n"
        f"    <rom index=\"5\">\n        <part>\n"
        + "\n".join("            " + " ".join(f"{b:02X}" for b in ds[i:i + 16]) for i in range(0, len(ds), 16))
        + "\n        </part>\n    </rom>\n")
    art = art_zip(g, games) if with_art else None
    return f"""<misterromdescription>
    <name>{display_name(g)}</name>
    <region>{region}</region>
    <homebrew>no</homebrew>
    <bootleg>{bootleg}</bootleg>
    <version></version>
    <alternative></alternative>
    <platform></platform>
    <series>{series}</series>
    <year>{g["year"]}</year>
    <manufacturer>{g["manuf"]}</manufacturer>
    <category>Shooter</category>

    <setname>{g["name"]}</setname>
    <parent>{parent}</parent>
    <mameversion>{MAME_VERSION}</mameversion>
    <rbf>{RBF}</rbf>
    <about></about>

    <resolution>15kHz</resolution>
    <rotation>{rotation}</rotation>
    <flip>yes</flip>

    <players>2 (alternating)</players>
    <joystick>2-way horizontal</joystick>
    <special_controls></special_controls>
    <num_buttons>{nbtn}</num_buttons>
    <buttons names="{names}" default="{mra_tidy.button_defaults(names, 'A,Y,B,X,Select,Start,R,L')}"/>

    <switches default="{",".join(f"{b:02X}" for b in idle)}">
{dip_lines}
    </switches>

    <!-- Index 0: {INDEX0_TEXT.get(variant, "CPU 0x0000-0x7FFF (MAME maincpu)")} -->
    <rom index="0" md5="none" zip="{zipname}">
{chr(10).join(lines)}
    </rom>

    <!-- Index 1: board variant, flags, sound board, input map, colour overlay (see Arcade-SpaceInvaders.sv) -->
    <rom index="1">
        <part>
{cfg_rows}
        </part>
    </rom>
{hiscore_xml(g)}{ds_block}{art_xml(art, g["rot"], {t: port_default(f) for t, f in ports.items()}) if art else ""}
    <remark>{remark(g)}</remark>
    <mratimestamp>20260930000000</mratimestamp>
</misterromdescription>
"""


def title_case(text):
    """Capitalise every word, small words included; acronyms (US, II, PCB) stay as written."""
    out = []
    for word in re.split(r"(\s+|[()/,-])", text):
        if word and word[0].isalpha():
            word = word[0].upper() + word[1:]
        out.append(word)
    return "".join(out)


def clean_title(desc):
    """Parent title: the description without its trailing parenthesised qualifiers."""
    return re.sub(r"(\s*\([^()]*\))+$", "", desc).strip()


def display_name(g):
    if g["name"] in NAME_OVERRIDE:
        return NAME_OVERRIDE[g["name"]]
    return title_case(clean_title(g["desc"]) if g["parent"] is None else g["desc"])


def remark(g):
    """'Title (Maker)', without repeating a maker the title already names."""
    m = re.fullmatch(r'bootleg \((.+)\)', g["manuf"])
    maker = f"{m.group(1)} bootleg" if m else g["manuf"]
    desc = title_case(g["desc"])
    return desc if maker.lower() in g["desc"].lower() else f"{desc} ({title_case(maker)})"


def safe(name):
    return re.sub(r'\s*/\s*', " - ", re.sub(r'[\\:*?"<>|]', "-", name))


def out_path(root, g, games):
    if g["parent"] is None:
        return root / f"{safe(display_name(g))}.mra"
    top = games.get(g["parent"])
    parent_title = display_name(top) if top else title_case(clean_title(g["desc"]))
    return root / "_alternatives" / f"_{safe(parent_title)}" / f"{safe(display_name(g))}.mra"


def rom_segments(g, src):
    """ioctl index 0 layout for a set (shared with verilator/build_rom.py)."""
    v = board_cfg(g)
    regions, ignored = VARIANT_REGIONS.get(v, REGIONS), set(BOARD_IGNORED.get(v, frozenset()))
    f3 = family3(g)
    if family4(g) and family4(g).get("col") == 7:   # phantom2 cloud PROM
        f3 = (20, 1)
    if f3:                                     # colour boards: PROM (and polaris clouds) at 0x20000 when the mode reads it
        ignored |= {"proms", "user1", "stars", "audiocpu"}
        regions = dict(regions)
        if f3[1] in (1, 3, 4):
            ignored.discard("proms")
            regions["proms"] = (0x20000, 0x800)
        if f3[1] == 4:
            ignored.discard("user1")
            regions["user1"] = (0x20800, 0x100)
        if g["machine"] in AUDIOCPU_REGIONS:
            ignored.discard("audiocpu")
            regions["audiocpu"] = AUDIOCPU_REGIONS[g["machine"]]
    return place(parse_roms(src, g["name"]), g["name"], frozenset(ignored), regions)


def strip_if0(src):
    """Drop `#if 0` ... `#endif` blocks (and the `#if 0` half of an `#else`), as the compiler does. MAME parks
    unverified INPUT_PORTS there: spclaser's Intruder-manual DIPs overwrote its IN1 coin / start / fire / joystick
    (2026-11-02, Space War had no working controls). Nested `#if` inside a dead block is tracked by depth."""
    out, dead, depth = [], False, 0
    for line in src.split("\n"):
        t = line.strip()
        if dead:
            if t.startswith("#if"):
                depth += 1
            elif t.startswith("#endif"):
                if depth == 0:
                    dead = False
                else:
                    depth -= 1
            elif t.startswith("#else") and depth == 0:
                dead = False
            out.append("")
            continue
        if t == "#if 0" or t.startswith("#if 0 ") or t.startswith("#if 0\t") or t.startswith("#if 0//"):
            dead, depth = True, 0
            out.append("")
            continue
        out.append(line)
    return "\n".join(out)


def main():
    """Each driver is parsed on its own: INPUT_PORTS / config names repeat across the drivers."""
    out_dir = Path(sys.argv[2])
    wanted = set(sys.argv[3:])
    drivers = [Path(f) for f in sys.argv[1].split(",")]
    all_games = {}
    for d in drivers:
        for n, g in parse_games(strip_if0(d.read_text())).items():
            all_games.setdefault(n, dict(g, drv=d.name))
    for d in drivers:
        src = strip_if0(d.read_text())
        games = {n: dict(g, drv=d.name) for n, g in parse_games(src).items()}
        build_inputs = parse_inputs(src)
        names = [n for n in games if n in wanted] if wanted else \
                [n for n, g in games.items() if board_cfg(g) is not None and g["working"]]
        for name in names:
            try:
                main_one(name, games, all_games, src, build_inputs, out_dir)
            except SystemExit as e:
                if wanted:
                    raise
                print(f"SKIPPED {name}: {e}")
    if HISCORE_UNMEASURED:
        print("hiscore not measured yet (no entry written):", " ".join(HISCORE_UNMEASURED))
    if HISCORE_REJECTED:
        print("hiscore.dat entry outside the hiscore port / limits (no entry written):", " ".join(HISCORE_REJECTED))
    missing = wanted - set(all_games)
    if missing:
        raise SystemExit(f"unknown sets: {sorted(missing)}")


def main_one(name, games, all_games, src, build_inputs, out_dir):
    g = games[name]
    if board_cfg(g) is None:
        raise SystemExit(f'{name}: board {g["drv"]} {g["machine"]} / {g["init"]} not implemented')
    segs = rom_segments(g, src)
    for root, with_art in [(out_dir, False)] + ([(out_dir / "_artwork", True)] if art_zip(g, all_games) else []):
        path = out_path(root, g, all_games)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(mra_tidy.tidy(mra(g, all_games, segs, build_inputs, with_art)))
        print(f'{name:12s} {path.relative_to(out_dir)}')


if __name__ == "__main__":
    main()
