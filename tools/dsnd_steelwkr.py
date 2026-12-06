"""Steel Worker (Taito 1980) sound for the discrete sound engine (master tools/dsnd.py, rtl/dsnd_engine.sv).
Engine key "8080bw:steelwkr".

No schematic and no MAME sound model (MAME 8080bw.cpp steelwkr routes ports 3 / 5 to the invadpt2 sample handlers,
MACHINE_IMPERFECT_SOUND). Built from the game code (ROM 1.36-8.41, z80dasm) and measured against Hamster's Arcade
Archives Steel Worker (https://www.youtube.com/watch?v=_WJCV5_ZjIQ, line-level): the sounds are modelled to match the recording
(pitch, sweep law, harmonics, envelope, level), not a circuit. RAM 2016 / 2017 = port 3 / port 5 shadows (bit set
0557, clear 0550).
  LATCH1 = port 3:
    D0 / D1  fall (1368: both set when the worker starts falling, cleared with mask 1B after the first landing
             pulse). Video 178.08 s: a steady 2585 Hz tone + a 690-2300 Hz warble (exponential pitch, 0.16 s cycle,
             starts at the top); the PCB recording has the same pair. D0 = tone, D1 = warble is a guess (the game
             only ever sets both). The warble yields
             to D3 (the video's first whistle sweep cuts it off): one oscillator, shared.
    D2       noise burst (023A -> 1570: ~7 ms strobe, then OUT 6). Low-passed noise (150 / 800 / 4000 Hz poles),
             level ramps linearly to 0 in 0.95 s. Re-triggered by each strobe.
    D3       landing whistle (13D1 with RAM 20D0 = 0: after a fall; 1333 clears 20D0 on the way down). 9 pulses,
             5 frames on / 10 off. A free-running linear sweep 2190 -> 250 Hz every 0.19 s (fundamental + 2nd
             harmonic), VCA held while D3 is high, then e^(-t / 0.28 s) through a 0.355 threshold (the recording's
             fade-out shape).
    D4       bonus beeps (13D1 with 20D0 != 0: the worker reached the goal, 0AF6 path). 960 Hz square, on while D4
             is high (the game times the 9 beeps).
    D5       sound enable (set at game start, attract mode is silent).
  LATCH2 = port 5: D1-D3 walking drone (1309 / 131E: all three set / cleared together, 23 frames on / 5 off). 75.6 Hz
    buzz, period-averaged waveform fit: pulse (62 % duty) + square at 2 f + rising ramp, high pass 100 Hz, two low
    passes at 330 Hz. D5 = cocktail flip (not sound).
Levels: RMS in the Hamster recording, dBFS: whistle -11, fall tone -14.2 / warble -15.7, noise -15.3 (start),
drone -18, beeps -20.8.
Real PCB cross-check (https://www.youtube.com/watch?v=YxmwwMvw5LA, Chack'n, microphone recording): same bit roles
(goal -> tone pulses at 975 Hz (its 2nd harmonic loudest), fall (130.7-131.9 s) -> warble + high tone, then the
0.19 s whistle sweeps), drone 74.3-74.9 Hz, walk cycle 0.465 s. Its oscillators sit lower than Hamster's (whistle
~1700 -> 250 Hz, warble ~650-2030 Hz / 0.135 s, noise burst ~0.7 s); the model keeps the cleaner Hamster numbers.
"""
import dsnd_rate  # noqa: F401,E402  master assembler + this core's FS, before any dsnd import
import math
from dsnd import Board, LATCH1, LATCH2, q, ONE, FS, rc_exp


def db(v):
    return 10 ** (v / 20)


# levels (peak amplitude, 1.0 = full scale) from the recording's RMS
A_WHISTLE = db(-11.3) * 2 ** 0.5 / 1.08        # fundamental + 0.4 2nd harmonic
A_TONE = db(-14.2) * 2 ** 0.5
A_WARBLE = db(-15.7) * 2 ** 0.5
A_NOISE = db(-15.3) / 0.086                    # filtered LFSR RMS per unit (measured on the engine)
A_DRONE = db(-18.0) / 0.20                     # filtered drone RMS per unit (measured on the engine)
A_BEEP = db(-20.5)

F_DRONE = 75.6
F_TONE = 2585.0
F_BEEP = 960.0
W_LO, W_HI, W_T = 690.0, 2300.0, 0.160         # warble: pitch range, cycle
S_HI, S_LO, S_T = 2190.0, 250.0, 0.190         # whistle sweep: start, end, period
WH_TAU, WH_TH = 0.28, 0.355                    # whistle release, VCA threshold
N_T = 0.95                                     # noise burst length


def phase(b, ph, inc):
    """ph += inc (register), wrapped to 0 .. 1.0"""
    b.op("LD", ph); b.op("ADD", inc)
    b.op("CMPI", imm=ONE); b.op("ADDI", imm=-ONE); b.op("STF", ph); b.op("ADDI", imm=ONE); b.op("STNF", ph)


def sine(b, ph, out):
    """out = parabolic sine of phase ph (3rd harmonic -29 dB): q = 2 ph - 1, 4 q (1 - |q|)"""
    b.op("LD", ph); b.op("MULI", imm=2 * ONE); b.op("ADDI", imm=-ONE); b.op("ST", "_q")
    b.op("ABS"); b.op("ST", "_aq"); b.op("LDI", imm=ONE); b.op("SUB", "_aq"); b.op("MUL", "_q")
    b.op("MULI", imm=4 * ONE); b.op("ST", out)


def gate(b, reg, tau):
    """reg -> 1.0 while F, else -> 0, time constant tau (click-free switching)"""
    b.op("LDI", imm=0); b.op("LDIF", imm=ONE); b.op("RC", reg, imm=q(rc_exp(tau)))


def steelwkr():
    b = Board("steelwkr")

    # ---------------------------------------------------------------- walking drone (port 5 D1-D3)
    b.kreg("d_inc", F_DRONE / FS, "O", clamp=False)
    phase(b, "d_ph", "d_inc")
    b.op("LD", "d_ph"); b.op("CMPI", imm=q(0.62))                   # pulse, 62 % duty, zero mean
    b.op("LDI", imm=q(98 * (1 - 0.62))); b.op("LDIF", imm=q(-98 * 0.62)); b.op("ST", "d_s")
    b.op("LD", "d_ph"); b.op("MULI", imm=2 * ONE)                     # square at 2 f
    b.op("CMPI", imm=ONE); b.op("ADDI", imm=-ONE); b.op("STF", "_t"); b.op("ADDI", imm=ONE); b.op("STNF", "_t")
    b.op("LD", "_t"); b.op("CMPI", imm=q(0.5))
    b.op("LDI", imm=q(20 * 0.5)); b.op("LDIF", imm=q(-20 * 0.5)); b.op("ADD", "d_s"); b.op("ST", "d_s")
    b.op("LD", "d_ph"); b.op("ADDI", imm=q(-0.5)); b.op("MULI", imm=q(56)); b.op("ADD", "d_s"); b.op("ST", "d_s")
    b.op("BIT", 0, b.src(LATCH2, 1)); b.op("FOR", 0, b.src(LATCH2, 2)); b.op("FOR", 0, b.src(LATCH2, 3))
    gate(b, "d_g", 0.002)
    b.op("MUL", "d_s"); b.op("MULI", imm=q(A_DRONE / 100)); b.op("ST", "d_x")
    b.crfilter("d_hp", "d_x", 1.0, 1 / (2 * math.pi * 100))       # high pass 100 Hz
    b.rcfilter("d_l1", "d_hp", 1.0, 1 / (2 * math.pi * 330))      # low pass 330 Hz x 2
    b.rcfilter("d_l2", "d_l1", 1.0, 1 / (2 * math.pi * 330))
    b.op("ST", "mix")

    # ---------------------------------------------------------------- noise burst (port 3 D2, rising edge)
    b.op("BIT", 0, b.src(LATCH1, 2)); b.op("LDI", imm=0); b.op("LDIF", imm=ONE); b.op("ST", "n_b")
    b.op("SUB", "n_bp"); b.op("CMPI", imm=q(0.5))                     # rising edge: restart
    b.op("LDI", imm=ONE); b.op("STF", "n_e")
    b.op("LD", "n_b"); b.op("ST", "n_bp")
    b.kreg("n_dec", -1.0 / (N_T * FS), "T", clamp=False)
    b.op("LD", "n_e"); b.op("ADD", "n_dec"); b.op("MAXI", imm=0); b.op("ST", "n_e")
    b.noise(0, A_NOISE)
    b.op("MUL", "n_e"); b.op("ST", "n_x")
    b.rcfilter("n_l1", "n_x", 1.0, 1 / (2 * math.pi * 150))
    b.rcfilter("n_l2", "n_l1", 1.0, 1 / (2 * math.pi * 800))
    b.rcfilter("n_l3", "n_l2", 1.0, 1 / (2 * math.pi * 4000))
    b.op("ADD", "mix"); b.op("ST", "mix")

    # ---------------------------------------------------------------- bonus beeps (port 3 D4)
    b.kreg("b_inc", F_BEEP / FS, "O", clamp=False)
    phase(b, "b_ph", "b_inc")
    b.op("BIT", 0, b.src(LATCH1, 4))
    gate(b, "b_g", 0.0007)
    b.op("MULI", imm=q(A_BEEP)); b.op("ST", "_t")
    b.op("LD", "b_ph"); b.op("CMPI", imm=q(0.5)); b.op("LD", "_t"); b.op("STNF", "b_x")
    b.op("LDI", imm=0); b.op("SUB", "_t"); b.op("STF", "b_x")
    b.rcfilter("b_lp", "b_x", 1.0, 1 / (2 * math.pi * 8000))
    b.op("ADD", "mix"); b.op("ST", "mix")

    # ---------------------------------------------------------------- landing whistle (port 3 D3)
    b.kreg("s_dec", -1.0 / (S_T * FS), "T", clamp=False)              # sweep: free running, 1 -> 0 in 0.19 s
    b.op("LD", "s_c"); b.op("ADD", "s_dec"); b.op("CMPI", imm=0)
    b.op("ADDI", imm=ONE); b.op("STNF", "s_c"); b.op("ADDI", imm=-ONE); b.op("STF", "s_c")
    b.op("LD", "s_c"); b.op("MULI", imm=q((S_HI - S_LO) / FS)); b.op("ADDI", imm=q(S_LO / FS))
    b.op("MUL", "_fO"); b.op("ST", "s_inc")
    b.groups.add("O")
    phase(b, "s_ph", "s_inc")
    sine(b, "s_ph", "s_x")
    b.op("LD", "s_ph"); b.op("MULI", imm=2 * ONE)                     # 2nd harmonic
    b.op("CMPI", imm=ONE); b.op("ADDI", imm=-ONE); b.op("STF", "_t"); b.op("ADDI", imm=ONE); b.op("STNF", "_t")
    sine(b, "_t", "_t")
    b.op("LD", "_t"); b.op("MULI", imm=q(0.4)); b.op("ADD", "s_x"); b.op("ST", "s_x")
    b.kreg("w_k", 1.0 - rc_exp(WH_TAU), "T", clamp=False)            # envelope: held while D3, then e^(-t / 0.28 s)
    b.op("BIT", 0, b.src(LATCH1, 3))
    at = b.skip_if(False)
    b.op("LDI", imm=ONE); b.op("RC", "w_e", imm=q(rc_exp(0.002)))    # D3 high: charge toward 1.0 (2 ms)
    at2 = b.jump()
    b.land(at)
    b.op("LD", "w_e"); b.op("MUL", "w_k"); b.op("ST", "w_e")          # D3 low: decay
    b.land(at2)
    b.op("LD", "w_e"); b.op("ADDI", imm=q(-WH_TH)); b.op("MAXI", imm=0); b.op("MULI", imm=q(1 / (1 - WH_TH)))
    b.op("MUL", "s_x"); b.op("MULI", imm=q(A_WHISTLE))
    b.op("ADD", "mix"); b.op("ST", "mix")

    # ---------------------------------------------------------------- fall: tone (D0) + warble (D1, not D3)
    b.kreg("t_inc", F_TONE / FS, "O", clamp=False)
    phase(b, "t_ph", "t_inc")
    sine(b, "t_ph", "t_x")
    b.op("BIT", 0, b.src(LATCH1, 0))
    gate(b, "t_g", 0.002)
    b.op("MUL", "t_x"); b.op("MULI", imm=q(A_TONE)); b.op("ADD", "mix"); b.op("ST", "mix")
    # warble: control phase u_ph restarts at 0 (top of the sweep) on D1 rising
    b.op("BIT", 0, b.src(LATCH1, 1)); b.op("LDI", imm=0); b.op("LDIF", imm=ONE); b.op("ST", "u_b")
    b.op("SUB", "u_bp"); b.op("CMPI", imm=q(0.5))
    b.op("LDI", imm=0); b.op("STF", "u_ph")
    b.op("LD", "u_b"); b.op("ST", "u_bp")
    b.kreg("u_inc", 1.0 / (W_T * FS), "T", clamp=False)
    phase(b, "u_ph", "u_inc")
    b.op("LD", "u_ph"); b.op("MULI", imm=2 * ONE); b.op("ADDI", imm=-ONE); b.op("ABS"); b.op("ST", "_u")   # 1 -> 0 -> 1
    oct_ = math.log2(W_HI / W_LO)
    b.op("MULI", imm=q(0.6)); b.op("ADDI", imm=q(0.4)); b.op("MUL", "_u"); b.op("MULI", imm=q(oct_))
    b.op("EXP"); b.op("MULI", imm=q(W_LO / FS)); b.op("MUL", "_fO"); b.op("ST", "u_inc2")
    phase(b, "v_ph", "u_inc2")
    sine(b, "v_ph", "v_x")
    b.op("BIT", 0, b.src(LATCH1, 1)); b.op("FAND", 1, b.src(LATCH1, 3))   # D1 and not D3
    gate(b, "v_g", 0.002)
    b.op("MUL", "v_x"); b.op("MULI", imm=q(A_WARBLE)); b.op("ADD", "mix"); b.op("ST", "mix")

    # ---------------------------------------------------------------- sound enable (port 3 D5)
    b.op("BIT", 0, b.src(LATCH1, 5))
    gate(b, "en", 0.005)
    b.op("MUL", "mix")
    b.op("OUT")
    return b.finish()
